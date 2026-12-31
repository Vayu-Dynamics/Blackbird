// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! `blackbird verify --ext <id>`: an extension's own gates, run by name.
//!
//! # Why this is separate from the core gate harness
//!
//! `blackbird verify` runs one case per CPU solver plus the canonical physics
//! suite, and its verdict is the repository's honesty record. A mod cannot
//! reach that code path: the gates live in their own crates, and the host's
//! `verify_gate:builtin.*` slots are sealed precisely so a mod cannot claim to
//! have replaced one (`blackbird_ext_abi::is_sealed_target`).
//!
//! What a mod *can* do is contribute a gate of its own, and this module runs
//! them. The core groups and the extension group are reported side by side and
//! never merged: `all_green` over the extension group means "every gate this
//! mod declared passed", which says nothing about the core gates, and the core
//! verdict says nothing about the mod.
//!
//! # The gate contract
//!
//! A capability declared with `"kind": "verify_gate"` answers one JSON object:
//!
//! ```json
//! {"passed": true, "detail": "20 nodes, 3 load cases, max residual 4e-12"}
//! ```
//!
//! `passed` is required and must be a boolean; `detail` is optional and is
//! carried into the report so a failure says more than "false". Anything else -
//! a list, a number, a missing `passed`, a string `"true"` - is a **failure**
//! with the shape named, never a silent pass: a gate that cannot say whether it
//! passed has not passed. A duplicate JSON key anywhere in the answer is
//! likewise a failure: `{"passed": false, "passed": true}` states two
//! verdicts, and keeping only the last would let the second erase the first.

use blackbird_core::CancelToken;
use blackbird_ext_abi::CapabilityKind;

use crate::registry::ExtensionRegistry;
use crate::ExtHostError;

/// One extension gate's outcome.
#[derive(Debug, Clone)]
pub struct ExtGateOutcome {
    /// Extension that declared the gate.
    pub ext: String,
    /// Full capability address, `verify_gate:user.mymod.smoke`.
    pub address: String,
    /// `true` when the gate actually answered. A refused or malformed answer
    /// is `checked = true, passed = false`: the gate ran and did not pass.
    pub checked: bool,
    /// `true` when there was nothing to run (the extension declares no gate).
    pub skipped: bool,
    pub passed: bool,
    /// What the gate said, or why it did not pass.
    pub detail: String,
}

/// The extension half of a `verify` report.
#[derive(Debug, Clone)]
pub struct ExtVerifyReport {
    /// Extensions asked for, in the order `--ext` named them.
    pub requested: Vec<String>,
    pub gates: Vec<ExtGateOutcome>,
    /// Every requested extension declared at least one gate, and every gate
    /// that ran passed.
    ///
    /// An extension with no gate makes this `false`: `verify --ext user.x` is
    /// a claim that `user.x` was checked, and running nothing is not that.
    pub all_green: bool,
}

impl ExtVerifyReport {
    /// The one-line reason this report is not green, or `None`.
    ///
    /// A gate that never ran and a gate that ran and failed are different
    /// worlds, so they never share a sentence: "failed" would claim a
    /// measurement that was never taken.
    pub fn failure_reason(&self) -> Option<String> {
        if self.all_green {
            return None;
        }
        let failed: Vec<&str> = self
            .gates
            .iter()
            .filter(|g| !g.skipped && !g.passed)
            .map(|g| g.address.as_str())
            .collect();
        let skipped: Vec<&str> = self
            .gates
            .iter()
            .filter(|g| g.skipped)
            .map(|g| g.ext.as_str())
            .collect();
        let nothing = || {
            format!(
                "nothing was checked for {}: declare a `verify_gate` capability, or drop it \
                 from `--ext` (an unchecked extension is not a checked one)",
                skipped.join(", ")
            )
        };
        match (failed.is_empty(), skipped.is_empty()) {
            (true, true) => Some(
                "no extension gate ran: `--ext` named no extension with a `verify_gate` \
                 capability"
                    .to_string(),
            ),
            (true, false) => Some(nothing()),
            (false, true) => Some(format!("extension gate failed: {}", failed.join(", "))),
            (false, false) => Some(format!(
                "extension gate failed: {}; {}",
                failed.join(", "),
                nothing()
            )),
        }
    }

    pub fn to_json(&self) -> serde_json::Value {
        serde_json::json!({
            "requested": self.requested,
            "gates": self
                .gates
                .iter()
                .map(|g| {
                    serde_json::json!({
                        "ext": g.ext,
                        "address": g.address,
                        "checked": g.checked,
                        "skipped": g.skipped,
                        "passed": g.passed,
                        "detail": g.detail,
                    })
                })
                .collect::<Vec<_>>(),
            "all_green": self.all_green,
            "note": "extension gates only: they are not the core verify groups, and a green \
                     extension group says nothing about the core gates",
        })
    }
}

/// Runs every `verify_gate` the named extensions declare.
///
/// A named id that discovery did not find is refused by [`ExtensionRegistry::load`],
/// which names the id and the roots searched. A gate that refuses or answers a
/// shape this contract does not define is a failure, not an error: the caller
/// wants a verdict per gate, and one broken mod must not stop the others from
/// reporting.
pub fn run_extension_gates(
    registry: &mut ExtensionRegistry,
    ids: &[String],
) -> Result<ExtVerifyReport, ExtHostError> {
    let mut gates = Vec::new();
    // One token for the whole sweep: a `verify` a user interrupts has no
    // worker to join, so the token is what a long gate polls.
    let cancel = CancelToken::never();
    for id in ids {
        if !registry
            .entry(id)
            .map(|e| e.is_loaded())
            .unwrap_or(false)
        {
            let state = registry
                .entry(id)
                .map(|e| e.state.as_str().to_string())
                .unwrap_or_else(|| "not discovered".to_string());
            return Err(ExtHostError::BadState {
                id: id.clone(),
                state,
                remedy: "`blackbird ext list` shows what discovery found; a `--ext` id must \
                         name a loadable extension"
                    .to_string(),
            });
        }
        let declared: Vec<String> = registry
            .entry(id)
            .map(|e| {
                e.manifest
                    .capabilities
                    .iter()
                    .filter(|c| c.kind == CapabilityKind::VerifyGate)
                    .map(|c| blackbird_ext_abi::capability_address(CapabilityKind::VerifyGate, &c.id))
                    .collect()
            })
            .unwrap_or_default();
        if declared.is_empty() {
            gates.push(ExtGateOutcome {
                ext: id.clone(),
                address: format!("verify_gate:{id}"),
                checked: false,
                skipped: true,
                passed: false,
                detail: "this extension declares no `verify_gate` capability, so there was \
                         nothing to check"
                    .to_string(),
            });
            continue;
        }
        for address in declared {
            gates.push(run_one(registry, id, &address, &cancel));
        }
    }
    let all_green = !gates.is_empty() && gates.iter().all(|g| g.passed);
    Ok(ExtVerifyReport {
        requested: ids.to_vec(),
        gates,
        all_green,
    })
}

/// One gate: call it, then read its answer against the contract.
fn run_one(
    registry: &mut ExtensionRegistry,
    ext: &str,
    address: &str,
    cancel: &CancelToken,
) -> ExtGateOutcome {
    let mut outcome = ExtGateOutcome {
        ext: ext.to_string(),
        address: address.to_string(),
        checked: true,
        skipped: false,
        passed: false,
        detail: String::new(),
    };
    let answer = match registry.invoke(address, b"{}", cancel) {
        Ok(bytes) => bytes,
        Err(e) => {
            // A gate that threw did not pass. The error is the detail.
            outcome.detail = format!("the gate refused to answer: {e}");
            return outcome;
        }
    };
    let (passed, detail) = read_gate_answer(&answer);
    outcome.passed = passed;
    outcome.detail = detail;
    outcome
}

/// Read one gate answer against the contract: `(passed, detail)`, where
/// anything the contract does not define is `(false, why)`.
fn read_gate_answer(answer: &[u8]) -> (bool, String) {
    let value: serde_json::Value = match serde_json::from_slice(answer) {
        Ok(v) => v,
        Err(e) => {
            return (
                false,
                format!(
                    "the gate's answer is not JSON ({e}); expected `{{\"passed\": true, \
                     \"detail\": \"...\"}}`"
                ),
            );
        }
    };
    // Duplicate keys: serde keeps only the last occurrence, so
    // `{"passed":false,...,"passed":true}` would read as a pass and the
    // first verdict would be silently dropped. Scan the raw answer (only
    // now that it is known-valid JSON) and fail the gate naming the key:
    // an answer that states its verdict twice has not stated it once.
    if let Ok(text) = std::str::from_utf8(answer) {
        if let Some((key, line, column)) = blackbird_ext_abi::manifest::duplicate_json_key(text) {
            return (
                false,
                format!(
                    "the gate's answer carries duplicate JSON key `{key}` at line {line}, \
                     column {column}: serde keeps only the last occurrence, so the earlier \
                     `{key}` would be silently dropped; keep exactly one `{key}` per object"
                ),
            );
        }
    }
    let Some(object) = value.as_object() else {
        return (
            false,
            format!(
                "the gate answered a {}, not an object; expected `{{\"passed\": bool, \
                 \"detail\": \"...\"}}`",
                shape_of(&value)
            ),
        );
    };
    match object.get("passed") {
        Some(serde_json::Value::Bool(passed)) => {
            let detail = object
                .get("detail")
                .and_then(|d| d.as_str())
                .unwrap_or(if *passed { "" } else { "the gate reported a failure" })
                .to_string();
            (*passed, detail)
        }
        Some(other) => (
            false,
            format!(
                "`passed` is {}, not a boolean: a gate answers true or false, because a \
                 truthy string cannot be told apart from a typo",
                shape_of(other)
            ),
        ),
        None => (
            false,
            format!(
                "the answer has no `passed` field (keys: {}); a gate must state its verdict",
                object.keys().cloned().collect::<Vec<_>>().join(", ")
            ),
        ),
    }
}

fn shape_of(value: &serde_json::Value) -> &'static str {
    match value {
        serde_json::Value::Null => "null",
        serde_json::Value::Bool(_) => "boolean",
        serde_json::Value::Number(_) => "number",
        serde_json::Value::String(_) => "string",
        serde_json::Value::Array(_) => "list",
        serde_json::Value::Object(_) => "object",
    }
}

#[cfg(test)]
mod tests {
    use super::read_gate_answer;

    #[test]
    fn a_duplicate_passed_key_is_a_failed_gate_not_a_pass() {
        // serde keeps the last `passed`, so without a raw-text scan this
        // answer reads as a pass even though it first said false: an
        // ambiguous verdict is a failure, never a silent pass.
        let (passed, detail) =
            read_gate_answer(br#"{"passed":false,"detail":"residual too large","passed":true}"#);
        assert!(!passed, "duplicate `passed` must not pass: {detail}");
        assert!(
            detail.contains("duplicate JSON key `passed`"),
            "detail must name the duplicate key: {detail}"
        );
    }

    #[test]
    fn an_escaped_spelling_of_passed_still_collides() {
        let (passed, detail) = read_gate_answer(br#"{"passed":false,"pass\u0065d":true}"#);
        assert!(!passed, "escaped duplicate must not pass: {detail}");
        assert!(
            detail.contains("duplicate JSON key `passed`"),
            "detail must name the decoded duplicate key: {detail}"
        );
    }

    #[test]
    fn a_duplicate_detail_key_is_a_failed_gate() {
        let (passed, detail) =
            read_gate_answer(br#"{"passed":true,"detail":"fine","detail":"also fine"}"#);
        assert!(!passed, "duplicate `detail` must not pass: {detail}");
        assert!(
            detail.contains("duplicate JSON key `detail`"),
            "detail must name the duplicate key: {detail}"
        );
    }

    #[test]
    fn ordinary_pass_and_fail_answers_are_read_as_before() {
        let (passed, detail) = read_gate_answer(br#"{"passed":true,"detail":"20 nodes"}"#);
        assert!(passed);
        assert_eq!(detail, "20 nodes");
        let (passed, detail) = read_gate_answer(br#"{"passed":false,"detail":"residual 1e-2"}"#);
        assert!(!passed);
        assert_eq!(detail, "residual 1e-2");
        let (passed, detail) = read_gate_answer(br#"{"passed":false}"#);
        assert!(!passed);
        assert_eq!(detail, "the gate reported a failure");
    }

    #[test]
    fn duplicate_looking_text_inside_a_string_is_legal() {
        let (passed, detail) = read_gate_answer(
            br##"{"passed":true,"detail":"saw {\"passed\":false,\"passed\":true} upstream"}"##,
        );
        assert!(passed, "string content is not a key: {detail}");
        assert!(detail.contains("upstream"), "{detail}");
    }

    #[test]
    fn the_same_key_in_a_nested_object_is_legal() {
        let (passed, detail) = read_gate_answer(
            br#"{"passed":true,"detail":"ok","meta":{"passed":false},"other":{"passed":false}}"#,
        );
        assert!(passed, "nested keys are their own object: {detail}");
        assert_eq!(detail, "ok");
    }

    #[test]
    fn malformed_answers_still_fail_with_the_shape_named() {
        let (passed, detail) = read_gate_answer(b"not json");
        assert!(!passed);
        assert!(detail.contains("not JSON"), "{detail}");
        let (passed, detail) = read_gate_answer(br#"[true]"#);
        assert!(!passed);
        assert!(detail.contains("answered a list"), "{detail}");
        let (passed, detail) = read_gate_answer(br#"{"detail":"no verdict"}"#);
        assert!(!passed);
        assert!(detail.contains("no `passed` field"), "{detail}");
        let (passed, detail) = read_gate_answer(br#"{"passed":"true"}"#);
        assert!(!passed);
        assert!(detail.contains("not a boolean"), "{detail}");
    }
}
