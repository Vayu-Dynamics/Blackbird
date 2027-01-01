// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Client for the remote-worker protocol.
//!
//! The bearer token comes from a caller-supplied value (in the CLI, the
//! value of an environment variable named by `--token-env`). It is sent
//! only in the `Authorization` header and never appears in a URL, an error
//! message, or a log line.
//!
//! Every result bundle is verified locally before it is presented as
//! valid: the receipt's `results_hash` is recomputed from the results and
//! every artifact's SHA-256 is checked against the bytes that arrived. A
//! mismatch quarantines the raw bundle beside the requested output path
//! and fails loudly, naming the file and both hashes.

use std::path::Path;
use std::time::Duration;

use blackbird_core::scene::sha256_hex;
use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::bundle::{
    Artifact, CaseBundle, ResultBundle, ARTIFACT_RECEIPT, ARTIFACT_RESULTS,
};
use crate::error::RemoteError;

/// Default environment variable name holding the bearer token.
pub const DEFAULT_TOKEN_ENV: &str = "BLACKBIRD_TOKEN";

pub struct WorkerClient {
    pub base_url: String,
    agent: ureq::Agent,
    token: String,
}

/// Resolves a token from the named environment variable.
///
/// The error names the variable and the remedy, never a value.
pub fn token_from_env(env_name: &str) -> Result<String, RemoteError> {
    match std::env::var(env_name) {
        Ok(v) if !v.trim().is_empty() => Ok(v.trim().to_string()),
        _ => Err(RemoteError::MissingToken(env_name.to_string())),
    }
}

impl WorkerClient {
    pub fn new(base_url: impl Into<String>, token: impl Into<String>) -> Self {
        let cfg = ureq::Agent::config_builder()
            .timeout_global(Some(Duration::from_secs(120)))
            .http_status_as_error(false)
            .build();
        Self {
            base_url: base_url.into().trim_end_matches('/').to_string(),
            agent: ureq::Agent::new_with_config(cfg),
            token: token.into(),
        }
    }

    /// Builds a client whose token is read from `env_name`. The variable is
    /// never echoed in an error.
    pub fn from_env(base_url: impl Into<String>, env_name: &str) -> Result<Self, RemoteError> {
        let token = token_from_env(env_name)?;
        Ok(Self::new(base_url, token))
    }

    fn url(&self, path: &str) -> String {
        format!("{}{}", self.base_url, path)
    }

    fn auth_header(&self) -> String {
        format!("Bearer {}", self.token)
    }

    fn handle(
        &self,
        url: &str,
        resp: Result<ureq::http::Response<ureq::Body>, ureq::Error>,
    ) -> Result<(u16, String), RemoteError> {
        let mut resp = resp.map_err(|e| RemoteError::Http {
            url: url.to_string(),
            message: e.to_string(),
        })?;
        let status = resp.status().as_u16();
        let body = resp
            .body_mut()
            .read_to_string()
            .map_err(|e| RemoteError::Http {
                url: url.to_string(),
                message: e.to_string(),
            })?;
        if status == 401 || status == 403 {
            let message = error_message(&body);
            return Err(RemoteError::Unauthorized {
                status,
                url: url.to_string(),
                message,
            });
        }
        Ok((status, body))
    }

    /// `GET /health` (no authentication).
    pub fn health(&self) -> Result<Value, RemoteError> {
        let url = self.url("/health");
        let (status, body) = self.handle(&url, self.agent.get(&url).call())?;
        if !(200..300).contains(&status) {
            return Err(RemoteError::HttpStatus {
                status,
                url,
                message: error_message(&body),
            });
        }
        parse_value_response("health", &url, &body)
    }

    /// `GET /jobs`.
    pub fn jobs(&self) -> Result<Value, RemoteError> {
        let url = self.url("/jobs");
        let (status, body) = self.handle(
            &url,
            self.agent
                .get(&url)
                .header("Authorization", &self.auth_header())
                .call(),
        )?;
        if !(200..300).contains(&status) {
            return Err(RemoteError::HttpStatus {
                status,
                url,
                message: error_message(&body),
            });
        }
        parse_value_response("jobs", &url, &body)
    }

    /// `POST /jobs`. Returns the worker-assigned `job_id`.
    pub fn submit(&self, bundle: &CaseBundle) -> Result<String, RemoteError> {
        let url = self.url("/jobs");
        let (status, body) = self.handle(
            &url,
            self.agent
                .post(&url)
                .header("Authorization", &self.auth_header())
                .send_json(bundle),
        )?;
        if status != 201 {
            let message = error_message(&body);
            if status == 409 {
                return Err(RemoteError::InvalidBundle(message));
            }
            return Err(RemoteError::HttpStatus {
                status,
                url,
                message,
            });
        }
        parse_submit_response(&url, &body)
    }

    /// `GET /jobs/<id>`.
    pub fn status(&self, job_id: &str) -> Result<Value, RemoteError> {
        let url = self.url(&format!("/jobs/{job_id}"));
        let (status, body) = self.handle(
            &url,
            self.agent
                .get(&url)
                .header("Authorization", &self.auth_header())
                .call(),
        )?;
        if !(200..300).contains(&status) {
            return Err(RemoteError::HttpStatus {
                status,
                url,
                message: error_message(&body),
            });
        }
        parse_value_response("status", &url, &body)
    }

    /// `POST /jobs/<id>/cancel`.
    pub fn cancel(&self, job_id: &str) -> Result<Value, RemoteError> {
        let url = self.url(&format!("/jobs/{job_id}/cancel"));
        let (status, body) = self.handle(
            &url,
            self.agent
                .post(&url)
                .header("Authorization", &self.auth_header())
                .send_json(serde_json::json!({})),
        )?;
        if !(200..300).contains(&status) {
            return Err(RemoteError::HttpStatus {
                status,
                url,
                message: error_message(&body),
            });
        }
        parse_value_response("cancel", &url, &body)
    }

    /// `GET /jobs/<id>/result`. Returns `JobPending` while the job is not
    /// finished, `JobFailed` / `JobCancelled` when it ended without a
    /// result.
    pub fn result(&self, job_id: &str) -> Result<(ResultBundle, String), RemoteError> {
        let url = self.url(&format!("/jobs/{job_id}/result"));
        let (status, body) = self.handle(
            &url,
            self.agent
                .get(&url)
                .header("Authorization", &self.auth_header())
                .call(),
        )?;
        match status {
            200 => Ok((parse_result_bundle(job_id, &body)?, body)),
            202 => {
                if let Some(err) = result_duplicate_key_error(&url, &body) {
                    return Err(err);
                }
                let v: Value = serde_json::from_str(&body).unwrap_or(Value::Null);
                Err(RemoteError::JobPending {
                    job_id: job_id.to_string(),
                    status: v
                        .get("status")
                        .and_then(Value::as_str)
                        .unwrap_or("running")
                        .to_string(),
                })
            }
            409 => {
                if let Some(err) = result_duplicate_key_error(&url, &body) {
                    return Err(err);
                }
                let v: Value = serde_json::from_str(&body).unwrap_or(Value::Null);
                let state = v
                    .get("status")
                    .and_then(Value::as_str)
                    .unwrap_or("failed");
                let message = v
                    .get("error")
                    .and_then(Value::as_str)
                    .unwrap_or("no detail")
                    .to_string();
                if state == "cancelled" {
                    Err(RemoteError::JobCancelled {
                        job_id: job_id.to_string(),
                        message,
                    })
                } else {
                    Err(RemoteError::JobFailed {
                        job_id: job_id.to_string(),
                        message,
                    })
                }
            }
            other => Err(RemoteError::HttpStatus {
                status: other,
                url,
                message: error_message(&body),
            }),
        }
    }
}

/// Parses a free-form JSON response (`health`/`jobs`/`status`/`cancel`).
/// Duplicate keys would last-win silently -- a duplicate `status` can
/// flip a failed job to done in the client's poll loops -- so refuse
/// them by name after a successful parse. (`error_message` is
/// deliberately not scanned: it is the error path, and refusing there
/// would mask the real HTTP/auth failure.)
fn parse_value_response(context: &str, url: &str, body: &str) -> Result<Value, RemoteError> {
    let value: Value = serde_json::from_str(body).map_err(|e| RemoteError::Http {
        url: url.to_string(),
        message: format!("{context} response is not JSON: {e}"),
    })?;
    if let Some(message) = duplicate_key_message(&format!("{context} response"), body) {
        return Err(RemoteError::Http {
            url: url.to_string(),
            message,
        });
    }
    Ok(value)
}

/// Duplicate-key refusal for a non-200 result body (202 pending / 409
/// failed-or-cancelled), where a duplicate `status` would misclassify
/// the terminal state. Only when the body parses: a non-JSON body keeps
/// the existing fallback classification.
fn result_duplicate_key_error(url: &str, body: &str) -> Option<RemoteError> {
    serde_json::from_str::<Value>(body).ok()?;
    duplicate_key_message("result response", body).map(|message| RemoteError::Http {
        url: url.to_string(),
        message,
    })
}

/// Parses a submit response body, returning the worker-assigned job id.
/// A duplicate `job_id` would last-win silently and the client would
/// poll/cancel/fetch a different job than a first-win reader sees, so
/// refuse duplicate keys by name after a successful parse.
fn parse_submit_response(url: &str, body: &str) -> Result<String, RemoteError> {
    let value: Value = serde_json::from_str(body).map_err(|e| RemoteError::Http {
        url: url.to_string(),
        message: format!("submit response is not JSON: {e}"),
    })?;
    if let Some(message) = duplicate_key_message("submit response", body) {
        return Err(RemoteError::Http {
            url: url.to_string(),
            message,
        });
    }
    value
        .get("job_id")
        .and_then(Value::as_str)
        .map(str::to_string)
        .ok_or_else(|| RemoteError::BadResultBundle("submit response has no job_id".to_string()))
}

/// Parses a result-bundle body for the job that was requested. Split
/// out of `result` so the parse contract is testable without a live
/// worker. The envelope `job_id` must name the requested job and the
/// receipt `run_id` must name the same job: a bundle for a different
/// job is refused rather than handed back as this job's results.
fn parse_result_bundle(expected_job_id: &str, body: &str) -> Result<ResultBundle, RemoteError> {
    let bundle: ResultBundle = serde_json::from_str(body)
        .map_err(|e| RemoteError::BadResultBundle(format!("result bundle is malformed: {e}")))?;
    if bundle.job_id != expected_job_id {
        return Err(RemoteError::BadResultBundle(format!(
            "result bundle names job `{}` but job `{expected_job_id}` was requested; \
             refusing another job's results",
            bundle.job_id
        )));
    }
    if bundle.receipt.run_id != bundle.job_id {
        return Err(RemoteError::BadResultBundle(format!(
            "result bundle for job `{}` carries a receipt for run `{}`; the receipt \
             must name the same job as the envelope",
            bundle.job_id, bundle.receipt.run_id
        )));
    }
    // `results` is a free-form `Value`: duplicate keys inside it have
    // already last-won, and the receipt hash is recomputed over the
    // survivor, so a crafted envelope with two values for one coefficient
    // would verify against a hash of the second. Scan the raw body and
    // refuse by name, as the other JSON ingresses do.
    if let Some(err) = duplicate_key_error("result bundle", body) {
        return Err(err);
    }
    Ok(bundle)
}

/// The duplicate-key refusal for one raw JSON document, if it has one.
/// Call only after a successful parse (the scanner's contract).
fn duplicate_key_error(context: &str, text: &str) -> Option<RemoteError> {
    duplicate_key_message(context, text).map(RemoteError::BadResultBundle)
}

/// The duplicate-key refusal message for one raw JSON document, if any.
/// Call only after a successful parse (the scanner's contract).
fn duplicate_key_message(context: &str, text: &str) -> Option<String> {
    blackbird_ext_host::duplicate_json_key(text).map(|(key, line, column)| {
        format!(
            "{context} has duplicate JSON key `{key}` at line {line}, column {column}: \
             serde keeps only the last occurrence, so the earlier `{key}` would be \
             silently dropped; keep exactly one `{key}` per object"
        )
    })
}

fn error_message(body: &str) -> String {
    if let Ok(v) = serde_json::from_str::<Value>(body) {
        let code = v.get("code").and_then(Value::as_str);
        let err = v.get("error").and_then(Value::as_str);
        match (code, err) {
            (Some(c), Some(e)) => return format!("{c}: {e}"),
            (None, Some(e)) => return e.to_string(),
            _ => {}
        }
    }
    let trimmed = body.trim();
    if trimmed.is_empty() {
        "empty response body".to_string()
    } else {
        trimmed.chars().take(300).collect()
    }
}

/// One artifact's verification outcome.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct ArtifactCheck {
    pub path: String,
    pub sha256: String,
    pub bytes: usize,
    pub ok: bool,
}

/// What local verification proved about a returned bundle.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct VerificationReport {
    pub verified: bool,
    pub results_hash: String,
    pub artifacts: Vec<ArtifactCheck>,
}

/// Recomputes the results hash the way `build_receipt` hashed it: the
/// results object with its `results_hash` key (added after hashing)
/// removed.
pub fn recompute_results_hash(results: &Value) -> Result<String, RemoteError> {
    let mut hashed = results.clone();
    if let Some(obj) = hashed.as_object_mut() {
        obj.remove("results_hash");
    }
    let bytes = serde_json::to_vec(&hashed)
        .map_err(|e| RemoteError::BadResultBundle(format!("results do not serialize: {e}")))?;
    Ok(sha256_hex(&bytes))
}

/// Verifies a returned result bundle and, on failure, writes the raw JSON
/// to `quarantine_path` so a rejected result is preserved and clearly named
/// instead of being presented as valid.
pub fn verify_result_bundle(
    bundle: &ResultBundle,
    raw_json: &str,
    quarantine_path: &Path,
) -> Result<VerificationReport, RemoteError> {
    let quarantine = |err: RemoteError| -> RemoteError {
        if let Some(parent) = quarantine_path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let _ = std::fs::write(quarantine_path, raw_json);
        err
    };

    // 1. Receipt's results_hash against the results object.
    let recomputed = match recompute_results_hash(&bundle.results) {
        Ok(h) => h,
        Err(e) => return Err(quarantine(e)),
    };
    // Hex case is spelling, not content: the recomputed digest is
    // lowercase, but an uppercase receipt spelling is the same hash.
    if !recomputed.eq_ignore_ascii_case(&bundle.receipt.results_hash) {
        return Err(quarantine(RemoteError::ResultsHashMismatch {
            expected: bundle.receipt.results_hash.clone(),
            actual: recomputed,
            quarantine: quarantine_path.display().to_string(),
        }));
    }
    if let Some(stated) = bundle.results.get("results_hash").and_then(Value::as_str) {
        // As above, hex case is spelling, not content: the stated and
        // receipt spellings may differ in case and still agree.
        if !stated.eq_ignore_ascii_case(&bundle.receipt.results_hash) {
            return Err(quarantine(RemoteError::ResultsHashMismatch {
                expected: bundle.receipt.results_hash.clone(),
                actual: stated.to_string(),
                quarantine: quarantine_path.display().to_string(),
            }));
        }
    }

    // 2. Every artifact's SHA-256 against the bytes that arrived.
    let mut checks = Vec::with_capacity(bundle.artifacts.len());
    let mut decoded: Vec<(String, Vec<u8>)> = Vec::with_capacity(bundle.artifacts.len());
    for artifact in &bundle.artifacts {
        let bytes = match decode_artifact(artifact) {
            Ok(b) => b,
            Err(e) => return Err(quarantine(e)),
        };
        let actual = sha256_hex(&bytes);
        // Hex case is spelling, not content: accept an uppercase
        // declared digest, and report the canonical lowercase actual.
        let ok = actual.eq_ignore_ascii_case(&artifact.sha256);
        checks.push(ArtifactCheck {
            path: artifact.path.clone(),
            sha256: actual.clone(),
            bytes: bytes.len(),
            ok,
        });
        if !ok {
            return Err(quarantine(RemoteError::ArtifactHashMismatch {
                path: artifact.path.clone(),
                expected: artifact.sha256.clone(),
                actual,
                quarantine: quarantine_path.display().to_string(),
            }));
        }
        decoded.push((artifact.path.clone(), bytes));
    }

    // 3. The standard artifacts must agree with the envelope they came in:
    // a self-consistent `results.json` carrying different numbers would
    // still pass the envelope check above.
    for (path, bytes) in &decoded {
        let parsed: Value = match serde_json::from_slice(bytes) {
            Ok(v) => v,
            Err(e) => {
                return Err(quarantine(RemoteError::BadResultBundle(format!(
                    "artifact `{path}` is not valid JSON: {e}"
                ))))
            }
        };
        // Same hole one level down: duplicates inside a decoded artifact
        // collapse before the envelope comparison below, so both sides
        // would agree on the survivor. Refuse (and quarantine) by name.
        if let Ok(text) = std::str::from_utf8(bytes) {
            if let Some(err) = duplicate_key_error(&format!("artifact `{path}`"), text) {
                return Err(quarantine(err));
            }
        }
        if path == ARTIFACT_RESULTS && parsed != bundle.results {
            return Err(quarantine(RemoteError::BadResultBundle(format!(
                "artifact `{path}` does not match the bundle's results object; {path} was not \
                 what the receipt hashed"
            ))));
        }
        if path == ARTIFACT_RECEIPT {
            let receipt: blackbird_core::RunReceipt = match serde_json::from_value(parsed) {
                Ok(r) => r,
                Err(e) => {
                    return Err(quarantine(RemoteError::BadResultBundle(format!(
                        "artifact `{path}` is not a RunReceipt: {e}"
                    ))))
                }
            };
            // The artifact must carry the envelope receipt itself,
            // not just its hashes: comparing only results_hash and
            // scene_hash let a receipt.json whose status, headline
            // coefficients, or gate_note diverged verify as the
            // checked envelope. Compare the full parsed receipts as
            // canonical JSON (so defaults materialize the same way on
            // both sides), with hex case normalized: case is spelling,
            // not content, and an uppercase hash spelling still
            // carries the same receipt.
            let canonical = |receipt: &blackbird_core::RunReceipt| -> Option<Value> {
                let mut value = serde_json::to_value(receipt).ok()?;
                for field in ["results_hash", "scene_hash"] {
                    if let Some(hash) = value.get(field).and_then(Value::as_str) {
                        let lowered = hash.to_ascii_lowercase();
                        value[field] = Value::String(lowered);
                    }
                }
                Some(value)
            };
            if canonical(&receipt) != canonical(&bundle.receipt) {
                return Err(quarantine(RemoteError::BadResultBundle(format!(
                    "artifact `{path}` carries a different receipt than the bundle envelope"
                ))));
            }
        }
    }
    let has_receipt = decoded.iter().any(|(p, _)| p == ARTIFACT_RECEIPT);
    let has_results = decoded.iter().any(|(p, _)| p == ARTIFACT_RESULTS);
    if !has_receipt || !has_results {
        return Err(quarantine(RemoteError::BadResultBundle(
            "result bundle is missing its standard `receipt.json` / `results.json` artifacts"
                .to_string(),
        )));
    }

    Ok(VerificationReport {
        verified: true,
        // Canonical lowercase spelling, whatever case the receipt used.
        results_hash: recomputed,
        artifacts: checks,
    })
}

fn decode_artifact(artifact: &Artifact) -> Result<Vec<u8>, RemoteError> {
    use base64::Engine as _;
    base64::engine::general_purpose::STANDARD
        .decode(artifact.content_base64.as_bytes())
        .map_err(|e| {
            RemoteError::BadResultBundle(format!(
                "artifact `{}` is not valid base64: {e}",
                artifact.path
            ))
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Read as _, Write as _};

    /// One-shot HTTP server returning a canned status/body, so client
    /// response parsing is testable without a live worker.
    fn canned_client(status: u16, body: &str) -> WorkerClient {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let body = body.to_string();
        std::thread::spawn(move || {
            if let Ok((mut stream, _)) = listener.accept() {
                let mut buf = [0u8; 65536];
                let mut req = Vec::new();
                loop {
                    match stream.read(&mut buf) {
                        Ok(0) | Err(_) => break,
                        Ok(n) => {
                            req.extend_from_slice(&buf[..n]);
                            let text = String::from_utf8_lossy(&req);
                            if let Some(pos) = text.find("\r\n\r\n") {
                                let len = text[..pos]
                                    .lines()
                                    .find_map(|l| {
                                        l.to_ascii_lowercase()
                                            .strip_prefix("content-length:")
                                            .map(|v| v.trim().parse::<usize>().unwrap_or(0))
                                    })
                                    .unwrap_or(0);
                                if req.len() >= pos + 4 + len {
                                    break;
                                }
                            }
                        }
                    }
                }
                let _ = write!(
                    stream,
                    "HTTP/1.1 {status} X\r\ncontent-type: application/json\r\ncontent-length: {}\r\nconnection: close\r\n\r\n{body}",
                    body.len()
                );
            }
        });
        WorkerClient::new(format!("http://{addr}"), "test-token")
    }

    fn dummy_bundle() -> CaseBundle {
        serde_json::from_value(serde_json::json!({
            "schema_version": "1", "case_name": "c", "scene_json": "{}",
            "solver": "panel_2d"
        }))
        .unwrap()
    }

    #[test]
    fn submit_refuses_duplicate_json_keys() {
        // Duplicate job_id last-wins pre-fix: client polls the second job.
        let client = canned_client(
            201,
            r#"{"job_id":"job-1","job_id":"job-2","status":"queued"}"#,
        );
        let err = client.submit(&dummy_bundle()).unwrap_err();
        assert!(
            err.to_string().contains("duplicate JSON key `job_id`"),
            "{err}"
        );
        // Escaped spelling collides too.
        let client = canned_client(201, r#"{"job_id":"job-1","job\u005fid":"job-2"}"#);
        let err = client.submit(&dummy_bundle()).unwrap_err();
        assert!(
            err.to_string().contains("duplicate JSON key `job_id`"),
            "{err}"
        );
        // Controls: clean body returns its id; missing id still refused.
        let client = canned_client(201, r#"{"job_id":"job-1","status":"queued"}"#);
        assert_eq!(client.submit(&dummy_bundle()).unwrap(), "job-1");
        let client = canned_client(201, r#"{"status":"queued"}"#);
        assert!(client.submit(&dummy_bundle()).is_err());
    }

    fn bundle_json(results: &str) -> String {
        format!(
            r#"{{"job_id":"job-1","receipt":{{"run_id":"job-1","scene_hash":"s","solver_version":"0","seed":1,"host_gpu":"cpu","status":"completed","results_hash":"h","headline_coefficients":{{"cl":0.5,"cd":0.01,"cm":0.0,"attached_flow":true}}}},"results":{results},"artifacts":[]}}"#
        )
    }

    #[test]
    fn status_loaders_refuse_duplicate_json_keys() {
        // Duplicate status last-wins pre-fix: a failed job reads done.
        let client = canned_client(200, r#"{"job_id":"j1","status":"failed","status":"done"}"#);
        let err = client.status("j1").unwrap_err();
        assert!(
            err.to_string().contains("duplicate JSON key `status`"),
            "{err}"
        );
        // Escaped spelling collides too.
        let client = canned_client(200, r#"{"status":"failed","statu\u0073":"done"}"#);
        assert!(client.status("j1").is_err());
        let client = canned_client(200, r#"{"ok":true,"ok":false}"#);
        assert!(client.health().is_err());
        let client = canned_client(200, r#"[{"job_id":"a","job_id":"b"}]"#);
        assert!(client.jobs().is_err());
        let client = canned_client(200, r#"{"status":"running","status":"cancelled"}"#);
        assert!(client.cancel("j1").is_err());
        // Result 409: duplicate status misclassifies failed vs cancelled.
        let client = canned_client(
            409,
            r#"{"status":"failed","status":"cancelled","error":"x"}"#,
        );
        let err = client.result("j1").unwrap_err();
        assert!(
            err.to_string().contains("duplicate JSON key `status`"),
            "{err}"
        );
        // Result 202 duplicate status likewise refused, not JobPending.
        let client = canned_client(202, r#"{"status":"queued","status":"running"}"#);
        let err = client.result("j1").unwrap_err();
        assert!(
            err.to_string().contains("duplicate JSON key `status`"),
            "{err}"
        );
        // Controls: clean and sibling-key bodies parse unchanged.
        let client = canned_client(200, r#"{"job_id":"j1","status":"done"}"#);
        assert_eq!(client.status("j1").unwrap()["status"], "done");
        let client = canned_client(200, r#"{"a":{"status":"x"},"b":{"status":"y"}}"#);
        assert!(client.health().is_ok());
        let client = canned_client(409, r#"{"status":"cancelled","error":"x"}"#);
        assert!(matches!(
            client.result("j1").unwrap_err(),
            RemoteError::JobCancelled { .. }
        ));
    }

    #[test]
    fn result_bundle_refuses_duplicate_json_keys() {
        // Duplicate nested in `results` (a `Value`, so serde last-wins and
        // the hash check would only ever see the survivor).
        let err = parse_result_bundle("job-1", &bundle_json(r#"{"cl":0.1,"cl":0.5}"#)).unwrap_err();
        assert!(err.to_string().contains("duplicate JSON key `cl`"), "{err}");
        // Escaped spelling of the same key collides too.
        let err =
            parse_result_bundle("job-1", &bundle_json(r#"{"cl":0.1,"\u0063l":0.5}"#)).unwrap_err();
        assert!(err.to_string().contains("duplicate JSON key `cl`"), "{err}");
        // Controls: same key in sibling objects, duplicate-looking text in
        // a string value, and a clean bundle all parse.
        parse_result_bundle(
            "job-1",
            &bundle_json(r#"{"a":{"cl":0.1},"b":{"cl":0.5},"note":"\"cl\":0.1,\"cl\":0.5"}"#),
        )
        .unwrap();
        parse_result_bundle("job-1", &bundle_json(r#"{"cl":0.5}"#)).unwrap();
    }

    #[test]
    fn result_bundle_for_a_different_job_is_refused() {
        // The parse funnel itself refuses a mismatched envelope, a
        // mismatched receipt run_id, and accepts a matching bundle.
        let err = parse_result_bundle("job-2", &bundle_json(r#"{"cl":0.5}"#)).unwrap_err();
        assert!(matches!(err, RemoteError::BadResultBundle(_)), "{err}");
        assert!(err.to_string().contains("job-2"), "{err}");
        assert!(err.to_string().contains("job-1"), "{err}");
        let mismatched_run =
            bundle_json(r#"{"cl":0.5}"#).replace(r#""run_id":"job-1""#, r#""run_id":"r1""#);
        let err = parse_result_bundle("job-1", &mismatched_run).unwrap_err();
        assert!(matches!(err, RemoteError::BadResultBundle(_)), "{err}");
        assert!(err.to_string().contains("r1"), "{err}");
        assert!(err.to_string().contains("job-1"), "{err}");
        parse_result_bundle("job-1", &bundle_json(r#"{"cl":0.5}"#)).unwrap();

        // Envelope names a different job than the one requested: the
        // client must not hand back another job's results as this job's.
        let client = canned_client(200, &bundle_json(r#"{"cl":0.5}"#));
        let err = client.result("job-2").unwrap_err();
        assert!(matches!(err, RemoteError::BadResultBundle(_)), "{err}");
        assert!(err.to_string().contains("job-2"), "{err}");
        assert!(err.to_string().contains("job-1"), "{err}");

        // Envelope matches but the receipt's run_id names a different
        // run than the envelope job.
        let mismatched_run =
            bundle_json(r#"{"cl":0.5}"#).replace(r#""run_id":"job-1""#, r#""run_id":"r1""#);
        let client = canned_client(200, &mismatched_run);
        let err = client.result("job-1").unwrap_err();
        assert!(matches!(err, RemoteError::BadResultBundle(_)), "{err}");
        assert!(err.to_string().contains("r1"), "{err}");
        assert!(err.to_string().contains("job-1"), "{err}");

        // Control: envelope and receipt both name the requested job.
        let client = canned_client(200, &bundle_json(r#"{"cl":0.5}"#));
        let (bundle, _body) = client.result("job-1").unwrap();
        assert_eq!(bundle.job_id, "job-1");
        assert_eq!(bundle.receipt.run_id, "job-1");
    }

    #[test]
    fn verify_refuses_duplicate_keys_inside_artifacts() {
        let results = serde_json::json!({ "cl": 0.5 });
        let hash = recompute_results_hash(&results).unwrap();
        let receipt: blackbird_core::RunReceipt = serde_json::from_value(serde_json::json!({
            "run_id": "r1", "scene_hash": "s", "solver_version": "0", "seed": 1,
            "host_gpu": "cpu", "status": "completed", "results_hash": hash,
            "headline_coefficients": { "cl": 0.5, "cd": 0.01, "cm": 0.0, "attached_flow": true }
        }))
        .unwrap();
        let receipt_bytes = serde_json::to_vec(&receipt).unwrap();
        let dir = std::env::temp_dir().join("blackbird_remote_dup_keys_test");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let quarantine = dir.join("quarantine.json");
        // results.json carries a duplicate that collapses to exactly the
        // envelope results, with a correct artifact SHA-256: only the
        // duplicate-key scan can refuse it, and it must quarantine.
        let bundle = ResultBundle {
            job_id: "job-1".to_string(),
            receipt: receipt.clone(),
            results: results.clone(),
            artifacts: vec![
                Artifact::from_bytes(ARTIFACT_RECEIPT, &receipt_bytes),
                Artifact::from_bytes(ARTIFACT_RESULTS, br#"{"cl":0.1,"cl":0.5}"#),
            ],
        };
        let err = verify_result_bundle(&bundle, "raw", &quarantine).unwrap_err();
        assert!(err.to_string().contains("duplicate JSON key `cl`"), "{err}");
        assert!(err.to_string().contains(ARTIFACT_RESULTS), "{err}");
        assert!(quarantine.exists());
        // Valid bundle round-trips.
        let bundle = ResultBundle {
            artifacts: vec![
                Artifact::from_bytes(ARTIFACT_RECEIPT, &receipt_bytes),
                Artifact::from_bytes(ARTIFACT_RESULTS, br#"{"cl":0.5}"#),
            ],
            ..bundle
        };
        let report = verify_result_bundle(&bundle, "raw", &quarantine).unwrap();
        assert!(report.verified);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn uppercase_result_bundle_hashes_verify() {
        // Find a fixture whose digests actually contain a-f letters, so
        // the uppercase spellings below differ from the canonical ones
        // (an all-digit digest would pass even pre-fix).
        let has_letter = |h: &str| h.chars().any(|c| ('a'..='f').contains(&c));
        let scene_hash = "ab".repeat(32);
        let make_receipt = |results_hash: &str, scene_hash: &str| -> blackbird_core::RunReceipt {
            serde_json::from_value(serde_json::json!({
                "run_id": "r1", "scene_hash": scene_hash, "solver_version": "0",
                "seed": 1, "host_gpu": "cpu", "status": "completed",
                "results_hash": results_hash,
                "headline_coefficients": { "cl": 0.5, "cd": 0.01, "cm": 0.0, "attached_flow": true }
            }))
            .unwrap()
        };
        let mut fixture = None;
        for nonce in 0..1000 {
            let base = serde_json::json!({ "cl": 0.5, "nonce": nonce });
            let hash = recompute_results_hash(&base).unwrap();
            if !has_letter(&hash) {
                continue;
            }
            let mut results = base.clone();
            results["results_hash"] = Value::String(hash.clone());
            let receipt = make_receipt(&hash, &scene_hash);
            let receipt_bytes = serde_json::to_vec(&receipt).unwrap();
            let results_bytes = serde_json::to_vec(&results).unwrap();
            if has_letter(&sha256_hex(&receipt_bytes)) && has_letter(&sha256_hex(&results_bytes)) {
                fixture = Some((base, hash));
                break;
            }
        }
        let (base, hash) = fixture.expect("a fixture with a-f in every digest");
        assert!(has_letter(&hash));

        // Build a bundle with independent spellings at every site:
        // envelope receipt, stated results_hash, receipt.json artifact,
        // and the declared artifact digests (via `spell_artifact`).
        let build = |envelope_hash: &str,
                     envelope_scene: &str,
                     stated: &str,
                     receipt_json_hash: &str,
                     receipt_json_scene: &str,
                     spell_artifact: &dyn Fn(&str) -> String|
         -> ResultBundle {
            let mut results = base.clone();
            results["results_hash"] = Value::String(stated.to_string());
            let receipt_bytes =
                serde_json::to_vec(&make_receipt(receipt_json_hash, receipt_json_scene)).unwrap();
            let results_bytes = serde_json::to_vec(&results).unwrap();
            let mut artifacts = vec![
                Artifact::from_bytes(ARTIFACT_RECEIPT, &receipt_bytes),
                Artifact::from_bytes(ARTIFACT_RESULTS, &results_bytes),
            ];
            for artifact in &mut artifacts {
                artifact.sha256 = spell_artifact(&artifact.sha256);
            }
            ResultBundle {
                job_id: "job-1".to_string(),
                receipt: make_receipt(envelope_hash, envelope_scene),
                results,
                artifacts,
            }
        };
        let upper = hash.to_ascii_uppercase();
        let scene_upper = scene_hash.to_ascii_uppercase();
        assert_ne!(upper, hash);
        let dir = std::env::temp_dir().join("blackbird_remote_uppercase_hashes_test");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let quarantine = dir.join("quarantine.json");

        // (a) Every spelling uppercase: verifies, echoes canonical
        // lowercase, and quarantines nothing.
        let bundle = build(
            &upper,
            &scene_upper,
            &upper,
            &upper,
            &scene_upper,
            &|h: &str| h.to_ascii_uppercase(),
        );
        let report = verify_result_bundle(&bundle, "raw", &quarantine).unwrap();
        assert!(report.verified);
        assert_eq!(report.results_hash, hash);
        assert_eq!(report.artifacts.len(), 2);
        for check in &report.artifacts {
            assert!(check.ok, "{check:?}");
            assert_eq!(check.sha256, check.sha256.to_ascii_lowercase());
            assert!(has_letter(&check.sha256), "{check:?}");
        }
        assert!(!quarantine.exists());

        // (b) Mixed-case cross-spellings: lowercase envelope, uppercase
        // stated and receipt.json (scene_hash included), mixed-case
        // declared artifact digests.
        let mixed = |h: &str| -> String {
            h.chars()
                .enumerate()
                .map(|(i, c)| {
                    if i % 2 == 0 {
                        c.to_ascii_uppercase()
                    } else {
                        c
                    }
                })
                .collect()
        };
        let bundle = build(&hash, &scene_hash, &upper, &upper, &scene_upper, &mixed);
        let report = verify_result_bundle(&bundle, "raw", &quarantine).unwrap();
        assert!(report.verified);
        assert_eq!(report.results_hash, hash);
        for check in &report.artifacts {
            assert!(check.ok, "{check:?}");
            assert_eq!(check.sha256, check.sha256.to_ascii_lowercase());
        }
        assert!(!quarantine.exists());

        // (c) Controls: case-insensitivity must not become acceptance of
        // a different, short, or non-hex hash. Each is refused and
        // quarantined, with the stated spelling verbatim in the error.
        let wrong = "AB".repeat(32);
        assert!(!wrong.eq_ignore_ascii_case(&hash));
        for bad in [wrong, "AB".repeat(31), "G".repeat(64)] {
            let bundle = build(&bad, &scene_hash, &bad, &bad, &scene_hash, &|h: &str| {
                h.to_string()
            });
            let _ = std::fs::remove_file(&quarantine);
            let err = verify_result_bundle(&bundle, "raw", &quarantine).unwrap_err();
            assert!(err.to_string().contains(&bad), "{err}");
            assert!(quarantine.exists());
        }
        // Non-hex declared artifact digest, otherwise valid bundle.
        let mut bundle = build(&hash, &scene_hash, &hash, &hash, &scene_hash, &|h: &str| {
            h.to_string()
        });
        bundle.artifacts[0].sha256 = "G".repeat(64);
        let _ = std::fs::remove_file(&quarantine);
        let err = verify_result_bundle(&bundle, "raw", &quarantine).unwrap_err();
        assert!(err.to_string().contains(&"G".repeat(64)), "{err}");
        assert!(quarantine.exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn verify_refuses_receipt_json_diverging_beyond_hashes() {
        // receipt.json must carry the envelope receipt itself, not just
        // its two hashes: a divergent status / headline / gate_note
        // with matching hashes used to verify, so the artifact a
        // consumer reads could claim a different outcome than the
        // envelope that was checked.
        let results = serde_json::json!({ "cl": 0.5 });
        let hash = recompute_results_hash(&results).unwrap();
        let envelope: blackbird_core::RunReceipt = serde_json::from_value(serde_json::json!({
            "run_id": "r1", "scene_hash": "s", "solver_version": "0", "seed": 1,
            "host_gpu": "cpu", "status": "completed", "results_hash": hash,
            "headline_coefficients": { "cl": 0.5, "cd": 0.01, "cm": 0.0, "attached_flow": true },
            "gate_note": { "gates_run": ["panel"], "gates_skipped": [], "reference": "none" }
        }))
        .unwrap();
        let dir = std::env::temp_dir().join("blackbird_remote_receipt_binding_test");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let quarantine = dir.join("quarantine.json");
        let bundle_with = |receipt_bytes: &[u8]| ResultBundle {
            job_id: "job-1".to_string(),
            receipt: envelope.clone(),
            results: results.clone(),
            artifacts: vec![
                Artifact::from_bytes(ARTIFACT_RECEIPT, receipt_bytes),
                Artifact::from_bytes(ARTIFACT_RESULTS, br#"{"cl":0.5}"#),
            ],
        };
        // Positive control: the identical receipt verifies.
        let identical = serde_json::to_vec(&envelope).unwrap();
        let report = verify_result_bundle(&bundle_with(&identical), "raw", &quarantine).unwrap();
        assert!(report.verified);
        assert!(!quarantine.exists());
        // Each non-hash divergence is refused and quarantined, even
        // though results_hash and scene_hash still match.
        for mutate in [
            |v: &mut Value| v["status"] = Value::String("failed".to_string()),
            |v: &mut Value| v["headline_coefficients"]["cl"] = serde_json::json!(9.9),
            |v: &mut Value| v["gate_note"]["gates_skipped"] = serde_json::json!(["MODDED"]),
            |v: &mut Value| v["run_id"] = Value::String("r2".to_string()),
            |v: &mut Value| v["seed"] = serde_json::json!(2),
        ] {
            let mut divergent: Value = serde_json::from_slice(&identical).unwrap();
            mutate(&mut divergent);
            assert_eq!(divergent["results_hash"], envelope.results_hash);
            assert_eq!(divergent["scene_hash"], envelope.scene_hash);
            let bytes = serde_json::to_vec(&divergent).unwrap();
            let _ = std::fs::remove_file(&quarantine);
            let err = verify_result_bundle(&bundle_with(&bytes), "raw", &quarantine).unwrap_err();
            assert!(err.to_string().contains("different receipt"), "{err}");
            assert!(quarantine.exists());
        }
        let _ = std::fs::remove_dir_all(&dir);
    }
}
