// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! `blackbird-d`: the headless daemon binary the systemd unit names.
//!
//! The crate was library-only, so `deploy/systemd/blackbird-d.service` pointed an
//! `ExecStart` at a binary no build produced. This is that binary.
//!
//! Two transports over the same [`PersistentJobQueue`]:
//!
//! - **stdio JSON-RPC** (the default): one JSON object per line on stdin, one
//!   reply per line on stdout. The method names match the MCP server's job
//!   tools, so a client that speaks one can speak the other: `jobs.submit`,
//!   `jobs.get`, `jobs.results`, `jobs.cancel`, `health`.
//! - **HTTP** (`--listen [addr]`): the blocking REST server already in the
//!   library, on `DaemonConfig::bind_addr` unless an address is given.
//!
//! State lives in `--state` (default `<project>/daemon-jobs.json`) and job
//! scratch under `<project>/daemon`. Nothing is written to the working
//! directory unless the caller asks for it.

use std::io::{BufRead, Write};
use std::path::PathBuf;
use std::sync::Arc;

use blackbird_core::{load_launcher_selection, CaseScene};
use blackbird_daemon::{DaemonConfig, DaemonRestServer, PersistentJobQueue};
use serde_json::{Value, json};

fn usage() -> &'static str {
    "blackbird-d: headless job daemon\n\
     \n\
     usage: blackbird-d [--project DIR] [--state FILE] [--listen [ADDR]]\n\
            [--max-concurrent-gpu-jobs N]\n\
     \n\
       --project DIR    project root for scene-relative paths (default: cwd)\n\
       --state FILE     job database (default: DIR/daemon-jobs.json)\n\
       --max-concurrent-gpu-jobs N\n\
                        concurrent scene executions admitted (default 1;\n\
                        excess jobs queue) -- bounds GPU jobs too\n\
       --launcher FILE  launcher.json selection gating which solver\
                        modules may submit (else $BLACKBIRD_LAUNCHER)\
       --listen [ADDR]  serve the REST API instead of stdio JSON-RPC\n\
                        (default address: the daemon's own 127.0.0.1:7840)\n\
       --help           this text\n"
}

fn main() {
    let mut project = std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."));
    let mut state: Option<PathBuf> = None;
    let mut listen: Option<String> = None;
    let mut config = DaemonConfig::default();
    let mut launcher: Option<PathBuf> = None;

    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--help" | "-h" => {
                print!("{}", usage());
                return;
            }
            "--project" => {
                i += 1;
                match args.get(i) {
                    Some(p) => project = PathBuf::from(p),
                    None => fail("--project needs a directory"),
                }
            }
            "--state" => {
                i += 1;
                match args.get(i) {
                    Some(p) => state = Some(PathBuf::from(p)),
                    None => fail("--state needs a file path"),
                }
            }
            "--listen" => {
                // Optional address: take the next argument unless it is a flag.
                if let Some(next) = args.get(i + 1) {
                    if !next.starts_with("--") {
                        listen = Some(next.clone());
                        i += 1;
                    } else {
                        listen = Some(DaemonConfig::default().bind_addr.to_string());
                    }
                } else {
                    listen = Some(DaemonConfig::default().bind_addr.to_string());
                }
            }
            "--max-concurrent-gpu-jobs" => {
                i += 1;
                match args.get(i).and_then(|v| v.parse::<usize>().ok()) {
                    Some(n) => config.max_concurrent_gpu_jobs = n,
                    None => fail(
                        "--max-concurrent-gpu-jobs needs a positive integer count",
                    ),
                }
            }
            "--launcher" => {
                i += 1;
                match args.get(i) {
                    Some(p) => launcher = Some(PathBuf::from(p)),
                    None => fail("--launcher needs a launcher.json path"),
                }
            }
            other => fail(&format!("unknown argument '{other}'")),
        }
        i += 1;
    }

    let state_path = state.unwrap_or_else(|| project.join("daemon-jobs.json"));
    let queue = match PersistentJobQueue::open_with_config(
        state_path.clone(),
        project.clone(),
        config,
    ) {
        Ok(q) => Arc::new(q),
        Err(e) => fail(&format!(
            "cannot open the job database at {}: {e}",
            state_path.display()
        )),
    };

    // Launcher selection: explicit flag wins, else $BLACKBIRD_LAUNCHER.
    // A stated-but-invalid file refuses at startup, by name.
    match load_launcher_selection(launcher.as_deref()) {
        Ok(selection) => {
            if let Some(sel) = &selection {
                eprintln!(
                    "blackbird-d launcher: {} ({} modules on, hash {})",
                    sel.profile.label(),
                    sel.enabled_modules.len(),
                    &sel.selection_hash()[..12]
                );
            }
            queue.set_launcher(selection);
        }
        Err(e) => fail(&e),
    }

    match listen {
        Some(addr) => {
            let server = match DaemonRestServer::bind(queue, &addr) {
                Ok(s) => s,
                Err(e) => fail(&format!("cannot bind {addr}: {e}")),
            };
            eprintln!(
                "blackbird-d listening on http://{} (jobs: {})",
                server.local_addr(),
                state_path.display()
            );
            server.serve_forever();
        }
        None => {
            eprintln!(
                "blackbird-d ready on stdio JSON-RPC (jobs: {})",
                state_path.display()
            );
            serve_stdio(queue);
        }
    }
}

fn fail(message: &str) -> ! {
    eprintln!("blackbird-d: {message}");
    eprintln!("\n{}", usage());
    std::process::exit(2);
}

/// One JSON-RPC reply. Errors carry the code a JSON-RPC client expects.
fn reply(id: Value, result: Result<Value, String>) -> Value {
    match result {
        Ok(value) => json!({ "jsonrpc": "2.0", "id": id, "result": value }),
        Err(message) => json!({
            "jsonrpc": "2.0",
            "id": id,
            "error": { "code": -32000, "message": message },
        }),
    }
}

fn serve_stdio(queue: Arc<PersistentJobQueue>) {
    let stdin = std::io::stdin();
    let mut stdout = std::io::stdout();
    for line in stdin.lock().lines() {
        let Ok(line) = line else { break };
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let out = dispatch_line(&queue, trimmed);
        let _ = writeln!(stdout, "{out}");
        let _ = stdout.flush();
    }
}

/// One stdio JSON-RPC request line in, one reply value out.
fn dispatch_line(queue: &PersistentJobQueue, trimmed: &str) -> Value {
    let request: Value = match serde_json::from_str(trimmed) {
        Ok(v) => v,
        Err(e) => return reply(Value::Null, Err(format!("invalid JSON: {e}"))),
    };
    // Duplicate keys have already last-won in the parsed `Value` (a second
    // `method`, `params.job_id`, or scene field silently replaces the
    // first), so scan the raw line and refuse by name before dispatch --
    // the same guard the MCP transport applies. The reply id is null: a
    // duplicated `id` cannot be echoed honestly.
    if let Some((key, line, column)) = blackbird_ext_abi::manifest::duplicate_json_key(trimmed) {
        return reply(
            Value::Null,
            Err(format!(
                "invalid JSON: duplicate JSON key `{key}` at line {line}, column {column}: \
                 serde keeps only the last occurrence, so the earlier `{key}` would be \
                 silently dropped; keep exactly one `{key}` per object"
            )),
        );
    }
    let id = request.get("id").cloned().unwrap_or(Value::Null);
    let method = request
        .get("method")
        .and_then(|m| m.as_str())
        .unwrap_or_default()
        .to_string();
    let params = request.get("params").cloned().unwrap_or(Value::Null);
    reply(id, handle(queue, &method, &params))
}

fn handle(queue: &PersistentJobQueue, method: &str, params: &Value) -> Result<Value, String> {
    let job_id = |params: &Value| -> Result<String, String> {
        params
            .get("job_id")
            .and_then(|v| v.as_str())
            .map(|s| s.to_string())
            .ok_or_else(|| "params.job_id is required".to_string())
    };
    match method {
        // Liveness, and a statement of what this daemon can do.
        "health" => {
            let mut health = queue.health_json();
            health["methods"] =
                json!(["health", "jobs.submit", "jobs.get", "jobs.results", "jobs.cancel"]);
            Ok(health)
        }
        "jobs.submit" => {
            let scene_value = params
                .get("scene")
                .ok_or_else(|| "params.scene is required".to_string())?;
            let scene: CaseScene = serde_json::from_value(scene_value.clone())
                .map_err(|e| format!("params.scene is not a case scene: {e}"))?;
            // A `force` that is present but not a boolean is an error naming the
            // key, not a silent `false`: `{"force": "true"}` used to submit
            // without forcing and the caller was never told. Same contract as the
            // MCP dispatcher's `count_arg` / `num_arg`.
            let force = match params.get("force") {
                None | Some(Value::Null) => false,
                Some(Value::Bool(b)) => *b,
                Some(other) => {
                    return Err(format!(
                        "params.force must be a boolean, got {}",
                        match other {
                            Value::String(_) => "a string",
                            Value::Number(_) => "a number",
                            Value::Array(_) => "an array",
                            Value::Object(_) => "an object",
                            _ => "a non-boolean",
                        }
                    ))
                }
            };
            let job_id = queue
                .submit(scene, force)
                .map_err(|e| e.to_string())?;
            Ok(json!({ "job_id": job_id }))
        }
        "jobs.get" => {
            let id = job_id(params)?;
            let rec = queue.get(&id).map_err(|e| e.to_string())?;
            serde_json::to_value(&rec).map_err(|e| e.to_string())
        }
        "jobs.results" => {
            let id = job_id(params)?;
            let rec = queue.get(&id).map_err(|e| e.to_string())?;
            // One shape whether or not the job finished, the same shape the REST
            // endpoint gives.
            Ok(json!({
                "status": rec.status.as_str(),
                "results": rec.results,
                "error": rec.error,
            }))
        }
        "jobs.cancel" => {
            let id = job_id(params)?;
            let cancelled = queue.cancel(&id).map_err(|e| e.to_string())?;
            // Re-reading the status must not swallow an error into an empty
            // string: `cancel` succeeded, so the record exists and a failure here
            // is a real fault worth reporting.
            let status = queue.get(&id).map_err(|e| e.to_string())?.status;
            Ok(json!({ "cancelled": cancelled, "status": status.as_str() }))
        }
        other => Err(format!(
            "unknown method '{other}'; the methods are health, jobs.submit, jobs.get, jobs.results, jobs.cancel"
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A present-but-wrong-type `force` is refused by name; the caller is never
    /// silently given the default.
    #[test]
    fn a_force_that_is_not_a_boolean_is_refused_and_names_the_key() {
        let dir = std::env::temp_dir().join("blackbird_d_force_test");
        std::fs::create_dir_all(&dir).unwrap();
        let queue = PersistentJobQueue::open(dir.join("jobs.json"), dir.clone()).unwrap();
        let scene = json!({
            "schema_version": "0.1.0",
            "case_name": "force-arg",
            "airfoil": { "kind": "naca4", "code": "0012" },
            "operating_point": { "angle_of_attack_deg": 2.0, "reynolds_number": 500000.0 }
        });
        for bad in [json!("true"), json!(1), json!([true]), json!({})] {
            let params = json!({ "scene": scene, "force": bad });
            let err = match handle(&queue, "jobs.submit", &params) {
                Err(e) => e,
                Ok(v) => panic!("force {bad} was accepted: {v}"),
            };
            assert!(err.contains("params.force"), "{err}");
            assert!(err.contains("boolean"), "{err}");
        }
        // Absent and null both mean "not forced", and both submit.
        for params in [
            json!({ "scene": scene }),
            json!({ "scene": scene, "force": Value::Null }),
        ] {
            let ok = handle(&queue, "jobs.submit", &params).expect("a missing force is fine");
            assert!(
                ok["job_id"].as_str().is_some_and(|s| s.starts_with("job-")),
                "{ok}"
            );
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_health_method_lists_the_protocol_it_speaks() {
        let dir = std::env::temp_dir().join("blackbird_d_health_test");
        std::fs::create_dir_all(&dir).unwrap();
        let queue = PersistentJobQueue::open(dir.join("jobs.json"), dir.clone()).unwrap();
        let v = handle(&queue, "health", &Value::Null).unwrap();
        assert_eq!(v["status"], "ok");
        assert!(v["methods"].as_array().unwrap().len() >= 4);
        // An unknown method names the ones that exist instead of a bare error.
        let err = handle(&queue, "jobs.nope", &Value::Null).unwrap_err();
        assert!(err.contains("jobs.submit"), "{err}");
        let _ = std::fs::remove_dir_all(&dir);
    }
    #[test]
    fn stdio_line_refuses_duplicate_json_keys() {
        let dir = std::env::temp_dir().join("blackbird_d_dup_keys_test");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let queue = PersistentJobQueue::open(dir.join("jobs.json"), dir.clone()).unwrap();
        // Duplicate nested in the scene: refused naming the key, id null,
        // and no job is issued.
        let scene = r#"{"schema_version":"0.1.0","case_name":"dup","airfoil":{"kind":"naca4","code":"0012"},"operating_point":{"angle_of_attack_deg":2.0,"angle_of_attack_deg":9.0,"reynolds_number":500000.0}}"#;
        let line = format!(
            r#"{{"jsonrpc":"2.0","id":7,"method":"jobs.submit","params":{{"scene":{scene}}}}}"#
        );
        let out = dispatch_line(&queue, &line);
        assert_eq!(out["id"], Value::Null, "{out}");
        let msg = out["error"]["message"].as_str().unwrap_or_default();
        assert!(
            msg.contains("duplicate JSON key `angle_of_attack_deg`"),
            "{out}"
        );
        assert!(out.get("result").is_none(), "{out}");
        // Duplicate top-level method and params.job_id, and an escaped
        // spelling of `force`, are likewise refused by name.
        for (line, key) in [
            (
                r#"{"id":1,"method":"health","method":"jobs.cancel"}"#,
                "method",
            ),
            (
                r#"{"id":2,"method":"jobs.get","params":{"job_id":"a","job_id":"b"}}"#,
                "job_id",
            ),
            (
                r#"{"id":3,"method":"health","params":{"force":true,"\u0066orce":false}}"#,
                "force",
            ),
        ] {
            let out = dispatch_line(&queue, line);
            assert_eq!(out["id"], Value::Null, "{out}");
            let msg = out["error"]["message"].as_str().unwrap_or_default();
            assert!(
                msg.contains(&format!("duplicate JSON key `{key}`")),
                "{out}"
            );
        }
        // Controls: same key in sibling objects and duplicate-looking text
        // inside a string value are fine; a clean health line echoes its id;
        // malformed JSON keeps the existing reply.
        let out = dispatch_line(
            &queue,
            r#"{"id":4,"method":"health","params":{"a":{"x":1},"b":{"x":2},"note":"\"x\":1,\"x\":2"}}"#,
        );
        assert_eq!(out["id"], 4, "{out}");
        assert_eq!(out["result"]["status"], "ok", "{out}");
        let out = dispatch_line(&queue, "{not json");
        let msg = out["error"]["message"].as_str().unwrap_or_default();
        assert!(msg.starts_with("invalid JSON:"), "{out}");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
