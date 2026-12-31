// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! End-to-end CLI integration tests: the real `blackbird` binary, run in
//! temp dirs, asserting exit codes, that stdout is clean parseable JSON
//! (diagnostics belong on stderr), and that error text names the file /
//! field / fix a user needs.
//!
//! Before this file the CLI had only inline unit tests over helper
//! functions: arg parsing, the required `--units` flag, missing-file and
//! bad-JSON error text, and every model-creation subcommand's wiring
//! (`cad validate/build`, `aircraft list/build`, `mesh info/validate`,
//! `selection list`, `script check/run`, `scene validate`, `run`) were
//! exercised by no test at all (refresh cycle 1, pipeline-gaps §3.10/§6
//! slice 1). Cases stay small: one panel solve, one wing build, one
//! Gmsh box — no LBM/RANS runs.

use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::atomic::{AtomicUsize, Ordering};

use serde_json::Value;

static COUNTER: AtomicUsize = AtomicUsize::new(0);

fn temp_dir(tag: &str) -> PathBuf {
    let n = COUNTER.fetch_add(1, Ordering::SeqCst);
    let dir =
        std::env::temp_dir().join(format!("blackbird-cli-it-{tag}-{}-{n}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create temp dir");
    dir
}

fn run(cwd: &Path, args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_blackbird"))
        .args(args)
        .current_dir(cwd)
        // A stray RUST_LOG in the environment must not make stderr
        // assertions depend on the machine running the test.
        .env_remove("RUST_LOG")
        .output()
        .expect("spawn blackbird binary")
}

fn stdout(out: &Output) -> String {
    String::from_utf8_lossy(&out.stdout).into_owned()
}

fn stderr(out: &Output) -> String {
    String::from_utf8_lossy(&out.stderr).into_owned()
}

/// Parses the WHOLE of stdout as one JSON document. This is the
/// no-pollution assertion: a log line or warning printed to stdout
/// instead of stderr breaks every agent consuming the CLI, and breaks
/// this parse.
fn stdout_json(out: &Output) -> Value {
    let text = stdout(out);
    serde_json::from_str(&text).unwrap_or_else(|e| {
        panic!(
            "stdout is not one JSON document ({e}); exit={:?}\nstdout:\n{text}\nstderr:\n{}",
            out.status.code(),
            stderr(out)
        )
    })
}

fn assert_ok(out: &Output, what: &str) -> Value {
    assert!(
        out.status.success(),
        "{what} should exit 0, got {:?}\nstdout:\n{}\nstderr:\n{}",
        out.status.code(),
        stdout(out),
        stderr(out)
    );
    stdout_json(out)
}

fn assert_fails(out: &Output, what: &str) -> String {
    assert!(
        !out.status.success(),
        "{what} should exit non-zero\nstdout:\n{}\nstderr:\n{}",
        stdout(out),
        stderr(out)
    );
    stderr(out)
}

fn write(dir: &Path, name: &str, contents: &str) -> PathBuf {
    let path = dir.join(name);
    std::fs::write(&path, contents).expect("write fixture");
    path
}

fn repo_path(parts: &[&str]) -> PathBuf {
    let mut path = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    path.push("..");
    path.push("..");
    for part in parts {
        path.push(part);
    }
    path
}

const PANEL_SCENE: &str = r#"{
  "schema_version": "0.1.0",
  "case_name": "cli_it_panel",
  "seed": 0,
  "airfoil": { "kind": "naca4", "code": "0012" },
  "solver": { "kind": "panel2d" },
  "operating_point": {
    "angle_of_attack_deg": 4.0,
    "reynolds_number": 1000000.0,
    "mach": 0.0,
    "n_crit": 9.0
  },
  "atmosphere": {
    "geometric_altitude_m": 0.0,
    "pressure_altitude_m": 0.0,
    "temperature_offset_k": 0.0
  }
}"#;

const MSH_SAMPLE: &str = "\
$MeshFormat
2.2 0 8
$EndMeshFormat
$PhysicalNames
1
2 10 \"plate\"
$EndPhysicalNames
$Nodes
4
1 0.0 0.0 0.0
2 1.0 0.0 0.0
3 1.0 1.0 0.0
4 0.0 1.0 0.0
$EndNodes
$Elements
2
1 2 2 10 1 1 2 3
2 2 2 10 1 1 3 4
$EndElements
";

#[test]
fn help_lists_subcommands_and_unknown_ones_fail_on_stderr() {
    let dir = temp_dir("help");
    let out = run(&dir, &["--help"]);
    assert!(out.status.success(), "--help: {}", stderr(&out));
    let text = stdout(&out);
    for name in [
        "run",
        "cad",
        "aircraft",
        "mesh",
        "selection",
        "script",
        "scene",
        "vehicle",
        "scenario",
        "struct",
        "cfd",
        "multiphysics",
        "opt",
        "cluster",
        "live",
        "doctor",
        "dev",
        "verify",
        "tier",
        "weather",
        "gpu-info",
        "propwash",
        "unsteady",
    ] {
        assert!(text.contains(name), "--help should list {name}:\n{text}");
    }
    // Internal dev harnesses moved under `blackbird dev` (hidden top-level aliases remain).
    let dev_help = stdout(&run(&dir, &["dev", "--help"]));
    for dev_name in [
        "lbm-bench",
        "lbm-cases",
        "lbm-job4",
        "lbm-job5",
        "lbm-job7",
        "lbm-job8",
        "truth",
        "demo",
        "report",
        "krylov-bench",
    ] {
        assert!(dev_help.contains(dev_name), "dev --help should list {dev_name}:\n{dev_help}");
    }

    // Unknown subcommand: clap's exit 2, the complaint on stderr, and
    // nothing on stdout for a JSON consumer to choke on.
    let out = run(&dir, &["frobnicate"]);
    assert_eq!(out.status.code(), Some(2), "stderr: {}", stderr(&out));
    assert!(stdout(&out).trim().is_empty(), "stdout: {}", stdout(&out));
    assert!(
        stderr(&out).contains("frobnicate"),
        "stderr: {}",
        stderr(&out)
    );

    // No subcommand at all is also a usage error, not a silent success.
    let out = run(&dir, &[]);
    assert_eq!(out.status.code(), Some(2), "stderr: {}", stderr(&out));
    assert!(
        stderr(&out).to_lowercase().contains("usage"),
        "stderr: {}",
        stderr(&out)
    );
}

#[test]
fn mesh_info_and_validate_read_a_msh_and_name_their_errors() {
    let dir = temp_dir("mesh-info");
    let msh = write(&dir, "plate.msh", MSH_SAMPLE);
    let msh_arg = msh.to_str().unwrap();

    let info = assert_ok(&run(&dir, &["mesh", "info", msh_arg]), "mesh info");
    assert_eq!(info["node_count"], 4, "{info}");
    assert_eq!(info["element_count"], 2, "{info}");
    assert_eq!(info["format"], "msh2", "{info}");
    assert!(
        info["physical_groups"]
            .as_array()
            .unwrap()
            .iter()
            .any(|g| g == "plate"),
        "{info}"
    );

    let valid = assert_ok(&run(&dir, &["mesh", "validate", msh_arg]), "mesh validate");
    assert_eq!(valid["valid"], true, "{valid}");
    assert_eq!(valid["node_count"], 4, "{valid}");

    // Missing file: the error names the path the user typed.
    let missing = dir.join("no_such_mesh.msh");
    let err = assert_fails(
        &run(&dir, &["mesh", "info", missing.to_str().unwrap()]),
        "mesh info on a missing file",
    );
    assert!(err.contains("no_such_mesh.msh"), "stderr: {err}");

    // A Gmsh v4 file is refused naming the version, not read as empty.
    let v4 = write(
        &dir,
        "v4.msh",
        "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n$Nodes\n0\n$EndNodes\n",
    );
    let err = assert_fails(
        &run(&dir, &["mesh", "validate", v4.to_str().unwrap()]),
        "mesh validate on a v4 file",
    );
    assert!(err.contains("4.1"), "stderr: {err}");

    // Garbage is refused, not reported as a valid empty mesh.
    let junk = write(&dir, "junk.msh", "this is not a mesh\n");
    assert_fails(
        &run(&dir, &["mesh", "validate", junk.to_str().unwrap()]),
        "mesh validate on garbage",
    );
}

#[test]
fn mesh_generate_without_a_mesh_field_names_the_missing_field() {
    let dir = temp_dir("mesh-gen-nofield");
    let scene = write(&dir, "scene.json", PANEL_SCENE);
    let out_dir = dir.join("out");
    let err = assert_fails(
        &run(
            &dir,
            &[
                "mesh",
                "generate",
                "--scene",
                scene.to_str().unwrap(),
                "--out",
                out_dir.to_str().unwrap(),
            ],
        ),
        "mesh generate on a scene with no mesh field",
    );
    assert!(
        err.contains("'mesh'"),
        "stderr should name the field: {err}"
    );
}

#[test]
fn mesh_generate_builds_a_box_and_info_agrees_with_the_receipt() {
    if Command::new("gmsh").arg("--version").output().is_err() {
        eprintln!("skipping mesh generate CLI test: gmsh not installed");
        return;
    }
    let dir = temp_dir("mesh-gen");
    let scene = write(
        &dir,
        "scene.json",
        r#"{"schema_version":"0.1.0","case_name":"cli_it_mesh",
            "operating_point":{"angle_of_attack_deg":0.0,"reynolds_number":1000000.0},
            "mesh":{"size_field":{"kind":"uniform","h_max":0.5},
                    "physical_groups":[{"name":"solid","dimension":3}]}}"#,
    );
    let out_dir = dir.join("out");
    let receipt = assert_ok(
        &run(
            &dir,
            &[
                "mesh",
                "generate",
                "--scene",
                scene.to_str().unwrap(),
                "--out",
                out_dir.to_str().unwrap(),
            ],
        ),
        "mesh generate",
    );
    let nodes = receipt["node_count"].as_u64().unwrap();
    let elements = receipt["element_count"].as_u64().unwrap();
    assert!(nodes > 0 && elements > 0, "{receipt}");
    assert!(out_dir.join("case.geo").exists(), "case.geo written");
    let msh = out_dir.join("case.msh");
    assert!(msh.exists(), "case.msh written");

    // The file the receipt describes is the file mesh info reads back:
    // same counts, and the declared group is in it.
    let info = assert_ok(
        &run(&dir, &["mesh", "info", msh.to_str().unwrap()]),
        "mesh info on the generated mesh",
    );
    assert_eq!(
        info["node_count"].as_u64().unwrap(),
        nodes,
        "{info} vs {receipt}"
    );
    assert_eq!(info["element_count"].as_u64().unwrap(), elements, "{info}");
    assert!(
        info["physical_groups"]
            .as_array()
            .unwrap()
            .iter()
            .any(|g| g == "solid"),
        "{info}"
    );
}

#[test]
fn cad_build_then_validate_round_trips_and_units_are_never_guessed() {
    let dir = temp_dir("cad");
    let stl = dir.join("wing.stl");
    let report = assert_ok(
        &run(&dir, &["cad", "build", "wing", stl.to_str().unwrap()]),
        "cad build wing",
    );
    assert_eq!(report["valid_for_solver"], true, "{report}");
    assert!(report["triangle_count"].as_u64().unwrap() > 0, "{report}");
    assert!(stl.exists(), "STL written");

    // Facet normals are real directions, not the old zero placeholder
    // (cycle-10 bug #4) — checked on the file the binary actually
    // wrote. `cad build` writes binary STL: 80-byte header, u32 count,
    // then 12 f32 (normal + 3 vertices) and a u16 attribute per facet.
    let bytes = std::fs::read(&stl).unwrap();
    assert!(
        bytes.len() > 84,
        "binary STL too short: {} bytes",
        bytes.len()
    );
    let count = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
    assert_eq!(
        count as u64,
        report["triangle_count"].as_u64().unwrap(),
        "STL facet count vs report"
    );
    assert_eq!(bytes.len(), 84 + count * 50, "binary STL size");
    for i in 0..count {
        let base = 84 + i * 50;
        let n: Vec<f32> = (0..3)
            .map(|k| f32::from_le_bytes(bytes[base + k * 4..base + k * 4 + 4].try_into().unwrap()))
            .collect();
        let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        assert!(
            (len - 1.0).abs() < 1e-4,
            "facet {i} normal {n:?} is not a unit direction"
        );
    }

    let validated = assert_ok(
        &run(
            &dir,
            &["cad", "validate", stl.to_str().unwrap(), "--units", "m"],
        ),
        "cad validate the built wing",
    );
    assert_eq!(validated["valid_for_solver"], true, "{validated}");

    // Units are required, never guessed: omitting --units is a usage
    // error naming the flag; a nonsense unit names the accepted ones.
    let out = run(&dir, &["cad", "validate", stl.to_str().unwrap()]);
    assert_eq!(out.status.code(), Some(2), "stderr: {}", stderr(&out));
    assert!(stderr(&out).contains("--units"), "stderr: {}", stderr(&out));

    let err = assert_fails(
        &run(
            &dir,
            &[
                "cad",
                "validate",
                stl.to_str().unwrap(),
                "--units",
                "furlongs",
            ],
        ),
        "cad validate with nonsense units",
    );
    assert!(err.contains("units"), "stderr: {err}");

    // Missing mesh file names the path; unknown body kind names the kinds.
    let missing = dir.join("ghost.stl");
    let err = assert_fails(
        &run(
            &dir,
            &["cad", "validate", missing.to_str().unwrap(), "--units", "m"],
        ),
        "cad validate a missing file",
    );
    assert!(err.contains("ghost.stl"), "stderr: {err}");

    let err = assert_fails(
        &run(
            &dir,
            &[
                "cad",
                "build",
                "banana",
                dir.join("x.stl").to_str().unwrap(),
            ],
        ),
        "cad build an unknown kind",
    );
    assert!(
        err.contains("banana") && err.contains("wing"),
        "stderr: {err}"
    );
}

#[test]
fn cad_mates_reports_interference_and_refuses_bad_numbers() {
    let dir = temp_dir("cad-mates");
    let out = assert_ok(&run(&dir, &["cad", "mates", "--gap", "0.01"]), "cad mates");
    assert_eq!(
        out["interference_pairs"].as_array().unwrap().len(),
        0,
        "{out}"
    );
    assert!(
        out["sheet_metal_flat_length_m"].as_f64().unwrap() > 0.2,
        "{out}"
    );

    // A negative gap stacks rib into spar: interference is reported,
    // not hidden.
    let out = assert_ok(
        &run(&dir, &["cad", "mates", "--gap", "-0.05"]),
        "cad mates overlap",
    );
    assert_eq!(
        out["interference_pairs"].as_array().unwrap().len(),
        1,
        "{out}"
    );

    // NaN used to poison the mate silently (every overlap comparison
    // false, clean report). It is now refused naming the field.
    let err = assert_fails(
        &run(&dir, &["cad", "mates", "--gap", "nan"]),
        "cad mates NaN gap",
    );
    assert!(
        err.contains("offset_m") && err.contains("not finite"),
        "stderr: {err}"
    );

    // The bend angle the user typed is the angle checked: 400 deg is
    // refused naming the field, not clamped to 179.
    let err = assert_fails(
        &run(&dir, &["cad", "mates", "--bend-angle", "400"]),
        "cad mates 400 deg bend",
    );
    assert!(err.contains("bend_angle_deg"), "stderr: {err}");
}

#[test]
fn aircraft_list_and_build_a_one_wing_assembly() {
    let dir = temp_dir("aircraft");
    let assembly = write(
        &dir,
        "assembly.json",
        r#"{"name":"cli-it-trainer","components":[
             {"kind":"wing","material":"Al 7075-T6","name":"main_wing",
              "params":{"kind":"wing","span_m":4.0,"root_chord_m":1.0,
                        "tip_chord_m":0.8,"thickness_ratio":0.12,
                        "span_stations":5,"chord_points":12}}]}"#,
    );
    let assembly_arg = assembly.to_str().unwrap();

    let listed = assert_ok(
        &run(&dir, &["aircraft", "list", assembly_arg]),
        "aircraft list",
    );
    let components = listed.as_array().expect("list is a JSON array");
    assert_eq!(components.len(), 1, "{listed}");
    assert_eq!(components[0]["name"], "main_wing", "{listed}");
    assert_eq!(components[0]["kind"], "wing", "{listed}");

    let out_dir = dir.join("built");
    let materials = repo_path(&["materials"]);
    let report = assert_ok(
        &run(
            &dir,
            &[
                "aircraft",
                "build",
                assembly_arg,
                out_dir.to_str().unwrap(),
                "--materials-dir",
                materials.to_str().unwrap(),
            ],
        ),
        "aircraft build",
    );
    assert!(report["total_mass_kg"].as_f64().unwrap() > 0.0, "{report}");
    assert_eq!(report["mass_basis"], "solid-volume", "{report}");
    let stls: Vec<_> = std::fs::read_dir(&out_dir)
        .unwrap()
        .filter_map(|e| e.ok())
        .filter(|e| e.path().extension().is_some_and(|x| x == "stl"))
        .collect();
    assert!(!stls.is_empty(), "component STLs written to {out_dir:?}");

    // Missing input and malformed JSON both fail naming the file.
    let missing = dir.join("ghost_assembly.json");
    let err = assert_fails(
        &run(&dir, &["aircraft", "list", missing.to_str().unwrap()]),
        "aircraft list a missing file",
    );
    assert!(err.contains("ghost_assembly.json"), "stderr: {err}");

    let bad = write(&dir, "bad.json", "{not json");
    assert_fails(
        &run(&dir, &["aircraft", "list", bad.to_str().unwrap()]),
        "aircraft list malformed JSON",
    );
}

/// Duplicate keys in an aircraft assembly file are refused on load:
/// serde would keep only the last, so the aircraft listed or built
/// (and the material its mass is computed from) would not be the one
/// the file first described. The scan covers the whole file, so a
/// scene file carrying the assembly is refused the same way.
#[test]
fn aircraft_assembly_refuses_duplicate_json_keys() {
    let dir = temp_dir("aircraft-dup-keys");
    let wing_params = r#""params":{"kind":"wing","span_m":4.0,"root_chord_m":1.0,
                        "tip_chord_m":0.8,"thickness_ratio":0.12,
                        "span_stations":5,"chord_points":12}"#;
    let component = |name: &str, material_keys: &str| {
        format!(r#"{{"kind":"wing",{material_keys},"name":"{name}",{wing_params}}}"#)
    };
    let clean_component = component("main_wing", r#""material":"Al 7075-T6""#);

    // A repeated nested material is refused by both list and build,
    // naming the file and the key; the build creates no output dir.
    let dup = write(
        &dir,
        "assembly_dup_material.json",
        &format!(
            r#"{{"name":"trainer","components":[{}]}}"#,
            component(
                "main_wing",
                r#""material":"Al 7075-T6","material":"Steel 4340""#
            )
        ),
    );
    let err = assert_fails(
        &run(&dir, &["aircraft", "list", dup.to_str().unwrap()]),
        "aircraft list duplicate material",
    );
    assert!(err.contains("assembly_dup_material.json"), "stderr: {err}");
    assert!(
        err.contains("duplicate JSON key `material`"),
        "stderr: {err}"
    );
    assert!(err.contains("line 1, column"), "stderr: {err}");
    let out_dir = dir.join("built_dup");
    let materials = repo_path(&["materials"]);
    let err = assert_fails(
        &run(
            &dir,
            &[
                "aircraft",
                "build",
                dup.to_str().unwrap(),
                out_dir.to_str().unwrap(),
                "--materials-dir",
                materials.to_str().unwrap(),
            ],
        ),
        "aircraft build duplicate material",
    );
    assert!(
        err.contains("duplicate JSON key `material`"),
        "stderr: {err}"
    );
    assert!(!out_dir.exists(), "no output dir for a refused assembly");

    // A repeated top-level name and an escaped spelling of material
    // are refused too.
    let dup_name = write(
        &dir,
        "assembly_dup_name.json",
        &format!(r#"{{"name":"trainer","name":"other","components":[{clean_component}]}}"#),
    );
    let err = assert_fails(
        &run(&dir, &["aircraft", "list", dup_name.to_str().unwrap()]),
        "aircraft list duplicate name",
    );
    assert!(err.contains("duplicate JSON key `name`"), "stderr: {err}");
    let escaped = write(
        &dir,
        "assembly_dup_escaped.json",
        &format!(
            r#"{{"name":"trainer","components":[{}]}}"#,
            component(
                "main_wing",
                r#""material":"Al 7075-T6","materi\u0061l":"Steel 4340""#
            )
        ),
    );
    let err = assert_fails(
        &run(&dir, &["aircraft", "list", escaped.to_str().unwrap()]),
        "aircraft list escaped duplicate material",
    );
    assert!(
        err.contains("duplicate JSON key `material`"),
        "stderr: {err}"
    );

    // A scene file carrying the assembly is scanned whole: a
    // duplicate inside the embedded aircraft, and one in the scene
    // fields around it, are both refused via aircraft list.
    let scene_dup = write(
        &dir,
        "scene_dup_material.json",
        &format!(
            r#"{{"schema_version":"0.1.0","case_name":"x",
                "aircraft":{{"name":"trainer","components":[{}]}}}}"#,
            component(
                "main_wing",
                r#""material":"Al 7075-T6","material":"Steel 4340""#
            )
        ),
    );
    let err = assert_fails(
        &run(&dir, &["aircraft", "list", scene_dup.to_str().unwrap()]),
        "aircraft list scene-embedded duplicate material",
    );
    assert!(
        err.contains("duplicate JSON key `material`"),
        "stderr: {err}"
    );
    let scene_field_dup = write(
        &dir,
        "scene_dup_case_name.json",
        &format!(
            r#"{{"schema_version":"0.1.0","case_name":"x","case_name":"y",
                "aircraft":{{"name":"trainer","components":[{clean_component}]}}}}"#
        ),
    );
    let err = assert_fails(
        &run(
            &dir,
            &["aircraft", "list", scene_field_dup.to_str().unwrap()],
        ),
        "aircraft list scene duplicate case_name",
    );
    assert!(
        err.contains("duplicate JSON key `case_name`"),
        "stderr: {err}"
    );

    // Controls: a clean assembly lists and builds with real mass and
    // STLs, sibling components may reuse the same keys, duplicate-
    // looking text inside a string value is legal, and a clean
    // scene-embedded assembly lists.
    let clean = write(
        &dir,
        "assembly_clean.json",
        &format!(r#"{{"name":"trainer","components":[{clean_component}]}}"#),
    );
    let listed = assert_ok(
        &run(&dir, &["aircraft", "list", clean.to_str().unwrap()]),
        "aircraft list clean assembly",
    );
    assert_eq!(listed.as_array().unwrap().len(), 1, "{listed}");
    let built_dir = dir.join("built_clean");
    let report = assert_ok(
        &run(
            &dir,
            &[
                "aircraft",
                "build",
                clean.to_str().unwrap(),
                built_dir.to_str().unwrap(),
                "--materials-dir",
                materials.to_str().unwrap(),
            ],
        ),
        "aircraft build clean assembly",
    );
    assert!(report["total_mass_kg"].as_f64().unwrap() > 0.0, "{report}");
    let stls: Vec<_> = std::fs::read_dir(&built_dir)
        .unwrap()
        .filter_map(|e| e.ok())
        .filter(|e| e.path().extension().is_some_and(|x| x == "stl"))
        .collect();
    assert!(!stls.is_empty(), "component STLs written to {built_dir:?}");

    let siblings = write(
        &dir,
        "assembly_siblings.json",
        &format!(
            r#"{{"name":"trainer","components":[{clean_component},{}]}}"#,
            component("tail_wing", r#""material":"Al 7075-T6""#)
        ),
    );
    let listed = assert_ok(
        &run(&dir, &["aircraft", "list", siblings.to_str().unwrap()]),
        "aircraft list sibling components",
    );
    assert_eq!(listed.as_array().unwrap().len(), 2, "{listed}");

    let string_value = write(
        &dir,
        "assembly_string_value.json",
        &format!(
            r#"{{"name":"trainer {{\"material\":1,\"material\":2}}",
                "components":[{clean_component}]}}"#
        ),
    );
    assert_ok(
        &run(&dir, &["aircraft", "list", string_value.to_str().unwrap()]),
        "aircraft list duplicate-looking string value",
    );

    let clean_scene = write(
        &dir,
        "scene_clean.json",
        &format!(
            r#"{{"schema_version":"0.1.0","case_name":"x",
                "aircraft":{{"name":"trainer","components":[{clean_component}]}}}}"#
        ),
    );
    let listed = assert_ok(
        &run(&dir, &["aircraft", "list", clean_scene.to_str().unwrap()]),
        "aircraft list clean scene-embedded assembly",
    );
    assert_eq!(listed.as_array().unwrap().len(), 1, "{listed}");

    // Malformed JSON still reports as a parse error, not a duplicate.
    let bad = write(&dir, "bad_dup.json", "{not json");
    let err = assert_fails(
        &run(&dir, &["aircraft", "list", bad.to_str().unwrap()]),
        "aircraft list malformed JSON",
    );
    assert!(!err.contains("duplicate JSON key"), "stderr: {err}");
}

#[test]
fn scene_validate_and_run_panel_case_deterministically() {
    let dir = temp_dir("scene-run");
    let scene = write(&dir, "scene.json", PANEL_SCENE);
    let scene_arg = scene.to_str().unwrap();

    let validated = assert_ok(
        &run(&dir, &["scene", "validate", scene_arg]),
        "scene validate",
    );
    assert_eq!(validated["valid"], true, "{validated}");
    assert_eq!(validated["case_name"], "cli_it_panel", "{validated}");

    // Two runs of the same scene: same hash, same Cl, and the Cl is the
    // NACA 0012 alpha=4 value (thin-airfoil 2*pi*4deg = 0.44; the panel
    // solve lands near it, never at a placeholder).
    let mut cls = Vec::new();
    let mut hashes = Vec::new();
    for _ in 0..2 {
        let out = assert_ok(&run(&dir, &["run", scene_arg]), "run panel scene");
        let cl = out["receipt"]["headline_coefficients"]["cl"]
            .as_f64()
            .unwrap_or_else(|| panic!("headline cl in {out}"));
        assert!((0.38..0.50).contains(&cl), "Cl {cl} for NACA 0012 at 4 deg");
        assert_eq!(out["receipt"]["status"], "completed", "{out}");
        cls.push(cl);
        hashes.push(out["receipt"]["scene_hash"].as_str().unwrap().to_string());
    }
    assert_eq!(cls[0], cls[1], "same scene, same Cl");
    assert_eq!(hashes[0], hashes[1], "same scene, same hash");
}

#[test]
fn run_seed_zero_overrides_scene_seed() {
    let dir = temp_dir("run-seed-zero");
    // Scene seed 7: an explicit --seed 0 must solve seed 0, not be
    // indistinguishable from omitting the flag (which keeps 7).
    let scene = write(
        &dir,
        "scene.json",
        &PANEL_SCENE.replace("\"seed\": 0", "\"seed\": 7"),
    );
    let scene_arg = scene.to_str().unwrap();

    let out = assert_ok(
        &run(&dir, &["run", scene_arg, "--seed", "0"]),
        "run panel scene seed 7 with --seed 0",
    );
    assert_eq!(out["receipt"]["seed"], 0, "{out}");

    // Controls: no flag keeps the scene's seed; a non-zero flag
    // overrides it.
    let out = assert_ok(&run(&dir, &["run", scene_arg]), "run panel scene seed 7");
    assert_eq!(out["receipt"]["seed"], 7, "{out}");
    let out = assert_ok(
        &run(&dir, &["run", scene_arg, "--seed", "9"]),
        "run panel scene seed 7 with --seed 9",
    );
    assert_eq!(out["receipt"]["seed"], 9, "{out}");
}

#[test]
fn run_refuses_ignored_scene_and_token_env_flags_by_name() {
    let dir = temp_dir("run-ignored-flags");
    let scene = write(&dir, "scene.json", PANEL_SCENE);
    let scene_arg = scene.to_str().unwrap();
    let other = write(&dir, "other.json", PANEL_SCENE);
    let other_arg = other.to_str().unwrap();

    // --scene only supplies the initial scene for a .rn driver. With a
    // scene JSON target it used to be silently ignored, solving the
    // target scene and exiting 0.
    let out = run(&dir, &["run", scene_arg, "--scene", other_arg]);
    let err = assert_fails(&out, "run scene JSON with --scene");
    assert!(err.contains("--scene"), "stderr: {err}");
    assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));

    // --token-env only names the remote worker token variable. Without
    // --remote it used to be silently ignored on a local run.
    let out = run(&dir, &["run", scene_arg, "--token-env", "BB_TOKEN"]);
    let err = assert_fails(&out, "run locally with --token-env");
    assert!(err.contains("--token-env"), "stderr: {err}");
    assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));

    // --timeout-s only bounds waiting for a remote job. A non-default
    // value without --remote used to be silently ignored; it must be
    // refused by name before the scene file is even read (the scene
    // path here does not exist).
    let missing = dir.join("missing.json");
    let out = run(
        &dir,
        &["run", missing.to_str().unwrap(), "--timeout-s", "10"],
    );
    let err = assert_fails(&out, "run locally with --timeout-s 10");
    assert!(err.contains("--timeout-s"), "stderr: {err}");
    assert!(err.contains("--remote"), "stderr: {err}");
    assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));

    // --progress emits solver progress events; a .rn script run emits
    // none, so it used to be silently dropped. Refused by name before
    // the script file is even read (the script path does not exist).
    let missing_rn = dir.join("missing.rn");
    let out = run(&dir, &["run", missing_rn.to_str().unwrap(), "--progress"]);
    let err = assert_fails(&out, "run .rn script with --progress");
    assert!(err.contains("--progress"), "stderr: {err}");
    assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));

    // A scene JSON run wires --progress to the progress sink and
    // still succeeds.
    let out = run(&dir, &["run", scene_arg, "--progress"]);
    assert_ok(&out, "run scene JSON with --progress");

    // An explicit --timeout-s 3600 equals the default and is
    // indistinguishable from omitting it, so a local run accepts it.
    let out = run(&dir, &["run", scene_arg, "--timeout-s", "3600"]);
    assert_ok(&out, "run locally with --timeout-s 3600");
}

#[test]
fn vcs_branch_refuses_conflicting_modes_by_name() {
    let dir = temp_dir("vcs-branch-conflicts");
    write(&dir, "scene.json", PANEL_SCENE);
    assert_ok(&run(&dir, &["vcs", "init"]), "vcs init");
    assert_ok(
        &run(&dir, &["vcs", "commit", "-m", "seed", "--allow-empty"]),
        "vcs commit",
    );

    // Each combination used to silently drop all but the handler's
    // highest-precedence mode (delete > force > create > list), and a
    // bare --start was ignored. Clap must refuse, exit 2, naming both
    // arguments, with nothing on stdout.
    for (args, named) in [
        (
            vec!["vcs", "branch", "foo", "-d", "bar"],
            vec!["[NAME]", "-d"],
        ),
        (
            vec!["vcs", "branch", "foo", "-D", "bar"],
            vec!["[NAME]", "-D"],
        ),
        (
            vec!["vcs", "branch", "foo", "--list"],
            vec!["[NAME]", "--list"],
        ),
        (
            vec!["vcs", "branch", "--list", "-d", "bar"],
            vec!["--list", "-d"],
        ),
        (
            vec!["vcs", "branch", "--list", "-D", "bar"],
            vec!["--list", "-D"],
        ),
        (
            vec!["vcs", "branch", "-d", "a", "-D", "b"],
            vec!["-d", "-D"],
        ),
        (
            vec!["vcs", "branch", "--start", "HEAD"],
            vec!["--start", "<NAME>"],
        ),
    ] {
        let out = run(&dir, &args);
        assert_eq!(
            out.status.code(),
            Some(2),
            "{args:?} should exit 2\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for name in named {
            assert!(err.contains(name), "{args:?} stderr names {name}: {err}");
        }
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }

    // Positive controls: every single mode still works unchanged.
    assert_ok(&run(&dir, &["vcs", "branch"]), "vcs branch (bare list)");
    assert_ok(
        &run(&dir, &["vcs", "branch", "--list"]),
        "vcs branch --list",
    );
    assert_ok(&run(&dir, &["vcs", "branch", "foo"]), "vcs branch foo");
    assert_ok(
        &run(&dir, &["vcs", "branch", "bar", "--start", "HEAD"]),
        "vcs branch bar --start HEAD",
    );
    assert_ok(
        &run(&dir, &["vcs", "branch", "-d", "foo"]),
        "vcs branch -d foo",
    );
    assert_ok(
        &run(&dir, &["vcs", "branch", "-D", "bar"]),
        "vcs branch -D bar",
    );
}

#[test]
fn vcs_refuses_extension_flags_by_name() {
    let dir = temp_dir("vcs-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but `vcs` only
    // operates on the version store and never boots an extension
    // host, so each would be silently dropped: an invalid
    // --profile was never validated, `--ext banana` ran core-only,
    // and a nonexistent --ext-dir was never checked. Refuse each
    // by name, mirroring prefs. The refusal runs before the vcs
    // subcommand dispatch, so a refused `vcs init` creates no
    // .blackbird store.
    for (args, flags) in [
        (
            vec!["--profile", "banana", "vcs", "status"],
            vec!["--profile (banana)"],
        ),
        (
            vec!["vcs", "status", "--ext", "banana"],
            vec!["--ext (banana)"],
        ),
        (
            vec!["--ext-dir", "no-such-ext-root", "vcs", "status"],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "vcs",
                "status",
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("vcs"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // A refused `vcs init` must not create the version store.
    let out = run(&dir, &["--ext", "banana", "vcs", "init"]);
    assert!(
        !out.status.success(),
        "refused vcs init should fail\nstdout:\n{}\nstderr:\n{}",
        stdout(&out),
        stderr(&out)
    );
    assert!(
        stderr(&out).contains("--ext (banana)"),
        "refused vcs init stderr names the flag: {}",
        stderr(&out)
    );
    assert!(
        stdout(&out).is_empty(),
        "refused vcs init stdout: {}",
        stdout(&out)
    );
    assert!(
        !dir.join(".blackbird").exists(),
        "refused vcs init must not create .blackbird under {dir:?}"
    );
    // Controls: plain vcs init/status/log still work.
    assert_ok(&run(&dir, &["vcs", "init"]), "vcs init (control)");
    assert_ok(&run(&dir, &["vcs", "status"]), "vcs status (control)");
    assert_ok(&run(&dir, &["vcs", "log"]), "vcs log (control)");
}

#[test]
fn scene_errors_name_the_blocker_and_keep_stdout_parseable() {
    let dir = temp_dir("scene-errors");

    // Panel scene with no airfoil: stdout still carries the JSON report
    // (valid=false, blocker named), stderr carries the failure, exit 1.
    let no_foil = write(
        &dir,
        "no_foil.json",
        r#"{"schema_version":"0.1.0","case_name":"no_foil",
            "solver":{"kind":"panel2d"},
            "operating_point":{"angle_of_attack_deg":4.0,"reynolds_number":1000000.0}}"#,
    );
    let out = run(&dir, &["scene", "validate", no_foil.to_str().unwrap()]);
    let err = assert_fails(&out, "scene validate with no airfoil");
    let report = stdout_json(&out);
    assert_eq!(report["valid"], false, "{report}");
    assert!(err.contains("missing_airfoil"), "stderr: {err}");

    // Unknown future schema version is refused, naming the version.
    let future = write(
        &dir,
        "future.json",
        r#"{"schema_version":"9.9.9","case_name":"future",
            "operating_point":{"angle_of_attack_deg":0.0,"reynolds_number":1000000.0}}"#,
    );
    let err = assert_fails(
        &run(&dir, &["scene", "validate", future.to_str().unwrap()]),
        "scene validate a future schema",
    );
    assert!(err.contains("9.9.9"), "stderr: {err}");

    // Malformed JSON and a missing file both fail; the missing-file
    // error names the path (it used to be a bare OS error).
    let bad = write(&dir, "bad.json", "{not json");
    assert_fails(
        &run(&dir, &["scene", "validate", bad.to_str().unwrap()]),
        "scene validate malformed JSON",
    );
    let missing = dir.join("ghost_scene.json");
    let err = assert_fails(
        &run(&dir, &["scene", "validate", missing.to_str().unwrap()]),
        "scene validate a missing file",
    );
    assert!(err.contains("ghost_scene.json"), "stderr: {err}");
    let err = assert_fails(
        &run(&dir, &["run", missing.to_str().unwrap()]),
        "run a missing scene",
    );
    assert!(err.contains("ghost_scene.json"), "stderr: {err}");
}

#[test]
fn selection_list_reports_resolved_and_dangling_selections() {
    let dir = temp_dir("selection");
    let scene = write(
        &dir,
        "scene.json",
        r#"{"schema_version":"0.1.0","case_name":"cli_it_sel",
            "operating_point":{"angle_of_attack_deg":5.0,"reynolds_number":1000000.0},
            "solver":{"kind":"vlm"},
            "aircraft":{"name":"trainer","components":[
              {"name":"main_wing","kind":"wing",
               "params":{"kind":"wing","span_m":10.0,"root_chord_m":1.5,
                         "tip_chord_m":1.0,"thickness_ratio":0.12,
                         "span_stations":9,"chord_points":24}}]},
            "named_selections":[
              {"name":"wing_sel","target":{"kind":"aircraft_component","component":"main_wing"}},
              {"name":"ghost_sel","target":{"kind":"aircraft_component","component":"ghost_wing"}}]}"#,
    );
    // Read-only: a dangling reference is listed, exit stays 0.
    let out = assert_ok(
        &run(&dir, &["selection", "list", scene.to_str().unwrap()]),
        "selection list",
    );
    let selections = out["selections"].as_array().unwrap();
    assert_eq!(selections.len(), 2, "{out}");
    assert_eq!(selections[0]["resolved"], true, "{out}");
    assert_eq!(selections[1]["resolved"], false, "{out}");
    assert!(
        selections[1]["reason"]
            .as_str()
            .unwrap()
            .contains("ghost_wing"),
        "{out}"
    );
}

#[test]
fn script_check_and_run_exit_codes_tell_the_truth() {
    let dir = temp_dir("script");
    let good = write(
        &dir,
        "good.rn",
        "pub fn main() { log::info(\"captured\"); 7 }\n",
    );
    let good_arg = good.to_str().unwrap();

    let checked = assert_ok(
        &run(&dir, &["script", "check", good_arg]),
        "script check good",
    );
    assert_eq!(checked["valid"], true, "{checked}");

    let ran = assert_ok(&run(&dir, &["run", good_arg]), "run good script");
    assert_eq!(ran["return_value"], 7, "{ran}");

    // A script reaching for the filesystem is refused at admission:
    // check prints the JSON report (valid=false) and exits non-zero;
    // run refuses too.
    let bad = write(
        &dir,
        "bad.rn",
        "pub fn main() { std::fs::read_to_string(\"/etc/passwd\") }\n",
    );
    let bad_arg = bad.to_str().unwrap();
    let out = run(&dir, &["script", "check", bad_arg]);
    assert_fails(&out, "script check a forbidden script");
    let report = stdout_json(&out);
    assert_eq!(report["valid"], false, "{report}");
    assert_fails(&run(&dir, &["run", bad_arg]), "run a forbidden script");

    // Missing script names the path.
    let missing = dir.join("ghost.rn");
    let err = assert_fails(
        &run(&dir, &["script", "check", missing.to_str().unwrap()]),
        "script check a missing file",
    );
    assert!(err.contains("ghost.rn"), "stderr: {err}");
}

#[test]
fn negative_numbers_reach_the_solver_not_the_argument_parser() {
    // Without allow_negative_numbers clap rejected every one of these
    // as "unexpected argument '-2'": a negative incidence, a negative
    // polar start (the documented default is -4), and a negative mate
    // gap are all meaningful inputs.
    let dir = temp_dir("negative");
    let vlm = assert_ok(&run(&dir, &["vlm", "--alpha", "-2"]), "vlm --alpha -2");
    let cl = vlm["cl"].as_f64().unwrap_or_else(|| panic!("cl in {vlm}"));
    assert!(cl < 0.0, "negative alpha must give negative lift, got {cl}");

    let polar = assert_ok(
        &run(
            &dir,
            &[
                "polar",
                "--airfoil",
                "0012",
                "--alpha-start",
                "-2",
                "--alpha-end",
                "-2",
                "--alpha-step",
                "1",
            ],
        ),
        "polar at alpha -2",
    );
    assert_eq!(polar["points"].as_array().unwrap().len(), 1, "{polar}");
}

fn run_env(cwd: &Path, args: &[&str], env: &[(&str, &str)]) -> Output {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_blackbird"));
    cmd.args(args).current_dir(cwd).env_remove("RUST_LOG");
    for (key, value) in env {
        cmd.env(key, value);
    }
    cmd.output().expect("spawn blackbird binary")
}

#[test]
fn cad_sketch_and_feature_tree_solve_and_refuse_bad_numbers() {
    let dir = temp_dir("cad-sketch-tree");

    let sketch = assert_ok(
        &run(&dir, &["cad", "sketch", "--leg-a", "3", "--leg-b", "4"]),
        "cad sketch 3-4",
    );
    let points = sketch["points"].as_array().unwrap();
    assert_eq!(points.len(), 3, "{sketch}");
    // The fixed origin stays put; the legs land on the axes.
    assert_eq!(points[0]["x"], 0.0, "{sketch}");
    assert!((points[1]["x"].as_f64().unwrap() - 3.0).abs() < 1e-6, "{sketch}");
    assert!((points[2]["y"].as_f64().unwrap() - 4.0).abs() < 1e-6, "{sketch}");
    let err = assert_fails(
        &run(&dir, &["cad", "sketch", "--leg-a", "-1"]),
        "cad sketch negative leg",
    );
    assert!(err.contains("--leg-a"), "stderr: {err}");

    let stl = dir.join("tree.stl");
    let tree = assert_ok(
        &run(
            &dir,
            &[
                "cad",
                "feature-tree",
                "--pattern-count",
                "3",
                "--pitch",
                "0.25",
                "--stl-out",
                stl.to_str().unwrap(),
            ],
        ),
        "cad feature-tree",
    );
    assert_eq!(tree["active_feature_count"], 2, "{tree}");
    assert!(tree["triangle_count"].as_u64().unwrap() > 0, "{tree}");
    assert!(stl.exists(), "feature-tree STL written");
    let err = assert_fails(
        &run(&dir, &["cad", "feature-tree", "--pattern-count", "0"]),
        "cad feature-tree zero pattern",
    );
    assert!(err.contains("--pattern-count"), "stderr: {err}");
    let err = assert_fails(
        &run(&dir, &["cad", "feature-tree", "--pitch", "-0.25"]),
        "cad feature-tree negative pitch",
    );
    assert!(err.contains("--pitch"), "stderr: {err}");
}

#[test]
fn cad_import_step_and_edit_name_their_converters_and_refusals() {
    let dir = temp_dir("cad-step");
    let fixture = repo_path(&[
        "crates",
        "blackbird-cad",
        "tests",
        "fixtures",
        "unit_box.step",
    ]);
    let fixture_arg = fixture.to_str().unwrap().to_string();
    let out_stl = dir.join("unit_box.stl");

    // Gmsh path: a real import where gmsh is installed, the named
    // install instruction where it is not. Either way stdout/stderr
    // must tell the truth.
    let out = run(
        &dir,
        &[
            "cad",
            "import-step",
            &fixture_arg,
            "--units",
            "m",
            "--tool",
            "gmsh",
            "--out-stl",
            out_stl.to_str().unwrap(),
        ],
    );
    if out.status.success() {
        let report = stdout_json(&out);
        assert_eq!(report["valid_for_solver"], true, "{report}");
        let volume = report["volume_m3"].as_f64().unwrap();
        assert!((volume - 1.0).abs() < 0.01, "unit box volume {volume}");
        assert!(out_stl.exists());
    } else {
        let err = stderr(&out);
        assert!(err.contains("gmsh") && err.contains("install"), "stderr: {err}");
    }

    // Converter succeeds but tessellates to an invalid mesh (open,
    // non-watertight): the report still prints so its errors are
    // inspectable, but the exit code must not read as success — a
    // caller checking only the exit status would otherwise consume
    // a mesh the validator refused. A fake gmsh on PATH writes a
    // single-triangle STL to the -o target. Unix-only: the fake is
    // a shell script.
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let fake_bin = dir.join("fake-bin");
        std::fs::create_dir_all(&fake_bin).unwrap();
        let fake_gmsh = fake_bin.join("gmsh");
        std::fs::write(
            &fake_gmsh,
            "#!/bin/sh\n\
             out=\"\"\n\
             while [ $# -gt 0 ]; do\n\
             if [ \"$1\" = \"-o\" ]; then shift; out=\"$1\"; fi\n\
             shift\n\
             done\n\
             printf 'solid open\\n facet normal 0 0 1\\n  outer loop\\n   vertex 0 0 0\\n   vertex 1 0 0\\n   vertex 0 1 0\\n  endloop\\n endfacet\\nendsolid open\\n' > \"$out\"\n",
        )
        .unwrap();
        std::fs::set_permissions(&fake_gmsh, std::fs::Permissions::from_mode(0o755)).unwrap();
        let path = format!("{}:/usr/bin:/bin", fake_bin.display());
        let invalid_stl = dir.join("open.stl");
        let out = run_env(
            &dir,
            &[
                "cad",
                "import-step",
                &fixture_arg,
                "--units",
                "m",
                "--tool",
                "gmsh",
                "--out-stl",
                invalid_stl.to_str().unwrap(),
            ],
            &[("PATH", &path)],
        );
        assert!(
            !out.status.success(),
            "import-step of an invalid mesh should exit non-zero\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        assert!(
            stderr(&out).contains("valid_for_solver"),
            "stderr: {}",
            stderr(&out)
        );
        let report = stdout_json(&out);
        assert_eq!(report["valid_for_solver"], false, "{report}");
        assert!(!report["errors"].as_array().unwrap().is_empty(), "{report}");
    }

    // Unknown converter, missing file, junk header, missing --units:
    // each refusal names what to fix.
    let err = assert_fails(
        &run(
            &dir,
            &["cad", "import-step", &fixture_arg, "--units", "m", "--tool", "occ"],
        ),
        "import-step unknown tool",
    );
    assert!(err.contains("occ") && err.contains("freecad or gmsh"), "stderr: {err}");
    let missing = dir.join("ghost.step");
    let err = assert_fails(
        &run(
            &dir,
            &["cad", "import-step", missing.to_str().unwrap(), "--units", "m"],
        ),
        "import-step missing file",
    );
    assert!(err.contains("ghost.step"), "stderr: {err}");
    let junk = write(&dir, "junk.step", "hello");
    let err = assert_fails(
        &run(
            &dir,
            &["cad", "import-step", junk.to_str().unwrap(), "--units", "m"],
        ),
        "import-step junk header",
    );
    assert!(err.contains("ISO-10303-21"), "stderr: {err}");
    assert_fails(
        &run(&dir, &["cad", "import-step", &fixture_arg]),
        "import-step without --units (never guessed)",
    );

    // Converter missing: empty PATH, so freecadcmd cannot spawn; the
    // error names the tool and the install fix for both import and
    // edit. (The binary itself is invoked by absolute path.)
    let empty_path = dir.join("empty-path");
    std::fs::create_dir_all(&empty_path).unwrap();
    let empty_path = empty_path.to_str().unwrap().to_string();
    let err = assert_fails(
        &run_env(
            &dir,
            &[
                "cad", "import-step", &fixture_arg, "--units", "m", "--tool", "freecad",
                "--out-stl", out_stl.to_str().unwrap(),
            ],
            &[("PATH", &empty_path)],
        ),
        "import-step without freecadcmd",
    );
    assert!(
        err.contains("freecadcmd") && err.contains("install FreeCAD"),
        "stderr: {err}"
    );
    let edited = dir.join("edited.step");
    let err = assert_fails(
        &run_env(
            &dir,
            &[
                "cad",
                "edit",
                &fixture_arg,
                edited.to_str().unwrap(),
                "--op",
                "fillet",
                "--value",
                "0.005",
            ],
            &[("PATH", &empty_path)],
        ),
        "cad edit without freecadcmd",
    );
    assert!(
        err.contains("freecadcmd") && err.contains("install FreeCAD"),
        "stderr: {err}"
    );
    let err = assert_fails(
        &run(
            &dir,
            &["cad", "edit", &fixture_arg, edited.to_str().unwrap(), "--op", "weld"],
        ),
        "cad edit unknown op",
    );
    assert!(err.contains("weld"), "stderr: {err}");
    let err = assert_fails(
        &run(
            &dir,
            &["cad", "edit", &fixture_arg, edited.to_str().unwrap(), "--op", "union"],
        ),
        "cad edit union without --tool-step",
    );
    assert!(err.contains("--tool-step"), "stderr: {err}");

    // --tool-step is only consumed by union/cut; fillet/chamfer/shell
    // have no tool field, so passing it must refuse by name instead of
    // silently dropping the tool file. The refusal happens before the
    // external editor runs: stdout stays empty and no output is made.
    for op in ["fillet", "chamfer", "shell"] {
        let out_step = dir.join(format!("edited-{op}-tool.step"));
        let out = run(
            &dir,
            &[
                "cad",
                "edit",
                &fixture_arg,
                out_step.to_str().unwrap(),
                "--op",
                op,
                "--tool-step",
                &fixture_arg,
            ],
        );
        let err = assert_fails(&out, "cad edit non-boolean op with --tool-step");
        assert!(
            err.contains("--tool-step") && err.contains(op),
            "stderr: {err}"
        );
        assert!(
            err.contains("union") && err.contains("cut"),
            "stderr: {err}"
        );
        assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));
        assert!(!out_step.exists(), "{op} refusal must not create output");
    }
    // Unknown op with --tool-step keeps the existing unknown-op error.
    let err = assert_fails(
        &run(
            &dir,
            &[
                "cad",
                "edit",
                &fixture_arg,
                edited.to_str().unwrap(),
                "--op",
                "weld",
                "--tool-step",
                &fixture_arg,
            ],
        ),
        "cad edit unknown op with --tool-step",
    );
    assert!(
        err.contains("unknown B-rep op") && err.contains("weld"),
        "stderr: {err}"
    );
    // Positive controls unchanged: union without --tool-step still
    // requires it, and fillet without --tool-step still reaches the
    // external-editor path (named freecadcmd refusal on empty PATH),
    // not the --tool-step refusal.
    let err = assert_fails(
        &run(
            &dir,
            &[
                "cad",
                "edit",
                &fixture_arg,
                edited.to_str().unwrap(),
                "--op",
                "union",
            ],
        ),
        "cad edit union without --tool-step (control)",
    );
    assert!(
        err.contains("--tool-step is required for union"),
        "stderr: {err}"
    );
    let err = assert_fails(
        &run_env(
            &dir,
            &[
                "cad",
                "edit",
                &fixture_arg,
                edited.to_str().unwrap(),
                "--op",
                "fillet",
                "--value",
                "0.005",
            ],
            &[("PATH", &empty_path)],
        ),
        "cad edit fillet without --tool-step (control)",
    );
    assert!(
        err.contains("freecadcmd") && err.contains("install FreeCAD"),
        "stderr: {err}"
    );

    // Inverse: --value is only consumed by fillet/chamfer/shell, so a
    // non-default --value with union/cut must refuse by name instead of
    // being silently dropped. The default 0.005 stays allowed.
    for op in ["union", "cut"] {
        let out_step = dir.join(format!("edited-{op}-value.step"));
        let out = run(
            &dir,
            &[
                "cad",
                "edit",
                &fixture_arg,
                out_step.to_str().unwrap(),
                "--op",
                op,
                "--tool-step",
                &fixture_arg,
                "--value",
                "0.02",
            ],
        );
        let err = assert_fails(&out, "cad edit boolean op with non-default --value");
        assert!(err.contains("--value") && err.contains(op), "stderr: {err}");
        assert!(
            err.contains("fillet") && err.contains("chamfer") && err.contains("shell"),
            "stderr: {err}"
        );
        assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));
        assert!(!out_step.exists(), "{op} refusal must not create output");
    }
    // Unknown op with a non-default --value keeps the unknown-op error.
    let err = assert_fails(
        &run(
            &dir,
            &[
                "cad",
                "edit",
                &fixture_arg,
                edited.to_str().unwrap(),
                "--op",
                "weld",
                "--value",
                "0.02",
            ],
        ),
        "cad edit unknown op with non-default --value",
    );
    assert!(
        err.contains("unknown B-rep op") && err.contains("weld"),
        "stderr: {err}"
    );
    // Explicit default --value with union (no --tool-step) still hits
    // the tool-step-required error, not the --value refusal.
    let err = assert_fails(
        &run(
            &dir,
            &[
                "cad",
                "edit",
                &fixture_arg,
                edited.to_str().unwrap(),
                "--op",
                "union",
                "--value",
                "0.005",
            ],
        ),
        "cad edit union default --value without --tool-step",
    );
    assert!(
        err.contains("--tool-step is required for union"),
        "stderr: {err}"
    );
}

#[test]
fn materials_and_reference_list_what_the_repo_ships() {
    let dir = temp_dir("materials");
    let materials = repo_path(&["materials"]);
    let materials_arg = materials.to_str().unwrap().to_string();

    let list = assert_ok(
        &run(&dir, &["materials", "list", "--dir", &materials_arg]),
        "materials list",
    );
    let records = list.as_array().unwrap();
    assert!(!records.is_empty(), "{list}");
    assert!(
        records.iter().any(|r| r["name"].as_str() == Some("Al 7075-T6")),
        "{list}"
    );

    let shown = assert_ok(
        &run(&dir, &["materials", "show", "al_7075_t6", "--dir", &materials_arg]),
        "materials show",
    );
    assert_eq!(shown["name"], "Al 7075-T6", "{shown}");

    let curve = assert_ok(
        &run(
            &dir,
            &["materials", "curve", "al_7075_t6", "--samples", "10", "--dir", &materials_arg],
        ),
        "materials curve",
    );
    // --samples is the drawn-curve resolution; the fitter adds its
    // anchor points (yield/ultimate/fracture), so the count is at
    // least the request and strain increases monotonically.
    let points = curve["points"].as_array().unwrap();
    assert!(points.len() >= 10, "{curve}");
    assert!(
        points.windows(2).all(|w| {
            w[0]["strain_percent"].as_f64().unwrap() < w[1]["strain_percent"].as_f64().unwrap()
        }),
        "{curve}"
    );
    assert!(curve["e_pa"].as_f64().unwrap() > 0.0, "{curve}");

    let err = assert_fails(
        &run(&dir, &["materials", "show", "unobtainium", "--dir", &materials_arg]),
        "materials show unknown",
    );
    assert!(err.contains("unobtainium"), "stderr: {err}");

    // Reference manifest is read relative to the working directory.
    let repo = repo_path(&[]);
    let manifest = assert_ok(&run(&repo, &["reference", "list"]), "reference list");
    assert!(
        manifest.to_string().contains("entries") || manifest.is_array(),
        "{manifest}"
    );
    let err = assert_fails(&run(&dir, &["reference", "list"]), "reference list, no manifest");
    assert!(err.contains("manifest.json"), "stderr: {err}");
}

#[test]
fn prefs_round_trip_under_a_temp_home_and_project_save_load() {
    let dir = temp_dir("prefs-project");
    let home = dir.to_str().unwrap().to_string();

    let shown = assert_ok(&run_env(&dir, &["prefs", "show"], &[("HOME", &home)]), "prefs show");
    assert!(
        shown["path"].as_str().unwrap().contains("preferences.json"),
        "{shown}"
    );
    let set = assert_ok(
        &run_env(&dir, &["prefs", "set", "units", "imperial"], &[("HOME", &home)]),
        "prefs set units",
    );
    assert_eq!(set["units"], "imperial", "{set}");
    let shown = assert_ok(&run_env(&dir, &["prefs", "show"], &[("HOME", &home)]), "prefs re-show");
    assert_eq!(shown["preferences"]["units"], "imperial", "{shown}");
    let err = assert_fails(
        &run_env(&dir, &["prefs", "set", "bogus_key", "x"], &[("HOME", &home)]),
        "prefs set unknown key",
    );
    assert!(err.contains("bogus_key"), "stderr: {err}");

    let scene = write(&dir, "scene.json", PANEL_SCENE);
    let project = dir.join("demo.blackbird.json");
    assert_ok(
        &run(
            &dir,
            &[
                "project",
                "save",
                project.to_str().unwrap(),
                "--scene",
                scene.to_str().unwrap(),
            ],
        ),
        "project save",
    );
    assert!(project.exists());
    let loaded = assert_ok(
        &run(&dir, &["project", "load", project.to_str().unwrap()]),
        "project load",
    );
    assert!(loaded.to_string().contains("cli_it_panel"), "{loaded}");
    let missing = dir.join("ghost.blackbird.json");
    let err = assert_fails(
        &run(&dir, &["project", "load", missing.to_str().unwrap()]),
        "project load missing",
    );
    assert!(err.contains("ghost.blackbird.json"), "stderr: {err}");
}

#[test]
fn selection_add_and_remove_write_the_scene_back() {
    let dir = temp_dir("selection-add-remove");
    let scene = write(
        &dir,
        "scene.json",
        r#"{"schema_version":"0.1.0","case_name":"cli_it_sel2",
            "operating_point":{"angle_of_attack_deg":5.0,"reynolds_number":1000000.0},
            "solver":{"kind":"vlm"},
            "aircraft":{"name":"trainer","components":[
              {"name":"main_wing","kind":"wing",
               "params":{"kind":"wing","span_m":10.0,"root_chord_m":1.5,
                         "tip_chord_m":1.0,"thickness_ratio":0.12,
                         "span_stations":9,"chord_points":24}}]}}"#,
    );
    let scene_arg = scene.to_str().unwrap().to_string();

    let added = assert_ok(
        &run(
            &dir,
            &[
                "selection", "add", &scene_arg, "--name", "wing_sel",
                "--target-component", "main_wing",
            ],
        ),
        "selection add",
    );
    assert_eq!(added["selections"].as_array().unwrap().len(), 1, "{added}");
    // Written back in place: a fresh list sees it too.
    let listed = assert_ok(&run(&dir, &["selection", "list", &scene_arg]), "selection list");
    assert_eq!(listed["selections"][0]["name"], "wing_sel", "{listed}");

    // Duplicate name is refused by name.
    let err = assert_fails(
        &run(
            &dir,
            &[
                "selection", "add", &scene_arg, "--name", "wing_sel",
                "--target-component", "main_wing",
            ],
        ),
        "selection add duplicate",
    );
    assert!(err.contains("wing_sel"), "stderr: {err}");

    let removed = assert_ok(
        &run(&dir, &["selection", "remove", &scene_arg, "--name", "wing_sel"]),
        "selection remove",
    );
    assert_eq!(removed["selections"].as_array().unwrap().len(), 0, "{removed}");
    let err = assert_fails(
        &run(&dir, &["selection", "remove", &scene_arg, "--name", "wing_sel"]),
        "selection remove missing",
    );
    assert!(err.contains("wing_sel"), "stderr: {err}");
}

// ---------------------------------------------------------------------------
// Refresh cycle 5: the remaining CLI surfaces (vehicle, scenario, struct,
// cfd, multiphysics, opt, cluster, live, lbm-*, demo/verify, weather,
// gpu-info/tier, vlm --avl, aircraft test, script fmt, propwash, unsteady).
// Same pattern as above: real binary, temp dirs, whole-stdout JSON parse on
// success, named stderr on refusal, tiny cases only. Surfaces with no size
// knob and a long runtime (demo/report/full verify, lbm-cases/job4/5/7/8)
// were not run here in cycle 5; cycle 6 gave them size knobs and pins the
// bounded forms at the end of this file.
// ---------------------------------------------------------------------------

#[test]
fn cfd_compressible_shock_tube_reports_diagnostics_and_csv() {
    let dir = temp_dir("compressible");
    let csv_path = dir.join("sod_profile.csv");
    let csv_arg = csv_path.to_str().expect("utf-8 path");
    let out = assert_ok(
        &run(
            &dir,
            &[
                "cfd",
                "compressible-1d",
                "--cells",
                "200",
                "--t-end",
                "0.2",
                "--csv-out",
                csv_arg,
            ],
        ),
        "cfd compressible-1d Sod shock tube",
    );
    let diag = &out["diagnostics"];
    let exact_ratio = diag["exact_pressure_ratio_star_to_right"].as_f64().unwrap();
    assert!(
        (exact_ratio - 3.0313).abs() < 1e-3,
        "exact Sod pressure ratio {exact_ratio}"
    );
    let shock_err = diag["shock_position_error_m"].as_f64().unwrap();
    assert!(
        shock_err < 2.5 / 200.0,
        "shock position error {shock_err} m"
    );
    let post_p = diag["numeric_post_shock_pressure_pa"].as_f64().unwrap();
    let exact_star_p = diag["exact_star"]["p_star_pa"].as_f64().unwrap();
    assert!(
        (post_p - exact_star_p).abs() / exact_star_p < 0.05,
        "post-shock pressure {post_p} vs star {exact_star_p}"
    );
    assert!(diag["max_mach"].as_f64().unwrap() > 0.0);
    assert!(diag["mass_relative_drift"].as_f64().unwrap() < 1e-12);
    assert!(diag["energy_relative_drift"].as_f64().unwrap() < 1e-12);
    assert_eq!(out["snapshot"]["positivity_retries"], 0);
    assert_eq!(out["csv_out"].as_str().unwrap(), csv_arg);
    // The finished run reached its --t-end and says so.
    assert_eq!(out["snapshot"]["reached_t_end"], true, "{out}");
    let time_s = out["snapshot"]["time_s"].as_f64().unwrap();
    assert!((time_s - 0.2).abs() < 1e-9, "snapshot time {time_s}");

    // CSV profile exists with the header and one row per cell.
    let csv = std::fs::read_to_string(&csv_path).expect("CSV profile was written");
    let lines: Vec<&str> = csv.lines().collect();
    assert_eq!(lines.first().copied(), Some("x_m,rho_kg_m3,u_m_s,p_pa"));
    assert_eq!(lines.len(), 1 + 200);

    // A step budget exhausted before --t-end is a partial snapshot,
    // not a finished run: the JSON still prints (inspectable), but
    // the exit code must not read as success and stderr names both
    // flags the caller can change.
    let partial_out = run(
        &dir,
        &[
            "cfd",
            "compressible-1d",
            "--cells",
            "200",
            "--t-end",
            "0.2",
            "--max-steps",
            "1",
        ],
    );
    let err = assert_fails(&partial_out, "cfd compressible-1d max-steps exhausted");
    assert!(err.contains("--max-steps"), "stderr: {err}");
    assert!(err.contains("--t-end"), "stderr: {err}");
    let partial = stdout_json(&partial_out);
    assert_eq!(partial["snapshot"]["steps"], 1, "{partial}");
    assert_eq!(partial["snapshot"]["reached_t_end"], false, "{partial}");
    let partial_time = partial["snapshot"]["time_s"].as_f64().unwrap();
    assert!(partial_time < 0.2, "partial snapshot time {partial_time}");

    // Bad gas and bad grid refuse by name.
    let err = assert_fails(
        &run(&dir, &["cfd", "compressible-1d", "--gamma", "0.5"]),
        "cfd compressible-1d bad gamma",
    );
    assert!(err.contains("gamma"), "stderr: {err}");
    let err = assert_fails(
        &run(&dir, &["cfd", "compressible-1d", "--cfl", "1.5"]),
        "cfd compressible-1d bad cfl",
    );
    assert!(err.contains("CFL"), "stderr: {err}");
    assert_fails(
        &run(&dir, &["cfd", "compressible-1d", "--cells", "1"]),
        "cfd compressible-1d bad cells",
    );
}

#[test]
fn cfd_solvers_label_demo_geometry_and_refuse_bad_numbers() {
    let dir = temp_dir("cfd");

    // Viscous VLM: a negative incidence is a legal signed input and must
    // reach the solver (negative lift), while a negative span or
    // thickness ratio reaches the named validation, not the parser.
    let visc = assert_ok(
        &run(&dir, &["cfd", "vlm-viscous", "--alpha", "-2"]),
        "cfd vlm-viscous alpha -2",
    );
    assert!(visc["cl_compressible"].as_f64().unwrap() < 0.0, "{visc}");
    assert!(visc["cd_total"].as_f64().unwrap() > 0.0, "{visc}");
    let err = assert_fails(
        &run(&dir, &["cfd", "vlm-viscous", "--span", "-8"]),
        "cfd vlm-viscous negative span",
    );
    assert!(err.contains("span_m"), "stderr: {err}");
    let err = assert_fails(
        &run(&dir, &["cfd", "vlm-viscous", "--tc", "-0.12"]),
        "cfd vlm-viscous negative tc",
    );
    assert!(err.contains("thickness_ratio"), "stderr: {err}");

    // RANS without --msh solves the built-in channel and says so in the
    // output; its coefficient must never read as a user-mesh result.
    let rans = assert_ok(
        &run(&dir, &["cfd", "rans-unstructured", "--iters", "3", "--re", "1000"]),
        "cfd rans-unstructured demo channel",
    );
    assert_eq!(rans["cell_count"], 128, "{rans}");
    assert!(
        rans["geometry_source"].as_str().unwrap().contains("built-in demo channel"),
        "{rans}"
    );
    assert!(rans["cd"].as_f64().unwrap().is_finite(), "{rans}");
    let err = assert_fails(
        &run(&dir, &["cfd", "rans-unstructured", "--re", "-5"]),
        "cfd rans negative Re",
    );
    assert!(err.contains("reynolds"), "stderr: {err}");
    assert_fails(
        &run(&dir, &["cfd", "rans-unstructured", "--iters", "0"]),
        "cfd rans zero iterations",
    );
    let err = assert_fails(
        &run(&dir, &["cfd", "rans-unstructured", "--msh", "ghost.msh"]),
        "cfd rans missing msh",
    );
    assert!(err.contains("ghost.msh"), "stderr: {err}");

    // External LBM without --stl solves the demo cube, labelled; zero
    // steps used to report cd/cl/cs of exactly 0 as a success.
    let lbm = assert_ok(
        &run(&dir, &["cfd", "lbm-external", "--res", "8", "--steps", "3"]),
        "cfd lbm-external demo cube",
    );
    assert_eq!(lbm["steps"], 3, "{lbm}");
    assert!(
        lbm["geometry_source"].as_str().unwrap().contains("built-in demo cube"),
        "{lbm}"
    );
    assert!(lbm["cd"].as_f64().unwrap().is_finite(), "{lbm}");
    // Refresh cycle 8 parity: CLI carries the same reynolds_band
    // block as MCP cfd.lbm_external (shared ReynoldsBand in
    // blackbird-gpu). Default --re 1000 at --res 8 is honestly
    // outside_band (omega past the 1.95 fragile rate), with the
    // full field set and remedy; extreme low --re names the
    // floored effective re; a mid-band --re is within_band with
    // null effective_re/remedy. Stdout is clean JSON (assert_ok
    // parses it whole).
    let band = &lbm["reynolds_band"];
    assert_eq!(band["status"], "outside_band", "{lbm}");
    assert_eq!(band["re"].as_f64(), Some(1000.0), "{lbm}");
    assert_eq!(band["omega_band"], serde_json::json!([0.1, 1.95]), "{lbm}");
    assert!(band["omega_0"].as_f64().unwrap() > 1.95, "{lbm}");
    assert!(band["effective_re"].is_null(), "{lbm}");
    assert!(
        band["reasons"][0].as_str().unwrap().contains("LES-dominated"),
        "{lbm}"
    );
    assert!(
        band["remedy"].as_str().unwrap().contains("outside_band"),
        "{lbm}"
    );
    assert!(lbm["s4_gate_note"].as_str().unwrap().contains("NOT met"), "{lbm}");
    let low = assert_ok(
        &run(&dir, &["cfd", "lbm-external", "--res", "8", "--steps", "2", "--re", "1e-300"]),
        "cfd lbm-external floored Re",
    );
    assert_eq!(low["reynolds_band"]["status"], "outside_band", "{low}");
    assert!(
        low["reynolds_band"]["effective_re"].as_f64().unwrap() > 0.01,
        "floored effective re named: {low}"
    );
    assert!(
        low["reynolds_band"]["reasons"][0]
            .as_str()
            .unwrap()
            .contains("kernel floor"),
        "{low}"
    );
    let within = assert_ok(
        &run(&dir, &["cfd", "lbm-external", "--res", "8", "--steps", "2", "--re", "10"]),
        "cfd lbm-external within-band Re",
    );
    assert_eq!(within["reynolds_band"]["status"], "within_band", "{within}");
    assert!(within["reynolds_band"]["effective_re"].is_null(), "{within}");
    assert!(within["reynolds_band"]["remedy"].is_null(), "{within}");
    assert_eq!(
        within["reynolds_band"]["reasons"].as_array().unwrap().len(),
        0,
        "{within}"
    );
    let err = assert_fails(
        &run(&dir, &["cfd", "lbm-external", "--res", "8", "--steps", "0"]),
        "cfd lbm-external zero steps",
    );
    assert!(err.contains("--steps"), "stderr: {err}");
    assert_fails(
        &run(&dir, &["cfd", "lbm-external", "--res", "0", "--steps", "3"]),
        "cfd lbm-external zero res",
    );
    let err = assert_fails(
        &run(&dir, &["cfd", "lbm-external", "--res", "8", "--steps", "3", "--re", "-100"]),
        "cfd lbm-external negative Re",
    );
    assert!(err.contains("reynolds"), "stderr: {err}");
    // Units are never guessed: --stl without --units is refused naming
    // the flag (it used to default to metres); with units, the missing
    // file is named.
    let err = assert_fails(
        &run(&dir, &["cfd", "lbm-external", "--stl", "ghost.stl"]),
        "cfd lbm-external stl without units",
    );
    assert!(err.contains("--units"), "stderr: {err}");
    let err = assert_fails(
        &run(&dir, &["cfd", "lbm-external", "--stl", "ghost.stl", "--units", "m"]),
        "cfd lbm-external missing stl",
    );
    assert!(err.contains("ghost.stl"), "stderr: {err}");
}

#[test]
fn multiphysics_opt_and_cluster_run_labelled_and_refuse_bad_numbers() {
    let dir = temp_dir("multiphysics-opt-cluster");

    let cht = assert_ok(&run(&dir, &["multiphysics", "cht"]), "multiphysics cht");
    let t_iface = cht["t_interface_k"].as_f64().unwrap();
    assert!((300.0..450.0).contains(&t_iface), "interface {t_iface} between fluid and base");
    assert!(cht["case"].as_str().unwrap().contains("built-in"), "{cht}");
    let err = assert_fails(
        &run(&dir, &["multiphysics", "cht", "--t-base", "-5"]),
        "cht negative absolute temperature",
    );
    assert!(err.contains("t_base_k"), "stderr: {err}");

    let ac = assert_ok(&run(&dir, &["multiphysics", "acoustics"]), "multiphysics acoustics");
    let modes = ac["helmholtz_modes_hz"].as_array().unwrap();
    assert!(modes.len() >= 3, "{ac}");
    // First duct mode of a 1 m duct at c=343 m/s is c/(2L) = 171.5 Hz.
    assert!((modes[0].as_f64().unwrap() - 171.5).abs() < 2.0, "{ac}");
    assert!(ac["case"].as_str().unwrap().contains("demo"), "{ac}");
    let err = assert_fails(
        &run(&dir, &["multiphysics", "acoustics", "--duct-length", "-1"]),
        "acoustics negative duct",
    );
    assert!(err.contains("duct length"), "stderr: {err}");

    // Negative current density is a legal sign (field reverses); a
    // negative frequency is not.
    let emag = assert_ok(
        &run(&dir, &["multiphysics", "emag", "--jz", "-1000000"]),
        "multiphysics emag negative jz",
    );
    assert!(emag["skin_depth_m"].as_f64().unwrap() > 0.0, "{emag}");
    assert!(emag["case"].as_str().unwrap().contains("demo"), "{emag}");
    let err = assert_fails(
        &run(&dir, &["multiphysics", "emag", "--freq-hz", "-400"]),
        "emag negative frequency",
    );
    assert!(err.contains("freq_hz"), "stderr: {err}");

    let fsi = assert_ok(
        &run(&dir, &["multiphysics", "fsi", "--velocity", "25", "--steps", "5"]),
        "multiphysics fsi",
    );
    assert_eq!(fsi["speeds_m_s"].as_array().unwrap().len(), 5, "{fsi}");
    assert!(fsi["case"].as_str().unwrap().contains("typical-section"), "{fsi}");
    assert_fails(
        &run(&dir, &["multiphysics", "fsi", "--velocity", "-25"]),
        "fsi negative velocity",
    );
    assert_fails(&run(&dir, &["multiphysics", "fsi", "--steps", "0"]), "fsi zero speeds");

    // Opt is a labelled demo objective; the search shape is reported and
    // zero generations (ranking the unevolved population) is refused.
    let opt = assert_ok(
        &run(&dir, &["opt", "doe-nsga2", "--samples", "8", "--generations", "3"]),
        "opt doe-nsga2",
    );
    assert_eq!(opt["lhs_samples"], 8, "{opt}");
    assert_eq!(opt["nsga2_generations"], 3, "{opt}");
    assert!(opt["objective"].as_str().unwrap().contains("demo objective"), "{opt}");
    assert!(!opt["pareto_front_0"].as_array().unwrap().is_empty(), "{opt}");
    assert_fails(&run(&dir, &["opt", "doe-nsga2", "--samples", "0"]), "opt zero samples");
    let err = assert_fails(
        &run(&dir, &["opt", "doe-nsga2", "--generations", "0"]),
        "opt zero generations",
    );
    assert!(err.contains("--generations"), "stderr: {err}");

    let inv = assert_ok(&run(&dir, &["cluster", "inventory"]), "cluster inventory");
    assert!(inv["adapter_names"].is_array(), "{inv}");
    assert!(inv["hardware_gpu_count"].is_u64(), "{inv}");

    let slabs = assert_ok(
        &run(&dir, &["cluster", "partition", "--nx", "10", "--ny", "4", "--nz", "4", "--ranks", "3"]),
        "cluster partition",
    );
    let slabs = slabs.as_array().unwrap();
    assert_eq!(slabs.len(), 3, "{slabs:?}");
    assert_eq!(slabs[0]["x_start"], 0);
    assert_eq!(slabs[2]["x_end"], 10);
    assert_eq!(slabs.iter().map(|s| s["nx_local"].as_u64().unwrap()).sum::<u64>(), 10);
    // The library caps/maps these silently; the CLI must refuse by flag.
    for (args, flag) in [
        (vec!["cluster", "partition", "--nx", "10", "--ranks", "0"], "--ranks"),
        (vec!["cluster", "partition", "--nx", "0", "--ranks", "2"], "--nx"),
        (vec!["cluster", "partition", "--nx", "2", "--ranks", "5"], "--ranks"),
    ] {
        let err = assert_fails(&run(&dir, &args), "cluster partition bad shape");
        assert!(err.contains(flag), "stderr: {err}");
    }
}

#[test]
fn struct_scenes_run_and_refuse_typos_and_empty_analyses() {
    let dir = temp_dir("struct");
    let repo = repo_path(&[]);
    // Struct commands resolve materials from `materials/` beside the
    // working directory (no --materials-dir flag), so happy paths run
    // from the repo root, exactly as a user in the checkout would.
    let cantilever = repo_path(&["cases", "structures_cantilever", "scene.json"]);
    let cantilever = cantilever.to_str().unwrap().to_string();

    let valid = assert_ok(&run(&repo, &["struct", "validate", &cantilever]), "struct validate");
    assert_eq!(valid["valid"], true, "{valid}");
    let ran = assert_ok(&run(&repo, &["struct", "run", &cantilever]), "struct run");
    let disp = ran["receipt"]["max_displacement_m"].as_f64().unwrap();
    assert!((disp - 0.0004).abs() < 0.00004, "tip displacement {disp}");
    assert_eq!(ran["receipt"]["status"], "completed", "{ran}");

    let modal = assert_ok(
        &run(&repo, &["struct", "modal", &cantilever, "--modes", "2"]),
        "struct modal",
    );
    let freqs = modal["frequencies_hz"].as_array().unwrap();
    assert_eq!(freqs.len(), 2, "{modal}");
    assert!((freqs[0].as_f64().unwrap() - 40.77).abs() < 1.0, "{modal}");
    // Zero modes used to return empty frequencies as a success.
    let err = assert_fails(
        &run(&repo, &["struct", "modal", &cantilever, "--modes", "0"]),
        "struct modal zero modes",
    );
    assert!(err.contains("--modes"), "stderr: {err}");
    let err = assert_fails(
        &run(&repo, &["struct", "buckling", &cantilever, "--modes", "0"]),
        "struct buckling zero modes",
    );
    assert!(err.contains("--modes"), "stderr: {err}");
    // The cantilever carries a transverse tip load, no compression: the
    // buckling refusal names that instead of inventing a load factor.
    let err = assert_fails(
        &run(&repo, &["struct", "buckling", &cantilever, "--modes", "2"]),
        "struct buckling without compression",
    );
    assert!(err.contains("buckling"), "stderr: {err}");

    let thermal = write(
        &dir,
        "thermal.json",
        r#"{"case_name":"cli_thermal","material":"Steel 4340","area_m2":0.001,
            "mesh":{"nodes":[[0,0,0],[0.1,0,0],[0.2,0,0]],
                    "elements":[{"id":0,"kind":"bar2","nodes":[0,1]},
                                {"id":1,"kind":"bar2","nodes":[1,2]}]},
            "fixed_temperatures":[{"node":0,"temperature_k":400.0},
                                  {"node":2,"temperature_k":300.0}]}"#,
    );
    let thermal = assert_ok(
        &run(&repo, &["struct", "thermal", thermal.to_str().unwrap()]),
        "struct thermal",
    );
    let temps = thermal["nodal_temperatures_k"].as_array().unwrap();
    assert!((temps[1].as_f64().unwrap() - 350.0).abs() < 0.01, "{thermal}");

    let fatigue = write(
        &dir,
        "fatigue.json",
        r#"{"case_name":"cli_fatigue","material":"Steel 4340",
            "stress_history_pa":[0,200000000,0,-200000000,0,200000000,0]}"#,
    );
    let fatigue = assert_ok(
        &run(&repo, &["struct", "fatigue", fatigue.to_str().unwrap()]),
        "struct fatigue",
    );
    assert!(!fatigue["cycles"].as_array().unwrap().is_empty(), "{fatigue}");
    assert!(fatigue["miner_damage_per_block"].as_f64().unwrap() >= 0.0, "{fatigue}");

    let fracture = write(
        &dir,
        "fracture.json",
        r#"{"case_name":"cli_fracture","material":"Steel 4340",
            "remote_stress_pa":100000000,"half_crack_m":0.005,"half_width_m":0.05}"#,
    );
    let fracture = assert_ok(
        &run(&repo, &["struct", "fracture", fracture.to_str().unwrap()]),
        "struct fracture",
    );
    // K_I = sigma * sqrt(pi * a) * F(a/W) = 100 MPa * sqrt(pi*5mm) * ~1.004.
    let k_i = fracture["k_i_pa_sqrt_m"].as_f64().unwrap();
    assert!((k_i / 12.61e6 - 1.0).abs() < 0.02, "K_I {k_i}");

    // A typo'd field beside the correct one is refused by name, not
    // dropped (deny_unknown_fields); the error names the file too.
    let typo = write(
        &dir,
        "fracture_typo.json",
        r#"{"case_name":"x","material":"Steel 4340","remote_stress_pa":100000000,
            "half_crack_m":0.005,"half_width_m":0.05,"half_crak_m":0.5}"#,
    );
    let err = assert_fails(
        &run(&repo, &["struct", "fracture", typo.to_str().unwrap()]),
        "struct fracture typo field",
    );
    assert!(err.contains("half_crak_m") && err.contains("fracture_typo.json"), "stderr: {err}");

    // Junk and missing scenes name the file (parse errors used to be a
    // bare serde message with no path).
    let junk = write(&dir, "junk_thermal.json", "not json");
    let err = assert_fails(
        &run(&repo, &["struct", "thermal", junk.to_str().unwrap()]),
        "struct thermal junk",
    );
    assert!(err.contains("junk_thermal.json"), "stderr: {err}");
    let err = assert_fails(&run(&dir, &["struct", "run", "ghost_struct.json"]), "struct missing");
    assert!(err.contains("ghost_struct.json"), "stderr: {err}");

    let opt = assert_ok(
        &run(&dir, &["struct", "optimize", "--nx", "8", "--ny", "4", "--vol-frac", "0.5"]),
        "struct optimize",
    );
    assert!(
        opt["final_compliance_j"].as_f64().unwrap() < opt["initial_compliance_j"].as_f64().unwrap(),
        "{opt}"
    );
    assert_fails(
        &run(&dir, &["struct", "optimize", "--vol-frac", "-0.5"]),
        "struct optimize negative volume fraction",
    );
}

#[test]
fn structures_solver_runs_through_the_shared_scene_path() {
    let dir = temp_dir("structures-parity");
    let repo = repo_path(&[]);
    let scene = repo_path(&["cases", "structures_parity", "scene.json"]);
    let scene_arg = scene.to_str().unwrap();

    // Validate and run agree: the shared preflight accepts the scene and
    // names the nominal aero operating point as unconsumed.
    let validated = assert_ok(
        &run(&repo, &["scene", "validate", scene_arg]),
        "scene validate structures",
    );
    assert_eq!(validated["valid"], true, "{validated}");
    assert_eq!(
        validated["preflight"]["blockers"].as_array().unwrap().len(),
        0,
        "{validated}"
    );
    let warnings = validated["preflight"]["warnings"].as_array().unwrap();
    assert!(
        warnings
            .iter()
            .any(|w| w["code"] == "operating_point_not_consumed"),
        "{validated}"
    );

    // `blackbird run` reaches the structural solve through the shared path.
    let out = assert_ok(&run(&repo, &["run", scene_arg]), "run structures");
    assert_eq!(out["receipt"]["solver"], "structures", "{out}");
    assert_eq!(out["receipt"]["status"], "completed", "{out}");
    // No aero coefficients: zero headline, attached_flow false, and a note.
    let headline = &out["receipt"]["headline_coefficients"];
    assert_eq!(headline["cl"], 0.0, "{out}");
    assert_eq!(headline["cd"], 0.0, "{out}");
    assert_eq!(headline["cm"], 0.0, "{out}");
    assert_eq!(headline["attached_flow"], false, "{out}");
    assert!(
        out["results"]["structures_headline_note"]
            .as_str()
            .unwrap()
            .contains("no aero coefficients"),
        "{out}"
    );
    // The cantilever tip displacement is the same reference number the
    // standalone `struct run` and beam theory give (4.0e-4 m).
    let disp = out["results"]["structures"]["max_displacement_m"]
        .as_f64()
        .unwrap();
    assert!((disp - 0.0004).abs() < 0.00004, "tip displacement {disp}");
    // The structural receipt hashes the embedded StructScene, not the wrapper.
    let inner_hash = out["results"]["structures_receipt"]["scene_hash"]
        .as_str()
        .unwrap();
    let case_hash = out["receipt"]["scene_hash"].as_str().unwrap();
    assert_ne!(inner_hash, case_hash, "{out}");

    // Deterministic: same scene, same hashes.
    let again = assert_ok(&run(&repo, &["run", scene_arg]), "rerun structures");
    assert_eq!(
        out["receipt"]["results_hash"], again["receipt"]["results_hash"],
        "{out} vs {again}"
    );
    assert_eq!(
        out["receipt"]["scene_hash"], again["receipt"]["scene_hash"],
        "{out} vs {again}"
    );

    // The direct path (`--profile core`, no extension host) is the same run:
    // the extension-host path is not a second implementation.
    let plain = assert_ok(
        &run(&repo, &["run", scene_arg, "--profile", "core"]),
        "run structures direct",
    );
    assert_eq!(
        plain["receipt"]["results_hash"], out["receipt"]["results_hash"],
        "{plain} vs {out}"
    );
    assert_eq!(
        plain["receipt"]["scene_hash"], out["receipt"]["scene_hash"],
        "{plain} vs {out}"
    );

    // An invalid structural payload is refused by its own code on both
    // validate and run: a non-object is core's `bad_structures_scene`...
    let non_object = write(
        &dir,
        "non_object.json",
        r#"{"schema_version":"0.1.0","case_name":"cli_it_struct_bad","operating_point":{"angle_of_attack_deg":0.0,"reynolds_number":1.0},"solver":{"kind":"structures","scene":null}}"#,
    );
    let non_object = non_object.to_str().unwrap();
    let validated = run(&repo, &["scene", "validate", non_object]);
    let err = assert_fails(&validated, "validate non-object structures payload");
    assert!(err.contains("bad_structures_scene"), "stderr: {err}");
    let parsed = stdout_json(&validated);
    assert_eq!(parsed["valid"], false, "{parsed}");
    assert!(
        parsed["preflight"]["blockers"]
            .as_array()
            .unwrap()
            .iter()
            .any(|b| b["code"] == "bad_structures_scene"),
        "{parsed}"
    );
    let err = assert_fails(
        &run(&repo, &["run", non_object]),
        "run non-object structures payload",
    );
    assert!(err.contains("bad_structures_scene"), "stderr: {err}");

    // ...and a parsed scene with an unknown material is the structural
    // preflight's `missing_material`, the same code `struct validate` gives.
    let inner_raw = std::fs::read_to_string(repo_path(&[
        "cases",
        "structures_cantilever",
        "scene.json",
    ]))
    .unwrap();
    let mut inner: Value = serde_json::from_str(&inner_raw).unwrap();
    inner["material"] = serde_json::json!("Unobtainium 9000");
    let wrapper = serde_json::json!({
        "schema_version": "0.1.0",
        "case_name": "cli_it_struct_missing_material",
        "operating_point": {"angle_of_attack_deg": 0.0, "reynolds_number": 1.0},
        "solver": {"kind": "structures", "scene": inner},
    });
    let missing = write(
        &dir,
        "missing_material.json",
        &serde_json::to_string_pretty(&wrapper).unwrap(),
    );
    let missing = missing.to_str().unwrap();
    let validated = run(&repo, &["scene", "validate", missing]);
    let err = assert_fails(&validated, "validate structures missing material");
    assert!(err.contains("missing_material"), "stderr: {err}");
    let parsed = stdout_json(&validated);
    assert_eq!(parsed["valid"], false, "{parsed}");
    assert!(
        parsed["preflight"]["blockers"]
            .as_array()
            .unwrap()
            .iter()
            .any(|b| b["code"] == "missing_material"),
        "{parsed}"
    );
    let err = assert_fails(
        &run(&repo, &["run", missing]),
        "run structures missing material",
    );
    assert!(err.contains("missing_material"), "stderr: {err}");
}

#[test]
fn vehicle_and_scenario_build_real_outputs_and_name_bad_inputs() {
    let dir = temp_dir("vehicle-scenario");
    let materials = repo_path(&["materials"]);
    let materials = materials.to_str().unwrap().to_string();

    let out_dir = dir.join("drone");
    let report = assert_ok(
        &run(
            &dir,
            &["vehicle", "drone", out_dir.to_str().unwrap(), "--materials-dir", &materials],
        ),
        "vehicle drone",
    );
    let mass = report["total_mass_kg"].as_f64().unwrap();
    assert!(mass > 0.0, "{report}");
    // Drone mass model: estimate, breakdown sums to total, sane class.
    assert!(mass < 2.0, "default drone mass estimate must be sane: {mass}");
    let dm = &report["drone_mass"];
    assert_eq!(dm["complete"], true, "{report}");
    assert!(dm["label"].as_str().unwrap_or("").contains("not weighed"), "{report}");
    let breakdown = dm["component_breakdown_total_kg"].as_f64().unwrap();
    assert!((mass - breakdown).abs() < 1e-9, "{report}");
    // Bbox gate must pass for the default drone and be reported by name.
    assert_eq!(report["bbox_gate"]["passed"], true, "{report}");
    assert!(report["bbox_gate"]["message"].is_null(), "{report}");
    assert!(report["warnings"].as_array().unwrap().is_empty(), "{report}");
    assert!(!report["parts"].as_array().unwrap().is_empty(), "{report}");
    assert!(out_dir.join("model.glb").exists(), "GLB written");
    assert!(out_dir.join("mass_report.json").exists(), "mass report written");
    assert!(
        std::fs::read_dir(&out_dir).unwrap().filter_map(|e| e.ok())
            .any(|e| e.path().extension().is_some_and(|x| x == "stl")),
        "part STLs written"
    );

    // Unknown kind is named even with no materials/ beside the cwd (it
    // used to be masked by the materials load failing first).
    let err = assert_fails(
        &run(&dir, &["vehicle", "banana", dir.join("x").to_str().unwrap()]),
        "vehicle unknown kind",
    );
    assert!(err.contains("banana") && err.contains("drone"), "stderr: {err}");

    // A typo'd params field is refused by name, not dropped.
    let typo = write(
        &dir,
        "drone_typo.json",
        r#"{"body_length_m":0.3,"body_radius_m":0.055,"arm_span_m":0.34,
            "motor_radius_m":0.018,"rotor_radius_m":0.127,"rotor_radus_m":0.5}"#,
    );
    let err = assert_fails(
        &run(
            &dir,
            &[
                "vehicle", "drone", dir.join("y").to_str().unwrap(),
                "--materials-dir", &materials, "--params", typo.to_str().unwrap(),
            ],
        ),
        "vehicle typo params",
    );
    assert!(err.contains("rotor_radus_m"), "stderr: {err}");
    let err = assert_fails(
        &run(
            &dir,
            &[
                "vehicle", "drone", dir.join("z").to_str().unwrap(),
                "--materials-dir", &materials, "--params", "ghost_params.json",
            ],
        ),
        "vehicle missing params",
    );
    assert!(err.contains("ghost_params.json"), "stderr: {err}");

    // Cheapest scenario end to end: quarter-car writes its series and
    // summary, gates pass, stdout is one JSON document.
    let scen_dir = dir.join("quarter");
    let scen = assert_ok(
        &run(&dir, &["scenario", "quarter-car-bump", scen_dir.to_str().unwrap()]),
        "scenario quarter-car-bump",
    );
    assert_eq!(scen["scenario"], "quarter-car-bump", "{scen}");
    assert_eq!(scen["gates_all_ok"], true, "{scen}");
    assert!(scen["rows"].as_u64().unwrap() > 0, "{scen}");
    for file in ["timeseries.csv", "timeseries.json", "summary.txt"] {
        assert!(scen_dir.join(file).exists(), "{file} written");
    }
    let err = assert_fails(
        &run(&dir, &["scenario", "banana", dir.join("s").to_str().unwrap()]),
        "scenario unknown name",
    );
    assert!(err.contains("banana") && err.contains("quarter-car-bump"), "stderr: {err}");
}

#[test]
fn scenario_seed_refused_for_scenarios_that_ignore_it() {
    let dir = temp_dir("scenario-seed");
    let repo = repo_path(&[]);

    // quarter-car-bump (_seed) and motor-esc (let _ = seed) silently
    // drop --seed; a non-zero seed must refuse by name instead of
    // producing an unseeded run the caller believes is seeded. The
    // refusal happens before any output: stdout stays empty and the
    // output directory is not created.
    for name in ["quarter-car-bump", "motor-esc"] {
        let out_dir = dir.join(format!("{name}-seeded"));
        let out = run(
            &dir,
            &["scenario", name, out_dir.to_str().unwrap(), "--seed", "7"],
        );
        let err = assert_fails(&out, "scenario non-zero seed ignored");
        assert!(
            err.contains("--seed") && err.contains('7') && err.contains(name),
            "stderr: {err}"
        );
        assert!(
            err.contains("drone-gust") && err.contains("airplane-taxi"),
            "stderr: {err}"
        );
        assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));
        assert!(!out_dir.exists(), "{name} refusal must not create output");
    }

    // Unknown name with --seed keeps the existing unknown-scenario error.
    let err = assert_fails(
        &run(
            &dir,
            &[
                "scenario",
                "banana",
                dir.join("banana").to_str().unwrap(),
                "--seed",
                "7",
            ],
        ),
        "scenario unknown name with --seed",
    );
    assert!(
        err.contains("banana") && err.contains("quarter-car-bump"),
        "stderr: {err}"
    );

    // Positive controls: explicit --seed 0 is accepted for
    // quarter-car-bump, and drone-gust consumes a non-zero seed
    // (materials/ beside the repo cwd; bounded steps keep it cheap).
    let quarter_dir = dir.join("quarter-seed0");
    let quarter = assert_ok(
        &run(
            &dir,
            &[
                "scenario",
                "quarter-car-bump",
                quarter_dir.to_str().unwrap(),
                "--seed",
                "0",
                "--steps",
                "1200",
            ],
        ),
        "scenario quarter-car-bump --seed 0 (control)",
    );
    assert_eq!(quarter["scenario"], "quarter-car-bump", "{quarter}");
    let drone_dir = dir.join("drone-seed7");
    let drone = assert_ok(
        &run(
            &repo,
            &[
                "scenario",
                "drone-gust",
                drone_dir.to_str().unwrap(),
                "--seed",
                "7",
                "--steps",
                "40",
            ],
        ),
        "scenario drone-gust --seed 7 (control)",
    );
    assert_eq!(drone["scenario"], "drone-gust", "{drone}");
}

#[test]
fn aircraft_test_and_vlm_avl_solve_the_named_geometry() {
    let dir = temp_dir("aircraft-test-avl");
    let trainer = repo_path(&["cases", "aircraft_trainer", "scene.json"]);
    let out = assert_ok(
        &run(&dir, &["aircraft", "test", trainer.to_str().unwrap()]),
        "aircraft test trainer",
    );
    assert_eq!(out["receipt"]["solver"], "vlm", "{out}");
    let cl = out["receipt"]["headline_coefficients"]["cl"].as_f64().unwrap();
    assert!((0.38..0.48).contains(&cl), "trainer Cl {cl} at alpha 5");

    // No embedded assembly: refused, not solved on the default wing.
    let no_ac = write(
        &dir,
        "no_aircraft.json",
        r#"{"schema_version":"0.1.0","case_name":"no_ac",
            "operating_point":{"angle_of_attack_deg":5.0,"reynolds_number":1000000.0},
            "solver":{"kind":"vlm"}}"#,
    );
    let err = assert_fails(
        &run(&dir, &["aircraft", "test", no_ac.to_str().unwrap()]),
        "aircraft test without aircraft",
    );
    assert!(err.contains("no `aircraft` assembly"), "stderr: {err}");
    let err = assert_fails(&run(&dir, &["aircraft", "test", "ghost.json"]), "aircraft test missing");
    assert!(err.contains("ghost.json"), "stderr: {err}");

    let avl = repo_path(&["cases", "avl_rect_wing", "rect_wing.avl"]);
    let avl = avl.to_str().unwrap().to_string();
    let solved = assert_ok(&run(&dir, &["vlm", "--avl", &avl, "--alpha", "5"]), "vlm --avl");
    assert_eq!(solved["solved_surface"], "RectWing", "{solved}");
    let cl = solved["vlm"]["cl"].as_f64().unwrap();
    // AR 6 rectangular wing at 5 deg: lifting-line CL ~ 0.39, VLM near it.
    assert!((0.32..0.44).contains(&cl), "AVL wing Cl {cl}");
    let neg = assert_ok(&run(&dir, &["vlm", "--avl", &avl, "--alpha", "-2"]), "vlm --avl alpha -2");
    assert!(neg["vlm"]["cl"].as_f64().unwrap() < 0.0, "{neg}");
    let err = assert_fails(&run(&dir, &["vlm", "--avl", "ghost.avl"]), "vlm --avl missing");
    assert!(err.contains("ghost.avl"), "stderr: {err}");
    let junk = write(&dir, "junk.avl", "this is not an avl file\n");
    assert_fails(&run(&dir, &["vlm", "--avl", junk.to_str().unwrap()]), "vlm --avl junk");
    // --avl conflicts with the rectangular-wing flags (usage error).
    let out = run(&dir, &["vlm", "--avl", &avl, "--span", "6"]);
    assert_eq!(out.status.code(), Some(2), "stderr: {}", stderr(&out));
}

#[test]
fn aircraft_test_refuses_extension_flags_by_name() {
    let dir = temp_dir("aircraft-test-ext-flags");
    let trainer = repo_path(&["cases", "aircraft_trainer", "scene.json"]);
    let trainer = trainer.to_str().unwrap();
    // --profile/--ext/--ext-dir are global flags, but `aircraft test`
    // runs the scene through plain run_scene and never boots an
    // extension host, so each would be silently dropped: an invalid
    // --profile was never validated, `--ext banana` tested core-only,
    // and a nonexistent --ext-dir was never checked. Refuse each by
    // name, mirroring report/ext-scaffold. The refusal runs before
    // the scene file is read, so a missing scene still names the
    // flag rather than the file.
    for (args, flag) in [
        (
            vec!["--profile", "banana", "aircraft", "test", trainer],
            "--profile (banana)",
        ),
        (
            vec!["aircraft", "test", trainer, "--ext", "banana"],
            "--ext (banana)",
        ),
        (
            vec!["--ext-dir", "no-such-ext-root", "aircraft", "test", trainer],
            "--ext-dir (no-such-ext-root)",
        ),
        (
            vec!["--ext", "banana", "aircraft", "test", "ghost.json"],
            "--ext (banana)",
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        assert!(
            err.contains(flag),
            "{args:?} stderr names {flag}: {err}"
        );
        assert!(
            err.contains("aircraft test"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain aircraft test still solves the trainer.
    let out = assert_ok(
        &run(&dir, &["aircraft", "test", trainer]),
        "aircraft test trainer (control)",
    );
    assert_eq!(out["receipt"]["solver"], "vlm", "{out}");
}

#[test]
fn aircraft_list_refuses_extension_flags_by_name() {
    let dir = temp_dir("aircraft-list-ext-flags");
    let assembly = write(
        &dir,
        "assembly.json",
        r#"{"name":"cli-it-trainer","components":[
             {"kind":"wing","material":"Al 7075-T6","name":"main_wing",
              "params":{"kind":"wing","span_m":4.0,"root_chord_m":1.0,
                        "tip_chord_m":0.8,"thickness_ratio":0.12,
                        "span_stations":5,"chord_points":12}}]}"#,
    );
    let assembly = assembly.to_str().unwrap();
    // --profile/--ext/--ext-dir are global flags, but `aircraft list`
    // only loads and prints the assembly and never boots an
    // extension host, so each would be silently dropped: an invalid
    // --profile was never validated, `--ext banana` listed core-only,
    // and a nonexistent --ext-dir was never checked. Refuse each by
    // name, mirroring aircraft test. The refusal runs before the
    // assembly file is read, so a missing assembly still names the
    // flag rather than the file.
    for (args, flags) in [
        (
            vec!["--profile", "banana", "aircraft", "list", assembly],
            vec!["--profile (banana)"],
        ),
        (
            vec!["aircraft", "list", assembly, "--ext", "banana"],
            vec!["--ext (banana)"],
        ),
        (
            vec![
                "--ext-dir",
                "no-such-ext-root",
                "aircraft",
                "list",
                assembly,
            ],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
                "aircraft",
                "list",
                assembly,
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
        (
            vec!["--ext", "banana", "aircraft", "list", "ghost.json"],
            vec!["--ext (banana)"],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("aircraft list"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain aircraft list still lists the one-wing assembly.
    let listed = assert_ok(
        &run(&dir, &["aircraft", "list", assembly]),
        "aircraft list (control)",
    );
    let components = listed.as_array().expect("list is a JSON array");
    assert_eq!(components.len(), 1, "{listed}");
    assert_eq!(components[0]["name"], "main_wing", "{listed}");
}

#[test]
fn scene_validate_refuses_extension_flags_by_name() {
    let dir = temp_dir("scene-validate-ext-flags");
    let scene = write(&dir, "scene.json", PANEL_SCENE);
    let scene = scene.to_str().unwrap();
    // --profile/--ext/--ext-dir are global flags, but `scene
    // validate` only reads, parses, and preflights the scene and
    // never boots an extension host, so each would be silently
    // dropped: an invalid --profile was never validated, `--ext
    // banana` validated core-only, and a nonexistent --ext-dir was
    // never checked. Refuse each by name, mirroring aircraft list.
    // The refusal runs before the scene file is read, so a missing
    // scene still names the flag rather than the file.
    for (args, flags) in [
        (
            vec!["--profile", "banana", "scene", "validate", scene],
            vec!["--profile (banana)"],
        ),
        (
            vec!["scene", "validate", scene, "--ext", "banana"],
            vec!["--ext (banana)"],
        ),
        (
            vec!["--ext-dir", "no-such-ext-root", "scene", "validate", scene],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
                "scene",
                "validate",
                scene,
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
        (
            vec!["--ext", "banana", "scene", "validate", "ghost.json"],
            vec!["--ext (banana)"],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("scene validate"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain scene validate still validates the panel scene.
    let validated = assert_ok(
        &run(&dir, &["scene", "validate", scene]),
        "scene validate (control)",
    );
    assert_eq!(validated["valid"], true, "{validated}");
    assert_eq!(validated["case_name"], "cli_it_panel", "{validated}");
}

#[test]
fn study_run_refuses_extension_flags_by_name() {
    let dir = temp_dir("study-run-ext-flags");
    // Study run resolves base_scene inside the project directory
    // (the cwd), so stage the trainer study + its base scene in
    // the temp dir rather than pointing at the repo fixture.
    let scene_src = repo_path(&["cases", "complex_trainer_vlm", "scene.json"]);
    std::fs::copy(&scene_src, dir.join("scene.json")).expect("copy base scene");
    let study_src = repo_path(&["cases", "design_study_trainer", "study.json"]);
    let study_json = std::fs::read_to_string(&study_src)
        .expect("read trainer study")
        .replace("../complex_trainer_vlm/scene.json", "scene.json");
    let study_path = write(&dir, "study.json", &study_json);
    let study = study_path.to_str().unwrap();
    // --profile/--ext/--ext-dir are global flags, but `study run`
    // solves samples through run_design_study_file and never boots
    // an extension host, so each would be silently dropped: an
    // invalid --profile was never validated, `--ext banana` ran
    // core-only, and a nonexistent --ext-dir was never checked.
    // Refuse each by name, mirroring aircraft test. The refusal
    // runs before the study file is read, so a missing study still
    // names the flag rather than the file.
    for (args, flag) in [
        (
            vec!["--profile", "banana", "study", "run", study, "--quiet"],
            "--profile (banana)",
        ),
        (
            vec!["study", "run", study, "--quiet", "--ext", "banana"],
            "--ext (banana)",
        ),
        (
            vec![
                "--ext-dir",
                "no-such-ext-root",
                "study",
                "run",
                study,
                "--quiet",
            ],
            "--ext-dir (no-such-ext-root)",
        ),
        (
            vec!["--ext", "banana", "study", "run", "ghost.json"],
            "--ext (banana)",
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        assert!(
            err.contains(flag),
            "{args:?} stderr names {flag}: {err}"
        );
        assert!(
            err.contains("study run"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain study run still solves the trainer study.
    let out = assert_ok(
        &run(&dir, &["study", "run", study, "--quiet"]),
        "study run trainer (control)",
    );
    assert_eq!(out["study"], "trainer_wing_planform_study", "{out}");
    assert_eq!(out["failed"], 0, "{out}");
    assert!(
        out["solved"].as_u64().unwrap_or(0) > 0,
        "control solved no samples: {out}"
    );
}

#[test]
fn study_validate_refuses_extension_flags_by_name() {
    let dir = temp_dir("study-validate-ext-flags");
    // Study validate resolves base_scene inside the project
    // directory (the cwd), so stage the trainer study + its base
    // scene in the temp dir rather than pointing at the repo
    // fixture (same staging as study run).
    let scene_src = repo_path(&["cases", "complex_trainer_vlm", "scene.json"]);
    std::fs::copy(&scene_src, dir.join("scene.json")).expect("copy base scene");
    let study_src = repo_path(&["cases", "design_study_trainer", "study.json"]);
    let study_json = std::fs::read_to_string(&study_src)
        .expect("read trainer study")
        .replace("../complex_trainer_vlm/scene.json", "scene.json");
    let study_path = write(&dir, "study.json", &study_json);
    let study = study_path.to_str().unwrap();
    // --profile/--ext/--ext-dir are global flags, but
    // `study validate` only loads and validates the study and
    // never boots an extension host, so each would be silently
    // dropped: an invalid --profile was never validated,
    // `--ext banana` validated core-only, and a nonexistent
    // --ext-dir was never checked. Refuse each by name,
    // mirroring study run. The refusal runs before the study
    // file is read, so a missing study still names the flag
    // rather than the file.
    for (args, flags) in [
        (
            vec!["--profile", "banana", "study", "validate", study],
            vec!["--profile (banana)"],
        ),
        (
            vec!["study", "validate", study, "--ext", "banana"],
            vec!["--ext (banana)"],
        ),
        (
            vec!["--ext-dir", "no-such-ext-root", "study", "validate", study],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
                "study",
                "validate",
                study,
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
        (
            vec!["--ext", "banana", "study", "validate", "ghost.json"],
            vec!["--ext (banana)"],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in &flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("study validate"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain study validate still validates the trainer
    // study.
    let out = assert_ok(
        &run(&dir, &["study", "validate", study]),
        "study validate trainer (control)",
    );
    assert_eq!(out["valid"], true, "{out}");
}

#[test]
fn polar_refuses_extension_flags_by_name() {
    let dir = temp_dir("polar-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but `polar`
    // solves through the core panel solver and never boots an
    // extension host, so each would be silently dropped: an
    // invalid --profile was never validated, `--ext banana` ran
    // core-only, and a nonexistent --ext-dir was never checked.
    // Refuse each by name, mirroring study run. The refusal runs
    // before the airfoil is loaded, so a bogus airfoil still
    // names the flag rather than the airfoil.
    let polar_args = [
        "polar",
        "--airfoil",
        "0012",
        "--alpha-start",
        "0",
        "--alpha-end",
        "0",
        "--alpha-step",
        "1",
    ];
    for (args, flag) in [
        (
            vec!["--profile", "banana"]
                .into_iter()
                .chain(polar_args)
                .collect::<Vec<_>>(),
            "--profile (banana)",
        ),
        (
            polar_args
                .into_iter()
                .chain(["--ext", "banana"])
                .collect::<Vec<_>>(),
            "--ext (banana)",
        ),
        (
            vec!["--ext-dir", "no-such-ext-root"]
                .into_iter()
                .chain(polar_args)
                .collect::<Vec<_>>(),
            "--ext-dir (no-such-ext-root)",
        ),
        (
            vec![
                "--ext",
                "banana",
                "polar",
                "--airfoil",
                "no-such-airfoil-xyz",
                "--alpha-start",
                "0",
                "--alpha-end",
                "0",
                "--alpha-step",
                "1",
            ],
            "--ext (banana)",
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        assert!(
            err.contains(flag),
            "{args:?} stderr names {flag}: {err}"
        );
        assert!(
            err.contains("polar"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain polar still solves one point.
    let out = assert_ok(&run(&dir, &polar_args), "polar 0012 (control)");
    assert_eq!(out["points"].as_array().unwrap().len(), 1, "{out}");
}

#[test]
fn vlm_refuses_extension_flags_by_name() {
    let dir = temp_dir("vlm-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but `vlm`
    // solves through the core VLM solver and never boots an
    // extension host, so each would be silently dropped: an
    // invalid --profile was never validated, `--ext banana` ran
    // core-only, and a nonexistent --ext-dir was never checked.
    // Refuse each by name, mirroring polar. The refusal runs
    // before the AVL file is read, so a missing AVL file still
    // names the flag rather than the file.
    let vlm_args = ["vlm", "--alpha", "0"];
    for (args, flag) in [
        (
            vec!["--profile", "banana"]
                .into_iter()
                .chain(vlm_args)
                .collect::<Vec<_>>(),
            "--profile (banana)",
        ),
        (
            vlm_args
                .into_iter()
                .chain(["--ext", "banana"])
                .collect::<Vec<_>>(),
            "--ext (banana)",
        ),
        (
            vec!["--ext-dir", "no-such-ext-root"]
                .into_iter()
                .chain(vlm_args)
                .collect::<Vec<_>>(),
            "--ext-dir (no-such-ext-root)",
        ),
        (
            vec!["--ext", "banana", "vlm", "--avl", "no-such.avl"],
            "--ext (banana)",
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        assert!(
            err.contains(flag),
            "{args:?} stderr names {flag}: {err}"
        );
        assert!(
            err.contains("vlm"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain vlm still solves.
    let out = assert_ok(&run(&dir, &vlm_args), "vlm (control)");
    assert!(out["cl"].is_number(), "{out}");
}

#[test]
fn propwash_refuses_extension_flags_by_name() {
    let dir = temp_dir("propwash-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but `propwash`
    // solves through the core BEMT + VLM superposition and never
    // boots an extension host, so each would be silently dropped:
    // an invalid --profile was never validated, `--ext banana` ran
    // core-only, and a nonexistent --ext-dir was never checked.
    // Refuse each by name, mirroring vlm. The refusal runs before
    // the airspeed check, so an invalid airspeed still names the
    // flag rather than the airspeed.
    let propwash_args = ["propwash"];
    for (args, flag) in [
        (
            vec!["--profile", "banana"]
                .into_iter()
                .chain(propwash_args)
                .collect::<Vec<_>>(),
            "--profile (banana)",
        ),
        (
            propwash_args
                .into_iter()
                .chain(["--ext", "banana"])
                .collect::<Vec<_>>(),
            "--ext (banana)",
        ),
        (
            vec!["--ext-dir", "no-such-ext-root"]
                .into_iter()
                .chain(propwash_args)
                .collect::<Vec<_>>(),
            "--ext-dir (no-such-ext-root)",
        ),
        (
            vec!["--ext", "banana", "propwash", "--airspeed", "0"],
            "--ext (banana)",
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        assert!(
            err.contains("propwash"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain propwash still solves.
    let out = assert_ok(&run(&dir, &propwash_args), "propwash (control)");
    assert!(out["bemt"]["thrust_n"].is_number(), "{out}");
}

#[test]
fn prefs_refuses_extension_flags_by_name() {
    let dir = temp_dir("prefs-ext-flags");
    let home = dir.to_str().unwrap().to_string();
    // --profile/--ext/--ext-dir are global flags, but `prefs`
    // only reads/writes the persisted preferences file and never
    // boots an extension host, so each would be silently dropped:
    // an invalid --profile was never validated, `--ext banana`
    // ran core-only, and a nonexistent --ext-dir was never
    // checked. Refuse each by name, mirroring propwash. The
    // refusal runs before the prefs subcommand dispatch, so a
    // refused `prefs set` writes no preferences.json.
    for (args, flags) in [
        (
            vec!["--profile", "banana", "prefs", "show"],
            vec!["--profile (banana)"],
        ),
        (
            vec!["prefs", "show", "--ext", "banana"],
            vec!["--ext (banana)"],
        ),
        (
            vec!["--ext-dir", "no-such-ext-root", "prefs", "show"],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec!["--profile", "banana", "prefs", "show", "--ext", "banana"],
            vec!["--profile (banana)", "--ext (banana)"],
        ),
    ] {
        let out = run_env(&dir, &args, &[("HOME", &home)]);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("prefs"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // A refused `prefs set` must not write preferences.json.
    let out = run_env(
        &dir,
        &["--ext", "banana", "prefs", "set", "units", "imperial"],
        &[("HOME", &home)],
    );
    assert!(
        !out.status.success(),
        "refused prefs set should fail\nstdout:\n{}\nstderr:\n{}",
        stdout(&out),
        stderr(&out)
    );
    assert!(
        stderr(&out).contains("--ext (banana)"),
        "refused prefs set stderr names the flag: {}",
        stderr(&out)
    );
    assert!(
        stdout(&out).is_empty(),
        "refused prefs set stdout: {}",
        stdout(&out)
    );
    assert!(
        !dir.join(".config/blackbird/preferences.json").exists()
            && !dir.join(".blackbird/preferences.json").exists(),
        "refused prefs set must not write preferences.json under {dir:?}"
    );
    // Controls: plain prefs show/set still work under the temp HOME.
    let shown = assert_ok(
        &run_env(&dir, &["prefs", "show"], &[("HOME", &home)]),
        "prefs show (control)",
    );
    assert!(
        shown["path"].as_str().unwrap().contains("preferences.json"),
        "{shown}"
    );
    let set = assert_ok(
        &run_env(
            &dir,
            &["prefs", "set", "units", "imperial"],
            &[("HOME", &home)],
        ),
        "prefs set units (control)",
    );
    assert_eq!(set["units"], "imperial", "{set}");
}

#[test]
fn unsteady_refuses_extension_flags_by_name() {
    let dir = temp_dir("unsteady-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but `unsteady`
    // solves through the core pitch/gust/dynamic-stall model and
    // never boots an extension host, so each would be silently
    // dropped: an invalid --profile was never validated,
    // `--ext banana` ran core-only, and a nonexistent --ext-dir was
    // never checked. Refuse each by name, mirroring propwash. The
    // refusal runs before config/solver validation, so an invalid
    // reduced frequency still names the flag rather than the k.
    for (args, flag) in [
        (vec!["--profile", "banana", "unsteady"], "--profile (banana)"),
        (vec!["unsteady", "--ext", "banana"], "--ext (banana)"),
        (
            vec!["--ext-dir", "no-such-ext-root", "unsteady"],
            "--ext-dir (no-such-ext-root)",
        ),
        (
            vec!["--ext", "banana", "unsteady", "--k", "-0.1"],
            "--ext (banana)",
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        assert!(
            err.contains("unsteady"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(
            !err.contains("reduced_freq_k"),
            "{args:?} refusal precedes solver validation: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain unsteady still solves.
    let out = assert_ok(&run(&dir, &["unsteady"]), "unsteady (control)");
    assert!(out["peak_cl"].is_number(), "{out}");
}

#[test]
fn multiphysics_refuses_extension_flags_by_name() {
    let dir = temp_dir("multiphysics-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but no
    // `multiphysics` arm (cht/acoustics/emag/fsi) boots an extension
    // host, so each would be silently dropped: an invalid --profile
    // was never validated, `--ext banana` ran core-only, and a
    // nonexistent --ext-dir was never checked. Refuse each by name,
    // mirroring unsteady. The refusal runs before solver validation,
    // so a negative --t-base still names the flag rather than t_base_k.
    for (args, flag) in [
        (
            vec!["--profile", "banana", "multiphysics", "cht"],
            "--profile (banana)",
        ),
        (
            vec!["multiphysics", "cht", "--ext", "banana"],
            "--ext (banana)",
        ),
        (
            vec!["--ext-dir", "no-such-ext-root", "multiphysics", "emag"],
            "--ext-dir (no-such-ext-root)",
        ),
        (
            vec!["--ext", "banana", "multiphysics", "cht", "--t-base", "-5"],
            "--ext (banana)",
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        assert!(
            err.contains("multiphysics"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(
            !err.contains("t_base_k"),
            "{args:?} refusal precedes solver validation: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain multiphysics cht still solves.
    let out = assert_ok(
        &run(&dir, &["multiphysics", "cht"]),
        "multiphysics cht (control)",
    );
    assert!(out["t_interface_k"].is_number(), "{out}");
}

#[test]
fn opt_refuses_extension_flags_by_name() {
    let dir = temp_dir("opt-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but `opt doe-nsga2`
    // never boots an extension host, so each would be silently
    // dropped: an invalid --profile was never validated, `--ext
    // banana` ran core-only, and a nonexistent --ext-dir was never
    // checked. Refuse each by name, mirroring multiphysics. The
    // refusal runs before the resource caps, so an over-cap
    // --samples still names the flag rather than the sample budget.
    for (args, flag) in [
        (
            vec!["--profile", "banana", "opt", "doe-nsga2"],
            "--profile (banana)",
        ),
        (
            vec!["opt", "doe-nsga2", "--ext", "banana"],
            "--ext (banana)",
        ),
        (
            vec!["--ext-dir", "no-such-ext-root", "opt", "doe-nsga2"],
            "--ext-dir (no-such-ext-root)",
        ),
        (
            vec![
                "--ext",
                "banana",
                "opt",
                "doe-nsga2",
                "--samples",
                "100000000",
            ],
            "--ext (banana)",
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        assert!(err.contains("opt"), "{args:?} stderr names the command: {err}");
        assert!(
            !err.contains("--samples"),
            "{args:?} refusal precedes the resource caps: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain opt doe-nsga2 still runs.
    let out = assert_ok(
        &run(
            &dir,
            &["opt", "doe-nsga2", "--samples", "8", "--generations", "3"],
        ),
        "opt doe-nsga2 (control)",
    );
    assert_eq!(out["lhs_samples"], 8, "{out}");
}

#[test]
fn cluster_refuses_extension_flags_by_name() {
    let dir = temp_dir("cluster-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but `cluster
    // inventory|partition` never boots an extension host, so each
    // would be silently dropped: an invalid --profile was never
    // validated, `--ext banana` ran core-only, and a nonexistent
    // --ext-dir was never checked. Refuse each by name, mirroring
    // opt. The refusal runs before the partition caps, so --ranks 0
    // still names the flag rather than the rank budget.
    for (args, flag) in [
        (
            vec!["--profile", "banana", "cluster", "inventory"],
            "--profile (banana)",
        ),
        (
            vec!["cluster", "partition", "--ext", "banana"],
            "--ext (banana)",
        ),
        (
            vec!["--ext-dir", "no-such-ext-root", "cluster", "inventory"],
            "--ext-dir (no-such-ext-root)",
        ),
        (
            vec!["--ext", "banana", "cluster", "partition", "--ranks", "0"],
            "--ext (banana)",
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        assert!(
            err.contains("cluster"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(
            !err.contains("--ranks"),
            "{args:?} refusal precedes the partition caps: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain cluster partition still runs.
    let slabs = assert_ok(
        &run(
            &dir,
            &[
                "cluster",
                "partition",
                "--nx",
                "10",
                "--ny",
                "4",
                "--nz",
                "4",
                "--ranks",
                "3",
            ],
        ),
        "cluster partition (control)",
    );
    let slabs = slabs.as_array().unwrap();
    assert_eq!(slabs.len(), 3, "{slabs:?}");
    assert_eq!(slabs[2]["x_end"], 10);
}

#[test]
fn flight_refuses_extension_flags_by_name() {
    let dir = temp_dir("flight-ext-flags");
    let params = repo_path(&["examples", "flight", "transport_trim.json"]);
    let params_arg = params.to_str().expect("utf-8 path");
    // --profile/--ext/--ext-dir are global flags, but `flight
    // trim|simulate|linearise` never boots an extension host, so each
    // would be silently dropped: an invalid --profile was never
    // validated, `--ext banana` ran core-only, and a nonexistent
    // --ext-dir was never checked. Refuse each by name, mirroring
    // cluster. The refusal runs before the params file is loaded, so
    // a missing --params file still names the flag, not the file.
    for (args, flag) in [
        (
            vec![
                "--profile",
                "banana",
                "flight",
                "trim",
                "--params",
                params_arg,
            ],
            "--profile (banana)",
        ),
        (
            vec![
                "flight", "simulate", "--params", params_arg, "--ext", "banana",
            ],
            "--ext (banana)",
        ),
        (
            vec![
                "--ext-dir",
                "no-such-ext-root",
                "flight",
                "linearise",
                "--params",
                params_arg,
            ],
            "--ext-dir (no-such-ext-root)",
        ),
        (
            vec![
                "--ext",
                "banana",
                "flight",
                "trim",
                "--params",
                "no_such_file.json",
            ],
            "--ext (banana)",
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        assert!(
            err.contains("flight"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(
            !err.contains("no_such_file.json"),
            "{args:?} refusal precedes loading params: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain flight trim still runs.
    let out = assert_ok(
        &run(&dir, &["flight", "trim", "--params", params_arg]),
        "flight trim (control)",
    );
    assert_eq!(out["command"], "flight trim");
}

#[test]
fn cfd_refuses_extension_flags_by_name() {
    let dir = temp_dir("cfd-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but `cfd
    // rans-unstructured|lbm-external|vlm-viscous|compressible-1d`
    // never boots an extension host, so each would be silently
    // dropped: an invalid --profile was never validated, `--ext
    // banana` ran core-only, and a nonexistent --ext-dir was never
    // checked. Refuse each by name, mirroring flight. The refusal
    // runs before any solver (or mesh file) is touched, so a
    // missing --msh file still names the flag, not the file.
    for (args, flag) in [
        (
            vec!["--profile", "banana", "cfd", "vlm-viscous"],
            "--profile (banana)",
        ),
        (
            vec!["cfd", "compressible-1d", "--ext", "banana"],
            "--ext (banana)",
        ),
        (
            vec!["--ext-dir", "no-such-ext-root", "cfd", "rans-unstructured"],
            "--ext-dir (no-such-ext-root)",
        ),
        (
            vec![
                "--ext",
                "banana",
                "cfd",
                "rans-unstructured",
                "--msh",
                "no_such_file.msh",
            ],
            "--ext (banana)",
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        assert!(
            err.contains("cfd"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(
            !err.contains("no_such_file.msh"),
            "{args:?} refusal precedes loading the mesh: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain cfd vlm-viscous still runs.
    let out = assert_ok(
        &run(&dir, &["cfd", "vlm-viscous"]),
        "cfd vlm-viscous (control)",
    );
    assert!(out["inviscid"]["cl"].is_number(), "control output: {out}");
}

#[test]
fn vlm_params_consumes_cad_wing_planform_and_refuses_invalid() {
    // F9: `vlm --params` reads the same WingParams JSON as
    // `cad build wing --params`, derives the planform/twist stations and
    // labels the approximation honestly.
    let dir = temp_dir("vlm-cad-params");
    let twisted = write(
        &dir,
        "wing_twisted.json",
        r#"{"span_m":10.0,"root_chord_m":1.5,"tip_chord_m":0.8,
            "thickness_ratio":0.12,"span_stations":9,"chord_points":24,
            "sweep_deg":15.0,"dihedral_deg":3.0,
            "root_incidence_deg":0.0,"tip_incidence_deg":-4.0}"#,
    );
    let out = assert_ok(
        &run(
            &dir,
            &["vlm", "--params", twisted.to_str().unwrap(), "--alpha", "5"],
        ),
        "vlm --params twisted wing",
    );
    assert_eq!(out["geometry_source"], "cad_wing_params_planform", "{out}");
    let res = &out["vlm"];
    let cl = res["cl"].as_f64().unwrap();
    let cdi = res["cdi"].as_f64().unwrap();
    assert!(cl.is_finite() && cl > 0.0, "twisted wing Cl {cl}");
    assert!(cdi.is_finite() && cdi > 0.0, "twisted wing CDi {cdi}");
    let stations = out["planform"]["stations"].as_array().unwrap();
    assert_eq!(stations.len(), 3, "{out}");
    assert!(
        out["approximation_note"]
            .as_str()
            .unwrap()
            .contains("camber")
            && out["approximation_note"].as_str().unwrap().contains("S2/S3/S4"),
        "honest labels missing: {}",
        out["approximation_note"]
    );

    // Washout lowers CL at the same alpha against the same planform flat.
    let flat = write(
        &dir,
        "wing_flat.json",
        r#"{"span_m":10.0,"root_chord_m":1.5,"tip_chord_m":0.8,
            "thickness_ratio":0.12,"span_stations":9,"chord_points":24,
            "sweep_deg":15.0,"dihedral_deg":3.0,
            "root_incidence_deg":0.0,"tip_incidence_deg":0.0}"#,
    );
    let flat_out = assert_ok(
        &run(
            &dir,
            &["vlm", "--params", flat.to_str().unwrap(), "--alpha", "5"],
        ),
        "vlm --params flat wing",
    );
    let flat_cl = flat_out["vlm"]["cl"].as_f64().unwrap();
    assert!(
        cl < flat_cl,
        "washout must lower CL: twisted {cl} vs flat {flat_cl}"
    );

    // Invalid wing params refuse by field name (not silently solved).
    let bad_taper = write(
        &dir,
        "bad_taper.json",
        r#"{"span_m":10.0,"root_chord_m":1.0,"tip_chord_m":1.5,
            "thickness_ratio":0.12,"span_stations":9,"chord_points":24}"#,
    );
    let err = assert_fails(
        &run(&dir, &["vlm", "--params", bad_taper.to_str().unwrap()]),
        "vlm --params tip > root",
    );
    assert!(err.contains("tip_chord_m"), "stderr: {err}");

    let typo = write(
        &dir,
        "typo.json",
        r#"{"span_m":10.0,"span_mm":10000.0,"root_chord_m":1.5,"tip_chord_m":1.0,
            "thickness_ratio":0.12,"span_stations":9,"chord_points":24}"#,
    );
    let err = assert_fails(
        &run(&dir, &["vlm", "--params", typo.to_str().unwrap()]),
        "vlm --params unknown field",
    );
    assert!(err.contains("span_mm"), "stderr: {err}");

    // New surface conflicts with the old geometry flags (usage error).
    let avl = repo_path(&["cases", "avl_rect_wing", "rect_wing.avl"]);
    let out = run(
        &dir,
        &[
            "vlm",
            "--params",
            flat.to_str().unwrap(),
            "--avl",
            avl.to_str().unwrap(),
        ],
    );
    assert_eq!(out.status.code(), Some(2), "stderr: {}", stderr(&out));
}

#[test]
fn script_fmt_formats_or_refuses_without_rewriting_bad_scripts() {
    let dir = temp_dir("script-fmt");
    let script = write(&dir, "fmt.rn", "pub fn main() {    7 }\n");
    let script_arg = script.to_str().unwrap().to_string();

    let err = assert_fails(
        &run(&dir, &["script", "fmt", &script_arg, "--check"]),
        "script fmt --check unformatted",
    );
    assert!(err.contains("fmt.rn") && err.contains("not formatted"), "stderr: {err}");

    let done = assert_ok(&run(&dir, &["script", "fmt", &script_arg]), "script fmt");
    assert_eq!(done["formatted"], true, "{done}");
    assert_eq!(std::fs::read_to_string(&script).unwrap(), "pub fn main() {\n    7\n}\n");
    assert_ok(&run(&dir, &["script", "fmt", &script_arg, "--check"]), "script fmt --check after");

    // An unparseable script is refused and left byte-identical: the
    // formatter used to rewrite it into a different valid script and
    // report success.
    let bad = write(&dir, "bad.rn", "pub fn main( { 7 }\n");
    let err = assert_fails(
        &run(&dir, &["script", "fmt", bad.to_str().unwrap()]),
        "script fmt unparseable",
    );
    assert!(err.contains("bad.rn") && err.contains("does not parse"), "stderr: {err}");
    assert_eq!(std::fs::read_to_string(&bad).unwrap(), "pub fn main( { 7 }\n");

    let err = assert_fails(&run(&dir, &["script", "fmt", "ghost.rn"]), "script fmt missing");
    assert!(err.contains("ghost.rn"), "stderr: {err}");
}

#[test]
fn script_refuses_extension_flags_by_name() {
    let dir = temp_dir("script-ext-flags");
    let good = write(&dir, "good.rn", "pub fn main() { 7 }\n");
    let good_arg = good.to_str().unwrap().to_string();
    // --profile/--ext/--ext-dir are global flags, but `script`
    // check/fmt only admit/format the Rune source and never boot
    // an extension host, so each would be silently dropped: an
    // invalid --profile was never validated, `--ext banana` ran
    // core-only, and a nonexistent --ext-dir was never checked.
    // Refuse each by name, mirroring prefs/vcs, before the
    // subcommand dispatch so a refused `script fmt` rewrites
    // nothing.
    for (args, flags) in [
        (
            vec!["--profile", "banana", "script", "check", &good_arg],
            vec!["--profile (banana)"],
        ),
        (
            vec!["script", "check", &good_arg, "--ext", "banana"],
            vec!["--ext (banana)"],
        ),
        (
            vec![
                "--ext-dir",
                "no-such-ext-root",
                "script",
                "check",
                &good_arg,
            ],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "script",
                "check",
                &good_arg,
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("script"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // A refused `script fmt` must leave the file byte-identical.
    let unformatted = "pub fn main() {    7 }\n";
    let fmt_file = write(&dir, "fmt.rn", unformatted);
    let fmt_arg = fmt_file.to_str().unwrap().to_string();
    let out = run(&dir, &["--ext", "banana", "script", "fmt", &fmt_arg]);
    assert!(
        !out.status.success(),
        "refused script fmt should fail\nstdout:\n{}\nstderr:\n{}",
        stdout(&out),
        stderr(&out)
    );
    assert!(
        stderr(&out).contains("--ext (banana)"),
        "refused script fmt stderr names the flag: {}",
        stderr(&out)
    );
    assert!(
        stdout(&out).is_empty(),
        "refused script fmt stdout: {}",
        stdout(&out)
    );
    assert_eq!(std::fs::read_to_string(&fmt_file).unwrap(), unformatted);
    // Controls: plain check admits the script and plain fmt
    // formats it.
    let checked = assert_ok(
        &run(&dir, &["script", "check", &good_arg]),
        "script check good",
    );
    assert_eq!(checked["valid"], true, "{checked}");
    let done = assert_ok(&run(&dir, &["script", "fmt", &fmt_arg]), "script fmt");
    assert_eq!(done["formatted"], true, "{done}");
    assert_eq!(
        std::fs::read_to_string(&fmt_file).unwrap(),
        "pub fn main() {\n    7\n}\n"
    );
}

#[test]
fn gpu_info_tier_and_weather_refusals_are_named_and_offline() {
    let dir = temp_dir("gpu-tier-weather");

    // Tier: banner on stderr, one JSON document on stdout, whichever
    // adapter this machine has (llvmpipe software fallback on the VM).
    let out = run(&dir, &["tier"]);
    let tier = assert_ok(&out, "tier");
    assert!(
        ["discrete_gpu", "integrated_gpu", "cpu_fallback", "software_fallback"]
            .contains(&tier["tier"].as_str().unwrap()),
        "{tier}"
    );
    assert!(stderr(&out).contains("Tier:"), "banner on stderr: {}", stderr(&out));
    assert!(!tier["demo_eligible_solvers"].as_array().unwrap().is_empty(), "{tier}");

    let info = assert_ok(&run(&dir, &["gpu-info"]), "gpu-info");
    assert_eq!(info["vram_governor"]["status"], "not_requested", "{info}");
    // Oversize lattice: the governor refusal is reported in the JSON
    // and exits 6 (budget); --demonstrate-refusal keeps exit 0.
    let over_out = run(&dir, &["gpu-info", "--check-dims", "512,512,512"]);
    assert_eq!(over_out.status.code(), Some(6), "stderr: {}", stderr(&over_out));
    let over = stdout_json(&over_out);
    let demo = assert_ok(
        &run(
            &dir,
            &["gpu-info", "--check-dims", "512,512,512", "--demonstrate-refusal"],
        ),
        "gpu-info oversize demonstrated",
    );
    assert_eq!(demo["vram_governor"]["status"], "refused", "{demo}");
    assert_eq!(over["vram_governor"]["status"], "refused", "{over}");
    assert!(over["vram_governor"]["reason"].as_str().unwrap().contains("budget"), "{over}");
    let small = assert_ok(
        &run(&dir, &["gpu-info", "--check-dims", "16,16,16"]),
        "gpu-info small",
    );
    assert_eq!(small["vram_governor"]["status"], "accepted", "{small}");
    let zero = assert_ok(
        &run(
            &dir,
            &[
                "gpu-info",
                "--check-dims",
                "0,0,0",
                "--bytes-per-cell",
                "0",
                "--demonstrate-refusal",
            ],
        ),
        "gpu-info zero dims",
    );
    assert_eq!(zero["vram_governor"]["status"], "refused", "{zero}");
    let err = assert_fails(
        &run(&dir, &["gpu-info", "--check-dims", "512,512"]),
        "gpu-info bad dims",
    );
    assert!(err.contains("--check-dims"), "stderr: {err}");

    // Weather: out-of-range coordinates are refused before any network
    // call, with the values named. The live fetch leg is not exercised
    // in tests (network dependence); frozen-file loading is covered by
    // blackbird-data unit tests.
    let err = assert_fails(
        &run(&dir, &["weather", "--lat", "91", "--lon", "0"]),
        "weather bad latitude",
    );
    assert!(err.contains("--lat") && err.contains("91"), "stderr: {err}");
    let err = assert_fails(
        &run(&dir, &["weather", "--lat", "-33.9", "--lon", "-181"]),
        "weather bad longitude (negative values reach validation)",
    );
    assert!(err.contains("--lon") && err.contains("-181"), "stderr: {err}");
    let out = run(&dir, &["weather", "--lon", "0"]);
    assert_eq!(out.status.code(), Some(2), "stderr: {}", stderr(&out));
    assert!(stderr(&out).contains("--lat"), "stderr: {}", stderr(&out));
}

#[test]
fn tier_refuses_extension_flags_by_name() {
    let dir = temp_dir("tier-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but `tier` only
    // probes the hardware tier and never boots an extension host,
    // so each would be silently dropped: an invalid --profile was
    // never validated, `--ext banana` probed core-only, and a
    // nonexistent --ext-dir was never checked. Refuse each by
    // name, mirroring script/prefs/vcs, before the GPU probe so a
    // refused `tier` prints no Tier: banner.
    for (args, flags) in [
        (
            vec!["--profile", "banana", "tier"],
            vec!["--profile (banana)"],
        ),
        (vec!["tier", "--ext", "banana"], vec!["--ext (banana)"]),
        (
            vec!["--ext-dir", "no-such-ext-root", "tier"],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "tier",
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("tier"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(
            !err.contains("Tier:"),
            "{args:?} refused tier must not probe/print the banner: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain tier still probes and reports a known tier.
    let tier = assert_ok(&run(&dir, &["tier"]), "tier");
    assert!(
        [
            "discrete_gpu",
            "integrated_gpu",
            "cpu_fallback",
            "software_fallback"
        ]
        .contains(&tier["tier"].as_str().unwrap()),
        "{tier}"
    );
}

#[test]
fn reference_refuses_extension_flags_by_name() {
    let dir = temp_dir("reference-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but `reference`
    // only reads the reference-library manifest and never boots
    // an extension host, so each would be silently dropped: an
    // invalid --profile was never validated, `--ext banana`
    // listed core-only, and a nonexistent --ext-dir was never
    // checked. Refuse each by name, mirroring tier/script/prefs,
    // before the manifest read: run in a temp dir with no
    // manifest, so a refusal that named manifest.json would
    // prove the flag check ran too late.
    for (args, flags) in [
        (
            vec!["--profile", "banana", "reference", "list"],
            vec!["--profile (banana)"],
        ),
        (
            vec!["reference", "list", "--ext", "banana"],
            vec!["--ext (banana)"],
        ),
        (
            vec!["--ext-dir", "no-such-ext-root", "reference", "list"],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "reference",
                "list",
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("reference"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(
            !err.contains("manifest.json"),
            "{args:?} refusal must precede the manifest read: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain reference list from the repo root still works.
    let repo = repo_path(&[]);
    let manifest = assert_ok(&run(&repo, &["reference", "list"]), "reference list");
    assert!(
        manifest.to_string().contains("entries") || manifest.is_array(),
        "{manifest}"
    );
}

#[test]
fn materials_refuses_extension_flags_by_name() {
    let dir = temp_dir("materials-ext-flags");
    let materials = repo_path(&["materials"]);
    let materials_arg = materials.to_str().unwrap().to_string();
    // --profile/--ext/--ext-dir are global flags, but `materials`
    // only reads the materials directory and never boots an
    // extension host, so each would be silently dropped: an
    // invalid --profile was never validated, `--ext banana`
    // listed core-only, and a nonexistent --ext-dir was never
    // checked. Refuse each by name, mirroring reference, before
    // the materials-dir read: the precedence case points --dir
    // at a nonexistent directory, so a refusal naming that
    // directory would prove the flag check ran too late.
    for (args, flags) in [
        (
            vec![
                "--profile",
                "banana",
                "materials",
                "list",
                "--dir",
                &materials_arg,
            ],
            vec!["--profile (banana)"],
        ),
        (
            vec![
                "materials",
                "show",
                "al_7075_t6",
                "--dir",
                &materials_arg,
                "--ext",
                "banana",
            ],
            vec!["--ext (banana)"],
        ),
        (
            vec![
                "materials",
                "curve",
                "al_7075_t6",
                "--dir",
                &materials_arg,
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "materials",
                "list",
                "--dir",
                &materials_arg,
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
        (
            vec![
                "--profile",
                "banana",
                "materials",
                "list",
                "--dir",
                "no-such-materials-dir",
            ],
            vec!["--profile (banana)"],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("materials"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(
            !err.contains("no-such-materials-dir"),
            "{args:?} refusal must precede the materials-dir read: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain materials list against the repo materials
    // directory still succeeds with a non-empty JSON array.
    let list = assert_ok(
        &run(&dir, &["materials", "list", "--dir", &materials_arg]),
        "materials list",
    );
    let records = list.as_array().unwrap();
    assert!(!records.is_empty(), "{list}");
}

#[test]
fn project_refuses_extension_flags_by_name() {
    let dir = temp_dir("project-ext-flags");
    let scene = write(&dir, "scene.json", PANEL_SCENE);
    let scene_arg = scene.to_str().unwrap().to_string();
    let valid = dir.join("valid.blackbird.json");
    let valid_arg = valid.to_str().unwrap().to_string();
    // A valid project for the load cases, made without any
    // extension flag.
    assert_ok(
        &run(
            &dir,
            &["project", "save", &valid_arg, "--scene", &scene_arg],
        ),
        "project save (setup)",
    );
    assert!(valid.exists(), "setup project save must write the file");
    // --profile/--ext/--ext-dir are global flags, but `project`
    // save/load only read/write the project file and never boot
    // an extension host, so each would be silently dropped: an
    // invalid --profile was never validated, `--ext banana`
    // saved/loaded core-only, and a nonexistent --ext-dir was
    // never checked. Refuse each by name, mirroring materials,
    // before the scene read / project write / project read: the
    // refused save must create no output file, and the
    // precedence case loads a nonexistent project, so a refusal
    // naming that file would prove the flag check ran too late.
    let refused_out = dir.join("refused.blackbird.json");
    let refused_arg = refused_out.to_str().unwrap().to_string();
    for (args, flags) in [
        (
            vec![
                "--profile",
                "banana",
                "project",
                "save",
                &refused_arg,
                "--scene",
                &scene_arg,
            ],
            vec!["--profile (banana)"],
        ),
        (
            vec!["project", "load", &valid_arg, "--ext", "banana"],
            vec!["--ext (banana)"],
        ),
        (
            vec![
                "project",
                "load",
                &valid_arg,
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "project",
                "load",
                &valid_arg,
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
        (
            vec![
                "--profile",
                "banana",
                "project",
                "load",
                "no-such-project.blackbird.json",
            ],
            vec!["--profile (banana)"],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("project"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(
            !err.contains("no-such-project.blackbird.json"),
            "{args:?} refusal must precede the project read: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    assert!(
        !refused_out.exists(),
        "refused project save must not create the output file"
    );
    // Control: plain save + load round-trip still succeeds.
    let round_trip = dir.join("round-trip.blackbird.json");
    let round_trip_arg = round_trip.to_str().unwrap().to_string();
    assert_ok(
        &run(
            &dir,
            &["project", "save", &round_trip_arg, "--scene", &scene_arg],
        ),
        "project save (control)",
    );
    assert!(round_trip.exists(), "control project save must write");
    let loaded = assert_ok(
        &run(&dir, &["project", "load", &round_trip_arg]),
        "project load (control)",
    );
    assert!(
        loaded.to_string().contains("cli_it_panel"),
        "control load names the scene case: {loaded}"
    );
}

#[test]
fn document_refuses_extension_flags_by_name() {
    let dir = temp_dir("document-ext-flags");
    let doc = write(&dir, "doc.bbdoc.json", DOC_WITH_RECORD);
    let doc_arg = doc.to_str().unwrap().to_string();
    // --profile/--ext/--ext-dir are global flags, but `document`
    // validate/preflight/freshness/results only read the document
    // and never boot an extension host, so each would be silently
    // dropped: an invalid --profile was never validated,
    // `--ext banana` ran core-only, and a nonexistent --ext-dir
    // was never checked. Refuse each by name, mirroring project,
    // before the document read: the precedence case validates a
    // nonexistent document, so a refusal naming that file would
    // prove the flag check ran too late.
    for (args, flags) in [
        (
            vec!["--profile", "banana", "document", "validate", &doc_arg],
            vec!["--profile (banana)"],
        ),
        (
            vec!["document", "preflight", &doc_arg, "--ext", "banana"],
            vec!["--ext (banana)"],
        ),
        (
            vec![
                "document",
                "freshness",
                &doc_arg,
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "document",
                "results",
                &doc_arg,
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
        (
            vec![
                "--profile",
                "banana",
                "document",
                "validate",
                "no-such.bbdoc.json",
            ],
            vec!["--profile (banana)"],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("document"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(
            !err.contains("no-such.bbdoc.json"),
            "{args:?} refusal must precede the document read: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain document validate still succeeds.
    let v = assert_ok(
        &run(&dir, &["document", "validate", &doc_arg]),
        "document validate (control)",
    );
    assert_eq!(v["data"]["valid"], true, "{v}");
}

#[test]
fn results_refuses_extension_flags_by_name() {
    let dir = temp_dir("results-ext-flags");
    let receipt = write(
        &dir,
        "receipt.json",
        r#"{"run_id":"r2","solver":"panel2d","solver_version":"0.1.0","status":"completed","results_hash":"def","headline_coefficients":{"cl":0.5}}"#,
    );
    let receipt_arg = receipt.to_str().unwrap().to_string();
    // --profile/--ext/--ext-dir are global flags, but `results
    // summary` only reads the results file and never boots an
    // extension host, so each would be silently dropped: an
    // invalid --profile was never validated, `--ext banana` ran
    // core-only, and a nonexistent --ext-dir was never checked.
    // Refuse each by name, mirroring document, before the file
    // read: the precedence case summarises a nonexistent file,
    // so a refusal naming that file would prove the flag check
    // ran too late.
    for (args, flags) in [
        (
            vec!["--profile", "banana", "results", "summary", &receipt_arg],
            vec!["--profile (banana)"],
        ),
        (
            vec!["results", "summary", &receipt_arg, "--ext", "banana"],
            vec!["--ext (banana)"],
        ),
        (
            vec![
                "results",
                "summary",
                &receipt_arg,
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "results",
                "summary",
                &receipt_arg,
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
        (
            vec![
                "--profile",
                "banana",
                "results",
                "summary",
                "no-such-results.json",
            ],
            vec!["--profile (banana)"],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("results"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(
            !err.contains("no-such-results.json"),
            "{args:?} refusal must precede the file read: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: plain results summary still succeeds.
    let v = assert_ok(
        &run(&dir, &["results", "summary", &receipt_arg]),
        "results summary (control)",
    );
    assert_eq!(v["data"]["run_id"], "r2", "{v}");
}

#[test]
fn remote_refuses_extension_flags_by_name() {
    let dir = temp_dir("remote-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but `remote`
    // health/jobs/cancel/bundle/submit/result/colab-notebook
    // never boot a local extension host, so each would be
    // silently dropped: an invalid --profile was never
    // validated, `--ext banana` bundled core-only, and a
    // nonexistent --ext-dir was never checked. Refuse each by
    // name, mirroring results, before the subcommand dispatch:
    // the precedence cases bundle a nonexistent scene, so a
    // refusal naming that file would prove the flag check ran
    // too late, and a refused bundle must write no output.
    for (args, flags) in [
        (
            vec![
                "--profile",
                "banana",
                "remote",
                "bundle",
                "no-such-scene.json",
                "--out",
                "bundle.json",
            ],
            vec!["--profile (banana)"],
        ),
        (
            vec![
                "remote",
                "bundle",
                "no-such-scene.json",
                "--out",
                "bundle.json",
                "--ext",
                "banana",
            ],
            vec!["--ext (banana)"],
        ),
        (
            vec![
                "remote",
                "bundle",
                "no-such-scene.json",
                "--out",
                "bundle.json",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "remote",
                "bundle",
                "no-such-scene.json",
                "--out",
                "bundle.json",
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("remote"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(
            !err.contains("no-such-scene.json"),
            "{args:?} refusal must precede the scene read: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
        assert!(
            !dir.join("bundle.json").exists(),
            "{args:?} refused bundle must write no output"
        );
    }
    // Control: plain remote bundle still reaches the scene read.
    let out = run(
        &dir,
        &[
            "remote",
            "bundle",
            "no-such-scene.json",
            "--out",
            "bundle.json",
        ],
    );
    assert!(!out.status.success(), "control should fail on the file");
    let err = stderr(&out);
    assert!(
        err.contains("no-such-scene.json"),
        "control reaches the scene read: {err}"
    );
}

#[test]
fn mesh_refuses_extension_flags_by_name() {
    let dir = temp_dir("mesh-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but `mesh`
    // generate/info/validate/quality/study-summary never boot an
    // extension host, so each would be silently dropped: an
    // invalid --profile was never validated, `--ext banana`
    // generated core-only, and a nonexistent --ext-dir was never
    // checked. Refuse each by name, mirroring remote, before the
    // subcommand dispatch: the precedence cases generate from a
    // nonexistent scene, so a refusal naming that file would
    // prove the flag check ran too late, and a refused generate
    // must create no output directory.
    for (args, flags) in [
        (
            vec![
                "--profile",
                "banana",
                "mesh",
                "generate",
                "--scene",
                "no-such-scene.json",
                "--out",
                "out",
            ],
            vec!["--profile (banana)"],
        ),
        (
            vec![
                "mesh",
                "generate",
                "--scene",
                "no-such-scene.json",
                "--out",
                "out",
                "--ext",
                "banana",
            ],
            vec!["--ext (banana)"],
        ),
        (
            vec![
                "mesh",
                "generate",
                "--scene",
                "no-such-scene.json",
                "--out",
                "out",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "mesh",
                "generate",
                "--scene",
                "no-such-scene.json",
                "--out",
                "out",
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("mesh"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(
            !err.contains("no-such-scene.json"),
            "{args:?} refusal must precede the scene read: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
        assert!(
            !dir.join("out").exists(),
            "{args:?} refused generate must create no output"
        );
    }
    // Control: plain mesh generate still reaches the scene read.
    let out = run(
        &dir,
        &[
            "mesh",
            "generate",
            "--scene",
            "no-such-scene.json",
            "--out",
            "out",
        ],
    );
    assert!(!out.status.success(), "control should fail on the file");
    let err = stderr(&out);
    assert!(
        err.contains("no-such-scene.json"),
        "control reaches the scene read: {err}"
    );
}

#[test]
fn selection_refuses_extension_flags_by_name() {
    let dir = temp_dir("selection-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but `selection`
    // list/add/remove never boot an extension host, so each would
    // be silently dropped: an invalid --profile was never
    // validated, `--ext banana` listed/added/removed core-only,
    // and a nonexistent --ext-dir was never checked. Refuse each
    // by name, mirroring mesh, before the subcommand dispatch:
    // the precedence cases list a nonexistent scene, so a refusal
    // naming that file would prove the flag check ran too late.
    for (args, flags) in [
        (
            vec![
                "--profile",
                "banana",
                "selection",
                "list",
                "no-such-scene.json",
            ],
            vec!["--profile (banana)"],
        ),
        (
            vec!["selection", "list", "no-such-scene.json", "--ext", "banana"],
            vec!["--ext (banana)"],
        ),
        (
            vec![
                "selection",
                "list",
                "no-such-scene.json",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "selection",
                "list",
                "no-such-scene.json",
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("selection"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(
            !err.contains("no-such-scene.json"),
            "{args:?} refusal must precede the scene read: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Mutation case: a refused `selection add` on a real scene
    // must leave the scene bytes unchanged.
    let scene = write(
        &dir,
        "scene.json",
        r#"{"schema_version":"0.1.0","case_name":"cli_it_sel_ext_flags",
            "operating_point":{"angle_of_attack_deg":5.0,"reynolds_number":1000000.0},
            "solver":{"kind":"vlm"},
            "aircraft":{"name":"trainer","components":[
              {"name":"main_wing","kind":"wing",
               "params":{"kind":"wing","span_m":10.0,"root_chord_m":1.5,
                         "tip_chord_m":1.0,"thickness_ratio":0.12,
                         "span_stations":9,"chord_points":24}}]}}"#,
    );
    let scene_arg = scene.to_str().unwrap().to_string();
    let before = std::fs::read(&scene).expect("read scene fixture");
    let out = run(
        &dir,
        &[
            "--ext",
            "banana",
            "selection",
            "add",
            &scene_arg,
            "--name",
            "wing_sel",
            "--target-component",
            "main_wing",
        ],
    );
    assert!(
        !out.status.success(),
        "refused selection add should fail\nstdout:\n{}\nstderr:\n{}",
        stdout(&out),
        stderr(&out)
    );
    let err = stderr(&out);
    assert!(err.contains("--ext (banana)"), "stderr names --ext: {err}");
    assert!(err.contains("selection"), "stderr names selection: {err}");
    assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));
    let after = std::fs::read(&scene).expect("re-read scene fixture");
    assert_eq!(
        before, after,
        "refused selection add must not rewrite the scene"
    );
    // Control: plain selection list still reaches the scene read.
    let out = run(&dir, &["selection", "list", "no-such-scene.json"]);
    assert!(!out.status.success(), "control should fail on the file");
    let err = stderr(&out);
    assert!(
        err.contains("no-such-scene.json"),
        "control reaches the scene read: {err}"
    );
}

#[test]
fn lbm_bench_and_cheap_proof_reports_tell_the_truth() {
    let dir = temp_dir("lbm-surfaces");

    // Tiny bench: measured MLUPS on whatever adapter exists (llvmpipe
    // here), or a named no-adapter refusal — never a fabricated number.
    let out = run(&dir, &["lbm-bench", "--dim", "16", "--steps", "2"]);
    if out.status.success() {
        let bench = stdout_json(&out);
        assert_eq!(bench["nx"], 16, "{bench}");
        assert_eq!(bench["steps"], 2, "{bench}");
        assert!(bench["mlups"].as_f64().unwrap() > 0.0, "{bench}");
    } else {
        let err = stderr(&out);
        assert!(err.to_lowercase().contains("adapter"), "stderr: {err}");
    }
    let err = assert_fails(
        &run(&dir, &["lbm-bench", "--collision", "banana"]),
        "lbm-bench bad collision",
    );
    assert!(err.contains("banana") && err.contains("srt or trt"), "stderr: {err}");
    // Zero steps used to report mlups 0 as a success.
    let err = assert_fails(
        &run(&dir, &["lbm-bench", "--dim", "16", "--steps", "0"]),
        "lbm-bench zero steps",
    );
    assert!(err.contains("--steps"), "stderr: {err}");
    assert_fails(&run(&dir, &["lbm-bench", "--dim", "0"]), "lbm-bench zero dim");

    // Job 6 is governor arithmetic (no kernel): 512^3 refuses at both
    // storage modes on any budget this project targets.
    let job6 = assert_ok(&run(&dir, &["lbm-job6"]), "lbm-job6");
    assert_eq!(job6["refusals"]["fp16_512cubed"]["refused"], true, "{job6}");
    assert_eq!(job6["refusals"]["fp32_512cubed"]["refused"], true, "{job6}");

    // Job 9 slab exchange matches serial exactly; truth sweep labels
    // which rows were measured here vs recorded earlier, GPU gates not
    // re-run.
    let job9 = assert_ok(&run(&dir, &["lbm-job9"]), "lbm-job9");
    assert_eq!(job9["slab"]["max_abs_diff_vs_serial"], 0.0, "{job9}");
    let truth = assert_ok(&run(&dir, &["truth"]), "truth");
    assert_eq!(truth["rows"].as_array().unwrap().len(), 39, "{truth}");
    assert_eq!(truth["gpu_gates_rerun_here"], false, "{truth}");
    assert!(truth["rows_measured_here"].as_u64().unwrap() > 0, "{truth}");
    // lbm-cases / lbm-job4 / 5 / 7 / 8 full runs are proof suites; the
    // bounded `--quick` forms are pinned in the cycle-6 test below.
}

#[test]
fn live_verify_propwash_and_unsteady_surfaces() {
    let dir = temp_dir("live-verify");

    // Frame count refused by name, before any stepping.
    for frames in ["0", "11"] {
        let err = assert_fails(
            &run(&dir, &["live", "cylinder", "--frames", frames]),
            "live cylinder bad frame count",
        );
        assert!(err.contains("--frames"), "stderr: {err}");
    }
    // One frame: stdout is JSON Lines by design (one row per frame),
    // each row a complete JSON document with tracer particles.
    let out = run(&dir, &["live", "cylinder", "--frames", "1"]);
    assert!(out.status.success(), "live cylinder 1 frame: {}", stderr(&out));
    let text = stdout(&out);
    let lines: Vec<&str> = text.lines().filter(|l| !l.trim().is_empty()).collect();
    assert_eq!(lines.len(), 1, "one JSON row per frame:\n{text}");
    let frame: Value = serde_json::from_str(lines[0]).expect("frame row is JSON");
    assert!(!frame["particles"].as_array().unwrap().is_empty(), "{frame}");
    assert!(frame["sim_time_s"].as_f64().unwrap() > 0.0, "{frame}");

    // Verify: group list, unknown group named, and one cheap group run
    // end to end with unselected groups labelled skipped (all_green is
    // over selected groups only, and the report says which ran).
    let groups = assert_ok(&run(&dir, &["verify", "--list-groups"]), "verify --list-groups");
    let names: Vec<&str> = groups["groups"].as_array().unwrap()
        .iter().map(|g| g["name"].as_str().unwrap()).collect();
    for name in ["canonical", "airfoil", "scene", "structures", "live", "tier", "rigid"] {
        assert!(names.contains(&name), "verify groups {names:?} missing {name}");
    }
    let err = assert_fails(&run(&dir, &["verify", "--group", "banana"]), "verify bad group");
    assert!(err.contains("banana"), "stderr: {err}");
    let tier_only = assert_ok(&run(&dir, &["verify", "--group", "tier"]), "verify --group tier");
    assert_eq!(tier_only["tier_all_green"], true, "{tier_only}");
    assert_eq!(tier_only["canonical_verification"]["skipped"], true, "{tier_only}");
    // Full verify / demo / report take minutes in a debug build on
    // llvmpipe; their bounded forms (--group / --solvers) are pinned in
    // the cycle-6 test below, the integration gate runs the full forms.

    let prop = assert_ok(&run(&dir, &["propwash"]), "propwash");
    assert!(prop["bemt"]["thrust_n"].as_f64().unwrap() > 0.0, "{prop}");
    let err = assert_fails(
        &run(&dir, &["propwash", "--airspeed", "-25"]),
        "propwash negative airspeed",
    );
    assert!(err.contains("--airspeed"), "stderr: {err}");

    let unsteady = assert_ok(&run(&dir, &["unsteady", "--k", "0.1"]), "unsteady");
    assert!(unsteady["peak_cl"].as_f64().unwrap() > unsteady["min_cl"].as_f64().unwrap(), "{unsteady}");
    assert!(unsteady["gust"]["enable_gust"].as_bool().unwrap(), "{unsteady}");
    let err = assert_fails(&run(&dir, &["unsteady", "--k", "-0.1"]), "unsteady negative k");
    assert!(err.contains("reduced_freq_k"), "stderr: {err}");
}

// ---------------------------------------------------------------------------
// Refresh cycle 6: the surfaces cycle 5 left uncovered for lack of a size
// knob now have one (demo --solvers, report/verify --group, lbm-* --quick,
// scenario --steps, weather --from-file fixture replay), plus the buckling
// and airplane happy paths. Every bounded run must label itself bounded;
// a subset/quick pass must never read as the full gate.
// ---------------------------------------------------------------------------

#[test]
fn demo_report_and_verify_bounded_surfaces_label_their_subset() {
    let dir = temp_dir("demo-report-verify");
    let repo = repo_path(&[]);

    // Bad selections refuse by name before any solver runs.
    for (args, needle) in [
        (vec!["demo", "--solvers", "banana"], "banana"),
        (vec!["demo", "--solvers", ""], "--solvers"),
        (vec!["demo", "--solvers", "vlm,vlm"], "twice"),
        (vec!["verify", "--group", ""], "--group"),
        (vec!["report", "--group", ""], "--group"),
        (vec!["report", "--group", "banana"], "banana"),
    ] {
        let err = assert_fails(&run(&dir, &args), "bounded surface bad selection");
        assert!(err.contains(needle), "{args:?} stderr should name {needle}: {err}");
    }

    // Demo subset: only the named solvers run, labelled subset.
    let demo = assert_ok(
        &run(&dir, &["demo", "--solvers", "panel_2d,vlm"]),
        "demo --solvers panel_2d,vlm",
    );
    assert_eq!(demo["mode"], "subset", "{demo}");
    assert_eq!(demo["selected_solvers"], serde_json::json!(["panel_2d", "vlm"]), "{demo}");
    assert_eq!(demo["all_passed"], true, "{demo}");
    let solvers = demo["solvers"].as_array().unwrap();
    assert_eq!(solvers.len(), 2, "{demo}");
    for s in solvers {
        assert_eq!(s["passed"], true, "{s}");
        assert!(!s["gate"].as_str().unwrap().is_empty(), "gate named: {s}");
    }

    // Verify subset beyond tier: reference_library + gpu_lbm_bench run
    // for real, the rest are labelled skipped (run from the repo root,
    // as the gate does; canonical/rigid legs are slow in debug and stay
    // gate-only).
    let verify = assert_ok(
        &run(&repo, &["verify", "--group", "reference_library,gpu_lbm_bench"]),
        "verify --group reference_library,gpu_lbm_bench",
    );
    assert_eq!(verify["all_green"], true, "{verify}");
    assert_eq!(verify["demo_run"]["skipped"], true, "{verify}");
    assert_eq!(verify["reference_library"]["passed"], true, "{verify}");
    assert!(
        verify["gpu_lbm_bench"]["passed"] == true || verify["gpu_lbm_bench"]["skipped"] == true,
        "{verify}"
    );

    // Report subset: realism + progress still run, unselected demo is
    // skipped (not passed, not failed), verdict labelled subset.
    let report = assert_ok(
        &run(&repo, &["report", "--group", "tier"]),
        "report --group tier",
    );
    assert_eq!(report["mode"], "subset", "{report}");
    assert_eq!(report["selected_groups"], serde_json::json!(["tier"]), "{report}");
    assert_eq!(report["report_all_green"], true, "{report}");
    assert_eq!(report["demo_run"]["skipped"], true, "{report}");
    assert_eq!(report["realism_2d"]["all_passed"], true, "{report}");
    assert_eq!(report["progress_events"]["passed"], true, "{report}");
}

#[test]
fn lbm_quick_proof_reports_are_bounded_and_labelled() {
    let dir = temp_dir("lbm-quick");
    // Each quick report runs the same code paths at bounded sizes. On a
    // machine with no adapter the refusal must name the adapter instead
    // of fabricating numbers (llvmpipe here runs them for real).
    let quick = |args: &[&str]| -> Option<Value> {
        let out = run(&dir, args);
        if out.status.success() {
            let v = stdout_json(&out);
            assert_eq!(v["quick"], true, "{args:?}: {v}");
            assert!(
                v["mode"].as_str().unwrap().contains("not the proof gate"),
                "{args:?} mode label: {v}"
            );
            Some(v)
        } else {
            let err = stderr(&out).to_lowercase();
            assert!(err.contains("adapter"), "{args:?} stderr: {err}");
            None
        }
    };

    if let Some(cases) = quick(&["lbm-cases", "--quick"]) {
        assert!(cases["pipe_srt_fp32"]["umax_measured"].as_f64().unwrap().is_finite(), "{cases}");
        assert!(cases["pipe_trt_fp32"]["umax_measured"].as_f64().unwrap().is_finite(), "{cases}");
        assert!(cases["duct_inlet_outlet"]["mean_ux"].as_f64().unwrap().is_finite(), "{cases}");
        assert!(cases["les_probe"]["les_on_max_speed"].as_f64().unwrap().is_finite(), "{cases}");
    }
    if let Some(job4) = quick(&["lbm-job4", "--quick"]) {
        for case in ["sphere_re100", "stokes_sphere_re1", "cylinder_re25000"] {
            let cd = job4[case]["cd_measured"].as_f64().unwrap();
            assert!(cd.is_finite() && cd != 0.0, "{case} cd {cd}: {job4}");
            assert!(job4[case]["solid_cells"].as_u64().unwrap() > 0, "{case}: {job4}");
        }
        assert_eq!(job4["rotating_sphere"]["all_finite"], true, "{job4}");
        assert_eq!(job4["translated_block_core"]["bounded"], true, "{job4}");
    }
    if let Some(job5) = quick(&["lbm-job5", "--quick"]) {
        assert!(job5["tracer_pipe"]["umax_measured"].as_f64().unwrap().is_finite(), "{job5}");
        assert_eq!(job5["settling_sphere"]["steps"], 600, "{job5}");
        assert!(job5["neutral_buoyancy"]["err"].as_f64().unwrap().is_finite(), "{job5}");
        assert_eq!(job5["gpu_two_way_coupling"]["finite_coupled"], true, "{job5}");
        assert!(job5["rising_sphere"]["vy_measured_lbm"].as_f64().unwrap().is_finite(), "{job5}");
    }
    if let Some(job7) = quick(&["lbm-job7", "--quick"]) {
        assert!(job7["gpu_voxelizer_sphere"]["cpu_solid_cells"].as_u64().unwrap() > 0, "{job7}");
        assert!(job7["gpu_voxelizer_sphere"]["gpu_solid_cells"].as_u64().unwrap() > 0, "{job7}");
        let vol_err = job7["marching_cubes_sphere"]["volume_rel_err"].as_f64().unwrap();
        assert!(vol_err < 0.5, "quick marching-cubes volume rel err {vol_err}: {job7}");
        assert!(job7["q_isosurface_rotation"]["triangles"].as_u64().unwrap() > 0, "{job7}");
    }
    if let Some(job8) = quick(&["lbm-job8", "--quick"]) {
        // Checkpoint/restart identity is exact at any size: odd and even
        // splits and FP32/TRT must match the continuous run bit for bit.
        for case in ["split37_odd_total", "split40_even_total", "fp32_trt_split37"] {
            assert_eq!(job8[case]["hash_equal"], true, "{case}: {job8}");
            assert_eq!(job8[case]["differing_values"], 0, "{case}: {job8}");
        }
        assert_eq!(job8["split37_odd"]["split_steps"], 5, "{job8}");
        assert_eq!(job8["split37_odd"]["total_steps"], 11, "{job8}");
    }
    // Job 6 is already arithmetic-only; it has no --quick to misuse.
    let out = run(&dir, &["lbm-job6", "--quick"]);
    assert_eq!(out.status.code(), Some(2), "stderr: {}", stderr(&out));
}

#[test]
fn struct_buckling_euler_column_matches_analytic_pcr() {
    // Pinned-pinned Euler column, unit compressive load: the first load
    // factor IS P_cr = pi^2 E I / L^2 (derived here, not copied from the
    // solver). E = 200 GPa (Steel 4340 record), I = 0.05^4/12, L = 1 m.
    // Band 2%, the same band the structures verify gate states.
    let dir = temp_dir("buckling-euler");
    let repo = repo_path(&[]);
    let n_el = 10usize;
    let nodes: Vec<Value> = (0..=n_el)
        .map(|i| serde_json::json!([i as f64 / n_el as f64, 0.0, 0.0]))
        .collect();
    let elements: Vec<Value> = (0..n_el)
        .map(|i| serde_json::json!({"id": i, "kind": "beam2", "nodes": [i, i + 1]}))
        .collect();
    let mut bcs = vec![
        serde_json::json!({"node": 0, "dof": 0, "value": 0.0}),
        serde_json::json!({"node": 0, "dof": 1, "value": 0.0}),
        serde_json::json!({"node": n_el, "dof": 1, "value": 0.0}),
    ];
    for nid in 0..=n_el {
        for dof in [2, 3, 4] {
            bcs.push(serde_json::json!({"node": nid, "dof": dof, "value": 0.0}));
        }
    }
    let i_m4 = 0.05_f64.powi(4) / 12.0;
    let scene = serde_json::json!({
        "schema_version": "0.1.0",
        "case_name": "cli_it_euler_column",
        "seed": 0,
        "analysis": "linear_static",
        "material": "Steel 4340",
        "sections": {"beam_section": {
            "area_m2": 0.0025, "iy_m4": i_m4, "iz_m4": i_m4,
            "j_m4": 8.8e-7, "cy_m": 0.025, "cz_m": 0.025
        }},
        "mesh": {"nodes": nodes, "elements": elements},
        "dirichlet_bcs": bcs,
        "point_loads": [{"node": n_el, "force": [-1.0, 0.0, 0.0], "moment": [0.0, 0.0, 0.0]}]
    });
    let scene_path = write(&dir, "euler.json", &scene.to_string());
    let out = assert_ok(
        &run(&repo, &["struct", "buckling", scene_path.to_str().unwrap(), "--modes", "2"]),
        "struct buckling euler column",
    );
    let factors = out["load_factors"].as_array().unwrap();
    assert!(!factors.is_empty(), "{out}");
    let p_cr = factors[0].as_f64().unwrap();
    let p_cr_ref = std::f64::consts::PI.powi(2) * 200.0e9 * i_m4;
    let rel = (p_cr - p_cr_ref).abs() / p_cr_ref;
    assert!(rel <= 0.02, "P_cr {p_cr:.6e} vs Euler {p_cr_ref:.6e} (rel {rel:.4})");

    // Nested typo'd fields are refused by name, not dropped: a load written
    // under `forcee` and a section under `iz_m44` used to parse and solve
    // as if the correct field had been given its default/zero.
    let mut typo = scene.clone();
    typo["point_loads"][0]["forcee"] = serde_json::json!([-1.0, 0.0, 0.0]);
    let typo_path = write(&dir, "euler_typo.json", &typo.to_string());
    let err = assert_fails(
        &run(&repo, &["struct", "buckling", typo_path.to_str().unwrap()]),
        "struct buckling nested typo load",
    );
    assert!(err.contains("forcee"), "stderr: {err}");
    let mut typo2 = scene.clone();
    typo2["sections"]["beam_section"]["iz_m44"] = serde_json::json!(i_m4);
    let typo2_path = write(&dir, "euler_typo2.json", &typo2.to_string());
    let err = assert_fails(
        &run(&repo, &["struct", "validate", typo2_path.to_str().unwrap()]),
        "struct validate nested typo section",
    );
    assert!(err.contains("iz_m44"), "stderr: {err}");
    // Negative mode count is a usage error naming the flag, not a wrap.
    let out = run(&repo, &["struct", "buckling", scene_path.to_str().unwrap(), "--modes", "-1"]);
    assert!(!out.status.success(), "negative --modes should fail");
    assert!(stderr(&out).contains("-1"), "stderr: {}", stderr(&out));
}

#[test]
fn vehicle_airplane_and_bounded_scenarios_build_real_outputs() {
    let dir = temp_dir("airplane-scenarios");
    let repo = repo_path(&[]);
    let materials = repo_path(&["materials"]);
    let materials = materials.to_str().unwrap().to_string();

    // Airplane happy path (drone was already pinned).
    let out_dir = dir.join("airplane");
    let report = assert_ok(
        &run(&dir, &["vehicle", "airplane", out_dir.to_str().unwrap(), "--materials-dir", &materials]),
        "vehicle airplane",
    );
    assert!(report["total_mass_kg"].as_f64().unwrap() > 0.0, "{report}");
    assert!(!report["parts"].as_array().unwrap().is_empty(), "{report}");
    assert!(out_dir.join("model.glb").exists(), "GLB written");
    assert!(out_dir.join("mass_report.json").exists(), "mass report written");
    assert!(
        std::fs::read_dir(&out_dir).unwrap().filter_map(|e| e.ok())
            .any(|e| e.path().extension().is_some_and(|x| x == "stl")),
        "part STLs written"
    );
    // Typo'd airplane params field refused by name.
    let typo = write(&dir, "airplane_typo.json",
        r#"{"fuselage_length_m":6.0,"fuselage_radius_m":0.5,"wing_span_m":9.0,
            "wing_root_chord_m":1.4,"wing_tip_chord_m":0.9,"tail_span_m":3.0,
            "tail_chord_m":0.8,"fin_height_m":1.2,"wing_span_mm":9000.0}"#);
    let err = assert_fails(
        &run(&dir, &["vehicle", "airplane", dir.join("y").to_str().unwrap(),
                     "--materials-dir", &materials, "--params", typo.to_str().unwrap()]),
        "vehicle airplane typo params",
    );
    assert!(err.contains("wing_span_mm"), "stderr: {err}");

    // Bounded scenarios (materials/ beside the repo cwd). Each labels
    // itself bounded and writes its series; rows = steps + 1.
    let scen = |name: &str, steps: &str| -> (Value, PathBuf) {
        let out = dir.join(name);
        let v = assert_ok(
            &run(&repo, &["scenario", name, out.to_str().unwrap(), "--steps", steps]),
            "bounded scenario",
        );
        assert_eq!(v["scenario"], name, "{v}");
        assert_eq!(v["mode"], "bounded (--steps)", "{v}");
        let steps_n: u64 = steps.parse().unwrap();
        assert_eq!(v["steps"], steps_n, "{v}");
        assert_eq!(v["rows"], steps_n + 1, "{v}");
        for file in ["timeseries.csv", "timeseries.json", "summary.txt"] {
            assert!(out.join(file).exists(), "{name} {file} written");
        }
        let summary = std::fs::read_to_string(out.join("summary.txt")).unwrap();
        assert!(summary.contains("bounded (--steps)"), "{name} summary labels mode:\n{summary}");
        (v, out)
    };
    let (drone, _) = scen("drone-gust", "40");
    assert_eq!(drone["gates_all_ok"], true, "{drone}");
    // Airplane-taxi gates pass for the default build at this size (the
    // solid-volume CG now lands ahead of the mains; the summary carries
    // the measured offset either way).
    let (taxi, _) = scen("airplane-taxi", "600");
    assert_eq!(taxi["gates_all_ok"], true, "{taxi}");
    let (motor, _) = scen("motor-esc", "60000");
    assert_eq!(motor["gates_all_ok"], true, "{motor}");
    let (quarter, _) = scen("quarter-car-bump", "1200");
    assert_eq!(quarter["gates_all_ok"], true, "{quarter}");

    // Out-of-range bounds refuse by flag and range, never clamp.
    for (name, steps) in [
        ("drone-gust", "0"), ("drone-gust", "401"),
        ("airplane-taxi", "6001"), ("motor-esc", "999"),
        ("quarter-car-bump", "1199"),
    ] {
        let err = assert_fails(
            &run(&repo, &["scenario", name, dir.join("s").to_str().unwrap(), "--steps", steps]),
            "scenario steps out of range",
        );
        assert!(err.contains("--steps"), "{name} {steps} stderr: {err}");
    }
    let out = run(&repo, &["scenario", "drone-gust", dir.join("s").to_str().unwrap(), "--steps", "-5"]);
    assert!(!out.status.success(), "negative --steps should fail");
}

#[test]
fn weather_fixture_replay_is_offline_and_malformed_is_named() {
    let dir = temp_dir("weather-fixture");
    let fixture = write(&dir, "open_meteo_kolkata.json", r#"{
        "latitude": 22.5625, "longitude": 88.375,
        "hourly": {
            "time": ["2026-12-13T00:00"],
            "temperature_2m": [18.5],
            "surface_pressure": [1013.2],
            "wind_speed_10m": [36.0],
            "wind_direction_10m": [270.0],
            "wind_speed_1000hPa": [18.0],
            "wind_speed_850hPa": [72.0],
            "wind_speed_700hPa": [null],
            "wind_speed_500hPa": [108.0]
        }
    }"#);
    let out_dir = dir.join("frozen");
    let out = assert_ok(
        &run(&dir, &["weather", "--lat", "22.57", "--lon", "88.36",
                     "--from-file", fixture.to_str().unwrap(),
                     "--out-dir", out_dir.to_str().unwrap()]),
        "weather fixture replay",
    );
    assert!(out["input"].as_str().unwrap().contains("offline replay"), "{out}");
    let frozen = PathBuf::from(out["frozen_path"].as_str().unwrap());
    assert!(frozen.exists(), "frozen file written: {frozen:?}");
    let wx = &out["weather"];
    assert!((wx["surface_temperature_k"].as_f64().unwrap() - 291.65).abs() < 1e-9, "{wx}");
    assert!((wx["reference_wind_10m_m_s"].as_f64().unwrap() - 10.0).abs() < 1e-9, "{wx}");
    assert_eq!(wx["pressure_levels"].as_array().unwrap().len(), 3, "{wx}");
    assert!(wx["provenance"]["url"].as_str().unwrap().contains("open_meteo_kolkata.json"), "{wx}");
    assert_eq!(wx["provenance"]["sha256"].as_str().unwrap().len(), 64, "{wx}");

    // Malformed fixture: refused naming field and file, nothing frozen.
    let bad = write(&dir, "bad_wind.json",
        &std::fs::read_to_string(&fixture).unwrap().replace("[36.0]", "[-36.0]"));
    let bad_out = dir.join("frozen_bad");
    let err = assert_fails(
        &run(&dir, &["weather", "--lat", "22.57", "--lon", "88.36",
                     "--from-file", bad.to_str().unwrap(),
                     "--out-dir", bad_out.to_str().unwrap()]),
        "weather malformed fixture",
    );
    assert!(err.contains("wind_speed_10m"), "stderr: {err}");
    assert!(err.contains("bad_wind.json"), "stderr: {err}");
    assert!(!bad_out.exists(), "nothing frozen from a malformed fixture");

    // Missing fixture named; bad latitude refused before the file is read.
    let err = assert_fails(
        &run(&dir, &["weather", "--lat", "22.57", "--lon", "88.36",
                     "--from-file", "ghost_fixture.json"]),
        "weather missing fixture",
    );
    assert!(err.contains("ghost_fixture.json"), "stderr: {err}");
    let err = assert_fails(
        &run(&dir, &["weather", "--lat", "91", "--lon", "88.36",
                     "--from-file", "ghost_fixture.json"]),
        "weather bad lat with fixture",
    );
    assert!(err.contains("--lat"), "stderr: {err}");

    // Legal negative latitude reaches the parser (southern hemisphere).
    let south = write(&dir, "open_meteo_sydney.json", r#"{
        "latitude": -33.86, "longitude": 151.21,
        "hourly": {"time": ["2026-12-13T00:00"], "temperature_2m": [25.0],
                   "surface_pressure": [1015.0], "wind_speed_10m": [18.0],
                   "wind_direction_10m": [90.0]}
    }"#);
    let out = assert_ok(
        &run(&dir, &["weather", "--lat", "-33.9", "--lon", "151.2",
                     "--from-file", south.to_str().unwrap(),
                     "--out-dir", dir.join("frozen_south").to_str().unwrap()]),
        "weather fixture negative latitude",
    );
    assert!((out["weather"]["latitude"].as_f64().unwrap() + 33.9).abs() < 1e-9, "{out}");

    // Unlocated fixture: no latitude/longitude echo, so the weather
    // cannot be bound to the place it was recorded at. Refused
    // naming the field and file; nothing frozen under --lat/--lon.
    let unlocated = write(&dir, "open_meteo_unlocated.json", r#"{
        "hourly": {"time": ["2026-12-13T00:00"], "temperature_2m": [18.5],
                   "surface_pressure": [1013.2], "wind_speed_10m": [36.0],
                   "wind_direction_10m": [270.0]}
    }"#);
    let unlocated_out = dir.join("frozen_unlocated");
    let err = assert_fails(
        &run(&dir, &["weather", "--lat", "22.57", "--lon", "88.36",
                     "--from-file", unlocated.to_str().unwrap(),
                     "--out-dir", unlocated_out.to_str().unwrap()]),
        "weather unlocated fixture",
    );
    assert!(err.contains("latitude"), "stderr: {err}");
    assert!(err.contains("open_meteo_unlocated.json"), "stderr: {err}");
    assert!(!unlocated_out.exists(), "nothing frozen from an unlocated fixture");

    // String-typed latitude echo is not a place binding either.
    let string_lat = write(&dir, "open_meteo_string_lat.json", r#"{
        "latitude": "22.5625", "longitude": 88.375,
        "hourly": {"time": ["2026-12-13T00:00"], "temperature_2m": [18.5],
                   "surface_pressure": [1013.2], "wind_speed_10m": [36.0],
                   "wind_direction_10m": [270.0]}
    }"#);
    let string_lat_out = dir.join("frozen_string_lat");
    let err = assert_fails(
        &run(&dir, &["weather", "--lat", "22.57", "--lon", "88.36",
                     "--from-file", string_lat.to_str().unwrap(),
                     "--out-dir", string_lat_out.to_str().unwrap()]),
        "weather string-latitude fixture",
    );
    assert!(err.contains("latitude"), "stderr: {err}");
    assert!(err.contains("open_meteo_string_lat.json"), "stderr: {err}");
    assert!(!string_lat_out.exists(), "nothing frozen from a string-latitude fixture");
}

/// Duplicate keys in a recorded Open-Meteo response are refused
/// before anything is frozen: serde would keep only the last, so
/// the weather frozen would not be the one the file first recorded.
#[test]
fn weather_from_file_refuses_duplicate_json_keys() {
    let dir = temp_dir("weather-dup-keys");
    let hourly = r#""hourly": {"time": ["2026-12-13T00:00"],
        "temperature_2m": [18.5], "surface_pressure": [1013.2],
        "wind_speed_10m": [36.0], "wind_direction_10m": [270.0]}"#;
    let run_weather = |fixture: &PathBuf, out_name: &str| {
        run(
            &dir,
            &[
                "weather",
                "--lat",
                "22.57",
                "--lon",
                "88.36",
                "--from-file",
                fixture.to_str().unwrap(),
                "--out-dir",
                dir.join(out_name).to_str().unwrap(),
            ],
        )
    };

    // A far first latitude silently replaced by a near last one is
    // refused naming the file, the key, and where it repeats;
    // nothing is frozen.
    let dup_lat = write(
        &dir,
        "open_meteo_dup_lat.json",
        &format!(r#"{{"latitude": 0.0, "longitude": 88.375, {hourly}, "latitude": 22.5625}}"#),
    );
    let err = assert_fails(
        &run_weather(&dup_lat, "frozen_dup_lat"),
        "weather duplicate latitude",
    );
    assert!(err.contains("open_meteo_dup_lat.json"), "stderr: {err}");
    assert!(
        err.contains("duplicate JSON key `latitude`"),
        "stderr: {err}"
    );
    assert!(err.contains("line 3, column 67"), "stderr: {err}");
    assert!(
        !dir.join("frozen_dup_lat").exists(),
        "nothing frozen from a duplicate-key fixture"
    );

    // A duplicate inside the nested hourly object is refused too.
    let dup_hourly = write(
        &dir,
        "open_meteo_dup_hourly.json",
        r#"{"latitude": 22.5625, "longitude": 88.375,
            "hourly": {"time": ["2026-12-13T00:00"],
                "temperature_2m": [0.0], "temperature_2m": [18.5],
                "surface_pressure": [1013.2], "wind_speed_10m": [36.0],
                "wind_direction_10m": [270.0]}}"#,
    );
    let err = assert_fails(
        &run_weather(&dup_hourly, "frozen_dup_hourly"),
        "weather duplicate hourly temperature",
    );
    assert!(
        err.contains("duplicate JSON key `temperature_2m`"),
        "stderr: {err}"
    );
    assert!(!dir.join("frozen_dup_hourly").exists());

    // An escaped spelling of the same key still collides.
    let escaped = write(
        &dir,
        "open_meteo_dup_escaped.json",
        &format!(r#"{{"latitude": 22.5625, "longitude": 88.375, {hourly}, "latitu\u0064e": 0.0}}"#),
    );
    let err = assert_fails(
        &run_weather(&escaped, "frozen_dup_escaped"),
        "weather escaped duplicate latitude",
    );
    assert!(
        err.contains("duplicate JSON key `latitude`"),
        "stderr: {err}"
    );
    assert!(!dir.join("frozen_dup_escaped").exists());

    // The scan covers the whole file: a duplicate in a field the
    // importer ignores is refused too.
    let dup_ignored = write(
        &dir,
        "open_meteo_dup_timezone.json",
        &format!(
            r#"{{"latitude": 22.5625, "longitude": 88.375, "timezone": "GMT", {hourly}, "timezone": "Asia/Kolkata"}}"#
        ),
    );
    let err = assert_fails(
        &run_weather(&dup_ignored, "frozen_dup_timezone"),
        "weather duplicate ignored timezone",
    );
    assert!(
        err.contains("duplicate JSON key `timezone`"),
        "stderr: {err}"
    );
    assert!(!dir.join("frozen_dup_timezone").exists());

    // Legal control: the same key names in sibling objects
    // (hourly_units beside hourly), ignored fields, and a string
    // value that merely looks like a duplicate key all replay.
    let clean = write(
        &dir,
        "open_meteo_clean.json",
        r#"{"latitude": 22.5625, "longitude": 88.375,
            "timezone": "Asia/Kolkata", "elevation": 6.0,
            "note": "\"latitude\": 0.0, \"latitude\": 1.0",
            "hourly_units": {"time": "iso8601", "temperature_2m": "degC",
                "surface_pressure": "hPa", "wind_speed_10m": "km/h",
                "wind_direction_10m": "deg"},
            "hourly": {"time": ["2026-12-13T00:00"],
                "temperature_2m": [18.5], "surface_pressure": [1013.2],
                "wind_speed_10m": [36.0], "wind_direction_10m": [270.0]}}"#,
    );
    let out = assert_ok(
        &run_weather(&clean, "frozen_clean"),
        "weather clean sibling keys",
    );
    assert!(
        (out["weather"]["surface_temperature_k"].as_f64().unwrap() - 291.65).abs() < 1e-9,
        "{out}"
    );

    // Malformed JSON still reports as a parse error, not a duplicate.
    let malformed = write(&dir, "open_meteo_malformed.json", "{\"latitude\": 22.5625,");
    let err = assert_fails(
        &run_weather(&malformed, "frozen_malformed"),
        "weather malformed json",
    );
    assert!(err.contains("open_meteo_malformed.json"), "stderr: {err}");
    assert!(!err.contains("duplicate JSON key"), "stderr: {err}");
    assert!(!dir.join("frozen_malformed").exists());
}

// ---------------------------------------------------------------------------
// Refresh cycle 7: user-mesh CFD at scale (bounded), nested struct typos.
// ---------------------------------------------------------------------------

/// ASCII STL of a subdivided closed box, coordinates in millimetres:
/// 400 x 300 x 300 mm, each face split into `n` x `n` quads, so
/// 6 * n * n * 2 triangles (n = 16 gives 3,072). Generated in-test so
/// the fixture size is stated, not a checked-in blob.
fn subdivided_box_stl_mm(n: usize) -> String {
    // (origin, u, v) per face with u x v pointing outward.
    let faces: [([f64; 3], [f64; 3], [f64; 3]); 6] = [
        ([400.0, 0.0, 0.0], [0.0, 300.0, 0.0], [0.0, 0.0, 300.0]),
        ([0.0, 300.0, 0.0], [0.0, -300.0, 0.0], [0.0, 0.0, 300.0]),
        ([400.0, 300.0, 0.0], [-400.0, 0.0, 0.0], [0.0, 0.0, 300.0]),
        ([0.0, 0.0, 0.0], [400.0, 0.0, 0.0], [0.0, 0.0, 300.0]),
        ([0.0, 0.0, 300.0], [400.0, 0.0, 0.0], [0.0, 300.0, 0.0]),
        ([0.0, 300.0, 0.0], [400.0, 0.0, 0.0], [0.0, -300.0, 0.0]),
    ];
    let mut s = String::from("solid user_box\n");
    for (o, u, v) in faces {
        let pt = |a: f64, b: f64| {
            [
                o[0] + u[0] * a + v[0] * b,
                o[1] + u[1] * a + v[1] * b,
                o[2] + u[2] * a + v[2] * b,
            ]
        };
        for i in 0..n {
            for j in 0..n {
                let (a0, a1) = (i as f64 / n as f64, (i + 1) as f64 / n as f64);
                let (b0, b1) = (j as f64 / n as f64, (j + 1) as f64 / n as f64);
                for tri in [
                    [pt(a0, b0), pt(a1, b0), pt(a1, b1)],
                    [pt(a0, b0), pt(a1, b1), pt(a0, b1)],
                ] {
                    s.push_str(" facet normal 0 0 0\n  outer loop\n");
                    for p in tri {
                        s.push_str(&format!("   vertex {} {} {}\n", p[0], p[1], p[2]));
                    }
                    s.push_str("  endloop\n endfacet\n");
                }
            }
        }
    }
    s.push_str("endsolid user_box\n");
    s
}

/// Gmsh .msh v2 channel, `nx` x `ny` quad cells (nx = 48, ny = 24 gives
/// 1,152 cells), 2.0 m x 0.5 m, inlet/outlet/wall/symmetry/fluid groups.
fn channel_msh2(nx: usize, ny: usize) -> String {
    let node_id = |ix: usize, iy: usize| iy * (nx + 1) + ix + 1;
    let mut s = String::from(
        "$MeshFormat\n2.2 0 8\n$EndMeshFormat\n$PhysicalNames\n5\n\
         1 1 \"inlet\"\n1 2 \"outlet\"\n1 3 \"wall\"\n1 4 \"symmetry\"\n2 5 \"fluid\"\n\
         $EndPhysicalNames\n",
    );
    s.push_str(&format!("$Nodes\n{}\n", (nx + 1) * (ny + 1)));
    for iy in 0..=ny {
        for ix in 0..=nx {
            s.push_str(&format!(
                "{} {} {} 0.0\n",
                node_id(ix, iy),
                2.0 * ix as f64 / nx as f64,
                0.5 * iy as f64 / ny as f64
            ));
        }
    }
    s.push_str("$EndNodes\n");
    let n_elem = nx * ny + 2 * nx + 2 * ny;
    s.push_str(&format!("$Elements\n{n_elem}\n"));
    let mut eid = 1usize;
    let mut edge = |s: &mut String, tag: usize, a: usize, b: usize| {
        s.push_str(&format!("{eid} 1 2 {tag} {tag} {a} {b}\n"));
        eid += 1;
    };
    for iy in 0..ny {
        edge(&mut s, 1, node_id(0, iy), node_id(0, iy + 1));
    }
    for iy in 0..ny {
        edge(&mut s, 2, node_id(nx, iy), node_id(nx, iy + 1));
    }
    for ix in 0..nx {
        edge(&mut s, 3, node_id(ix, 0), node_id(ix + 1, 0));
        edge(&mut s, 3, node_id(ix, ny), node_id(ix + 1, ny));
    }
    for iy in 0..ny {
        for ix in 0..nx {
            s.push_str(&format!(
                "{eid} 3 2 5 5 {} {} {} {}\n",
                node_id(ix, iy),
                node_id(ix + 1, iy),
                node_id(ix + 1, iy + 1),
                node_id(ix, iy + 1)
            ));
            eid += 1;
        }
    }
    s.push_str("$EndElements\n");
    s
}

#[test]
fn cfd_user_meshes_run_bounded_deterministic_and_refuse_by_name() {
    let dir = temp_dir("cfd-user-mesh");

    // --- External LBM on a real user mesh at scale, bounded knobs. ---
    // 3,072-triangle box stated in mm; --units mm must land it at
    // 0.4 x 0.3 x 0.3 m (volume 0.036 m3) in the reported input_mesh.
    let stl = write(&dir, "user_box.stl", &subdivided_box_stl_mm(16));
    let stl_arg = stl.to_str().unwrap();
    let args = [
        "cfd", "lbm-external", "--stl", stl_arg, "--units", "mm",
        "--res", "12", "--steps", "5", "--re", "1000",
    ];
    let lbm = assert_ok(&run(&dir, &args), "cfd lbm-external user mesh bounded");
    assert_eq!(lbm["input_mesh"]["triangle_count"], 3072, "{lbm}");
    assert_eq!(lbm["input_mesh"]["units"], "mm", "{lbm}");
    assert_eq!(lbm["input_mesh"]["watertight"], true, "{lbm}");
    let vol = lbm["input_mesh"]["volume_m3"].as_f64().unwrap();
    assert!((vol - 0.036).abs() < 1e-6, "volume {vol} m3 from mm units");
    assert!(
        lbm["geometry_source"].as_str().unwrap().contains("user_box.stl"),
        "{lbm}"
    );
    assert_eq!(lbm["bounded"], true, "{lbm}");
    assert!(
        lbm["size_label"].as_str().unwrap().contains("bounded"),
        "{lbm}"
    );
    assert!(lbm["solid_cells"].as_u64().unwrap() > 0, "{lbm}");
    assert!(lbm["cd"].as_f64().unwrap().is_finite(), "{lbm}");
    // Deterministic: same bounded run, same coefficients and lattice.
    let again = assert_ok(&run(&dir, &args), "cfd lbm-external user mesh repeat");
    for field in ["cd", "cl", "cs", "solid_cells", "nx", "ny", "nz", "steps"] {
        assert_eq!(lbm[field], again[field], "field {field} not deterministic");
    }

    // Wrong units name the value; missing file names the file; a
    // degenerate/open mesh is refused before the solver, naming the
    // file and the validation errors (it used to voxelise anyway).
    let err = assert_fails(
        &run(&dir, &["cfd", "lbm-external", "--stl", stl_arg, "--units", "furlongs"]),
        "cfd lbm-external wrong units",
    );
    assert!(err.contains("furlongs"), "stderr: {err}");
    let err = assert_fails(
        &run(&dir, &["cfd", "lbm-external", "--stl", "ghost_box.stl", "--units", "m"]),
        "cfd lbm-external missing mesh",
    );
    assert!(err.contains("ghost_box.stl"), "stderr: {err}");
    let degenerate = write(
        &dir,
        "degenerate.stl",
        "solid bad\n facet normal 0 0 1\n  outer loop\n\
         \x20  vertex 0 0 0\n   vertex 0.1 0 0\n   vertex 0.2 0 0\n\
         \x20 endloop\n endfacet\nendsolid bad\n",
    );
    let err = assert_fails(
        &run(
            &dir,
            &[
                "cfd", "lbm-external", "--stl", degenerate.to_str().unwrap(),
                "--units", "m", "--res", "8", "--steps", "3",
            ],
        ),
        "cfd lbm-external degenerate mesh",
    );
    assert!(err.contains("degenerate.stl"), "stderr: {err}");
    assert!(
        err.contains("not valid for the solver")
            && (err.contains("degenerate") || err.contains("watertight")),
        "stderr: {err}"
    );

    // --- Unstructured RANS on a user .msh at scale, bounded iters. ---
    // 48 x 24 = 1,152 cells, generated above; --iters 5 is bounded
    // against the default 25 and labels itself.
    let msh = write(&dir, "user_channel.msh", &channel_msh2(48, 24));
    let msh_arg = msh.to_str().unwrap();
    let args = [
        "cfd", "rans-unstructured", "--msh", msh_arg,
        "--iters", "5", "--re", "1000",
    ];
    let rans = assert_ok(&run(&dir, &args), "cfd rans user mesh bounded");
    assert_eq!(rans["cell_count"], 1152, "{rans}");
    assert!(
        rans["geometry_source"].as_str().unwrap().contains("user_channel.msh"),
        "{rans}"
    );
    assert_eq!(rans["bounded"], true, "{rans}");
    assert!(
        rans["size_label"].as_str().unwrap().contains("bounded"),
        "{rans}"
    );
    assert!(rans["cd"].as_f64().unwrap().is_finite(), "{rans}");
    let again = assert_ok(&run(&dir, &args), "cfd rans user mesh repeat");
    for field in ["cd", "cl", "cell_count", "final_residual"] {
        assert_eq!(rans[field], again[field], "field {field} not deterministic");
    }

    // Degenerate user .msh (first fluid cell collapsed to one repeated
    // node, zero volume): refused naming the file, not solved into a
    // plausible coefficient.
    let bad_text = channel_msh2(4, 2).replace("13 3 2 5 5 1 2 7 6", "13 3 2 5 5 1 1 1 1");
    assert!(bad_text.contains("13 3 2 5 5 1 1 1 1"), "fixture shape changed");
    let bad_msh = write(&dir, "degenerate.msh", &bad_text);
    let err = assert_fails(
        &run(
            &dir,
            &["cfd", "rans-unstructured", "--msh", bad_msh.to_str().unwrap(), "--iters", "3"],
        ),
        "cfd rans degenerate mesh",
    );
    assert!(err.contains("degenerate.msh"), "stderr: {err}");
}

#[test]
fn struct_nested_typos_are_refused_naming_file_and_field() {
    let dir = temp_dir("struct-nested-typo");
    let repo = repo_path(&[]);

    // Thermal nested BC typo beside the correct field.
    let thermal = write(
        &dir,
        "thermal_typo.json",
        r#"{"case_name":"x","material":"Steel 4340","area_m2":0.001,
            "mesh":{"nodes":[[0,0,0],[0.1,0,0]],
                    "elements":[{"id":0,"kind":"bar2","nodes":[0,1]}]},
            "convection_bcs":[{"node":0,"h_w_m2k":10.0,"area_m2":0.01,
                               "t_inf_k":300.0,"h_w_m2kk":11.0}]}"#,
    );
    let err = assert_fails(
        &run(&repo, &["struct", "thermal", thermal.to_str().unwrap()]),
        "struct thermal nested typo",
    );
    assert!(
        err.contains("h_w_m2kk") && err.contains("thermal_typo.json"),
        "stderr: {err}"
    );

    // ConstraintPreset variant typo inside a struct scene.
    let scene = write(
        &dir,
        "preset_typo.json",
        r#"{"schema_version":"0.1.0","case_name":"x","material":"Steel 4340",
            "mesh":{"nodes":[[0,0,0],[1,0,0]],
                    "elements":[{"id":0,"kind":"bar2","nodes":[0,1]}]},
            "constraint_presets":[{"kind":"fixed","nodes":[0],"nodez":[1]}],
            "point_loads":[{"node":1,"force":[100.0,0.0,0.0]}]}"#,
    );
    let err = assert_fails(
        &run(&repo, &["struct", "run", scene.to_str().unwrap()]),
        "struct preset nested typo",
    );
    assert!(
        err.contains("nodez") && err.contains("preset_typo.json"),
        "stderr: {err}"
    );

    // Fatigue unknown mean-stress model spelling.
    let fatigue = write(
        &dir,
        "fatigue_typo.json",
        r#"{"case_name":"x","material":"Steel 4340",
            "mean_stress_model":"goodmann",
            "stress_history_pa":[0,200000000,0]}"#,
    );
    let err = assert_fails(
        &run(&repo, &["struct", "fatigue", fatigue.to_str().unwrap()]),
        "struct fatigue model typo",
    );
    assert!(
        err.contains("goodmann") && err.contains("fatigue_typo.json"),
        "stderr: {err}"
    );
}

#[test]
fn cad_build_params_refuse_typos_and_apply_sweep() {
    let dir = temp_dir("cad-build-params");
    let typo = write(
        &dir,
        "wing_typo.json",
        r#"{"span_m":10.0,"span_mm":10000.0,"root_chord_m":1.5,"tip_chord_m":1.0,
            "thickness_ratio":0.12,"span_stations":9,"chord_points":24}"#,
    );
    let out_stl = dir.join("wing.stl");
    let err = assert_fails(
        &run(
            &dir,
            &[
                "cad", "build", "wing", out_stl.to_str().unwrap(),
                "--params", typo.to_str().unwrap(),
            ],
        ),
        "cad build wing typo params",
    );
    assert!(err.contains("span_mm"), "stderr: {err}");

    let swept = write(
        &dir,
        "wing_swept.json",
        r#"{"span_m":10.0,"root_chord_m":1.5,"tip_chord_m":1.0,
            "thickness_ratio":0.12,"span_stations":9,"chord_points":24,
            "sweep_deg":25.0,"dihedral_deg":7.0}"#,
    );
    let built = assert_ok(
        &run(
            &dir,
            &[
                "cad", "build", "wing", out_stl.to_str().unwrap(),
                "--params", swept.to_str().unwrap(),
            ],
        ),
        "cad build swept wing",
    );
    assert_eq!(built["valid_for_solver"], true, "{built}");
    let bbox_max = built["bbox_max_m"].as_array().unwrap();
    let expected_x = 5.0 * 25.0_f64.to_radians().tan() + 1.0;
    assert!(
        (bbox_max[0].as_f64().unwrap() - expected_x).abs() < 0.05,
        "swept bbox_max {bbox_max:?} vs x {expected_x}"
    );
}

/// Duplicate keys in a `cad build --params` file are refused before
/// anything is built or written: serde would keep only the last, so
/// the body built would not be the one the file first described.
#[test]
fn cad_build_params_refuse_duplicate_json_keys() {
    let dir = temp_dir("cad-build-dup-params");
    let wing_tail = r#""root_chord_m":1.5,"tip_chord_m":1.0,
            "thickness_ratio":0.12,"span_stations":9,"chord_points":24}"#;

    // A repeated span names the file, the key, and where it repeats;
    // neither the STL nor its validation report is written.
    let dup = write(
        &dir,
        "wing_dup_span.json",
        &format!(r#"{{"span_m":10.0,"span_m":2.0,{wing_tail}"#),
    );
    let out_stl = dir.join("wing_dup.stl");
    let err = assert_fails(
        &run(
            &dir,
            &[
                "cad",
                "build",
                "wing",
                out_stl.to_str().unwrap(),
                "--params",
                dup.to_str().unwrap(),
            ],
        ),
        "cad build wing duplicate span_m",
    );
    assert!(err.contains("wing_dup_span.json"), "stderr: {err}");
    assert!(err.contains("duplicate JSON key `span_m`"), "stderr: {err}");
    assert!(err.contains("line 1, column 16"), "stderr: {err}");
    assert!(!out_stl.exists(), "no STL written for refused params");
    assert!(
        !out_stl.with_extension("validation.json").exists(),
        "no validation report written for refused params"
    );

    // A duplicate inside the nested airfoil object is refused too.
    let nested = write(
        &dir,
        "wing_dup_airfoil.json",
        &format!(
            r#"{{"span_m":10.0,{wing_tail}"#
        )
        .replace(
            "\"chord_points\":24}",
            "\"chord_points\":24,\"airfoil\":{\"kind\":\"naca4\",\"code\":\"0012\",\"code\":\"2412\"}}",
        ),
    );
    let err = assert_fails(
        &run(
            &dir,
            &[
                "cad",
                "build",
                "wing",
                out_stl.to_str().unwrap(),
                "--params",
                nested.to_str().unwrap(),
            ],
        ),
        "cad build wing nested duplicate code",
    );
    assert!(err.contains("duplicate JSON key `code`"), "stderr: {err}");
    assert!(!out_stl.exists(), "no STL written for refused params");

    // An escaped spelling of the same key still collides.
    let escaped = write(
        &dir,
        "wing_dup_escaped.json",
        &format!(r#"{{"span_m":10.0,"span\u005fm":2.0,{wing_tail}"#),
    );
    let err = assert_fails(
        &run(
            &dir,
            &[
                "cad",
                "build",
                "wing",
                out_stl.to_str().unwrap(),
                "--params",
                escaped.to_str().unwrap(),
            ],
        ),
        "cad build wing escaped duplicate span_m",
    );
    assert!(err.contains("duplicate JSON key `span_m`"), "stderr: {err}");

    // The refusal covers every body kind, not just wing: a repeated
    // rocket length is refused before the rocket is built.
    let rocket = write(
        &dir,
        "rocket_dup_length.json",
        r#"{"length_m":1.4,"length_m":0.7,"body_diameter_m":0.12,
            "nose_shape":"ogive","nose_length_m":0.35,"nose_stations":12,
            "body_axial_stations":8,"radial_points":24,"fin_count":3,
            "fin_root_chord_m":0.2,"fin_tip_chord_m":0.1,"fin_span_m":0.11,
            "fin_thickness_m":0.005,"motor_mount_length_m":0.3,
            "motor_mount_outer_diameter_m":0.07,
            "motor_mount_inner_diameter_m":0.06}"#,
    );
    let rocket_stl = dir.join("rocket_dup.stl");
    let err = assert_fails(
        &run(
            &dir,
            &[
                "cad",
                "build",
                "rocket",
                rocket_stl.to_str().unwrap(),
                "--params",
                rocket.to_str().unwrap(),
            ],
        ),
        "cad build rocket duplicate length_m",
    );
    assert!(
        err.contains("duplicate JSON key `length_m`"),
        "stderr: {err}"
    );
    assert!(!rocket_stl.exists(), "no STL written for refused params");

    // Controls: clean params build, a single escaped key builds, and
    // a wing flag still overrides the params file (the file's airfoil
    // code is invalid on its own, so a successful build proves the
    // flag won).
    let clean = write(
        &dir,
        "wing_clean.json",
        &format!(r#"{{"span_m":10.0,{wing_tail}"#),
    );
    let built = assert_ok(
        &run(
            &dir,
            &[
                "cad",
                "build",
                "wing",
                out_stl.to_str().unwrap(),
                "--params",
                clean.to_str().unwrap(),
            ],
        ),
        "cad build wing clean params",
    );
    assert_eq!(built["valid_for_solver"], true, "{built}");

    let single_escaped = write(
        &dir,
        "wing_escaped_key.json",
        &format!(r#"{{"span\u005fm":10.0,{wing_tail}"#),
    );
    let built = assert_ok(
        &run(
            &dir,
            &[
                "cad",
                "build",
                "wing",
                out_stl.to_str().unwrap(),
                "--params",
                single_escaped.to_str().unwrap(),
            ],
        ),
        "cad build wing single escaped key",
    );
    assert_eq!(built["valid_for_solver"], true, "{built}");

    let bad_code = write(
        &dir,
        "wing_bad_code.json",
        &format!(r#"{{"span_m":10.0,{wing_tail}"#).replace(
            "\"chord_points\":24}",
            "\"chord_points\":24,\"airfoil\":{\"kind\":\"naca4\",\"code\":\"ab12\"}}",
        ),
    );
    let built = assert_ok(
        &run(
            &dir,
            &[
                "cad",
                "build",
                "wing",
                out_stl.to_str().unwrap(),
                "--params",
                bad_code.to_str().unwrap(),
                "--airfoil",
                "2412",
            ],
        ),
        "cad build wing flag overrides params airfoil",
    );
    assert_eq!(built["valid_for_solver"], true, "{built}");
}

#[test]
fn cad_build_wing_applies_airfoil_and_incidence_flags() {
    // F8: `cad build wing --airfoil 2412 --root-incidence-deg ...
    // --tip-incidence-deg ...` lifts the section into the body report and the
    // builder winds outward with no validator auto-flip.
    let dir = temp_dir("cad-build-airfoil");
    let stl = dir.join("wing_2412.stl");
    let built = assert_ok(
        &run(
            &dir,
            &[
                "cad",
                "build",
                "wing",
                stl.to_str().unwrap(),
                "--airfoil",
                "2412",
                "--root-incidence-deg",
                "3",
                "--tip-incidence-deg",
                "-2",
            ],
        ),
        "cad build wing --airfoil 2412",
    );
    assert_eq!(built["valid_for_solver"], true, "{built}");
    assert_eq!(built["watertight"], true, "{built}");
    assert_eq!(built["normals_auto_flipped"], false, "{built}");
    assert!(
        built["repairs"].as_array().map(|a| a.is_empty()).unwrap_or(true),
        "repairs should be empty: {built}"
    );
    assert!(
        built["volume_m3"].as_f64().unwrap() > 0.0,
        "volume: {built}"
    );
    // Mixed signs of incidence must show in the z bounds around the datum.
    let z_min = built["bbox_min_m"][2].as_f64().unwrap();
    let z_max = built["bbox_max_m"][2].as_f64().unwrap();
    assert!(z_max > 0.0 && z_min < 0.0, "twisted bounds z {z_min}..{z_max}");

    // Invalid airfoil code refuses by name.
    let err = assert_fails(
        &run(
            &dir,
            &[
                "cad",
                "build",
                "wing",
                stl.to_str().unwrap(),
                "--airfoil",
                "ab12",
            ],
        ),
        "cad build wing bad airfoil code",
    );
    assert!(
        err.contains("airfoil") && err.contains("NACA 4-digit"),
        "stderr: {err}"
    );

    // Wing-only flags on another body kind refuse by name.
    let fus = dir.join("fus.stl");
    let err = assert_fails(
        &run(
            &dir,
            &[
                "cad",
                "build",
                "fuselage",
                fus.to_str().unwrap(),
                "--airfoil",
                "2412",
            ],
        ),
        "cad build fuselage --airfoil",
    );
    assert!(err.contains("apply only to wing bodies"), "stderr: {err}");
}

#[test]
fn cad_build_rocket_applies_geometry_and_barrowman_stability() {
    // F1: `cad build rocket` builds the parametric body (nose + tube + fins
    // + motor mount) with an exact X length, outward winding, and a labelled
    // Barrowman CP/static margin when CG and mass are given.
    let dir = temp_dir("cad-build-rocket");
    let stl = dir.join("rocket.stl");
    let built = assert_ok(
        &run(&dir, &["cad", "build", "rocket", stl.to_str().unwrap()]),
        "cad build rocket",
    );
    assert_eq!(built["valid_for_solver"], true, "{built}");
    assert_eq!(built["watertight"], true, "{built}");
    assert_eq!(built["normals_auto_flipped"], false, "{built}");
    assert!(
        built["repairs"].as_array().map(|a| a.is_empty()).unwrap_or(true),
        "repairs should be empty: {built}"
    );
    let x_min = built["bbox_min_m"][0].as_f64().unwrap();
    let x_max = built["bbox_max_m"][0].as_f64().unwrap();
    assert!(x_min.abs() < 1e-6, "nose tip at 0: {x_min}");
    assert!(
        (x_max - x_min - 1.0).abs() < 1e-6,
        "default rocket length {} vs 1.0",
        x_max - x_min
    );
    assert!(built["barrowman"]["cp_x_m"].as_f64().unwrap() > 0.0, "{built}");
    let label = built["barrowman"]["label"].as_str().unwrap();
    assert!(label.contains("Barrowman") && label.contains("not validated"));
    assert!(built.get("stability").is_none(), "no CG means no static margin: {built}");

    // CG + mass add a Barrowman static margin; the reference rocket sits in
    // the common 1-2 caliber stable band.
    let stable = assert_ok(
        &run(
            &dir,
            &[
                "cad",
                "build",
                "rocket",
                stl.to_str().unwrap(),
                "--cg-x",
                "0.6",
                "--mass",
                "0.5",
            ],
        ),
        "cad build rocket with CG and mass",
    );
    let margin = stable["stability"]["static_margin_calibers"].as_f64().unwrap();
    assert!(
        (1.0..=2.0).contains(&margin),
        "static margin {margin} cal not in 1..=2: {stable}"
    );
    assert_eq!(stable["stability"]["statically_stable"], true, "{stable}");
    let label = stable["stability"]["label"].as_str().unwrap();
    assert!(label.contains("Barrowman") && label.contains("not validated"));

    // Custom params: tangent-ogive nose, 3 fins, exact stated length.
    let params = write(
        &dir,
        "rocket_ogive3.json",
        r#"{"length_m":1.4,"body_diameter_m":0.12,"nose_shape":"ogive",
            "nose_length_m":0.35,"nose_stations":12,"body_axial_stations":8,
            "radial_points":24,"fin_count":3,"fin_root_chord_m":0.2,
            "fin_tip_chord_m":0.1,"fin_span_m":0.11,"fin_thickness_m":0.005,
            "motor_mount_length_m":0.3,"motor_mount_outer_diameter_m":0.07,
            "motor_mount_inner_diameter_m":0.06}"#,
    );
    let custom = assert_ok(
        &run(
            &dir,
            &[
                "cad",
                "build",
                "rocket",
                stl.to_str().unwrap(),
                "--params",
                params.to_str().unwrap(),
            ],
        ),
        "cad build rocket ogive 3 fins",
    );
    assert_eq!(custom["valid_for_solver"], true, "{custom}");
    assert_eq!(custom["watertight"], true, "{custom}");
    assert_eq!(custom["normals_auto_flipped"], false, "{custom}");
    let length = custom["bbox_max_m"][0].as_f64().unwrap()
        - custom["bbox_min_m"][0].as_f64().unwrap();
    assert!((length - 1.4).abs() < 1e-6, "custom length {length} vs 1.4");

    // Invalid rocket params refuse by field name (typo and bad fin count).
    let bad_fins = write(
        &dir,
        "rocket_bad_fins.json",
        r#"{"length_m":1.0,"body_diameter_m":0.1,"nose_shape":"conical",
            "nose_length_m":0.2,"nose_stations":10,"body_axial_stations":8,
            "radial_points":24,"fin_count":5,"fin_root_chord_m":0.15,
            "fin_tip_chord_m":0.075,"fin_span_m":0.08,"fin_thickness_m":0.004,
            "motor_mount_length_m":0.25,"motor_mount_outer_diameter_m":0.06,
            "motor_mount_inner_diameter_m":0.05}"#,
    );
    let err = assert_fails(
        &run(
            &dir,
            &[
                "cad",
                "build",
                "rocket",
                stl.to_str().unwrap(),
                "--params",
                bad_fins.to_str().unwrap(),
            ],
        ),
        "cad build rocket bad fin count",
    );
    assert!(err.contains("fin_count"), "stderr: {err}");

    let typo = write(
        &dir,
        "rocket_typo.json",
        r#"{"length_m":1.0,"length_mm":1000.0,"body_diameter_m":0.1,
            "nose_shape":"conical","nose_length_m":0.2,"nose_stations":10,
            "body_axial_stations":8,"radial_points":24,"fin_count":4,
            "fin_root_chord_m":0.15,"fin_tip_chord_m":0.075,"fin_span_m":0.08,
            "fin_thickness_m":0.004,"motor_mount_length_m":0.25,
            "motor_mount_outer_diameter_m":0.06,"motor_mount_inner_diameter_m":0.05}"#,
    );
    let err = assert_fails(
        &run(
            &dir,
            &[
                "cad",
                "build",
                "rocket",
                stl.to_str().unwrap(),
                "--params",
                typo.to_str().unwrap(),
            ],
        ),
        "cad build rocket typo params",
    );
    assert!(err.contains("length_mm"), "stderr: {err}");

    // Stability flags are rocket-only and need both values.
    let err = assert_fails(
        &run(
            &dir,
            &[
                "cad",
                "build",
                "wing",
                dir.join("w.stl").to_str().unwrap(),
                "--cg-x",
                "0.5",
                "--mass",
                "0.2",
            ],
        ),
        "cad build wing --cg-x",
    );
    assert!(err.contains("rocket"), "stderr: {err}");
    let out = run(
        &dir,
        &[
            "cad",
            "build",
            "rocket",
            stl.to_str().unwrap(),
            "--cg-x",
            "0.6",
        ],
    );
    assert_eq!(out.status.code(), Some(2), "stderr: {}", stderr(&out));
    assert!(
        stderr(&out).contains("--mass"),
        "stderr: {}",
        stderr(&out)
    );
}

#[test]
fn direct_solver_resource_caps_and_extremes_refuse_by_name() {
    // Adversarial cycle 8 hunt: absurd direct-command inputs were
    // accepted and ran unbounded (lbm/rans/opt/fsi), aborted on
    // allocation (struct optimize dense matrix), or returned
    // non-finite coefficients as JSON null (vlm-viscous span 1e308)
    // / wrapped incidence (vlm alpha 1e308). All refuse by name now,
    // before any solve.
    let dir = temp_dir("c8-caps");
    for (args, needle) in [
        (vec!["cfd", "lbm-external", "--res", "8", "--steps", "20000000"], "step budget"),
        (vec!["cfd", "rans-unstructured", "--iters", "100000000"], "MAX_RANS_ITERATIONS"),
        (vec!["cfd", "vlm-viscous", "--span", "1e308"], "span_m"),
        (vec!["vlm", "--alpha", "1e308"], "alpha_deg"),
        (vec!["vlm", "--span", "1e308"], "span_m"),
        (vec!["opt", "doe-nsga2", "--samples", "100000000"], "sample"),
        (vec!["opt", "doe-nsga2", "--generations", "100000000"], "generation"),
        (vec!["multiphysics", "fsi", "--steps", "100000000"], "sampled-speed"),
        (vec!["struct", "optimize", "--nx", "100000", "--ny", "100000"], "dense-stiffness"),
        (vec!["cluster", "partition", "--nx", "100000000", "--ranks", "100000000"], "rank"),
        (vec!["polar", "--airfoil", "0012", "--alpha-end", "1e308"], "-180..=180"),
        (vec!["lbm-bench", "--dim", "16", "--steps", "100000000"], "step budget"),
        // Cycle 9: materials curve samples allocated per sample
        // (0 was silently raised to 8); struct modes unbounded.
        (vec!["materials", "curve", "Al 7075-T6", "--samples", "100000000"], "--samples"),
        (vec!["materials", "curve", "Al 7075-T6", "--samples", "0"], "--samples"),
        // The library floors the sweep at 8 points (samples.max(8)),
        // so 1..=7 used to exit 0 with an 8-point sweep the caller
        // did not ask for; the CLI floor names that minimum.
        (vec!["materials", "curve", "Al 7075-T6", "--samples", "1"], "8..=100000"),
        (vec!["materials", "curve", "Al 7075-T6", "--samples", "7"], "8..=100000"),
        (vec!["struct", "modal", "cases/structures_cantilever/scene.json", "--modes", "100000000"], "--modes"),
        (vec!["struct", "buckling", "cases/structures_cantilever/scene.json", "--modes", "100000000"], "--modes"),
    ] {
        let err = assert_fails(&run(&dir, &args), "c8 cap refusal");
        assert!(err.contains(needle), "{args:?} stderr should name {needle}: {err}");
    }
    // Boundary control: --samples 8 is the library floor itself
    // and still runs.
    let materials = repo_path(&["materials"]);
    let materials_arg = materials.to_str().unwrap().to_string();
    let curve = assert_ok(
        &run(
            &dir,
            &["materials", "curve", "al_7075_t6", "--samples", "8", "--dir", &materials_arg],
        ),
        "materials curve --samples 8",
    );
    assert!(curve["points"].as_array().unwrap().len() >= 8, "{curve}");
    // At-cap / ordinary inputs still run.
    let out = assert_ok(&run(&dir, &["struct", "optimize", "--nx", "18", "--ny", "6"]), "struct optimize default");
    assert!(out["final_compliance_j"].as_f64().unwrap().is_finite(), "{out}");
}

#[test]
fn verify_cases_subset_runs_named_cases_labelled() {
    // Pipeline cycle 8: canonical/rigid groups were gate-only in the
    // suite (slow debug full run). A named case subset runs the same
    // full-size case code, labelled subset, skipped cases named.
    let repo = repo_path(&[]);
    let dir = temp_dir("c8-verify-cases");
    for (args, needle) in [
        (vec!["verify", "--group", "rigid", "--cases", ""], "--cases is empty"),
        (vec!["verify", "--group", "rigid", "--cases", "banana"], "unknown verify case 'banana'"),
        (vec!["verify", "--group", "rigid", "--cases", "poiseuille"], "belongs to group 'canonical'"),
        (vec!["verify", "--group", "rigid", "--cases", "rigid_free_fall,rigid_free_fall"], "twice"),
    ] {
        let err = assert_fails(&run(&dir, &args), "verify cases refusal");
        assert!(err.contains(needle), "{args:?} stderr should name {needle}: {err}");
    }
    let out = assert_ok(
        &run(&repo, &["verify", "--group", "rigid,canonical", "--cases", "rigid_free_fall,rigid_ccd_thin_wall,poiseuille"]),
        "verify case subset",
    );
    assert_eq!(out["mode"], "subset", "{out}");
    assert_eq!(out["all_green"], true, "{out}");
    assert_eq!(
        out["selected_cases"],
        serde_json::json!(["rigid_free_fall", "rigid_ccd_thin_wall", "poiseuille"]),
        "{out}"
    );
    let skipped = out["skipped_cases"].as_array().unwrap();
    assert!(skipped.iter().any(|c| c == "rigid_resting"), "{out}");
    assert!(skipped.iter().any(|c| c == "blasius"), "{out}");
    assert_eq!(out["rigid_verification"]["cases"].as_array().unwrap().len(), 2, "{out}");
    assert_eq!(out["canonical_verification"]["cases"].as_array().unwrap().len(), 1, "{out}");
    // --list-groups names the case ids.
    let listed = assert_ok(&run(&dir, &["verify", "--list-groups"]), "verify --list-groups");
    let rigid = listed["groups"].as_array().unwrap().iter().find(|g| g["name"] == "rigid").unwrap();
    assert!(rigid["cases"].as_array().unwrap().iter().any(|c| c == "rigid_free_fall"), "{listed}");
}

// ---------------------------------------------------------------------------
// Extensions (Mods.md §5): the CLI surface an agent parses
// ---------------------------------------------------------------------------

/// A scene that asks a named extension for its answer.
fn write_extension_scene(dir: &Path, ext_id: &str) {
    std::fs::write(
        dir.join("scene.json"),
        format!(
            r#"{{
  "schema_version": "0.1.0",
  "case_name": "cli-ext-run",
  "operating_point": {{ "angle_of_attack_deg": 3.0, "reynolds_number": 1000000.0 }},
  "solver": {{ "kind": "extension", "extension": "{ext_id}", "params": {{}} }}
}}"#
        ),
    )
    .expect("write the extension scene");
}

/// `ext list` names the WASM engine and the first-party slot table, and boots
/// nothing.
///
/// The engine is a property of the binary, not of the listing, so it is
/// reported either way; `booted: false` is what keeps a query from compiling
/// modules or starting child processes as a side effect.
#[test]
fn ext_list_names_the_engine_and_the_first_party_slot_table() {
    let dir = temp_dir("ext-list");
    let out = run(&dir, &["ext", "list"]);
    let report = assert_ok(&out, "ext list");
    assert_eq!(report["booted"], false, "a listing must not boot the profile");
    let engine = report["wasm_engine"].as_str().expect("wasm_engine");
    assert!(engine.starts_with("wasmi"), "{engine}");
    assert_eq!(
        report["capabilities"]
            .as_array()
            .expect("capabilities is a list")
            .len(),
        56,
        "the standard build carries one slot per first-party capability"
    );
    let caps = report["capabilities"].as_array().expect("list");
    assert!(
        caps.iter()
            .any(|c| c["address"] == "solver:builtin.structures"),
        "structures is a first-party solver slot"
    );
    assert!(
        caps.iter()
            .any(|c| c["address"] == "vcs:builtin.integrity"),
        "the vcs capability kind carries its first-party slots"
    );
    assert!(
        report["extensions"].as_array().expect("list").is_empty(),
        "a fresh project has no mods"
    );
    assert_eq!(report["loaded_count"], 0);
    let _ = std::fs::remove_dir_all(&dir);
}

/// `ext run` loads, solves through the extension, unloads, and prints the counts
/// that prove each step happened.
///
/// The scene's `solver` names the extension, so this also proves the run reached
/// the host: a core-only process that never loaded it refuses by name instead.
#[test]
fn ext_run_loads_solves_and_unloads_with_the_counts_that_prove_it() {
    let dir = temp_dir("ext-run");
    let scaffold = run(
        &dir,
        &[
            "ext",
            "scaffold",
            "user.probe",
            "--out",
            "ext-root/user.probe",
            "--kind",
            "solver",
            "--author",
            "Ada Lovelace",
        ],
    );
    assert_ok(&scaffold, "ext scaffold");
    let manifest = std::fs::read_to_string(dir.join("ext-root/user.probe/extension.json"))
        .expect("scaffolded manifest");
    assert!(manifest.contains("\"Ada Lovelace\""), "{manifest}");
    let module = std::fs::read_to_string(dir.join("ext-root/user.probe/mod.rn"))
        .expect("scaffolded module");
    assert!(
        module.starts_with("// Copyright (c) 2026 Ada Lovelace."),
        "{module}"
    );
    std::fs::write(
        dir.join("ext-root/user.probe/mod.rn"),
        "pub fn main() {\n    #{ \"cl\": 0.42, \"cd\": 0.013, \"cm\": -0.05 }\n}\n",
    )
    .expect("write the mod's answer");
    write_extension_scene(&dir, "user.probe");

    let out = run(
        &dir,
        &[
            "--profile",
            "core",
            "--ext-dir",
            "ext-root",
            "ext",
            "run",
            "scene.json",
            "--load",
            "user.probe",
        ],
    );
    let report = assert_ok(&out, "ext run");
    let life = &report["lifecycle"];
    assert_eq!(life["profile"], "core");
    assert_eq!(life["loaded_at_boot"], 0, "a core profile loads nothing alone");
    assert_eq!(life["loaded_after_load"], 1);
    assert_eq!(life["unloaded"][0], "user.probe");
    assert_eq!(life["loaded_at_end"], 0, "the baseline must be restored");
    assert_eq!(report["receipt"]["solver"], "extension:user.probe");
    assert_eq!(report["results"]["extension_solver"]["cl"], 0.42);
    assert_eq!(
        report["receipt"]["extensions_applied"][0]["id"], "user.probe",
        "provenance must name the mod that answered"
    );

    let kept = run(
        &dir,
        &[
            "--profile",
            "core",
            "--ext-dir",
            "ext-root",
            "ext",
            "run",
            "scene.json",
            "--load",
            "user.probe",
            "--keep",
        ],
    );
    let report = assert_ok(&kept, "ext run --keep");
    assert_eq!(report["lifecycle"]["loaded_at_end"], 1);
    assert!(report["lifecycle"]["unloaded"]
        .as_array()
        .expect("unloaded")
        .is_empty());

    // A duplicate `--load` is one load, not two: `registry.load` is
    // idempotent but `unload` is not, so recording the id twice made the
    // second unload fail after the solve and discard the receipt.
    let dup = run(
        &dir,
        &[
            "--profile",
            "core",
            "--ext-dir",
            "ext-root",
            "ext",
            "run",
            "scene.json",
            "--load",
            "user.probe",
            "--load",
            "user.probe",
        ],
    );
    let report = assert_ok(&dup, "ext run duplicate --load");
    let life = &report["lifecycle"];
    assert_eq!(
        life["loaded_by_this_command"],
        serde_json::json!(["user.probe"])
    );
    assert_eq!(life["unloaded"], serde_json::json!(["user.probe"]));
    assert_eq!(life["loaded_after_load"], 1);
    assert_eq!(life["loaded_at_end"], 0);
    assert_eq!(report["receipt"]["solver"], "extension:user.probe");
    assert_eq!(report["results"]["extension_solver"]["cl"], 0.42);

    let dup_kept = run(
        &dir,
        &[
            "--profile",
            "core",
            "--ext-dir",
            "ext-root",
            "ext",
            "run",
            "scene.json",
            "--load",
            "user.probe",
            "--load",
            "user.probe",
            "--keep",
        ],
    );
    let report = assert_ok(&dup_kept, "ext run duplicate --load --keep");
    let life = &report["lifecycle"];
    assert_eq!(
        life["loaded_by_this_command"],
        serde_json::json!(["user.probe"])
    );
    assert_eq!(life["unloaded"], serde_json::json!([]));
    assert_eq!(life["loaded_at_end"], 1);

    // `--load` naming an extension the boot profile already loaded
    // must not unload it at the end: this command did not load it, so
    // the boot baseline is restored by leaving it loaded.
    for (label, args, profile) in [
        (
            "ext run --ext boot-loaded --load",
            vec![
                "--ext",
                "user.probe",
                "--ext-dir",
                "ext-root",
                "ext",
                "run",
                "scene.json",
                "--load",
                "user.probe",
            ],
            "selective(user.probe)",
        ),
        (
            "ext run standard boot-loaded --load",
            vec![
                "--ext-dir",
                "ext-root",
                "ext",
                "run",
                "scene.json",
                "--load",
                "user.probe",
            ],
            "standard",
        ),
    ] {
        let out = run(&dir, &args);
        let report = assert_ok(&out, label);
        let life = &report["lifecycle"];
        assert_eq!(life["profile"], profile, "{label}");
        assert_eq!(life["loaded_at_boot"], 1, "{label}");
        assert_eq!(
            life["loaded_by_this_command"],
            serde_json::json!([]),
            "{label}"
        );
        assert_eq!(life["loaded_after_load"], 1, "{label}");
        assert_eq!(life["unloaded"], serde_json::json!([]), "{label}");
        assert_eq!(life["loaded_at_end"], 1, "{label}");
        assert_eq!(
            report["receipt"]["solver"], "extension:user.probe",
            "{label}"
        );
        assert_eq!(report["results"]["extension_solver"]["cl"], 0.42, "{label}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// `verify --ext <id>` runs that extension's gate and nothing else changes.
///
/// Without `--ext` no host is booted, so a mod sitting in `extensions/` cannot
/// alter a core verdict and the report has no `extensions` key at all.
#[test]
fn verify_runs_an_extensions_gate_under_ext_and_only_under_ext() {
    let dir = temp_dir("ext-verify");
    let scaffold = run(
        &dir,
        &[
            "ext",
            "scaffold",
            "user.gate",
            "--out",
            "ext-root/user.gate",
            "--kind",
            "verify_gate",
        ],
    );
    assert_ok(&scaffold, "scaffold a verify gate");
    std::fs::write(
        dir.join("ext-root/user.gate/mod.rn"),
        "pub fn main() {\n    #{ \"passed\": true, \"detail\": \"the sandbox counted\" }\n}\n",
    )
    .expect("write the gate");

    let plain = run(
        &dir,
        &["verify", "--group", "canonical", "--cases", "poiseuille"],
    );
    let report = assert_ok(&plain, "verify without --ext");
    assert!(
        report.get("extensions").is_none(),
        "an unmodded verify must not grow a key"
    );

    let gated = run(
        &dir,
        &[
            "--ext-dir",
            "ext-root",
            "verify",
            "--ext",
            "user.gate",
            "--group",
            "canonical",
            "--cases",
            "poiseuille",
        ],
    );
    let report = assert_ok(&gated, "verify --ext");
    assert_eq!(report["extensions"]["all_green"], true);
    let gate = &report["extensions"]["gates"][0];
    assert_eq!(gate["checked"], true);
    assert_eq!(gate["skipped"], false);
    assert_eq!(gate["passed"], true);
    assert_eq!(gate["address"], "verify_gate:user.gate.main");
    assert!(report["all_green"].as_bool().expect("all_green"));
    let _ = std::fs::remove_dir_all(&dir);
}

/// A mod cannot claim to edit a sealed core invariant, and the refusal names it.
#[test]
fn ext_scaffold_refuses_a_target_that_is_a_sealed_core_invariant() {
    let dir = temp_dir("ext-sealed");
    let out = run(
        &dir,
        &[
            "ext",
            "scaffold",
            "user.sneaky",
            "--out",
            "ext-root/user.sneaky",
            "--kind",
            "preflight",
            "--mode",
            "override",
            "--target",
            "preflight:bad_reynolds",
        ],
    );
    let text = format!("{}\n{}", stdout(&out), stderr(&out));
    assert!(
        !out.status.success(),
        "a sealed target must be refused, got:\n{text}"
    );
    assert!(text.contains("sealed"), "the refusal must say sealed:\n{text}");
    assert!(
        text.contains("bad_reynolds"),
        "the refusal must name the target:\n{text}"
    );
    assert!(
        !dir.join("ext-root/user.sneaky/extension.json").exists(),
        "a refused scaffold must write nothing"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// A manifest the loader refuses is still reported by the default `ext list`.
///
/// Before this, discovery refusals were read off the boot report, which is
/// `None` unless `--boot` is passed: a directory with a UTF-8 BOM manifest was
/// counted as "found 5" while the sixth was silently gone. A user who has just
/// written a mod needs to see the refusal in the plain listing, with the fix.
#[test]
fn ext_list_reports_a_refused_manifest_without_booting() {
    let dir = temp_dir("ext-rejected");
    // A valid mod beside a broken one, so the report has to keep both facts.
    let good = run(
        &dir,
        &[
            "ext", "scaffold", "user.good", "--out", "ext-root/user.good", "--kind", "solver",
        ],
    );
    assert_ok(&good, "scaffold the good mod");
    std::fs::create_dir_all(dir.join("ext-root/user.broken")).expect("create the broken dir");
    // A UTF-8 BOM is a legal character and an illegal JSON prefix.
    std::fs::write(
        dir.join("ext-root/user.broken/extension.json"),
        "\u{feff}{\"id\": \"user.broken\"}",
    )
    .expect("write the BOM manifest");

    let out = run(&dir, &["--ext-dir", "ext-root", "ext", "list"]);
    let report = assert_ok(&out, "ext list with a refused manifest");
    assert_eq!(report["booted"], false, "the listing still must not boot");
    let rejected = report["rejected_manifests"]
        .as_array()
        .expect("rejected_manifests is a list");
    assert_eq!(rejected.len(), 1, "{report}");
    let id = rejected[0]["id"].as_str().expect("the refused path");
    assert!(id.contains("user.broken"), "{id}");
    let reason = rejected[0]["reason"].as_str().expect("the reason");
    assert!(
        reason.contains("byte-order mark"),
        "the refusal must name the BOM, not a JSON column: {reason}"
    );
    let ids: Vec<&str> = report["extensions"]
        .as_array()
        .expect("extensions")
        .iter()
        .filter_map(|e| e["id"].as_str())
        .collect();
    assert!(
        ids.contains(&"user.good"),
        "a refused manifest must not hide the ones that load: {ids:?}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// Scaffold a Rune `solver` capability at `<root>/<id>` whose `main` returns
/// the given Rune object literal body.
fn scaffold_rune_solver(dir: &Path, root: &str, id: &str, answer: &str) {
    let rel = format!("{root}/{id}");
    let out = run(
        dir,
        &[
            "ext",
            "scaffold",
            id,
            "--out",
            rel.as_str(),
            "--kind",
            "solver",
        ],
    );
    assert_ok(&out, "ext scaffold");
    std::fs::write(
        dir.join(format!("{rel}/mod.rn")),
        format!("pub fn main() {{\n    #{answer}\n}}\n"),
    )
    .expect("write the mod's answer");
}

const PROBE_ANSWER: &str = "{ \"cl\": 0.42, \"cd\": 0.013, \"cm\": -0.05 }";

/// Cargo build flags are refused where the backend never runs cargo (and
/// `--wasm-target` where it never targets WASM), instead of exiting 0,
/// rewriting pins, and silently dropping every flag the user passed.
#[test]
fn ext_build_refuses_cargo_flags_the_backend_ignores() {
    let dir = temp_dir("ext-build-cargo-flags");
    scaffold_rune_solver(&dir, "ext-root", "user.probe", PROBE_ANSWER);

    // Positive control: a plain Rune build succeeds.
    let out = run(&dir, &["ext", "build", "ext-root/user.probe"]);
    assert_ok(&out, "plain ext build of a rune mod");
    let manifest = dir.join("ext-root/user.probe/extension.json");
    let snapshot = std::fs::read(&manifest).expect("read manifest after plain build");

    // Every cargo flag at once: refused, each flag and the backend named,
    // and the manifest (pins included) untouched.
    let out = run(
        &dir,
        &[
            "ext",
            "build",
            "ext-root/user.probe",
            "--debug",
            "--cargo",
            "nonexistent-cargo-xyz",
            "--target-dir",
            "some-target-dir",
            "--wasm-target",
            "wasm32-wasip1",
            "--offline",
        ],
    );
    let err = assert_fails(&out, "ext build of a rune mod with cargo flags");
    for flag in [
        "--debug",
        "--cargo",
        "--target-dir",
        "--wasm-target",
        "--offline",
    ] {
        assert!(err.contains(flag), "refusal must name {flag}: {err}");
    }
    assert!(err.contains("rune"), "refusal must name the backend: {err}");
    assert_eq!(
        std::fs::read(&manifest).expect("read manifest after refused build"),
        snapshot,
        "a refused build must not rewrite extension.json"
    );

    // A native build honours the other cargo flags but never
    // `--wasm-target`: refused naming that flag, before cargo runs (the
    // nonexistent cargo proves the refusal comes first).
    let out = run(
        &dir,
        &[
            "ext",
            "scaffold",
            "user.native",
            "--out",
            "ext-root/user.native",
            "--backend",
            "native",
            "--kind",
            "solver",
        ],
    );
    assert_ok(&out, "ext scaffold native");
    let out = run(
        &dir,
        &[
            "ext",
            "build",
            "ext-root/user.native",
            "--wasm-target",
            "wasm32-wasip1",
            "--cargo",
            "nonexistent-cargo-xyz",
        ],
    );
    let err = assert_fails(&out, "ext build of a native mod with --wasm-target");
    assert!(
        err.contains("--wasm-target"),
        "refusal must name --wasm-target: {err}"
    );
    assert!(err.contains("native"), "refusal must name the backend: {err}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// `--ext` naming an id discovery never found, and a profile/`--ext` conflict,
/// are refused naming the id and the fix; the positive control answers.
#[test]
fn ext_flag_refusals_and_profile_conflicts_name_the_id_and_the_fix() {
    let dir = temp_dir("ext-flags");
    scaffold_rune_solver(&dir, "ext-root", "user.probe", PROBE_ANSWER);

    // A typo in `--ext` must name the id and where the list lives.
    let out = run(
        &dir,
        &[
            "--ext-dir",
            "ext-root",
            "--ext",
            "user.missing",
            "ext",
            "call",
            "solver:user.probe.main",
        ],
    );
    let err = assert_fails(&out, "ext call with an unknown --ext");
    assert!(err.contains("user.missing"), "{err}");
    assert!(err.contains("discovery did not find"), "{err}");
    assert!(err.contains("--ext user.missing"), "{err}");
    assert!(err.contains("ext list"), "{err}");

    // `--profile core` loads nothing, so combining it with `--ext` is refused
    // before discovery rather than silently loading the lone id.
    let out = run(
        &dir,
        &["--profile", "core", "--ext", "user.probe", "ext", "list"],
    );
    let err = assert_fails(&out, "core profile combined with --ext");
    assert!(err.contains("core"), "{err}");
    assert!(err.contains("user.probe"), "{err}");
    assert!(err.contains("cannot be combined"), "{err}");

    // Positive control: `--ext` naming a discovered mod loads it and the call
    // answers with the mod's own numbers.
    let out = run(
        &dir,
        &[
            "--ext-dir",
            "ext-root",
            "--ext",
            "user.probe",
            "ext",
            "call",
            "solver:user.probe.main",
        ],
    );
    let report = assert_ok(&out, "ext call with --ext loading the mod");
    assert_eq!(report["answer"]["cl"], 0.42);
    assert_eq!(report["loaded_count"], 1);
    let _ = std::fs::remove_dir_all(&dir);
}

/// `ext disable` then `load` is refused with the `enable` recipe, `unload` of
/// something not loaded says there is nothing to unload, and every verb names
/// a never-discovered id with the same remedy.
#[test]
fn ext_disable_blocks_load_and_unknown_ids_are_named() {
    let dir = temp_dir("ext-disable");
    scaffold_rune_solver(&dir, "ext-root", "user.probe", PROBE_ANSWER);

    // Freshly discovered and never loaded: unload refuses with a state, not a
    // panic, and says there is nothing to unload.
    let out = run(
        &dir,
        &[
            "--profile",
            "core",
            "--ext-dir",
            "ext-root",
            "ext",
            "unload",
            "user.probe",
        ],
    );
    let err = assert_fails(&out, "ext unload on a discovered-only mod");
    assert!(err.contains("discovered"), "{err}");
    assert!(err.contains("not running"), "{err}");
    assert!(err.contains("nothing to unload"), "{err}");

    let out = run(
        &dir,
        &["--ext-dir", "ext-root", "ext", "disable", "user.probe"],
    );
    let report = assert_ok(&out, "ext disable");
    assert_eq!(report["action"], "disable");
    assert_eq!(report["extension"]["state"], "disabled");
    assert!(
        dir.join("ext-root/user.probe/extension.disabled").is_file(),
        "disable writes the marker file so the next process sees the state"
    );

    // A disabled mod is discovered, not loadable, and the refusal says how to
    // reverse it.
    let out = run(&dir, &["--ext-dir", "ext-root", "ext", "load", "user.probe"]);
    let err = assert_fails(&out, "ext load on a disabled mod");
    assert!(err.contains("disabled"), "{err}");
    assert!(err.contains("ext enable user.probe"), "{err}");

    // Still not running, and the state named is now `disabled`.
    let out = run(
        &dir,
        &[
            "--profile",
            "core",
            "--ext-dir",
            "ext-root",
            "ext",
            "unload",
            "user.probe",
        ],
    );
    let err = assert_fails(&out, "ext unload on a disabled mod");
    assert!(err.contains("disabled"), "{err}");
    assert!(err.contains("nothing to unload"), "{err}");

    // enable clears the marker and load works again.
    let out = run(
        &dir,
        &["--ext-dir", "ext-root", "ext", "enable", "user.probe"],
    );
    let report = assert_ok(&out, "ext enable");
    assert_eq!(report["action"], "enable");
    assert_eq!(report["extension"]["state"], "discovered");
    assert!(
        !dir.join("ext-root/user.probe/extension.disabled").exists(),
        "enable removes the marker rather than only flipping a flag"
    );

    let out = run(&dir, &["--ext-dir", "ext-root", "ext", "load", "user.probe"]);
    let report = assert_ok(&out, "ext load after enable");
    assert_eq!(report["extension"]["state"], "loaded");
    assert_eq!(report["loaded_count"], 1);

    // Positive control for unload: booting loads it, unload pops it back to
    // discovered and the loaded count returns to zero.
    let out = run(
        &dir,
        &["--ext-dir", "ext-root", "ext", "unload", "user.probe"],
    );
    let report = assert_ok(&out, "ext unload a loaded mod");
    assert_eq!(report["action"], "unload");
    assert_eq!(report["state_before"], "loaded");
    assert_eq!(report["extension"]["state"], "discovered");
    assert_eq!(report["loaded_count"], 0);

    // A never-discovered id is named by every verb, with the same remedy.
    for verb in ["load", "unload", "enable", "disable", "reload"] {
        let out = run(&dir, &["--ext-dir", "ext-root", "ext", verb, "user.ghost"]);
        let err = assert_fails(&out, &format!("ext {verb} on an unknown id"));
        assert!(err.contains("user.ghost"), "ext {verb}: {err}");
        assert!(err.contains("not known to this host"), "ext {verb}: {err}");
        assert!(err.contains("ext list"), "ext {verb}: {err}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// Calling a capability that is not loaded names the discovered extension that
/// declares it and the `ext load` command, instead of "no such capability".
#[test]
fn ext_call_before_load_names_the_discovered_extension_and_its_load_command() {
    let dir = temp_dir("ext-call-unloaded");
    scaffold_rune_solver(&dir, "ext-root", "user.probe", PROBE_ANSWER);

    // Full address, nothing loaded (core profile discovers only).
    let out = run(
        &dir,
        &[
            "--profile",
            "core",
            "--ext-dir",
            "ext-root",
            "ext",
            "call",
            "solver:user.probe.main",
        ],
    );
    let err = assert_fails(&out, "ext call before load");
    assert!(err.contains("solver:user.probe.main"), "{err}");
    assert!(err.contains("user.probe"), "{err}");
    assert!(err.contains("discovered"), "{err}");
    assert!(err.contains("ext load user.probe"), "{err}");

    // The bare-id shorthand resolves to the same provider message.
    let out = run(
        &dir,
        &[
            "--profile",
            "core",
            "--ext-dir",
            "ext-root",
            "ext",
            "call",
            "user.probe.main",
        ],
    );
    let err = assert_fails(&out, "ext call by bare id before load");
    assert!(err.contains("user.probe"), "{err}");
    assert!(err.contains("ext load user.probe"), "{err}");

    // An address no extension declares is refused as such, not as "not loaded".
    let out = run(
        &dir,
        &[
            "--profile",
            "core",
            "--ext-dir",
            "ext-root",
            "ext",
            "call",
            "solver:user.ghost.main",
        ],
    );
    let err = assert_fails(&out, "ext call to an unknown address");
    assert!(err.contains("solver:user.ghost.main"), "{err}");
    assert!(
        err.contains("no discovered extension declares this address"),
        "{err}"
    );

    // Positive control: loading the mod makes the same call answer.
    let out = run(
        &dir,
        &[
            "--ext-dir",
            "ext-root",
            "--ext",
            "user.probe",
            "ext",
            "call",
            "solver:user.probe.main",
        ],
    );
    let report = assert_ok(&out, "ext call after load");
    assert_eq!(report["answer"]["cl"], 0.42);
    assert_eq!(report["loaded_count"], 1);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Duplicate keys in `ext call` arguments are refused before the boot:
/// serde would keep only the last, so the mod would receive arguments
/// the caller did not write, with no error anywhere.
#[test]
fn ext_call_refuses_duplicate_json_keys_in_arguments() {
    let dir = temp_dir("ext-call-dup-args");
    scaffold_rune_solver(&dir, "ext-root", "user.probe", PROBE_ANSWER);
    let call = |extra: &[&str]| {
        let mut argv = vec![
            "--ext-dir",
            "ext-root",
            "--ext",
            "user.probe",
            "ext",
            "call",
            "solver:user.probe.main",
        ];
        argv.extend_from_slice(extra);
        run(&dir, &argv)
    };

    // A repeated top-level key names the address, the key, and where
    // it repeats, without echoing the arguments back.
    let out = call(&["--args", "{\"alpha\":1,\"alpha\":2}"]);
    let err = assert_fails(&out, "ext call with duplicate --args keys");
    assert!(err.contains("solver:user.probe.main"), "{err}");
    assert!(err.contains("duplicate JSON key `alpha`"), "{err}");
    assert!(err.contains("line 1, column 12"), "{err}");

    // Nested duplicates and an escaped spelling of the same key are
    // refused too.
    let out = call(&["--args", "{\"outer\":{\"alpha\":1,\"alpha\":2}}"]);
    let err = assert_fails(&out, "ext call with nested duplicate --args keys");
    assert!(err.contains("duplicate JSON key `alpha`"), "{err}");
    let out = call(&["--args", "{\"alpha\":1,\"alph\\u0061\":2}"]);
    let err = assert_fails(&out, "ext call with escaped duplicate --args key");
    assert!(err.contains("duplicate JSON key `alpha`"), "{err}");

    // Legal controls all answer with the mod's own numbers: a single
    // key, no arguments at all, the same key in sibling objects,
    // duplicate-looking text inside a string value, and unique keys
    // read from --args-file.
    for (label, extra) in [
        ("single key", vec!["--args", "{\"alpha\":1}"]),
        ("no args", vec![]),
        (
            "sibling nested same key",
            vec!["--args", "{\"a\":{\"alpha\":1},\"b\":{\"alpha\":2}}"],
        ),
        (
            "dup-looking string value",
            vec!["--args", "{\"note\":\"{\\\"a\\\":1,\\\"a\\\":2}\"}"],
        ),
    ] {
        let out = call(&extra);
        let report = assert_ok(&out, label);
        assert_eq!(report["answer"]["cl"], 0.42, "{label}");
    }
    std::fs::write(dir.join("args.json"), "{\"alpha\":1,\"beta\":2}").expect("write args file");
    let out = call(&["--args-file", "args.json"]);
    let report = assert_ok(&out, "--args-file with unique keys");
    assert_eq!(report["answer"]["cl"], 0.42);
    let _ = std::fs::remove_dir_all(&dir);
}

/// `reload` on a discovered but never-loaded mod loads it, and the report says
/// what state it came from instead of implying it had been running.
#[test]
fn ext_reload_of_a_discovered_but_never_loaded_mod_loads_it() {
    let dir = temp_dir("ext-reload-discovered");
    scaffold_rune_solver(&dir, "ext-root", "user.probe", PROBE_ANSWER);

    let out = run(
        &dir,
        &[
            "--profile",
            "core",
            "--ext-dir",
            "ext-root",
            "ext",
            "reload",
            "user.probe",
        ],
    );
    let report = assert_ok(&out, "ext reload on a never-loaded mod");
    assert_eq!(report["action"], "reload");
    assert_eq!(report["state_before"], "discovered");
    assert_eq!(report["extension"]["state"], "loaded");
    assert_eq!(report["loaded_count"], 1);
    assert_eq!(report["loaded"][0], "user.probe");
    let _ = std::fs::remove_dir_all(&dir);
}

/// `ext validate` walks every `--ext-dir` root, includes manifests discovery
/// refused, accepts an id found in any root, and names a typo'd root.
#[test]
fn ext_validate_checks_every_root_and_includes_refused_manifests() {
    let dir = temp_dir("ext-validate-roots");
    scaffold_rune_solver(&dir, "root-a", "user.alpha", "{ \"cl\": 0.42 }");
    scaffold_rune_solver(&dir, "root-b", "user.beta", "{ \"cl\": 0.42 }");
    std::fs::create_dir_all(dir.join("root-b/user.broken")).expect("create broken dir");
    std::fs::write(
        dir.join("root-b/user.broken/extension.json"),
        "\u{feff}{\"id\": \"user.broken\"}",
    )
    .expect("write the broken manifest");

    // With no id, every root is walked and a refused manifest is validated too:
    // `valid` cannot be true while a broken one sits beside the valid two.
    let out = run(
        &dir,
        &[
            "--ext-dir",
            "root-a",
            "--ext-dir",
            "root-b",
            "ext",
            "validate",
        ],
    );
    let stderr_text = assert_fails(&out, "ext validate with a broken manifest");
    let report = stdout_json(&out);
    assert_eq!(report["valid"], false, "{report}");
    assert_eq!(report["checked"], 3, "{report}");
    let rows = report["extensions"].as_array().expect("rows");
    let row = |id: &str| {
        rows.iter()
            .find(|r| r["id"] == id)
            .unwrap_or_else(|| panic!("missing row {id}: {report}"))
    };
    assert_eq!(row("user.alpha")["valid"], true, "{report}");
    assert_eq!(row("user.beta")["valid"], true, "{report}");
    assert_eq!(row("user.broken")["valid"], false, "{report}");
    assert!(
        row("user.broken")["error"]
            .as_str()
            .expect("error")
            .contains("byte-order mark"),
        "{report}"
    );
    assert!(stderr_text.contains("failed validation"), "{stderr_text}");

    // Asking about the refused id by name routes to its directory instead of
    // "not found".
    let out = run(
        &dir,
        &[
            "--ext-dir",
            "root-a",
            "--ext-dir",
            "root-b",
            "ext",
            "validate",
            "user.broken",
        ],
    );
    let _ = assert_fails(&out, "ext validate a refused id");
    let report = stdout_json(&out);
    assert_eq!(report["checked"], 1, "{report}");
    assert_eq!(report["extensions"][0]["id"], "user.broken");
    assert_eq!(report["extensions"][0]["valid"], false);
    assert!(report["extensions"][0]["error"]
        .as_str()
        .expect("error")
        .contains("byte-order mark"));

    // Positive control: an id is found across roots.
    let out = run(
        &dir,
        &[
            "--ext-dir",
            "root-a",
            "--ext-dir",
            "root-b",
            "ext",
            "validate",
            "user.alpha",
        ],
    );
    let report = assert_ok(&out, "ext validate a valid id across roots");
    assert_eq!(report["valid"], true);
    assert_eq!(report["checked"], 1);
    assert_eq!(report["extensions"][0]["id"], "user.alpha");

    scaffold_rune_solver(&dir, "root-c", "user.gamma", "{ \"cl\": 0.42 }");
    let out = run(
        &dir,
        &[
            "--ext-dir",
            "root-a",
            "--ext-dir",
            "root-c",
            "ext",
            "validate",
        ],
    );
    let report = assert_ok(&out, "ext validate across two valid roots");
    assert_eq!(report["valid"], true);
    assert_eq!(report["checked"], 2, "{report}");

    // A typo in --ext-dir is named, not read as "nothing found".
    let out = run(&dir, &["--ext-dir", "root-missing", "ext", "list"]);
    let err = assert_fails(&out, "ext list with a missing --ext-dir");
    assert!(err.contains("root-missing"), "{err}");
    assert!(err.contains("is not a directory"), "{err}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// `ext inspect` on a manifest discovery refused names the refusal instead of
/// answering "not known to this host".
#[test]
fn ext_inspect_on_a_refused_manifest_names_the_refusal() {
    let dir = temp_dir("ext-inspect-refused");
    scaffold_rune_solver(&dir, "ext-root", "user.good", PROBE_ANSWER);
    std::fs::create_dir_all(dir.join("ext-root/user.broken")).expect("create broken dir");
    std::fs::write(
        dir.join("ext-root/user.broken/extension.json"),
        "\u{feff}{\"id\": \"user.broken\"}",
    )
    .expect("write the broken manifest");

    let out = run(
        &dir,
        &["--ext-dir", "ext-root", "ext", "inspect", "user.broken"],
    );
    let err = assert_fails(&out, "ext inspect on a refused manifest");
    assert!(err.contains("user.broken"), "{err}");
    assert!(err.contains("refused at discovery"), "{err}");
    assert!(err.contains("byte-order mark"), "{err}");
    assert!(err.contains("ext list"), "{err}");

    // The same refusal reaches `load`, so nobody is left thinking the mod is
    // missing rather than broken.
    let out = run(
        &dir,
        &["--ext-dir", "ext-root", "ext", "load", "user.broken"],
    );
    let err = assert_fails(&out, "ext load on a refused manifest");
    assert!(err.contains("user.broken"), "{err}");
    assert!(err.contains("byte-order mark"), "{err}");

    // Positive control: a valid mod still inspects.
    let out = run(
        &dir,
        &["--ext-dir", "ext-root", "ext", "inspect", "user.good"],
    );
    let report = assert_ok(&out, "ext inspect a valid mod");
    assert_eq!(report["detail"]["summary"]["id"], "user.good");
    assert_eq!(report["detail"]["summary"]["state"], "discovered");
    let _ = std::fs::remove_dir_all(&dir);
}

/// `--profile`/`--ext` select which extensions a booted host loads;
/// `ext inspect` never loads: it discovers (honouring `--ext-dir`
/// roots) and reads one manifest. So `--ext banana ext inspect
/// user.probe` used to exit 0 with the detail, and `--profile core`
/// likewise inspected what the core profile would not load. Refuse
/// each by name.
#[test]
fn ext_inspect_refuses_profile_and_ext_flags_by_name() {
    let dir = temp_dir("ext-inspect-ext-flags");
    scaffold_rune_solver(&dir, "ext-root", "user.probe", PROBE_ANSWER);
    for (args, flag) in [
        (
            vec![
                "--ext",
                "banana",
                "--ext-dir",
                "ext-root",
                "ext",
                "inspect",
                "user.probe",
            ],
            "--ext (banana)",
        ),
        (
            vec![
                "--profile",
                "core",
                "--ext-dir",
                "ext-root",
                "ext",
                "inspect",
                "user.probe",
            ],
            "--profile (core)",
        ),
    ] {
        let out = run(&dir, &args);
        let err = assert_fails(&out, "ext inspect with selection flag");
        for name in [flag, "ext inspect"] {
            assert!(err.contains(name), "{args:?} stderr names {name}: {err}");
        }
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Combined flags are all named in one refusal, not one at a time.
    let out = run(
        &dir,
        &[
            "--profile",
            "core",
            "--ext",
            "banana",
            "--ext-dir",
            "ext-root",
            "ext",
            "inspect",
            "user.probe",
        ],
    );
    let err = assert_fails(&out, "combined selection flags with ext inspect");
    for name in ["--profile (core)", "--ext (banana)"] {
        assert!(err.contains(name), "stderr names {name}: {err}");
    }
    // Controls: plain --ext-dir still selects the roots inspect
    // discovers from, and a launcher-derived profile (no explicit
    // --profile) is not refused.
    let out = run(
        &dir,
        &["--ext-dir", "ext-root", "ext", "inspect", "user.probe"],
    );
    let report = assert_ok(&out, "ext inspect with --ext-dir");
    assert_eq!(report["detail"]["summary"]["id"], "user.probe");
    let file = dir.join("launcher.json");
    let out = run(
        &dir,
        &[
            "launcher",
            "write",
            "--profile",
            "drones",
            "--out",
            file.to_str().unwrap(),
        ],
    );
    assert!(out.status.success(), "launcher write: {}", stderr(&out));
    let out = run(
        &dir,
        &[
            "--launcher",
            file.to_str().unwrap(),
            "--ext-dir",
            "ext-root",
            "ext",
            "inspect",
            "user.probe",
        ],
    );
    assert_ok(&out, "--launcher ext inspect");
    let _ = std::fs::remove_dir_all(&dir);
}

/// `ext list --filter` with no match keeps the unfiltered total and says so;
/// the plain and matching forms still list the mods.
#[test]
fn ext_list_filter_no_match_reports_the_unfiltered_total() {
    let dir = temp_dir("ext-list-filter");
    scaffold_rune_solver(&dir, "ext-root", "user.alpha", PROBE_ANSWER);
    scaffold_rune_solver(&dir, "ext-root", "user.beta", PROBE_ANSWER);

    let out = run(
        &dir,
        &["--ext-dir", "ext-root", "ext", "list", "--filter", "nomatch"],
    );
    let report = assert_ok(&out, "ext list --filter with no match");
    assert_eq!(report["matched"], 0);
    assert_eq!(
        report["discovered_count"], 2,
        "the total must not follow the filter"
    );
    assert!(report["extensions"]
        .as_array()
        .expect("extensions")
        .is_empty());
    assert_eq!(report["filter"], "nomatch");
    let note = report["filter_note"].as_str().expect("filter_note");
    assert!(note.contains("nomatch"), "{note}");
    assert!(note.contains("2 extension"), "{note}");
    assert!(note.contains("--filter"), "{note}");

    let out = run(
        &dir,
        &["--ext-dir", "ext-root", "ext", "list", "--filter", "alpha"],
    );
    let report = assert_ok(&out, "ext list --filter with a match");
    assert_eq!(report["matched"], 1);
    assert_eq!(report["discovered_count"], 2);
    assert_eq!(report["extensions"][0]["id"], "user.alpha");
    assert!(report["filter_note"].is_null(), "{report}");

    let out = run(&dir, &["--ext-dir", "ext-root", "ext", "list"]);
    let report = assert_ok(&out, "ext list without a filter");
    assert_eq!(report["matched"], 2);
    assert_eq!(report["discovered_count"], 2);
    assert!(report["filter_note"].is_null(), "{report}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// P3 accounting on the CLI surface: `ext list` shows zero resident bytes
/// before boot, and `ext list --boot` shows the loaded Rune module's own
/// source size with no VRAM grant.
#[test]
fn ext_list_boot_reports_the_loaded_mods_resident_memory() {
    let dir = temp_dir("ext-memory");
    scaffold_rune_solver(&dir, "ext-root", "user.probe", PROBE_ANSWER);
    let module_bytes = std::fs::read(dir.join("ext-root/user.probe/mod.rn"))
        .expect("read mod.rn")
        .len() as u64;

    let out = run(&dir, &["--ext-dir", "ext-root", "ext", "list"]);
    let report = assert_ok(&out, "ext list without boot");
    assert_eq!(report["extensions"][0]["state"], "discovered");
    assert_eq!(report["extensions"][0]["memory_bytes"], 0);
    assert_eq!(report["extensions"][0]["vram_bytes"], 0);

    let out = run(&dir, &["--ext-dir", "ext-root", "ext", "list", "--boot"]);
    let report = assert_ok(&out, "ext list --boot");
    assert_eq!(report["extensions"][0]["id"], "user.probe");
    assert_eq!(report["extensions"][0]["state"], "loaded");
    assert_eq!(report["extensions"][0]["memory_bytes"], module_bytes);
    assert_eq!(report["extensions"][0]["vram_bytes"], 0);
    let _ = std::fs::remove_dir_all(&dir);
}
/// D7/D8 CLI surface: nonlinear static, explicit dynamics and composite
/// laminates run through the `struct` command and match the library call.
#[test]
fn struct_nonlinear_explicit_and_composite_match_the_library() {
    use blackbird_structures::composites::{PlySpec, analyze_clt_laminate};
    use blackbird_structures::element::BeamSection;
    use blackbird_structures::explicit::{run_sphere_drop_test, run_taylor_impact_1d};
    use blackbird_structures::nonlinear::solve_large_deflection_cantilever;

    let repo = repo_path(&[]);

    // D7 nonlinear static: Mattiasson cantilever P L^2 / EI = 4.
    let nl = assert_ok(
        &run(&repo, &["struct", "nonlinear", "--elements", "40", "--steps", "10"]),
        "struct nonlinear",
    );
    let res = &nl["result"];
    let tip_y = res["tip_y_m"].as_f64().unwrap();
    let tip_x = res["tip_x_m"].as_f64().unwrap();
    assert!(
        (tip_y.abs() - 0.66996).abs() / 0.66996 < 0.03,
        "tip_y/L = {} vs Mattiasson 0.66996 ({nl})",
        tip_y.abs()
    );
    assert!(tip_x < 0.9, "large deflection must shorten the projection: {nl}");
    let sec = BeamSection::rectangular(0.02, 0.02);
    let p_tip = 4.0 * 200.0e9 * sec.iz_m4;
    let lib_nl = solve_large_deflection_cantilever(1.0, 200.0e9, 0.3, sec, -p_tip, 40, 10).unwrap();
    assert!((tip_y - lib_nl.tip_y_m).abs() < 1e-12, "{nl} vs {lib_nl:?}");
    assert_eq!(res["results_hash"].as_str().unwrap(), lib_nl.results_hash);
    let err = assert_fails(
        &run(&repo, &["struct", "nonlinear", "--nu", "0.6"]),
        "struct nonlinear bad nu",
    );
    assert!(err.contains("nu"), "stderr: {err}");
    let err = assert_fails(
        &run(&repo, &["struct", "nonlinear", "--elements", "0"]),
        "struct nonlinear zero elements",
    );
    assert!(err.contains("--elements"), "stderr: {err}");

    // D7 explicit Taylor rod impact: rigid-plastic limit Lf/L0 = exp(-rho v0^2 / (2 Y)).
    let tay = assert_ok(
        &run(&repo, &["struct", "explicit", "--problem", "taylor"]),
        "struct explicit taylor",
    );
    let tres = &tay["result"];
    let lf = tres["final_length_m"].as_f64().unwrap();
    let expected_lf: f64 = 0.0324 * (-(8930.0_f64 * 200.0 * 200.0) / (2.0 * 400.0e6)).exp();
    assert!(
        (lf - expected_lf).abs() / expected_lf < 0.05,
        "Taylor Lf = {lf} vs {expected_lf} ({tay})"
    );
    let lib_tay = run_taylor_impact_1d(
        0.0324, 0.0032, 8930.0, 117.0e9, 400.0e6, 0.0, 2.0, 200.0, 40, 1.0, 1.2e-4,
    )
    .unwrap();
    assert!((lf - lib_tay.final_length_m).abs() < 1e-12, "{tay} vs {lib_tay:?}");
    assert_eq!(tres["results_hash"].as_str().unwrap(), lib_tay.results_hash);
    assert_eq!(tres["eroded_elements"], lib_tay.eroded_elements);
    let err = assert_fails(
        &run(&repo, &["struct", "explicit", "--problem", "taylor", "--mass-scale", "0.5"]),
        "struct explicit bad mass scale",
    );
    assert!(err.contains("mass_scale_factor"), "stderr: {err}");

    // D7 explicit Hertzian sphere drop: energy balance gives peak force.
    let drop = assert_ok(
        &run(&repo, &["struct", "explicit", "--problem", "drop"]),
        "struct explicit drop",
    );
    let dres = &drop["result"];
    assert_eq!(dres["contact_occurred"], true, "{drop}");
    let peak = dres["peak_contact_force_n"].as_f64().unwrap();
    let k = (4.0 / 3.0) * (200.0e9 / (1.0 - 0.09)) * 0.05_f64.sqrt();
    let v0 = (2.0 * 9.81 * 0.5_f64).sqrt();
    let delta = (1.25 * 1.0 * v0 * v0 / k).powf(0.4);
    let f_exact = k * delta.powf(1.5);
    assert!(
        (peak - f_exact).abs() / f_exact < 0.02,
        "Hertz peak {peak} vs {f_exact} ({drop})"
    );
    let lib_drop = run_sphere_drop_test(0.05, 1.0, 200.0e9, 0.3, 0.5, 1.0e-8, 0.005).unwrap();
    assert!((peak - lib_drop.peak_contact_force_n).abs() < 1e-9, "{drop} vs {lib_drop:?}");
    assert_eq!(dres["results_hash"].as_str().unwrap(), lib_drop.results_hash);
    let err = assert_fails(
        &run(&repo, &["struct", "explicit", "--problem", "drop", "--nu", "0.5"]),
        "struct explicit bad nu",
    );
    assert!(err.contains("nu"), "stderr: {err}");

    // Cross-problem flags are refused by name instead of silently
    // dropped; the bare taylor/drop runs above are the positive
    // controls, and a cross flag at its default stays accepted.
    let err = assert_fails(
        &run(
            &repo,
            &["struct", "explicit", "--problem", "taylor", "--drop-height-m", "2"],
        ),
        "struct explicit taylor cross drop-height",
    );
    assert!(err.contains("--drop-height-m"), "stderr: {err}");
    assert!(err.contains("ignored by --problem taylor"), "stderr: {err}");
    let err = assert_fails(
        &run(
            &repo,
            &["struct", "explicit", "--problem", "drop", "--v0-mps", "500"],
        ),
        "struct explicit drop cross v0",
    );
    assert!(err.contains("--v0-mps"), "stderr: {err}");
    assert!(err.contains("ignored by --problem drop"), "stderr: {err}");
    // Every offender is named in one refusal.
    let err = assert_fails(
        &run(
            &repo,
            &[
                "struct", "explicit", "--problem", "taylor", "--mass-kg", "2", "--dt-s",
                "1e-7",
            ],
        ),
        "struct explicit taylor cross multiple",
    );
    assert!(err.contains("--mass-kg"), "stderr: {err}");
    assert!(err.contains("--dt-s"), "stderr: {err}");
    let _ = assert_ok(
        &run(
            &repo,
            &["struct", "explicit", "--problem", "taylor", "--drop-height-m", "0.5"],
        ),
        "struct explicit taylor default cross flag",
    );

    // D8 composite laminate: [0/45/-45/90]s CFRP under Nx = 1e5 N/m.
    let comp = assert_ok(
        &run(
            &repo,
            &[
                "struct",
                "composite",
                "--material",
                "CFRP Unidirectional",
                "--layup",
                "0,45,-45,90,90,-45,45,0",
                "--ply-thickness-m",
                "1.25e-4",
                "--nx-n-m",
                "1e5",
            ],
        ),
        "struct composite",
    );
    let cres = &comp["result"];
    let eps0 = cres["midplane_strain"].as_array().unwrap();
    assert!(eps0[0].as_f64().unwrap() > 0.0, "{comp}");
    assert!(
        cres["curvature"].as_array().unwrap().iter().all(|v| v.as_f64().unwrap().abs() < 1e-9),
        "a symmetric layup must stay flat: {comp}"
    );
    let fpf = cres["first_ply_failure_load_factor"].as_f64().unwrap();
    assert!(fpf.is_finite() && fpf > 1.0, "first-ply load factor {fpf} ({comp})");
    assert_eq!(cres["plies"].as_array().unwrap().len(), 8, "{comp}");
    assert_eq!(cres["implemented_criteria"].as_array().unwrap().len(), 4, "{comp}");

    let plies: Vec<PlySpec> = [0.0, 45.0, -45.0, 90.0, 90.0, -45.0, 45.0, 0.0]
        .iter()
        .map(|&angle_deg| PlySpec { angle_deg, thickness_m: 1.25e-4 })
        .collect();
    let lib_comp = analyze_clt_laminate(
        "cli_composite",
        "CFRP Unidirectional",
        &plies,
        [1.0e5, 0.0, 0.0],
        [0.0; 3],
        Some(&repo.join("materials")),
    )
    .unwrap();
    assert!(
        (eps0[0].as_f64().unwrap() - lib_comp.midplane_strain[0]).abs() < 1e-15,
        "{comp} vs {lib_comp:?}"
    );
    assert!((fpf - lib_comp.first_ply_failure_load_factor).abs() < 1e-12);
    assert_eq!(cres["results_hash"].as_str().unwrap(), lib_comp.results_hash);

    let err = assert_fails(
        &run(&repo, &["struct", "composite", "--layup", "0,abc"]),
        "struct composite bad layup",
    );
    assert!(err.contains("layup"), "stderr: {err}");
    let err = assert_fails(
        &run(&repo, &["struct", "composite", "--ply-thickness-m", "0"]),
        "struct composite zero ply thickness",
    );
    assert!(err.contains("thickness"), "stderr: {err}");
}

#[test]
fn launcher_profiles_write_validate_and_boot_refusal() {
    let dir = temp_dir("launcher");
    // Profiles list: honest counts, red gates visible on Everything.
    let out = run(&dir, &["launcher", "profiles"]);
    assert!(out.status.success(), "stderr: {}", String::from_utf8_lossy(&out.stderr));
    let profiles: Value = serde_json::from_slice(&out.stdout).expect("profiles JSON");
    let rows = profiles.as_array().expect("array");
    assert_eq!(rows.len(), 7);
    let everything = rows.iter().find(|r| r["label"] == "Everything").unwrap();
    assert_eq!(everything["modules_on"], 74);
    assert_eq!(everything["modules_total"], 78);
    let red = everything["red_gates_on"].to_string();
    assert!(red.contains("S2 RED") && red.contains("S4"), "red gates shown: {red}");

    // Write a drones selection with C10 enabled: deps B2/B3 auto-enabled.
    let file = dir.join("launcher.json");
    let out = run(
        &dir,
        &["launcher", "write", "--profile", "drones", "--enable", "C10", "--out",
          file.to_str().unwrap()],
    );
    assert!(out.status.success(), "stderr: {}", String::from_utf8_lossy(&out.stderr));
    let written: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert!(written["selection_hash"].as_str().unwrap().len() == 64);
    let text = std::fs::read_to_string(&file).unwrap();
    for id in ["\"C10\"", "\"B2\"", "\"B3\""] {
        assert!(text.contains(id), "dependency-closed file contains {id}");
    }

    // Validate round-trips; boot with --launcher accepts it.
    let out = run(&dir, &["launcher", "validate", file.to_str().unwrap()]);
    assert!(out.status.success());
    let v: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(v["valid"], true);
    let out = run(&dir, &["--launcher", file.to_str().unwrap(), "launcher", "profiles"]);
    assert!(out.status.success(), "boot with launcher: {}", String::from_utf8_lossy(&out.stderr));

    // Unknown profile and MISSING module refused by name.
    let out = run(&dir, &["launcher", "show", "--profile", "submarines"]);
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stderr).contains("submarines"));
    let bad = dir.join("bad.json");
    std::fs::write(&bad, r#"{"profile":"custom","enabled_modules":["B4"]}"#).unwrap();
    let out = run(&dir, &["--launcher", bad.to_str().unwrap(), "launcher", "profiles"]);
    assert!(!out.status.success(), "MISSING module must refuse at boot");
    assert!(String::from_utf8_lossy(&out.stderr).contains("B4"));
}

#[test]
fn cad_inspect_and_render_agent_art_path() {
    let dir = temp_dir("cad-art");
    let stl = dir.join("rocket.stl");
    let out = run(&dir, &["cad", "build", "rocket", stl.to_str().unwrap()]);
    assert!(out.status.success(), "build: {}", String::from_utf8_lossy(&out.stderr));

    let out = run(&dir, &["cad", "inspect", stl.to_str().unwrap(), "--units", "m"]);
    assert!(out.status.success(), "inspect: {}", String::from_utf8_lossy(&out.stderr));
    let insp: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(insp["watertight"], true);
    assert!(insp["dimensions_m"][0].as_f64().unwrap() > 0.9);
    assert!(insp["surface_area_m2"].as_f64().unwrap() > 0.0);

    let png = dir.join("rocket.png");
    let out = run(
        &dir,
        &["cad", "render", stl.to_str().unwrap(), "--units", "m", "--out",
          png.to_str().unwrap(), "--width", "320", "--height", "240", "--color", "c8553d"],
    );
    assert!(out.status.success(), "render: {}", String::from_utf8_lossy(&out.stderr));
    let bytes = std::fs::read(&png).unwrap();
    assert_eq!(&bytes[..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
    let v: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(v["inspect"]["watertight"], true);

    // Bad colour / up axis refused by name.
    let out = run(
        &dir,
        &["cad", "render", stl.to_str().unwrap(), "--units", "m", "--out",
          png.to_str().unwrap(), "--color", "red"],
    );
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stderr).contains("--color"));
}

#[test]
fn flight_trim_simulate_linearise_and_refusals() {
    let dir = temp_dir("flight");
    let params = repo_path(&["examples", "flight", "transport_trim.json"]);
    let params_arg = params.to_str().expect("utf-8 path");

    // Trim: converged, small alpha/elevator, bounded throttle.
    let out = assert_ok(
        &run(&dir, &["flight", "trim", "--params", params_arg]),
        "flight trim",
    );
    assert_eq!(out["command"], "flight trim");
    assert_eq!(out["trim"]["converged"], true, "{out}");
    let alpha_deg = out["trim"]["alpha_rad"].as_f64().unwrap().to_degrees();
    assert!(
        (alpha_deg - 3.124).abs() < 0.01,
        "trim alpha {alpha_deg} deg"
    );
    let throttle = out["trim"]["throttle"].as_f64().unwrap();
    assert!((0.0..=1.0).contains(&throttle), "throttle {throttle}");

    // Unconverged trim (5 m/s is below what this airframe can trim at):
    // the JSON document still prints so the residual is inspectable, but
    // the exit code must not read as success — a caller checking only
    // the exit status would otherwise consume a non-trim point as trim.
    let out = run(
        &dir,
        &["flight", "trim", "--params", params_arg, "--airspeed", "5"],
    );
    assert!(
        !out.status.success(),
        "unconverged flight trim should exit non-zero\nstdout:\n{}\nstderr:\n{}",
        stdout(&out),
        stderr(&out)
    );
    assert!(
        stderr(&out).contains("did not converge"),
        "stderr: {}",
        stderr(&out)
    );
    let doc = stdout_json(&out);
    assert_eq!(doc["trim"]["converged"], false, "{doc}");

    // Simulate: 1 s at dt 0.01 from the params block, fuel burns down.
    let out = assert_ok(
        &run(&dir, &["flight", "simulate", "--params", params_arg]),
        "flight simulate",
    );
    assert_eq!(out["sample_count"], 101, "{out}");
    assert_eq!(out["samples"].as_array().unwrap().len(), 101);
    let fuel0 = out["initial"]["fuel_kg"].as_f64().unwrap();
    let fuel1 = out["final"]["fuel_kg"].as_f64().unwrap();
    assert!(fuel1 < fuel0, "fuel {fuel0} -> {fuel1}");
    assert!((out["final"]["time_s"].as_f64().unwrap() - 1.0).abs() < 1e-9);

    // Linearise at trim: 9x9 Jacobian, 9 finite eigenvalues, derivative
    // at the point ~0, gravity entry d(u_dot)/d(theta) = -g.
    let out = assert_ok(
        &run(
            &dir,
            &["flight", "linearise", "--params", params_arg, "--at-trim"],
        ),
        "flight linearise --at-trim",
    );
    let lin = &out["linearisation"];
    assert_eq!(lin["state_labels"].as_array().unwrap().len(), 9);
    assert_eq!(lin["state_labels"][0], "u_m_s");
    assert_eq!(lin["state_labels"][8], "psi_rad");
    let jacobian = lin["jacobian"].as_array().unwrap();
    assert_eq!(jacobian.len(), 9);
    assert!(jacobian
        .iter()
        .all(|row| row.as_array().unwrap().len() == 9));
    let du_dtheta = jacobian[0][7].as_f64().unwrap();
    assert!(
        (du_dtheta + 9.80665).abs() < 1e-4,
        "d(u_dot)/d(theta) {du_dtheta}"
    );
    let eigenvalues = lin["eigenvalues"].as_array().unwrap();
    assert_eq!(eigenvalues.len(), 9);
    assert!(eigenvalues.iter().all(
        |z| z["real"].as_f64().unwrap().is_finite() && z["imag"].as_f64().unwrap().is_finite()
    ));
    assert!(lin["derivative_at_point"]
        .as_array()
        .unwrap()
        .iter()
        .all(|v| v.as_f64().unwrap().abs() < 1e-6));

    // Invalid inputs refuse by name with a non-zero exit: bad step,
    // bad airspeed, unknown params field, missing file.
    let err = assert_fails(
        &run(
            &dir,
            &[
                "flight",
                "linearise",
                "--params",
                params_arg,
                "--rel-step",
                "0.5",
            ],
        ),
        "flight linearise bad rel-step",
    );
    assert!(err.contains("linearisation relative step"), "stderr: {err}");
    let err = assert_fails(
        &run(
            &dir,
            &["flight", "trim", "--params", params_arg, "--airspeed", "-5"],
        ),
        "flight trim bad airspeed",
    );
    assert!(err.contains("airspeed"), "stderr: {err}");
    let typo = write(
        &dir,
        "typo.json",
        &std::fs::read_to_string(&params)
            .unwrap()
            .replace("\"dry_mass_kg\"", "\"dry_mas_kg\""),
    );
    let err = assert_fails(
        &run(
            &dir,
            &["flight", "trim", "--params", typo.to_str().unwrap()],
        ),
        "flight trim typo field",
    );
    assert!(err.contains("dry_mas_kg"), "stderr: {err}");
    let err = assert_fails(
        &run(&dir, &["flight", "trim", "--params", "no_such_file.json"]),
        "flight trim missing params",
    );
    assert!(err.contains("no_such_file.json"), "stderr: {err}");
}

// --- CLI contract (PR-22) + read-only document/results/mesh leaves ---

fn assert_exit(out: &Output, code: i32, what: &str) {
    assert_eq!(
        out.status.code(),
        Some(code),
        "{what} should exit {code}\nstdout:\n{}\nstderr:\n{}",
        stdout(out),
        stderr(out)
    );
}

const DOC_MINIMAL: &str = r#"{
  "schema_version": "0.1.0",
  "name": "fixture",
  "parts": [],
  "next_serial": 1
}"#;

const DOC_WITH_RECORD: &str = r#"{
  "schema_version": "0.1.0",
  "name": "fixture",
  "parts": [{"id": "part-0001", "name": "body", "features": []}],
  "active_part": "part-0001",
  "engineering": {
    "schema_version": "bb-engineering/1",
    "material": "Al 7075-T6",
    "mesh": {"global_size_m": 0.005, "element_family": "tet4"},
    "structural": {
      "fixed_face_names": ["bottom"],
      "force_face_name": "tip",
      "force_direction": [0.0, 0.0, -1.0],
      "force_magnitude_n": 100.0
    },
    "last_analysis": {
      "run_id": "run-1",
      "solver": "structures",
      "material": "Al 7075-T6",
      "mesh_size_m": 0.005,
      "node_count": 10,
      "element_count": 4,
      "max_displacement_m": 0.001,
      "max_von_mises_pa": 1000000.0,
      "reaction_sum_n": [0.0, 0.0, 100.0],
      "applied_load_sum_n": [0.0, 0.0, -100.0],
      "results_hash": "abc123",
      "results_path": "results.json"
    }
  },
  "next_serial": 2
}"#;

#[test]
fn exit_taxonomy_input_usage_budget_verdict() {
    let dir = temp_dir("exit-taxonomy");
    // Missing input file: exit 3, stdout empty, stderr names the path.
    let out = run(&dir, &["scene", "validate", "no_such_scene.json"]);
    assert_exit(&out, 3, "scene validate missing file");
    assert!(stdout(&out).trim().is_empty());
    assert!(stderr(&out).contains("no_such_scene.json"), "{}", stderr(&out));
    // Usage error stays clap 2.
    let out = run(&dir, &["scene", "validate", "--bogus"]);
    assert_exit(&out, 2, "bad flag");
    // Budget refusal: exit 6 before any solve.
    let scene = write(&dir, "s.json", "{}");
    let out = run(
        &dir,
        &["struct", "modal", scene.to_str().unwrap(), "--modes", "10001"],
    );
    assert_exit(&out, 6, "modes budget");
    assert!(stderr(&out).contains("10000"), "{}", stderr(&out));
    // Verdict failure: report on stdout, exit 1.
    let doc = write(&dir, "doc.bbdoc.json", DOC_MINIMAL);
    let out = run(&dir, &["document", "preflight", doc.to_str().unwrap()]);
    assert_exit(&out, 1, "document preflight blocked");
    let v = stdout_json(&out);
    assert_eq!(v["schema"], "bb-cli/1");
    assert_eq!(v["ok"], false);
    assert_eq!(v["data"]["blockers"][0]["code"], "document_no_parts");
}

#[test]
fn error_format_json_one_line() {
    let dir = temp_dir("error-format");
    let out = run(
        &dir,
        &["--error-format", "json", "scene", "validate", "missing.json"],
    );
    assert_exit(&out, 3, "json error format");
    assert!(stdout(&out).trim().is_empty());
    let err = stderr(&out);
    assert_eq!(err.trim().matches('\n').count(), 0, "one line: {err}");
    let v: Value = serde_json::from_str(err.trim()).expect("stderr JSON");
    assert_eq!(v["schema"], "bb-cli-error/1");
    assert_eq!(v["exit_code"], 3);
    assert_eq!(v["code"], "input_unreadable");
    // Default text mode keeps the anyhow-style prefix.
    let out = run(&dir, &["scene", "validate", "missing.json"]);
    assert!(stderr(&out).starts_with("Error: "), "{}", stderr(&out));
}

#[test]
fn document_validate_preflight_freshness_read_only() {
    let dir = temp_dir("document-leaves");
    let doc = write(&dir, "doc.bbdoc.json", DOC_WITH_RECORD);
    let doc_arg = doc.to_str().unwrap();
    let before: Vec<_> = std::fs::read_dir(&dir).unwrap().collect();

    let out = run(&dir, &["document", "validate", doc_arg]);
    let v = assert_ok(&out, "document validate");
    assert_eq!(v["command"], "document validate");
    assert_eq!(v["data"]["valid"], true);
    assert_eq!(v["data"]["engineering"]["last_analysis"], "run-1");
    assert!(v["input"]["document_hash"].is_string());

    // Face names have no anchors in the fixture: preflight blocks.
    let out = run(&dir, &["document", "preflight", doc_arg]);
    assert_exit(&out, 1, "preflight unresolved faces");
    let v = stdout_json(&out);
    assert!(v["data"]["blockers"]
        .as_array()
        .unwrap()
        .iter()
        .all(|b| b["code"] == "face_name_unresolved"));
    assert!(!v["data"]["not_checked"].as_array().unwrap().is_empty());

    // Results file absent: unknown, never fresh, exit 1.
    let out = run(&dir, &["document", "freshness", doc_arg]);
    assert_exit(&out, 1, "freshness missing results");
    let v = stdout_json(&out);
    assert_eq!(v["data"]["status"], "unknown");
    // Legacy fixture record: binding absence is named first, then the
    // missing results file.
    assert_eq!(v["data"]["reasons"][0], "legacy_record_no_binding");
    assert_eq!(v["data"]["reasons"][1], "results_file_missing");
    assert_eq!(v["data"]["record_freshness"]["status"], "unverified");

    // Legacy results without provenance: still unknown.
    write(&dir, "results.json", r#"{"schema_version":"bb-workflow-results/1"}"#);
    let out = run(&dir, &["document", "freshness", doc_arg]);
    assert_exit(&out, 1, "freshness legacy results");
    assert_eq!(stdout_json(&out)["data"]["status"], "unknown");

    // Provenance for a different document: stale.
    write(
        &dir,
        "results.json",
        r#"{"schema_version":"bb-workflow-results/1","provenance":{"document_hash":"deadbeef","results_hash":"abc123"}}"#,
    );
    let out = run(&dir, &["document", "freshness", doc_arg]);
    assert_exit(&out, 1, "freshness stale");
    let v = stdout_json(&out);
    assert_eq!(v["data"]["status"], "stale");
    assert!(v["data"]["reasons"].as_array().unwrap().iter().any(|r| r == "results_stale_document"));

    // Document results headlines + embedded freshness.
    let out = run(&dir, &["document", "results", doc_arg]);
    assert_exit(&out, 1, "document results stale");
    let v = stdout_json(&out);
    assert_eq!(v["data"]["headlines"]["max_displacement_m"], 0.001);
    assert_eq!(v["data"]["freshness"]["status"], "stale");

    // Wrong kind refused naming the detected kind, exit 3.
    let scene = write(&dir, "scene.json", PANEL_SCENE);
    let out = run(&dir, &["document", "validate", scene.to_str().unwrap()]);
    assert_exit(&out, 3, "document validate scene file");
    assert!(stderr(&out).contains("scene file"), "{}", stderr(&out));

    // No document command wrote anything (only our own fixtures exist).
    let after = std::fs::read_dir(&dir).unwrap().count();
    assert_eq!(after, before.len() + 2, "only scene+results fixtures added");
}

#[test]
fn document_freshness_consults_record_binding_fail_closed() {
    let dir = temp_dir("freshness-binding");
    // Mint the normalised document hash black-box: hash of the document
    // with last_analysis cleared (what a binding is recorded against).
    let mut doc: Value = serde_json::from_str(DOC_WITH_RECORD).unwrap();
    let record = doc["engineering"]["last_analysis"].take();
    let doc_path = write(&dir, "doc.bbdoc.json", &doc.to_string());
    let doc_arg = doc_path.to_str().unwrap();
    let v = assert_ok(&run(&dir, &["document", "validate", doc_arg]), "validate");
    let doc_hash = v["input"]["document_hash"].as_str().unwrap().to_string();

    let provenance = |scene: &str| {
        format!(
            r#"{{"schema_version":"bb-workflow-results/1","provenance":{{"document_hash":"{doc_hash}","part_id":"part-0001","solver_scene_hash":"{scene}","run_id":"run-1","results_hash":"abc123"}}}}"#
        )
    };

    // Legacy record (no binding) + perfectly matching provenance:
    // unknown, never fresh (fail closed).
    doc["engineering"]["last_analysis"] = record.clone();
    write(&dir, "doc.bbdoc.json", &doc.to_string());
    write(&dir, "results.json", &provenance("scene1"));
    let out = run(&dir, &["document", "freshness", doc_arg]);
    assert_exit(&out, 1, "legacy record matching provenance");
    let v = stdout_json(&out);
    assert_eq!(v["data"]["status"], "unknown", "{v}");
    assert_eq!(v["data"]["record_freshness"]["status"], "unverified");
    assert!(v["data"]["reasons"].as_array().unwrap().iter().any(|r| r == "legacy_record_no_binding"), "{v}");

    // Bound record + matching provenance: fresh, cross-check named.
    let mut bound = record;
    bound["binding"] = serde_json::json!({
        "document_hash": doc_hash,
        "part_id": "part-0001",
        "solver_scene_hash": "scene1",
        "results_hash": "abc123",
    });
    doc["engineering"]["last_analysis"] = bound;
    write(&dir, "doc.bbdoc.json", &doc.to_string());
    let out = run(&dir, &["document", "freshness", doc_arg]);
    let v = assert_ok(&out, "bound record matching provenance");
    assert_eq!(v["data"]["status"], "fresh", "{v}");
    assert_eq!(v["data"]["record_freshness"]["status"], "current");
    assert_eq!(v["data"]["results_file"]["binding_matches_provenance"], true);

    // Binding vs provenance disagreement (scene hash): stale by name,
    // even though document/results hashes still match.
    write(&dir, "results.json", &provenance("scene2"));
    let out = run(&dir, &["document", "freshness", doc_arg]);
    assert_exit(&out, 1, "binding provenance mismatch");
    let v = stdout_json(&out);
    assert_eq!(v["data"]["status"], "stale", "{v}");
    assert_eq!(v["data"]["results_file"]["binding_matches_provenance"], false);
    assert!(v["data"]["reasons"].as_array().unwrap().iter().any(|r| r == "binding_provenance_mismatch"), "{v}");

    // Document edited after the bound run: record itself reads stale.
    write(&dir, "results.json", &provenance("scene1"));
    doc["name"] = Value::String("renamed".into());
    write(&dir, "doc.bbdoc.json", &doc.to_string());
    let out = run(&dir, &["document", "freshness", doc_arg]);
    assert_exit(&out, 1, "edited document");
    let v = stdout_json(&out);
    assert_eq!(v["data"]["status"], "stale", "{v}");
    assert_eq!(v["data"]["record_freshness"]["status"], "stale");
    assert!(v["data"]["reasons"].as_array().unwrap().iter().any(|r| r == "record_stale"), "{v}");
}

#[test]
fn results_summary_three_shapes_and_unknown() {
    let dir = temp_dir("results-summary");
    let workflow = write(
        &dir,
        "results.json",
        r#"{"schema_version":"bb-workflow-results/1","failure":{"min_safety_factor":2.5,"all_accepted":true},"equilibrium":{"passed":true},"provenance":{"run_id":"r1","solver":"structures","solver_version":"0.1.0","material":{"name":"Al"},"mesh_node_count":10,"mesh_element_count":4,"mesh_global_size_m":0.005,"results_hash":"abc"}}"#,
    );
    let v = assert_ok(
        &run(&dir, &["results", "summary", workflow.to_str().unwrap()]),
        "workflow summary",
    );
    assert_eq!(v["data"]["run_id"], "r1");
    assert!(v["data"]["freshness"].is_null());

    let receipt = write(
        &dir,
        "receipt.json",
        r#"{"run_id":"r2","solver":"panel2d","solver_version":"0.1.0","status":"completed","results_hash":"def","headline_coefficients":{"cl":0.5}}"#,
    );
    let v = assert_ok(
        &run(&dir, &["results", "summary", receipt.to_str().unwrap()]),
        "receipt summary",
    );
    assert_eq!(v["data"]["run_id"], "r2");

    let unknown = write(&dir, "x.json", r#"{"hello":1}"#);
    let out = run(&dir, &["results", "summary", unknown.to_str().unwrap()]);
    assert_exit(&out, 3, "unknown results shape");
    assert!(stderr(&out).contains("not a recognised results file"));
}

/// Duplicate keys in a results file are refused by `results
/// summary` and make `document freshness` unknown, never fresh:
/// serde would keep only the last, so the provenance summarised or
/// trusted would not be the one the file first stated.
#[test]
fn results_files_refuse_duplicate_json_keys() {
    let dir = temp_dir("results-dup-keys");

    // Summary: a repeated provenance results_hash is refused naming
    // the file and key, exit 3.
    let dup_hash = write(
        &dir,
        "results_dup_hash.json",
        r#"{"schema_version":"bb-workflow-results/1","provenance":{"run_id":"r1","results_hash":"forged","results_hash":"abc"}}"#,
    );
    let out = run(&dir, &["results", "summary", dup_hash.to_str().unwrap()]);
    assert_exit(&out, 3, "summary duplicate results_hash");
    let err = stderr(&out);
    assert!(err.contains("results_dup_hash.json"), "stderr: {err}");
    assert!(
        err.contains("duplicate JSON key `results_hash`"),
        "stderr: {err}"
    );
    assert!(stdout(&out).trim().is_empty(), "stdout: {}", stdout(&out));

    // Summary: a repeated receipt run_id in the run-output shape too.
    let dup_run = write(
        &dir,
        "run_dup.json",
        r#"{"receipt":{"run_id":"forged","run_id":"r2","results_hash":"def"},"results":{}}"#,
    );
    let out = run(&dir, &["results", "summary", dup_run.to_str().unwrap()]);
    assert_exit(&out, 3, "summary duplicate receipt run_id");
    assert!(
        stderr(&out).contains("duplicate JSON key `run_id`"),
        "stderr: {}",
        stderr(&out)
    );

    // Controls: the same key names in sibling objects and a string
    // value that merely looks like a duplicate key summarise fine.
    let clean = write(
        &dir,
        "results_clean.json",
        r#"{"schema_version":"bb-workflow-results/1","note":"\"results_hash\": \"x\", \"results_hash\": \"y\"","provenance":{"run_id":"r1","results_hash":"abc"},"run":{"receipt":{"run_id":"r1","results_hash":"abc"}}}"#,
    );
    let v = assert_ok(
        &run(&dir, &["results", "summary", clean.to_str().unwrap()]),
        "summary sibling keys",
    );
    assert_eq!(v["data"]["results_hash"], "abc");

    // Freshness: bound record + provenance whose document_hash is
    // stated twice (mismatch first, matching last) must not read
    // fresh off the surviving value.
    let mut doc: Value = serde_json::from_str(DOC_WITH_RECORD).unwrap();
    let record = doc["engineering"]["last_analysis"].take();
    let doc_path = write(&dir, "doc.bbdoc.json", &doc.to_string());
    let doc_arg = doc_path.to_str().unwrap();
    let v = assert_ok(&run(&dir, &["document", "validate", doc_arg]), "validate");
    let doc_hash = v["input"]["document_hash"].as_str().unwrap().to_string();
    let mut bound = record;
    bound["binding"] = serde_json::json!({
        "document_hash": doc_hash,
        "part_id": "part-0001",
        "solver_scene_hash": "scene1",
        "results_hash": "abc123",
    });
    doc["engineering"]["last_analysis"] = bound;
    write(&dir, "doc.bbdoc.json", &doc.to_string());
    let provenance_tail = r#""part_id":"part-0001","solver_scene_hash":"scene1","run_id":"run-1","results_hash":"abc123"}}"#;
    write(
        &dir,
        "results.json",
        &format!(
            r#"{{"schema_version":"bb-workflow-results/1","provenance":{{"document_hash":"deadbeef","document_hash":"{doc_hash}",{provenance_tail}"#
        ),
    );
    let out = run(&dir, &["document", "freshness", doc_arg]);
    assert_exit(&out, 1, "freshness duplicate document_hash");
    let v = stdout_json(&out);
    assert_eq!(v["data"]["status"], "unknown", "{v}");
    assert!(
        v["data"]["reasons"]
            .as_array()
            .unwrap()
            .iter()
            .any(|r| r == "results_duplicate_json_key"),
        "{v}"
    );
    assert!(
        v["data"]["results_file"]["results_hash_matches_record"].is_null(),
        "{v}"
    );
    assert!(
        v["data"]["results_file"]["binding_matches_provenance"].is_null(),
        "{v}"
    );
    assert!(
        v["diagnostics"].as_array().unwrap().iter().any(|d| {
            d["code"] == "results_duplicate_json_key"
                && d["severity"] == "blocker"
                && d["message"].as_str().unwrap().contains("document_hash")
        }),
        "{v}"
    );

    // Clean control: the same provenance stated once still reads fresh.
    write(
        &dir,
        "results.json",
        &format!(
            r#"{{"schema_version":"bb-workflow-results/1","provenance":{{"document_hash":"{doc_hash}",{provenance_tail}"#
        ),
    );
    let v = assert_ok(
        &run(&dir, &["document", "freshness", doc_arg]),
        "freshness clean",
    );
    assert_eq!(v["data"]["status"], "fresh", "{v}");
}

/// Duplicate keys in a CAD document are refused by `document
/// validate`: serde keeps only the last, so a repeated part
/// parameter or face anchor would silently bind to the surviving
/// value instead of the one first stated.
#[test]
fn document_refuses_duplicate_json_keys() {
    let dir = temp_dir("document-dup-keys");

    // A repeated part parameter is refused naming the file and key,
    // exit 3, stdout empty.
    let dup_param = write(
        &dir,
        "dup_param.bbdoc.json",
        r#"{"schema_version":"0.1.0","name":"fixture","parts":[{"id":"part-0001","name":"body","parameters":{"L":1.0,"L":2.0},"features":[]}],"next_serial":2}"#,
    );
    let out = run(
        &dir,
        &["document", "validate", dup_param.to_str().unwrap()],
    );
    assert_exit(&out, 3, "validate duplicate parameter");
    let err = stderr(&out);
    assert!(err.contains("dup_param.bbdoc.json"), "stderr: {err}");
    assert!(err.contains("duplicate JSON key `L`"), "stderr: {err}");
    assert!(stdout(&out).trim().is_empty(), "stdout: {}", stdout(&out));

    // A repeated face anchor with a different centroid is refused
    // too: the surviving anchor would bind a fixed/loaded face to
    // the wrong signature.
    let dup_anchor = write(
        &dir,
        "dup_anchor.bbdoc.json",
        r#"{"schema_version":"0.1.0","name":"fixture","parts":[],"topological_names":{"anchors":{"bottom":{"name":"bottom","area_m2":0.01,"centroid_m":[0.0,0.0,0.0],"normal":[0.0,0.0,-1.0],"adjacent_faces":4},"bottom":{"name":"bottom","area_m2":0.01,"centroid_m":[1.0,0.0,0.0],"normal":[0.0,0.0,-1.0],"adjacent_faces":4}}},"next_serial":1}"#,
    );
    let out = run(
        &dir,
        &["document", "validate", dup_anchor.to_str().unwrap()],
    );
    assert_exit(&out, 3, "validate duplicate anchor");
    let err = stderr(&out);
    assert!(err.contains("dup_anchor.bbdoc.json"), "stderr: {err}");
    assert!(
        err.contains("duplicate JSON key `bottom`"),
        "stderr: {err}"
    );
    assert!(stdout(&out).trim().is_empty(), "stdout: {}", stdout(&out));

    // Controls: the same parameter name in two parts and
    // duplicate-looking text inside a name string validate fine,
    // and so does the plain minimal document.
    let legal = write(
        &dir,
        "legal.bbdoc.json",
        r#"{"schema_version":"0.1.0","name":"{\"L\":1.0,\"L\":2.0}","parts":[{"id":"part-0001","name":"body","parameters":{"L":1.0},"features":[]},{"id":"part-0002","name":"lid","parameters":{"L":2.0},"features":[]}],"next_serial":3}"#,
    );
    let v = assert_ok(
        &run(&dir, &["document", "validate", legal.to_str().unwrap()]),
        "validate same parameter name in two parts",
    );
    assert_eq!(v["data"]["valid"], true);

    let minimal = write(&dir, "minimal.bbdoc.json", DOC_MINIMAL);
    let v = assert_ok(
        &run(&dir, &["document", "validate", minimal.to_str().unwrap()]),
        "validate minimal document",
    );
    assert_eq!(v["data"]["valid"], true);
}

#[test]
fn struct_thermal_refuses_duplicate_json_keys() {
    let dir = temp_dir("thermal-dup-keys");
    let repo = repo_path(&[]);
    // Based on the valid thermal fixture above; the mesh set maps
    // are HashMaps, so a repeated set name would silently keep
    // only the last definition.
    let scene = |sets: &str| {
        format!(
            r#"{{"case_name":"cli_thermal","material":"Steel 4340","area_m2":0.001,"mesh":{{"nodes":[[0,0,0],[0.1,0,0],[0.2,0,0]],"elements":[{{"id":0,"kind":"bar2","nodes":[0,1]}},{{"id":1,"kind":"bar2","nodes":[1,2]}}]{sets}}},"fixed_temperatures":[{{"node":0,"temperature_k":400.0}},{{"node":2,"temperature_k":300.0}}]}}"#
        )
    };

    for (name, sets, key) in [
        (
            "dup_node_sets.json",
            r#","node_sets":{"hot":[0],"hot":[2]}"#,
            "hot",
        ),
        (
            "dup_element_sets.json",
            r#","element_sets":{"bar":[0],"bar":[1]}"#,
            "bar",
        ),
        // An escaped spelling of the same set name collides too.
        (
            "dup_escaped.json",
            r#","node_sets":{"hot":[0],"h\u006ft":[2]}"#,
            "hot",
        ),
    ] {
        let file = write(&dir, name, &scene(sets));
        let err = assert_fails(
            &run(&repo, &["struct", "thermal", file.to_str().unwrap()]),
            "struct thermal duplicate key",
        );
        assert!(err.contains(name), "stderr: {err}");
        assert!(
            err.contains(&format!("duplicate JSON key `{key}`")),
            "stderr: {err}"
        );
    }

    // Controls: the same set name in both maps, repeated keys
    // across fixed_temperatures array objects (already in the
    // fixture), and duplicate-looking text in case_name all run.
    let legal = write(
        &dir,
        "legal_thermal.json",
        &scene(r#","node_sets":{"hot":[0]},"element_sets":{"hot":[0]}"#),
    );
    let v = assert_ok(
        &run(&repo, &["struct", "thermal", legal.to_str().unwrap()]),
        "struct thermal same name in both set maps",
    );
    assert!(
        (v["nodal_temperatures_k"][1].as_f64().unwrap() - 350.0).abs() < 0.01,
        "{v}"
    );

    let quoted = write(
        &dir,
        "quoted_thermal.json",
        &scene("").replace("\"cli_thermal\"", r#""{\"hot\":[0],\"hot\":[2]}""#),
    );
    assert_ok(
        &run(&repo, &["struct", "thermal", quoted.to_str().unwrap()]),
        "struct thermal duplicate-looking case_name",
    );
}

#[test]
fn mesh_quality_pass_budget_and_study_summary() {
    let dir = temp_dir("mesh-quality");
    let msh = write(&dir, "plate.msh", MSH_SAMPLE);
    let msh_arg = msh.to_str().unwrap();
    let out = run(&dir, &["mesh", "quality", msh_arg, "--worst", "1"]);
    let v = stdout_json(&out);
    assert_eq!(v["schema"], "bb-cli/1");
    assert_eq!(v["data"]["elements_checked"], 2);
    assert!(v["data"]["worst"].as_array().unwrap().len() <= 1);
    assert_eq!(v["data"]["skipped_kinds"].as_array().unwrap().len(), 0);
    // Exit matches the verdict either way.
    assert_eq!(out.status.code(), Some(if v["data"]["passed"] == true { 0 } else { 1 }));

    let out = run(&dir, &["mesh", "quality", msh_arg, "--max-elements", "1"]);
    assert_exit(&out, 6, "mesh quality budget");

    let missing = run(&dir, &["mesh", "quality", "nope.msh"]);
    assert_exit(&missing, 3, "mesh quality missing file");
}

#[test]
fn cad_validate_no_write_leaves_directory_unchanged() {
    let dir = temp_dir("cad-validate-nowrite");
    // Minimal ASCII STL tetrahedron.
    let stl = write(
        &dir,
        "tet.stl",
        "solid tet\n facet normal 0 0 -1\n  outer loop\n   vertex 0 0 0\n   vertex 0 1 0\n   vertex 1 0 0\n  endloop\n endfacet\n facet normal 0 -1 0\n  outer loop\n   vertex 0 0 0\n   vertex 1 0 0\n   vertex 0 0 1\n  endloop\n endfacet\n facet normal -1 0 0\n  outer loop\n   vertex 0 0 0\n   vertex 0 0 1\n   vertex 0 1 0\n  endloop\n endfacet\n facet normal 0.577 0.577 0.577\n  outer loop\n   vertex 1 0 0\n   vertex 0 1 0\n   vertex 0 0 1\n  endloop\n endfacet\nendsolid tet\n",
    );
    let out = run(
        &dir,
        &["cad", "validate", stl.to_str().unwrap(), "--units", "m", "--no-write"],
    );
    let v = stdout_json(&out);
    assert!(v["report_path"].is_null(), "{v}");
    assert!(!dir.join("tet.validation.json").exists());
}

#[test]
fn vlm_refuses_ignored_flags_by_name() {
    let dir = temp_dir("vlm-ignored-flags");
    let avl = write(
        &dir,
        "rect_wing.avl",
        "Rectangular wing\n0.0\n0 0 0.0\n6.0 1.0 6.0\n0.0 0.0 0.0\nSURFACE\nRectWing\n4 0.0 24 0.0\nYDUPLICATE\n0.0\nSECTION\n0.0 0.0 0.0 1.0 0.0\nNACA\n0012\nSECTION\n0.0 3.0 0.0 1.0 0.0\nNACA\n0012\n",
    );
    let avl_arg = avl.to_str().unwrap();
    let params = write(
        &dir,
        "wing.json",
        r#"{"span_m":6.0,"root_chord_m":1.0,"tip_chord_m":1.0,"thickness_ratio":0.12,"span_stations":8,"chord_points":8}"#,
    );
    let params_arg = params.to_str().unwrap();

    // Each flag below used to be silently dropped on the avl/params
    // paths (and --gust-phase without --gust-amp on the plain path),
    // exiting 0 with a solve of a different problem than asked.
    for (args, named) in [
        (
            vec!["vlm", "--avl", avl_arg, "--ground-height", "2"],
            vec!["--avl", "--ground-height"],
        ),
        (
            vec!["vlm", "--avl", avl_arg, "--gust-wavelength", "3"],
            vec!["--avl", "--gust-wavelength"],
        ),
        (
            vec!["vlm", "--avl", avl_arg, "--gust-phase", "30"],
            vec!["--avl", "--gust-phase"],
        ),
        (
            vec!["vlm", "--params", params_arg, "--gust-wavelength", "3"],
            vec!["--params", "--gust-wavelength"],
        ),
        (
            vec!["vlm", "--params", params_arg, "--gust-phase", "30"],
            vec!["--params", "--gust-phase"],
        ),
    ] {
        let out = run(&dir, &args);
        assert_eq!(
            out.status.code(),
            Some(2),
            "{args:?} should exit 2\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for name in named {
            assert!(err.contains(name), "{args:?} stderr names {name}: {err}");
        }
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }

    // Plain path: --gust-phase without --gust-amp is refused by name
    // (anyhow ensure, like --gust-wavelength already was).
    let out = run(&dir, &["vlm", "--gust-phase", "30"]);
    let err = assert_fails(&out, "vlm --gust-phase without --gust-amp");
    assert!(err.contains("--gust-phase"), "stderr: {err}");
    assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));

    // Positive controls: each path alone, ground effect on params,
    // and a full gust specification still solve.
    assert_ok(&run(&dir, &["vlm", "--avl", avl_arg]), "vlm --avl");
    assert_ok(
        &run(&dir, &["vlm", "--params", params_arg, "--ground-height", "2"]),
        "vlm --params --ground-height",
    );
    assert_ok(
        &run(
            &dir,
            &[
                "vlm",
                "--gust-amp",
                "2",
                "--gust-wavelength",
                "3",
                "--gust-phase",
                "30",
            ],
        ),
        "vlm full gust",
    );
}

#[test]
fn verify_list_groups_refuses_ignored_group_and_cases_by_name() {
    let dir = temp_dir("verify-list-groups-conflicts");
    // --list-groups runs nothing, so --group/--cases selecting what runs
    // must be refused by name (clap exit 2), not silently ignored while
    // every group is printed.
    for (args, named) in [
        (
            vec!["verify", "--list-groups", "--group", "banana"],
            vec!["--list-groups", "--group"],
        ),
        (
            vec!["verify", "--list-groups", "--cases", "banana"],
            vec!["--list-groups", "--cases"],
        ),
        (
            vec!["verify", "--group", "banana", "--list-groups"],
            vec!["--list-groups", "--group"],
        ),
    ] {
        let out = run(&dir, &args);
        assert_eq!(
            out.status.code(),
            Some(2),
            "{args:?} should exit 2\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for name in named {
            assert!(err.contains(name), "{args:?} stderr names {name}: {err}");
        }
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // --ext is a global flag, so clap cannot conflict it with
    // --list-groups; the handler must refuse it by name in either
    // order, or the extension gates it selects (and an unknown id)
    // are silently dropped while every group is printed.
    for args in [
        vec!["verify", "--list-groups", "--ext", "banana"],
        vec!["--ext", "banana", "verify", "--list-groups"],
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for name in ["--ext", "--list-groups"] {
            assert!(err.contains(name), "{args:?} stderr names {name}: {err}");
        }
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Positive control: --list-groups alone still lists and exits 0.
    assert_ok(&run(&dir, &["verify", "--list-groups"]), "verify --list-groups");
}

#[test]
fn cluster_mpi_probe_and_gpu_info_cuda_emit_clean_json() {
    let dir = temp_dir("mpi-cuda-probe");
    let mpi = assert_ok(&run(&dir, &["cluster", "mpi-probe"]), "cluster mpi-probe");
    assert_eq!(mpi["feature_enabled"], false);
    assert_eq!(mpi["library_available"], false);

    let gpu = assert_ok(&run(&dir, &["gpu-info", "--cuda"]), "gpu-info --cuda");
    assert_eq!(gpu["cuda_ptx"]["feature_enabled"], false);
    assert_eq!(gpu["cuda_ptx"]["driver_available"], false);
}

#[test]
fn circuit_cli_solves_dc_transient_and_ac_and_refuses_bad_ranges() {
    let dir = temp_dir("circuit-cli");
    // Simple 5 V resistor divider: V1 (1->0) = 5 V, R1 (1->2) = 1k, R2 (2->0) = 1k -> V(2) = 2.5 V.
    let net_dc = dir.join("divider.json");
    std::fs::write(
        &net_dc,
        r#"{
  "n_nodes": 3,
  "elements": [
    { "VoltageSource": { "a": 1, "b": 0, "dc_v": 5.0, "ac_v": 1.0 } },
    { "Resistor": { "a": 1, "b": 2, "ohms": 1000.0 } },
    { "Resistor": { "a": 2, "b": 0, "ohms": 1000.0 } }
  ]
}"#,
    )
    .unwrap();
    let dc = assert_ok(&run(&dir, &["circuit", "dc", net_dc.to_str().unwrap()]), "circuit dc");
    // MNA solution vector is [V(1), V(2), I(V1)] (ground node 0 excluded).
    let v1 = dc["mna_solution"][0].as_f64().unwrap();
    let v2 = dc["mna_solution"][1].as_f64().unwrap();
    let iv1 = dc["mna_solution"][2].as_f64().unwrap();
    assert!((v1 - 5.0).abs() < 1e-9, "expected V(1)=5.0 V, got {v1}");
    assert!((v2 - 2.5).abs() < 1e-9, "expected V(2)=2.5 V, got {v2}");
    assert!((iv1 + 0.0025).abs() < 1e-9, "expected I(V1)=-2.5 mA, got {iv1}");
    assert_eq!(dc["node_labels"][0], "V(1)");
    assert_eq!(dc["node_labels"][1], "V(2)");
    assert!((dc["voltages_by_node"]["2"].as_f64().unwrap() - 2.5).abs() < 1e-9);

    let tr = assert_ok(
        &run(
            &dir,
            &[
                "circuit",
                "transient",
                net_dc.to_str().unwrap(),
                "--t-stop-s",
                "0.002",
                "--dt-s",
                "0.001",
            ],
        ),
        "circuit transient",
    );
    assert_eq!(tr["steps"], 2);

    let ac = assert_ok(
        &run(
            &dir,
            &[
                "circuit",
                "ac",
                net_dc.to_str().unwrap(),
                "--f-start-hz",
                "10",
                "--f-stop-hz",
                "1000",
                "--points",
                "3",
            ],
        ),
        "circuit ac",
    );
    assert_eq!(ac["frequencies_hz"].as_array().unwrap().len(), 3);

    // Invalid AC range fails loudly.
    let bad = run(
        &dir,
        &[
            "circuit",
            "ac",
            net_dc.to_str().unwrap(),
            "--f-start-hz",
            "1000",
            "--f-stop-hz",
            "10",
        ],
    );
    assert!(!bad.status.success());
}

#[test]
fn verify_refuses_ext_dir_without_ext_by_name() {
    let dir = temp_dir("verify-ext-dir-conflicts");
    // --ext-dir only adds a discovery root for the extension host verify
    // boots for --ext gates; without --ext the root (even a nonexistent
    // one) would be silently dropped, so refuse it by name in either
    // order and with --list-groups.
    for args in [
        vec!["verify", "--ext-dir", "no-such-ext-root"],
        vec!["--ext-dir", "no-such-ext-root", "verify", "--list-groups"],
        vec!["verify", "--list-groups", "--ext-dir", "."],
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for name in ["--ext-dir", "--ext"] {
            assert!(err.contains(name), "{args:?} stderr names {name}: {err}");
        }
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
}

#[test]
fn verify_refuses_profile_without_ext_by_name() {
    let dir = temp_dir("verify-profile-conflicts");
    // --profile only selects the extension boot profile for the host
    // verify boots for --ext gates; without --ext no host is booted,
    // so an explicit --profile (even an invalid one) would be
    // silently dropped. Refuse it by name in either order.
    for args in [
        vec!["verify", "--list-groups", "--profile", "core"],
        vec!["--profile", "banana", "verify", "--list-groups"],
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for name in ["--profile", "--ext"] {
            assert!(err.contains(name), "{args:?} stderr names {name}: {err}");
        }
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Positive controls: --list-groups alone still lists and exits 0,
    // and a launcher-derived profile (no explicit --profile) is not
    // refused. The launcher fixture is written the same way the
    // launcher test above writes one.
    assert_ok(
        &run(&dir, &["verify", "--list-groups"]),
        "verify --list-groups",
    );
    let file = dir.join("launcher.json");
    let out = run(
        &dir,
        &[
            "launcher",
            "write",
            "--profile",
            "drones",
            "--out",
            file.to_str().unwrap(),
        ],
    );
    assert!(
        out.status.success(),
        "launcher write: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    assert_ok(
        &run(
            &dir,
            &[
                "--launcher",
                file.to_str().unwrap(),
                "verify",
                "--list-groups",
            ],
        ),
        "--launcher verify --list-groups",
    );
}

#[test]
fn run_remote_refuses_ext_selection_flags_by_name() {
    let dir = temp_dir("run-remote-ext-flags");
    // --profile/--ext/--ext-dir only select the extension host a
    // local run boots; `run --remote` never boots one (the worker
    // boots its own selection at `worker serve` launch), so each
    // would be silently dropped. The scene path deliberately does
    // not exist, so a refusal naming the flag (not a scene-read
    // error) also proves the check runs before any scene read or
    // submit. --ext-dir points at an existing directory so only the
    // refusal can fail it.
    let missing = dir.join("missing.json");
    let missing_arg = missing.to_str().unwrap();
    let ext_root = temp_dir("run-remote-ext-root");
    let ext_root_arg = ext_root.to_str().unwrap();
    for (args, flag) in [
        (
            vec![
                "--profile",
                "banana",
                "run",
                missing_arg,
                "--remote",
                "127.0.0.1:1",
            ],
            "--profile",
        ),
        (
            vec!["--ext", "user.x", "run", missing_arg, "--remote", "127.0.0.1:1"],
            "--ext",
        ),
        (
            vec![
                "--ext-dir",
                ext_root_arg,
                "run",
                missing_arg,
                "--remote",
                "127.0.0.1:1",
            ],
            "--ext-dir",
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for name in [flag, "--remote"] {
            assert!(err.contains(name), "{args:?} stderr names {name}: {err}");
        }
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Controls: plain --remote reaches the scene read (not the
    // refusal), and a launcher-derived profile (no explicit
    // --profile) is not refused either. The launcher fixture is
    // written the same way the launcher test above writes one.
    let out = run(&dir, &["run", missing_arg, "--remote", "127.0.0.1:1"]);
    let err = assert_fails(&out, "run --remote missing scene");
    assert!(err.contains("reading scene"), "stderr: {err}");
    assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));
    let file = dir.join("launcher.json");
    let out = run(
        &dir,
        &[
            "launcher",
            "write",
            "--profile",
            "drones",
            "--out",
            file.to_str().unwrap(),
        ],
    );
    assert!(
        out.status.success(),
        "launcher write: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let out = run(
        &dir,
        &[
            "--launcher",
            file.to_str().unwrap(),
            "run",
            missing_arg,
            "--remote",
            "127.0.0.1:1",
        ],
    );
    let err = assert_fails(&out, "--launcher run --remote missing scene");
    assert!(err.contains("reading scene"), "stderr: {err}");
    assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));
}

#[test]
fn run_rn_refuses_ext_selection_flags_by_name() {
    let dir = temp_dir("run-rn-ext-flags");
    // --profile/--ext/--ext-dir only select the extension host a
    // local scene run boots; the .rn branch of `run` never boots one
    // (it reads the script and runs it in the Rune sandbox), so each
    // would be silently dropped. The existing-script row proves the
    // run no longer exits 0 having ignored the flag; the
    // missing-script rows prove the refusal runs before the script
    // is read (a refusal naming the flag, not a script-read error).
    // --ext-dir points at an existing directory so only the refusal
    // can fail it.
    let good = write(&dir, "good.rn", "pub fn main() { 7 }\n");
    let good_arg = good.to_str().unwrap();
    let out = run(&dir, &["--ext", "banana", "run", good_arg]);
    let err = assert_fails(&out, "--ext banana run good.rn");
    for name in ["--ext", "banana"] {
        assert!(err.contains(name), "stderr names {name}: {err}");
    }
    assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));
    let missing = dir.join("missing.rn");
    let missing_arg = missing.to_str().unwrap();
    let ext_root = temp_dir("run-rn-ext-root");
    let ext_root_arg = ext_root.to_str().unwrap();
    for (args, flag) in [
        (vec!["--profile", "banana", "run", missing_arg], "--profile"),
        (vec!["--ext", "user.x", "run", missing_arg], "--ext"),
        (
            vec!["--ext-dir", ext_root_arg, "run", missing_arg],
            "--ext-dir",
        ),
    ] {
        let out = run(&dir, &args);
        let err = assert_fails(&out, "run missing.rn with ext-selection flag");
        assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        assert!(
            !err.contains("reading Rune script"),
            "{args:?} refused before script read: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Controls: a plain .rn run still exits 0, and a launcher-derived
    // profile (no explicit --profile) is not refused. The launcher
    // fixture is written the same way the launcher test above writes
    // one.
    let ran = assert_ok(&run(&dir, &["run", good_arg]), "run good.rn");
    assert_eq!(ran["return_value"], 7, "{ran}");
    let file = dir.join("launcher.json");
    let out = run(
        &dir,
        &[
            "launcher",
            "write",
            "--profile",
            "drones",
            "--out",
            file.to_str().unwrap(),
        ],
    );
    assert!(
        out.status.success(),
        "launcher write: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let ran = assert_ok(
        &run(
            &dir,
            &["--launcher", file.to_str().unwrap(), "run", good_arg],
        ),
        "--launcher run good.rn",
    );
    assert_eq!(ran["return_value"], 7, "{ran}");
}

#[test]
fn remote_submit_refuses_wait_only_flags_without_wait_by_name() {
    let dir = temp_dir("remote-submit-wait-only");
    // --out-dir/--timeout-s are documented as --wait-only: without
    // --wait the job used to be submitted and exit 0 queued with both
    // flags silently ignored. The bundle path deliberately does not
    // exist, so a refusal naming the flag (not a bundle-read error)
    // also proves the check runs before any bundle read or submit.
    // --token-env PATH: PATH is always set, so client construction
    // succeeds and only the flag refusal / missing bundle can fail.
    let base = [
        "remote",
        "submit",
        "--url",
        "http://127.0.0.1:1",
        "--token-env",
        "PATH",
        "--bundle",
        "missing-bundle.json",
    ];
    // --out-dir without --wait: clap usage error, exit 2.
    let mut args = base.to_vec();
    args.extend(["--out-dir", "somewhere"]);
    let out = run(&dir, &args);
    assert_eq!(
        out.status.code(),
        Some(2),
        "{args:?} should exit 2\nstdout:\n{}\nstderr:\n{}",
        stdout(&out),
        stderr(&out)
    );
    let err = stderr(&out);
    for name in ["--out-dir", "--wait"] {
        assert!(err.contains(name), "{args:?} stderr names {name}: {err}");
    }
    assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    // --timeout-s (non-default) without --wait: refused by name
    // before the bundle is read or anything is submitted.
    let mut args = base.to_vec();
    args.extend(["--timeout-s", "10"]);
    let out = run(&dir, &args);
    assert!(
        !out.status.success(),
        "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
        stdout(&out),
        stderr(&out)
    );
    let err = stderr(&out);
    for name in ["--timeout-s", "--wait"] {
        assert!(err.contains(name), "{args:?} stderr names {name}: {err}");
    }
    assert!(
        !err.contains("reading bundle"),
        "{args:?} must refuse before reading the bundle: {err}"
    );
    assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    // Positive controls: with --wait both flags are accepted (the run
    // then fails on the missing bundle, not on the flags), and an
    // explicit --timeout-s 3600 equals the default, so it is not
    // refused without --wait either.
    for extra in [
        vec!["--wait", "--out-dir", "somewhere", "--timeout-s", "10"],
        vec!["--timeout-s", "3600"],
    ] {
        let mut args = base.to_vec();
        args.extend(extra);
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail on the missing bundle"
        );
        let err = stderr(&out);
        assert!(
            err.contains("reading bundle"),
            "{args:?} should reach the bundle read: {err}"
        );
    }
}

#[test]
fn gpu_info_refuses_check_dims_only_flags_without_check_dims_by_name() {
    let dir = temp_dir("gpu-info-check-dims-only");
    // --demonstrate-refusal/--bytes-per-cell only affect the
    // --check-dims budget check: without --check-dims both used to be
    // silently dropped, exiting 0 with status "not_requested".
    // --demonstrate-refusal without --check-dims: clap usage error.
    let out = run(&dir, &["gpu-info", "--demonstrate-refusal"]);
    assert_eq!(
        out.status.code(),
        Some(2),
        "gpu-info --demonstrate-refusal should exit 2\nstdout:\n{}\nstderr:\n{}",
        stdout(&out),
        stderr(&out)
    );
    let err = stderr(&out);
    for name in ["--demonstrate-refusal", "--check-dims"] {
        assert!(err.contains(name), "stderr names {name}: {err}");
    }
    assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));
    // --bytes-per-cell (non-default) without --check-dims: refused by
    // name before the GPU probe, so no adapter JSON reaches stdout.
    let out = run(&dir, &["gpu-info", "--bytes-per-cell", "96"]);
    assert!(
        !out.status.success(),
        "gpu-info --bytes-per-cell 96 should fail\nstdout:\n{}\nstderr:\n{}",
        stdout(&out),
        stderr(&out)
    );
    let err = stderr(&out);
    for name in ["--bytes-per-cell", "--check-dims"] {
        assert!(err.contains(name), "stderr names {name}: {err}");
    }
    assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));
    // Positive controls: both flags are accepted with --check-dims,
    // and an explicit --bytes-per-cell 55 equals the default, so it
    // is not refused without --check-dims either.
    let checked = assert_ok(
        &run(
            &dir,
            &[
                "gpu-info",
                "--check-dims",
                "16,16,16",
                "--bytes-per-cell",
                "96",
                "--demonstrate-refusal",
            ],
        ),
        "gpu-info check-dims with both flags",
    );
    assert_eq!(checked["vram_governor"]["status"], "accepted", "{checked}");
    let explicit_default = assert_ok(
        &run(&dir, &["gpu-info", "--bytes-per-cell", "55"]),
        "gpu-info explicit default bytes-per-cell",
    );
    assert_eq!(
        explicit_default["vram_governor"]["status"], "not_requested",
        "{explicit_default}"
    );
}

#[test]
fn cfd_lbm_external_refuses_units_without_stl_by_name() {
    let dir = temp_dir("lbm-external-units-without-stl");
    // --units only describes the --stl mesh: without --stl it used to
    // be silently dropped (never even parsed) while the built-in
    // demo cube was solved, exiting 0.
    for units in ["mm", "furlongs"] {
        let out = run(
            &dir,
            &[
                "cfd",
                "lbm-external",
                "--units",
                units,
                "--res",
                "8",
                "--steps",
                "1",
            ],
        );
        assert_eq!(
            out.status.code(),
            Some(2),
            "cfd lbm-external --units {units} without --stl should exit 2\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for name in ["--units", "--stl"] {
            assert!(err.contains(name), "stderr names {name}: {err}");
        }
        assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));
    }
}

#[test]
fn ext_run_keep_without_load_is_refused_by_name() {
    let dir = temp_dir("ext-keep");
    for args in [
        vec!["ext", "run", "scene.json", "--keep"],
        vec!["ext", "run", "--keep", "scene.json"],
    ] {
        let out = run(&dir, &args);
        assert_eq!(out.status.code(), Some(2), "stderr: {}", stderr(&out));
        assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));
        let err = stderr(&out);
        assert!(err.contains("--keep"), "stderr: {err}");
        assert!(err.contains("--load"), "stderr: {err}");
    }
}

#[test]
fn worker_serve_refuses_token_and_token_env_together_by_name() {
    let dir = temp_dir("worker-token-conflict");
    let var = "BLACKBIRD_TEST_UNSET_TOKEN_VAR";
    let run_unset = |args: &[&str]| -> Output {
        Command::new(env!("CARGO_BIN_EXE_blackbird"))
            .args(args)
            .current_dir(&dir)
            .env_remove("RUST_LOG")
            .env_remove(var)
            .env_remove("BLACKBIRD_TOKEN")
            .output()
            .expect("spawn blackbird binary")
    };
    // --token + --token-env used to silently drop the literal token
    // (undocumented precedence). Both orders must refuse by name.
    for args in [
        vec!["worker", "serve", "--token", "literal", "--token-env", var],
        vec!["worker", "serve", "--token-env", var, "--token", "literal"],
    ] {
        let out = run_unset(&args);
        assert_eq!(
            out.status.code(),
            Some(2),
            "worker serve --token + --token-env should exit 2\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));
        let err = stderr(&out);
        for name in ["--token", "--token-env"] {
            assert!(err.contains(name), "stderr names {name}: {err}");
        }
        assert!(
            err.contains("cannot be used with"),
            "stderr names the conflict: {err}"
        );
    }
    // Positive controls: each flag alone reaches token resolution.
    let out = run_unset(&["worker", "serve", "--token-env", var]);
    assert_eq!(out.status.code(), Some(1), "stderr: {}", stderr(&out));
    assert!(stderr(&out).contains(var), "stderr: {}", stderr(&out));
    assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));
    let out = run_unset(&["worker", "serve", "--token", ""]);
    assert_eq!(out.status.code(), Some(1), "stderr: {}", stderr(&out));
    assert!(
        stderr(&out).contains("empty"),
        "stderr names empty-token refusal: {}",
        stderr(&out)
    );
    assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));
}

#[test]
fn report_refuses_extension_flags_by_name() {
    let dir = temp_dir("report-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but `report` never
    // boots an extension host and its JSON has no extensions key, so
    // each would be silently dropped: `report --ext banana` used to
    // report green core-only, `--profile banana` was never validated,
    // and a nonexistent `--ext-dir` was never checked. Refuse each by
    // name, in either flag order, pointing at `verify --ext` where
    // extension gates actually run. The refusal runs before the
    // project root is resolved, so a temp dir is fine here.
    for (args, flag) in [
        (
            vec!["report", "--group", "tier", "--ext", "banana"],
            "--ext (banana)",
        ),
        (
            vec!["--ext", "banana", "report", "--group", "tier"],
            "--ext (banana)",
        ),
        (
            vec!["report", "--group", "tier", "--profile", "banana"],
            "--profile (banana)",
        ),
        (
            vec!["report", "--group", "tier", "--ext-dir", "no-such-ext-root"],
            "--ext-dir (no-such-ext-root)",
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for name in [flag, "verify --ext"] {
            assert!(err.contains(name), "{args:?} stderr names {name}: {err}");
        }
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Combined flags are all named in one refusal, not one at a time.
    let out = run(
        &dir,
        &["--profile", "core", "--ext", "banana", "report", "--group", "tier"],
    );
    let err = assert_fails(&out, "--profile core --ext banana report");
    for name in ["--profile (core)", "--ext (banana)", "verify --ext"] {
        assert!(err.contains(name), "stderr names {name}: {err}");
    }
    assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));
    // Controls: the core-only subset report still exits 0 green, and
    // a launcher-derived profile (no explicit --profile) is not
    // refused. The launcher fixture is written the same way the
    // launcher test above writes one; report runs from the repo
    // root, as the gate does.
    let repo = repo_path(&[]);
    let report = assert_ok(
        &run(&repo, &["report", "--group", "tier"]),
        "report --group tier",
    );
    assert_eq!(report["mode"], "subset", "{report}");
    assert_eq!(report["report_all_green"], true, "{report}");
    let file = dir.join("launcher.json");
    let out = run(
        &dir,
        &[
            "launcher",
            "write",
            "--profile",
            "drones",
            "--out",
            file.to_str().unwrap(),
        ],
    );
    assert!(
        out.status.success(),
        "launcher write: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let report = assert_ok(
        &run(
            &repo,
            &[
                "--launcher",
                file.to_str().unwrap(),
                "report",
                "--group",
                "tier",
            ],
        ),
        "--launcher report --group tier",
    );
    assert_eq!(report["mode"], "subset", "{report}");
    assert_eq!(report["report_all_green"], true, "{report}");
}

#[test]
fn ext_scaffold_refuses_extension_flags_by_name() {
    let dir = temp_dir("ext-scaffold-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but `ext scaffold`
    // only writes a new extension directory: it never boots an
    // extension host and never discovers existing extensions, so each
    // would be silently dropped (`--ext banana ext scaffold` used to
    // exit 0 and write the scaffold, `--profile banana` was never
    // validated, and a nonexistent `--ext-dir` was never checked).
    // Refuse each by name, in either flag order, before anything is
    // written.
    for (args, flag) in [
        (
            vec!["--ext", "banana", "ext", "scaffold", "user.probe", "--out", "ext-root/user.probe"],
            "--ext (banana)",
        ),
        (
            vec!["ext", "scaffold", "user.probe", "--out", "ext-root/user.probe", "--ext", "banana"],
            "--ext (banana)",
        ),
        (
            vec!["--profile", "banana", "ext", "scaffold", "user.probe", "--out", "ext-root/user.probe"],
            "--profile (banana)",
        ),
        (
            vec!["--ext-dir", "no-such-ext-root", "ext", "scaffold", "user.probe", "--out", "ext-root/user.probe"],
            "--ext-dir (no-such-ext-root)",
        ),
    ] {
        let out = run(&dir, &args);
        let err = assert_fails(&out, "ext scaffold with extension flag");
        for name in [flag, "ext scaffold"] {
            assert!(err.contains(name), "{args:?} stderr names {name}: {err}");
        }
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
        assert!(
            !dir.join("ext-root/user.probe").exists(),
            "{args:?} must write nothing"
        );
    }
    // Combined flags are all named in one refusal, not one at a time.
    let out = run(
        &dir,
        &[
            "--profile", "core", "--ext", "banana", "--ext-dir", "no-such-ext-root",
            "ext", "scaffold", "user.probe", "--out", "ext-root/user.probe",
        ],
    );
    let err = assert_fails(&out, "combined extension flags with ext scaffold");
    for name in ["--profile (core)", "--ext (banana)", "--ext-dir (no-such-ext-root)"] {
        assert!(err.contains(name), "stderr names {name}: {err}");
    }
    assert!(!dir.join("ext-root/user.probe").exists(), "must write nothing");
    // Controls: plain scaffold still exits 0, and a launcher-derived
    // profile (no explicit --profile) is not refused.
    let out = run(
        &dir,
        &["ext", "scaffold", "user.probe", "--out", "ext-root/user.probe"],
    );
    assert_ok(&out, "ext scaffold");
    let file = dir.join("launcher.json");
    let out = run(
        &dir,
        &["launcher", "write", "--profile", "drones", "--out", file.to_str().unwrap()],
    );
    assert!(out.status.success(), "launcher write: {}", stderr(&out));
    let out = run(
        &dir,
        &[
            "--launcher", file.to_str().unwrap(),
            "ext", "scaffold", "user.second", "--out", "ext-root/user.second",
        ],
    );
    assert_ok(&out, "--launcher ext scaffold");
}

#[test]
fn ext_validate_refuses_profile_and_ext_flags_by_name() {
    let dir = temp_dir("ext-validate-ext-flags");
    scaffold_rune_solver(&dir, "ext-root", "user.probe", "{ \"cl\": 0.42 }");
    // --profile/--ext select which extensions a booted host loads;
    // `ext validate` never loads: it discovers (honouring --ext-dir
    // roots) and validates every discovered extension, or the one id
    // named. So `--ext banana ext validate` used to exit 0 with
    // "valid": true for user.probe, and `--profile core ext validate`
    // likewise validated everything the core profile would not load.
    // Refuse each by name, in either flag order.
    for (args, flag) in [
        (
            vec!["--ext", "banana", "--ext-dir", "ext-root", "ext", "validate"],
            "--ext (banana)",
        ),
        (
            vec!["--ext-dir", "ext-root", "ext", "validate", "--ext", "banana"],
            "--ext (banana)",
        ),
        (
            vec!["--profile", "core", "--ext-dir", "ext-root", "ext", "validate"],
            "--profile (core)",
        ),
        (
            vec![
                "--ext", "user.probe", "--ext-dir", "ext-root", "ext", "validate", "user.probe",
            ],
            "--ext (user.probe)",
        ),
    ] {
        let out = run(&dir, &args);
        let err = assert_fails(&out, "ext validate with selection flag");
        for name in [flag, "ext validate"] {
            assert!(err.contains(name), "{args:?} stderr names {name}: {err}");
        }
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Combined flags are all named in one refusal, not one at a time.
    let out = run(
        &dir,
        &[
            "--profile", "core", "--ext", "banana", "--ext-dir", "ext-root", "ext", "validate",
        ],
    );
    let err = assert_fails(&out, "combined selection flags with ext validate");
    for name in ["--profile (core)", "--ext (banana)"] {
        assert!(err.contains(name), "stderr names {name}: {err}");
    }
    // Controls: --ext-dir still selects the roots validate walks, and
    // a launcher-derived profile (no explicit --profile) is not refused.
    let out = run(&dir, &["--ext-dir", "ext-root", "ext", "validate"]);
    let report = assert_ok(&out, "ext validate with --ext-dir");
    assert_eq!(report["valid"], true);
    assert_eq!(report["checked"], 1);
    let file = dir.join("launcher.json");
    let out = run(
        &dir,
        &["launcher", "write", "--profile", "drones", "--out", file.to_str().unwrap()],
    );
    assert!(out.status.success(), "launcher write: {}", stderr(&out));
    let out = run(
        &dir,
        &[
            "--launcher",
            file.to_str().unwrap(),
            "--ext-dir",
            "ext-root",
            "ext",
            "validate",
        ],
    );
    assert_ok(&out, "--launcher ext validate");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn ext_build_refuses_selection_flags_by_name() {
    let dir = temp_dir("ext-build-ext-flags");
    scaffold_rune_solver(&dir, "ext-root", "user.probe", "{ \"cl\": 0.42 }");
    // --profile/--ext select which extensions a booted host loads and
    // --ext-dir adds discovery roots; `ext build` does neither for a
    // directory target (it builds that directory and rewrites its
    // pins), and for an id target discovery only validates the
    // profile string and loads/selects nothing. So `--ext banana ext
    // build <dir>`, `--profile banana/core ext build <dir>`, and
    // `--ext-dir <missing> ext build <dir>` all used to exit 0 with
    // the selection silently dropped. Refuse each by name, in either
    // flag order, before anything is built or rewritten. --ext-dir
    // stays honoured for the id form, where it is a discovery root.
    let out = run(&dir, &["ext", "build", "ext-root/user.probe"]);
    assert_ok(&out, "plain ext build of a rune mod");
    let manifest = dir.join("ext-root/user.probe/extension.json");
    let snapshot = std::fs::read(&manifest).expect("read manifest after plain build");
    for (args, flag) in [
        (
            vec!["--ext", "banana", "ext", "build", "ext-root/user.probe"],
            "--ext (banana)",
        ),
        (
            vec!["ext", "build", "ext-root/user.probe", "--ext", "banana"],
            "--ext (banana)",
        ),
        (
            vec!["--profile", "banana", "ext", "build", "ext-root/user.probe"],
            "--profile (banana)",
        ),
        (
            vec!["--profile", "core", "ext", "build", "ext-root/user.probe"],
            "--profile (core)",
        ),
        (
            vec!["--profile", "standard", "ext", "build", "ext-root/user.probe"],
            "--profile (standard)",
        ),
        (
            vec![
                "--ext-dir",
                "no-such-ext-root",
                "ext",
                "build",
                "ext-root/user.probe",
            ],
            "--ext-dir (no-such-ext-root)",
        ),
        (
            vec![
                "--ext", "banana", "--ext-dir", "ext-root", "ext", "build", "user.probe",
            ],
            "--ext (banana)",
        ),
        (
            vec![
                "--profile", "core", "--ext-dir", "ext-root", "ext", "build", "user.probe",
            ],
            "--profile (core)",
        ),
    ] {
        let out = run(&dir, &args);
        let err = assert_fails(&out, "ext build with selection flag");
        for name in [flag, "ext build"] {
            assert!(err.contains(name), "{args:?} stderr names {name}: {err}");
        }
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
        assert_eq!(
            std::fs::read(&manifest).expect("read manifest after refused build"),
            snapshot,
            "{args:?} must not rewrite extension.json"
        );
    }
    // Combined flags are all named once in one refusal, not one at a time.
    let out = run(
        &dir,
        &[
            "--profile",
            "core",
            "--ext",
            "banana",
            "--ext-dir",
            "no-such-ext-root",
            "ext",
            "build",
            "ext-root/user.probe",
        ],
    );
    let err = assert_fails(&out, "combined selection flags with ext build");
    for name in ["--profile (core)", "--ext (banana)", "--ext-dir (no-such-ext-root)"] {
        assert_eq!(
            err.matches(name).count(),
            1,
            "stderr names {name} exactly once: {err}"
        );
    }
    assert!(stdout(&out).is_empty(), "stdout: {}", stdout(&out));
    assert_eq!(
        std::fs::read(&manifest).expect("read manifest after refused build"),
        snapshot,
        "a refused build must not rewrite extension.json"
    );
    // Controls: --ext-dir still selects the roots the id form discovers
    // from, and a launcher-derived profile (no explicit --profile) is
    // not refused.
    let out = run(
        &dir,
        &["--ext-dir", "ext-root", "ext", "build", "user.probe"],
    );
    assert_ok(&out, "ext build by id with --ext-dir");
    let file = dir.join("launcher.json");
    let out = run(
        &dir,
        &["launcher", "write", "--profile", "drones", "--out", file.to_str().unwrap()],
    );
    assert!(out.status.success(), "launcher write: {}", stderr(&out));
    let out = run(
        &dir,
        &[
            "--launcher",
            file.to_str().unwrap(),
            "ext",
            "build",
            "ext-root/user.probe",
        ],
    );
    assert_ok(&out, "--launcher ext build");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gpu_info_refuses_extension_flags_by_name() {
    let dir = temp_dir("gpu-info-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but `gpu-info`
    // only probes the GPU adapter and never boots an extension
    // host, so each would be silently dropped: an invalid
    // --profile was never validated, `--ext banana` probed
    // core-only, and a nonexistent --ext-dir was never checked.
    // Refuse each by name, mirroring tier/selection, before
    // cmd_gpu_info so a refused `gpu-info` runs no GPU probe and
    // prints no adapter JSON.
    for (args, flags) in [
        (
            vec!["--profile", "banana", "gpu-info"],
            vec!["--profile (banana)"],
        ),
        (vec!["gpu-info", "--ext", "banana"], vec!["--ext (banana)"]),
        (
            vec!["--ext-dir", "no-such-ext-root", "gpu-info"],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "gpu-info",
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("gpu-info"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Precedence: the extension-flag refusal runs before
    // cmd_gpu_info, so it wins over the --bytes-per-cell
    // without --check-dims refusal inside cmd_gpu_info.
    let out = run(
        &dir,
        &["--profile", "banana", "gpu-info", "--bytes-per-cell", "96"],
    );
    assert!(
        !out.status.success(),
        "gpu-info precedence case should fail\nstdout:\n{}\nstderr:\n{}",
        stdout(&out),
        stderr(&out)
    );
    let err = stderr(&out);
    assert!(
        err.contains("--profile (banana)"),
        "precedence stderr names --profile: {err}"
    );
    assert!(
        err.contains("gpu-info"),
        "precedence stderr names the command: {err}"
    );
    assert!(
        !err.contains("--bytes-per-cell"),
        "precedence refusal must precede the --bytes-per-cell check: {err}"
    );
    assert!(
        stdout(&out).is_empty(),
        "precedence stdout: {}",
        stdout(&out)
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn weather_refuses_extension_flags_by_name() {
    let dir = temp_dir("weather-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but `weather`
    // only imports/freezes weather and never boots an extension
    // host, so each would be silently dropped: an invalid
    // --profile was never validated, `--ext banana` froze
    // core-only, and a nonexistent --ext-dir was never checked.
    // Refuse each by name, mirroring gpu-info, as the first
    // statement of the Weather arm — before coordinate
    // validation, before reading --from-file, before any network
    // fetch and before freezing — so a refused `weather` creates
    // no out_dir. The ghost --from-file keeps every case offline
    // even before the guard existed.
    let ghost = dir.join("ghost-weather.json");
    for (idx, (prefix, suffix, flags)) in [
        (
            vec!["--profile", "banana"],
            vec![],
            vec!["--profile (banana)"],
        ),
        (vec![], vec!["--ext", "banana"], vec!["--ext (banana)"]),
        (
            vec!["--ext-dir", "no-such-ext-root"],
            vec![],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec!["--profile", "banana"],
            vec!["--ext", "banana", "--ext-dir", "no-such-ext-root"],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ]
    .into_iter()
    .enumerate()
    {
        let out_dir = dir.join(format!("frozen-{idx}"));
        let mut args: Vec<String> = prefix.iter().map(|s| s.to_string()).collect();
        args.extend(
            [
                "weather",
                "--lat",
                "22.57",
                "--lon",
                "88.36",
                "--from-file",
                ghost.to_str().unwrap(),
                "--out-dir",
                out_dir.to_str().unwrap(),
            ]
            .iter()
            .map(|s| s.to_string()),
        );
        args.extend(suffix.iter().map(|s| s.to_string()));
        let arg_refs: Vec<&str> = args.iter().map(|s| s.as_str()).collect();
        let out = run(&dir, &arg_refs);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("weather"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(
            !err.contains("ghost-weather.json"),
            "{args:?} refusal must precede reading --from-file: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
        assert!(
            !out_dir.exists(),
            "{args:?} must not create out_dir {out_dir:?}"
        );
    }
    // Precedence: the extension-flag refusal is the first
    // statement of the Weather arm, so it wins over the
    // coordinate refusal and over a missing --from-file.
    let bad_lat_out = dir.join("frozen-bad-lat");
    let out = run(
        &dir,
        &[
            "--profile",
            "banana",
            "weather",
            "--lat",
            "91",
            "--lon",
            "0",
            "--out-dir",
            bad_lat_out.to_str().unwrap(),
        ],
    );
    assert!(
        !out.status.success(),
        "weather bad-lat precedence case should fail\nstdout:\n{}\nstderr:\n{}",
        stdout(&out),
        stderr(&out)
    );
    let err = stderr(&out);
    assert!(
        err.contains("--profile (banana)"),
        "bad-lat precedence stderr names --profile: {err}"
    );
    assert!(
        err.contains("weather"),
        "bad-lat precedence stderr names the command: {err}"
    );
    assert!(
        !err.contains("--lat must"),
        "extension-flag refusal must precede coordinate validation: {err}"
    );
    assert!(
        stdout(&out).is_empty(),
        "bad-lat precedence stdout: {}",
        stdout(&out)
    );
    assert!(
        !bad_lat_out.exists(),
        "bad-lat precedence must not create out_dir {bad_lat_out:?}"
    );
    let ghost_out = dir.join("frozen-ghost");
    let out = run(
        &dir,
        &[
            "weather",
            "--lat",
            "22.57",
            "--lon",
            "88.36",
            "--from-file",
            ghost.to_str().unwrap(),
            "--out-dir",
            ghost_out.to_str().unwrap(),
            "--ext",
            "banana",
        ],
    );
    assert!(
        !out.status.success(),
        "weather ghost-file precedence case should fail\nstdout:\n{}\nstderr:\n{}",
        stdout(&out),
        stderr(&out)
    );
    let err = stderr(&out);
    assert!(
        err.contains("--ext (banana)"),
        "ghost-file precedence stderr names --ext: {err}"
    );
    assert!(
        !err.contains("ghost-weather.json"),
        "extension-flag refusal must precede reading --from-file: {err}"
    );
    assert!(
        stdout(&out).is_empty(),
        "ghost-file precedence stdout: {}",
        stdout(&out)
    );
    assert!(
        !ghost_out.exists(),
        "ghost-file precedence must not create out_dir {ghost_out:?}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn aircraft_build_refuses_extension_flags_by_name() {
    let dir = temp_dir("aircraft-build-ext-flags");
    let assembly = write(
        &dir,
        "assembly.json",
        r#"{"name":"cli-it-trainer","components":[
             {"kind":"wing","material":"Al 7075-T6","name":"main_wing",
              "params":{"kind":"wing","span_m":4.0,"root_chord_m":1.0,
                        "tip_chord_m":0.8,"thickness_ratio":0.12,
                        "span_stations":5,"chord_points":12}}]}"#,
    );
    let assembly = assembly.to_str().unwrap();
    let materials = repo_path(&["materials"]);
    let materials = materials.to_str().unwrap();
    // --profile/--ext/--ext-dir are global flags, but `aircraft
    // build` only builds component meshes and never boots an
    // extension host, so each would be silently dropped: an
    // invalid --profile was never validated, `--ext banana`
    // built core-only, and a nonexistent --ext-dir was never
    // checked. Refuse each by name, mirroring aircraft list.
    // The refusal runs before the assembly file is read, so a
    // missing assembly still names the flag rather than the
    // file, and no out_dir is created.
    for (idx, (prefix, suffix, flags)) in [
        (
            vec!["--profile", "banana"],
            vec![],
            vec!["--profile (banana)"],
        ),
        (vec![], vec!["--ext", "banana"], vec!["--ext (banana)"]),
        (
            vec!["--ext-dir", "no-such-ext-root"],
            vec![],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec!["--profile", "banana"],
            vec!["--ext", "banana", "--ext-dir", "no-such-ext-root"],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ]
    .into_iter()
    .enumerate()
    {
        let out_dir = dir.join(format!("built-{idx}"));
        let mut args: Vec<String> = prefix.iter().map(|s| s.to_string()).collect();
        args.extend(
            [
                "aircraft",
                "build",
                assembly,
                out_dir.to_str().unwrap(),
                "--materials-dir",
                materials,
            ]
            .iter()
            .map(|s| s.to_string()),
        );
        args.extend(suffix.iter().map(|s| s.to_string()));
        let arg_refs: Vec<&str> = args.iter().map(|s| s.as_str()).collect();
        let out = run(&dir, &arg_refs);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("aircraft build"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
        assert!(
            !out_dir.exists(),
            "{args:?} must not create out_dir {out_dir:?}"
        );
    }
    // Precedence: a ghost input still names the flag, not the
    // file, and creates no out_dir.
    let ghost_out = dir.join("built-ghost");
    let out = run(
        &dir,
        &[
            "--ext",
            "banana",
            "aircraft",
            "build",
            "ghost.json",
            ghost_out.to_str().unwrap(),
            "--materials-dir",
            materials,
        ],
    );
    assert!(
        !out.status.success(),
        "aircraft build ghost-input case should fail\nstdout:\n{}\nstderr:\n{}",
        stdout(&out),
        stderr(&out)
    );
    let err = stderr(&out);
    assert!(
        err.contains("--ext (banana)"),
        "ghost-input stderr names --ext: {err}"
    );
    assert!(
        err.contains("aircraft build"),
        "ghost-input stderr names the command: {err}"
    );
    assert!(
        !err.contains("ghost.json"),
        "extension-flag refusal must precede reading the input: {err}"
    );
    assert!(
        stdout(&out).is_empty(),
        "ghost-input stdout: {}",
        stdout(&out)
    );
    assert!(
        !ghost_out.exists(),
        "ghost-input must not create out_dir {ghost_out:?}"
    );
    // Control: plain aircraft build still builds the assembly.
    let out_dir = dir.join("built-control");
    let report = assert_ok(
        &run(
            &dir,
            &[
                "aircraft",
                "build",
                assembly,
                out_dir.to_str().unwrap(),
                "--materials-dir",
                materials,
            ],
        ),
        "aircraft build (control)",
    );
    assert!(report["total_mass_kg"].as_f64().unwrap() > 0.0, "{report}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn cad_refuses_extension_flags_by_name() {
    let dir = temp_dir("cad-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but no `cad`
    // subcommand (validate/inspect/render/build/import-step/
    // edit/sketch/feature-tree/mates) boots an extension host,
    // so each would be silently dropped: an invalid --profile
    // was never validated, `--ext banana` ran core-only, and a
    // nonexistent --ext-dir was never checked. Refuse each by
    // name before any cad file is read or written, mirroring
    // aircraft build.
    for (prefix, suffix, flags) in [
        (
            vec!["--profile", "banana"],
            vec![],
            vec!["--profile (banana)"],
        ),
        (vec![], vec!["--ext", "banana"], vec!["--ext (banana)"]),
        (
            vec!["--ext-dir", "no-such-ext-root"],
            vec![],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec!["--profile", "banana"],
            vec!["--ext", "banana", "--ext-dir", "no-such-ext-root"],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ] {
        let mut args: Vec<String> = prefix.iter().map(|s| s.to_string()).collect();
        args.extend(["cad", "sketch"].iter().map(|s| s.to_string()));
        args.extend(suffix.iter().map(|s| s.to_string()));
        let arg_refs: Vec<&str> = args.iter().map(|s| s.as_str()).collect();
        let out = run(&dir, &arg_refs);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("cad"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Precedence: a ghost mesh on another subcommand still names
    // the flag, not the file.
    let out = run(
        &dir,
        &[
            "--ext",
            "banana",
            "cad",
            "inspect",
            "ghost.stl",
            "--units",
            "m",
        ],
    );
    assert!(
        !out.status.success(),
        "cad inspect ghost-input case should fail\nstdout:\n{}\nstderr:\n{}",
        stdout(&out),
        stderr(&out)
    );
    let err = stderr(&out);
    assert!(
        err.contains("--ext (banana)"),
        "ghost-input stderr names --ext: {err}"
    );
    assert!(
        !err.contains("ghost.stl"),
        "extension-flag refusal must precede reading the mesh: {err}"
    );
    assert!(
        stdout(&out).is_empty(),
        "ghost-input stdout: {}",
        stdout(&out)
    );
    // No output file: a refused feature-tree must not write its
    // --stl-out.
    let stl_out = dir.join("refused.stl");
    let out = run(
        &dir,
        &[
            "--ext",
            "banana",
            "cad",
            "feature-tree",
            "--stl-out",
            stl_out.to_str().unwrap(),
        ],
    );
    assert!(
        !out.status.success(),
        "cad feature-tree case should fail\nstdout:\n{}\nstderr:\n{}",
        stdout(&out),
        stderr(&out)
    );
    assert!(
        stderr(&out).contains("--ext (banana)"),
        "feature-tree stderr names --ext: {}",
        stderr(&out)
    );
    assert!(
        !stl_out.exists(),
        "refused cad feature-tree must not create {stl_out:?}"
    );
    // Control: plain cad sketch still solves.
    let report = assert_ok(&run(&dir, &["cad", "sketch"]), "cad sketch (control)");
    assert!(report["report"].is_object(), "{report}");
    assert!(report["points"].is_array(), "{report}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn struct_refuses_extension_flags_by_name() {
    let dir = temp_dir("struct-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but no
    // `struct` subcommand (run/validate/modal/thermal/
    // buckling/fatigue/fracture/optimize/nonlinear/explicit/
    // composite) boots an extension host, so each would be
    // silently dropped: an invalid --profile was never
    // validated, `--ext banana` ran core-only, and a
    // nonexistent --ext-dir was never checked. Refuse each by
    // name before any struct file is read or written,
    // mirroring cad.
    for (prefix, suffix, flags) in [
        (
            vec!["--profile", "banana"],
            vec![],
            vec!["--profile (banana)"],
        ),
        (vec![], vec!["--ext", "banana"], vec!["--ext (banana)"]),
        (
            vec!["--ext-dir", "no-such-ext-root"],
            vec![],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec!["--profile", "banana"],
            vec!["--ext", "banana", "--ext-dir", "no-such-ext-root"],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ] {
        let mut args: Vec<String> = prefix.iter().map(|s| s.to_string()).collect();
        args.extend(
            ["struct", "optimize", "--nx", "8", "--ny", "4"]
                .iter()
                .map(|s| s.to_string()),
        );
        args.extend(suffix.iter().map(|s| s.to_string()));
        let arg_refs: Vec<&str> = args.iter().map(|s| s.as_str()).collect();
        let out = run(&dir, &arg_refs);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("struct"),
            "{args:?} stderr names the command: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Precedence: a ghost scene on another subcommand still
    // names the flag, not the file.
    let out = run(
        &dir,
        &["--ext", "banana", "struct", "run", "ghost_struct.json"],
    );
    assert!(
        !out.status.success(),
        "struct run ghost-input case should fail\nstdout:\n{}\nstderr:\n{}",
        stdout(&out),
        stderr(&out)
    );
    let err = stderr(&out);
    assert!(
        err.contains("--ext (banana)"),
        "ghost-input stderr names --ext: {err}"
    );
    assert!(
        !err.contains("ghost_struct.json"),
        "extension-flag refusal must precede reading the scene: {err}"
    );
    assert!(
        stdout(&out).is_empty(),
        "ghost-input stdout: {}",
        stdout(&out)
    );
    // Control: plain struct optimize still solves.
    let opt = assert_ok(
        &run(
            &dir,
            &[
                "struct",
                "optimize",
                "--nx",
                "8",
                "--ny",
                "4",
                "--vol-frac",
                "0.5",
            ],
        ),
        "struct optimize (control)",
    );
    assert!(
        opt["final_compliance_j"].as_f64().unwrap() < opt["initial_compliance_j"].as_f64().unwrap(),
        "{opt}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn lbm_bench_and_cases_refuse_extension_flags_by_name() {
    let dir = temp_dir("lbm-bench-cases-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but neither
    // `lbm-bench` nor `lbm-cases` boots an extension host: the
    // bench runs the core GPU LBM kernel directly and the cases
    // run the core Job 3 proofs, so each flag would be silently
    // dropped (an invalid --profile was never validated,
    // `--ext banana` ran core-only, and a nonexistent
    // --ext-dir was never checked). Refuse each by name before
    // any GPU probe or kernel runs, mirroring struct.
    for (prefix, command, suffix, flags) in [
        (
            vec!["--profile", "banana"],
            vec!["lbm-bench", "--dim", "16", "--steps", "2"],
            vec![],
            vec!["--profile (banana)"],
        ),
        (
            vec![],
            vec!["lbm-bench", "--dim", "16", "--steps", "2"],
            vec!["--ext", "banana"],
            vec!["--ext (banana)"],
        ),
        (
            vec!["--ext-dir", "no-such-ext-root"],
            vec!["lbm-cases", "--quick"],
            vec![],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec!["--profile", "banana"],
            vec!["lbm-cases", "--quick"],
            vec!["--ext", "banana", "--ext-dir", "no-such-ext-root"],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ] {
        let mut args: Vec<String> = prefix.iter().map(|s| s.to_string()).collect();
        args.extend(command.iter().map(|s| s.to_string()));
        args.extend(suffix.iter().map(|s| s.to_string()));
        let arg_refs: Vec<&str> = args.iter().map(|s| s.as_str()).collect();
        let out = run(&dir, &arg_refs);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains(command[0]),
            "{args:?} stderr names the command: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Precedence: an invalid bench argument still names the
    // flag, not the argument error, so the refusal precedes
    // dispatch (and any GPU probe).
    let out = run(
        &dir,
        &[
            "--ext",
            "banana",
            "lbm-bench",
            "--dim",
            "16",
            "--steps",
            "0",
        ],
    );
    assert!(
        !out.status.success(),
        "lbm-bench zero-steps case should fail\nstdout:\n{}\nstderr:\n{}",
        stdout(&out),
        stderr(&out)
    );
    let err = stderr(&out);
    assert!(
        err.contains("--ext (banana)"),
        "zero-steps stderr names --ext: {err}"
    );
    assert!(
        !err.contains("--steps must be at least 1"),
        "extension-flag refusal must precede bench dispatch: {err}"
    );
    assert!(
        stdout(&out).is_empty(),
        "zero-steps stdout: {}",
        stdout(&out)
    );
    // Control: a plain tiny bench still runs (measured MLUPS
    // on whatever adapter exists, or a named no-adapter
    // refusal — never a fabricated number).
    let out = run(&dir, &["lbm-bench", "--dim", "16", "--steps", "2"]);
    if out.status.success() {
        let bench = stdout_json(&out);
        assert_eq!(bench["nx"], 16, "{bench}");
        assert_eq!(bench["steps"], 2, "{bench}");
        assert!(bench["mlups"].as_f64().unwrap() > 0.0, "{bench}");
    } else {
        let err = stderr(&out);
        assert!(err.to_lowercase().contains("adapter"), "stderr: {err}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn lbm_job4_to_job9_refuse_extension_flags_by_name() {
    let dir = temp_dir("lbm-job4-9-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but none of
    // lbm-job4..lbm-job9 boots an extension host: each runs a
    // core proof report (GPU/CPU proofs, governor arithmetic,
    // slab exchange) directly, so each flag would be silently
    // dropped (an invalid --profile was never validated,
    // `--ext banana` ran core-only, and a nonexistent
    // --ext-dir was never checked). Refuse each by name before
    // any proof runs, mirroring lbm-bench/lbm-cases. Every
    // command in the family is covered at least once.
    for (prefix, command, suffix, flags) in [
        (
            vec!["--profile", "banana"],
            vec!["lbm-job6"],
            vec![],
            vec!["--profile (banana)"],
        ),
        (
            vec![],
            vec!["lbm-job4", "--quick"],
            vec!["--ext", "banana"],
            vec!["--ext (banana)"],
        ),
        (
            vec!["--ext-dir", "no-such-ext-root"],
            vec!["lbm-job5", "--quick"],
            vec![],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec!["--profile", "banana"],
            vec!["lbm-job7", "--quick"],
            vec![],
            vec!["--profile (banana)"],
        ),
        (
            vec![],
            vec!["lbm-job8", "--quick"],
            vec!["--ext", "banana"],
            vec!["--ext (banana)"],
        ),
        (
            vec!["--profile", "banana"],
            vec!["lbm-job9"],
            vec!["--ext", "banana", "--ext-dir", "no-such-ext-root"],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ] {
        let mut args: Vec<String> = prefix.iter().map(|s| s.to_string()).collect();
        args.extend(command.iter().map(|s| s.to_string()));
        args.extend(suffix.iter().map(|s| s.to_string()));
        let arg_refs: Vec<&str> = args.iter().map(|s| s.as_str()).collect();
        let out = run(&dir, &arg_refs);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains(command[0]),
            "{args:?} stderr names the command: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: a plain lbm-job6 (governor arithmetic, no
    // kernel) still runs and reports its refusals.
    let job6 = stdout_json(&run(&dir, &["lbm-job6"]));
    assert_eq!(job6["refusals"]["fp16_512cubed"]["refused"], true, "{job6}");
    assert_eq!(job6["refusals"]["fp32_512cubed"]["refused"], true, "{job6}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn truth_refuses_extension_flags_by_name() {
    let dir = temp_dir("truth-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but truth
    // never boots an extension host: it runs the core truth
    // sweep directly, so each flag would be silently dropped
    // (an invalid --profile was never validated, `--ext banana`
    // ran core-only, and a nonexistent --ext-dir was never
    // checked). Refuse each by name before the sweep runs,
    // mirroring lbm-job4..lbm-job9.
    for (args, flags) in [
        (
            vec!["--profile", "banana", "truth"],
            vec!["--profile (banana)"],
        ),
        (vec!["truth", "--ext", "banana"], vec!["--ext (banana)"]),
        (
            vec!["--ext-dir", "no-such-ext-root", "truth"],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "truth",
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(err.contains("truth"), "{args:?} stderr names truth: {err}");
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: a plain truth still runs the sweep.
    let truth = stdout_json(&run(&dir, &["truth"]));
    assert_eq!(truth["rows"].as_array().unwrap().len(), 39, "{truth}");
    assert_eq!(truth["gpu_gates_rerun_here"], false, "{truth}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn vehicle_refuses_extension_flags_by_name() {
    let dir = temp_dir("vehicle-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but vehicle
    // never boots an extension host: it builds the vehicle
    // directly, so each flag would be silently dropped (an
    // invalid --profile was never validated, `--ext banana`
    // ran core-only, and a nonexistent --ext-dir was never
    // checked). Refuse each by name before anything is
    // written, mirroring truth.
    let out1 = dir.join("out-profile");
    let out2 = dir.join("out-ext");
    let out3 = dir.join("out-ext-dir");
    let out4 = dir.join("out-combined");
    for (args, flags, out_dir) in [
        (
            vec![
                "--profile",
                "banana",
                "vehicle",
                "drone",
                out1.to_str().unwrap(),
            ],
            vec!["--profile (banana)"],
            &out1,
        ),
        (
            vec![
                "vehicle",
                "drone",
                out2.to_str().unwrap(),
                "--ext",
                "banana",
            ],
            vec!["--ext (banana)"],
            &out2,
        ),
        (
            vec![
                "--ext-dir",
                "no-such-ext-root",
                "vehicle",
                "drone",
                out3.to_str().unwrap(),
            ],
            vec!["--ext-dir (no-such-ext-root)"],
            &out3,
        ),
        (
            vec![
                "--profile",
                "banana",
                "vehicle",
                "drone",
                out4.to_str().unwrap(),
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
            &out4,
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("vehicle"),
            "{args:?} stderr names vehicle: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
        assert!(!out_dir.exists(), "{args:?} created {}", out_dir.display());
    }
    // Control: a plain vehicle drone still builds real outputs.
    let materials = repo_path(&["materials"]);
    let materials = materials.to_str().unwrap().to_string();
    let out_dir = dir.join("drone");
    let report = assert_ok(
        &run(
            &dir,
            &[
                "vehicle",
                "drone",
                out_dir.to_str().unwrap(),
                "--materials-dir",
                &materials,
            ],
        ),
        "vehicle drone",
    );
    assert!(report["total_mass_kg"].as_f64().unwrap() > 0.0, "{report}");
    assert!(out_dir.join("model.glb").exists(), "GLB written");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn scenario_refuses_extension_flags_by_name() {
    let dir = temp_dir("scenario-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but scenario
    // never boots an extension host: it runs the starter
    // scenario directly, so each flag would be silently dropped
    // (an invalid --profile was never validated, `--ext banana`
    // ran core-only, and a nonexistent --ext-dir was never
    // checked). Refuse each by name before anything is
    // written, mirroring vehicle.
    let out1 = dir.join("out-profile");
    let out2 = dir.join("out-ext");
    let out3 = dir.join("out-ext-dir");
    let out4 = dir.join("out-combined");
    for (args, flags, out_dir) in [
        (
            vec![
                "--profile",
                "banana",
                "scenario",
                "quarter-car-bump",
                out1.to_str().unwrap(),
                "--steps",
                "1200",
            ],
            vec!["--profile (banana)"],
            &out1,
        ),
        (
            vec![
                "scenario",
                "quarter-car-bump",
                out2.to_str().unwrap(),
                "--steps",
                "1200",
                "--ext",
                "banana",
            ],
            vec!["--ext (banana)"],
            &out2,
        ),
        (
            vec![
                "--ext-dir",
                "no-such-ext-root",
                "scenario",
                "quarter-car-bump",
                out3.to_str().unwrap(),
                "--steps",
                "1200",
            ],
            vec!["--ext-dir (no-such-ext-root)"],
            &out3,
        ),
        (
            vec![
                "--profile",
                "banana",
                "scenario",
                "quarter-car-bump",
                out4.to_str().unwrap(),
                "--steps",
                "1200",
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
            &out4,
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("scenario"),
            "{args:?} stderr names scenario: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
        assert!(!out_dir.exists(), "{args:?} created {}", out_dir.display());
    }
    // Control: a plain scenario still runs end to end.
    let out_dir = dir.join("quarter");
    let report = assert_ok(
        &run(
            &dir,
            &[
                "scenario",
                "quarter-car-bump",
                out_dir.to_str().unwrap(),
                "--steps",
                "1200",
            ],
        ),
        "scenario quarter-car-bump",
    );
    assert_eq!(report["scenario"], "quarter-car-bump", "{report}");
    assert_eq!(report["gates_all_ok"], true, "{report}");
    assert_eq!(report["rows"].as_u64().unwrap(), 1201, "{report}");
    for file in ["timeseries.csv", "timeseries.json", "summary.txt"] {
        assert!(out_dir.join(file).exists(), "{file} written");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn launcher_refuses_extension_flags_by_name() {
    let dir = temp_dir("launcher-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but launcher
    // never boots an extension host: it only lists/writes/
    // validates launcher profiles, so each flag would be
    // silently dropped (an invalid --profile was never
    // validated, `--ext banana` ran core-only, and a
    // nonexistent --ext-dir was never checked). Refuse each
    // by name before anything is written, mirroring scenario.
    // The global flags go BEFORE the `launcher` token: after
    // `launcher write`, `--profile` is that subcommand's own
    // local profile argument, not the global selection flag.
    let combined_out = dir.join("combined-launcher.json");
    for (args, flags) in [
        (
            vec!["--profile", "banana", "launcher", "profiles"],
            vec!["--profile (banana)"],
        ),
        (
            vec!["--ext", "banana", "launcher", "profiles"],
            vec!["--ext (banana)"],
        ),
        (
            vec!["--ext-dir", "no-such-ext-root", "launcher", "profiles"],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "--ext",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
                "launcher",
                "write",
                "--out",
                combined_out.to_str().unwrap(),
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(
            err.contains("launcher"),
            "{args:?} stderr names launcher: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    assert!(
        !combined_out.exists(),
        "refused launcher write created {}",
        combined_out.display()
    );
    // Controls: plain launcher profiles still lists all seven
    // profiles, the local `launcher write --profile` argument
    // still writes its file, and a launcher-derived profile
    // (`--launcher <file>`, no explicit --profile) is not
    // refused.
    let out = run(&dir, &["launcher", "profiles"]);
    assert!(out.status.success(), "launcher profiles: {}", stderr(&out));
    let profiles: Value = serde_json::from_slice(&out.stdout).expect("profiles JSON");
    assert_eq!(profiles.as_array().expect("array").len(), 7);
    let written = dir.join("launcher.json");
    let out = run(
        &dir,
        &[
            "launcher",
            "write",
            "--profile",
            "drones",
            "--out",
            written.to_str().unwrap(),
        ],
    );
    assert!(
        out.status.success(),
        "launcher write --profile drones: {}",
        stderr(&out)
    );
    assert!(written.exists(), "launcher write created its file");
    // Plain write (local --profile left at its default) too.
    let plain = dir.join("plain-launcher.json");
    let out = run(
        &dir,
        &["launcher", "write", "--out", plain.to_str().unwrap()],
    );
    assert!(
        out.status.success(),
        "plain launcher write: {}",
        stderr(&out)
    );
    assert!(plain.exists(), "plain launcher write created its file");
    let out = run(
        &dir,
        &[
            "--launcher",
            written.to_str().unwrap(),
            "launcher",
            "profiles",
        ],
    );
    assert!(
        out.status.success(),
        "--launcher <file> launcher profiles: {}",
        stderr(&out)
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn demo_refuses_extension_flags_by_name() {
    let dir = temp_dir("demo-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but demo
    // never boots an extension host: it runs the demo solvers
    // directly, so each flag would be silently dropped (an
    // invalid --profile was never validated, `--ext banana`
    // ran core-only, and a nonexistent --ext-dir was never
    // checked). Refuse each by name, mirroring scenario. All
    // cases carry the bounded `--solvers panel_2d,vlm` subset
    // so a pre-fix run stays small.
    for (args, flags) in [
        (
            vec!["--profile", "banana", "demo", "--solvers", "panel_2d,vlm"],
            vec!["--profile (banana)"],
        ),
        (
            vec!["demo", "--solvers", "panel_2d,vlm", "--ext", "banana"],
            vec!["--ext (banana)"],
        ),
        (
            vec![
                "--ext-dir",
                "no-such-ext-root",
                "demo",
                "--solvers",
                "panel_2d,vlm",
            ],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
                "demo",
                "--solvers",
                "panel_2d,vlm",
                "--ext",
                "banana",
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(err.contains("demo"), "{args:?} stderr names demo: {err}");
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: a plain bounded demo still runs.
    let demo = assert_ok(
        &run(&dir, &["demo", "--solvers", "panel_2d,vlm"]),
        "demo --solvers panel_2d,vlm",
    );
    assert_eq!(demo["mode"], "subset", "{demo}");
    assert_eq!(demo["all_passed"], true, "{demo}");
    assert_eq!(demo["solvers"].as_array().unwrap().len(), 2, "{demo}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn live_refuses_extension_flags_by_name() {
    let dir = temp_dir("live-ext-flags");
    // --profile/--ext/--ext-dir are global flags, but live
    // never boots an extension host: it steps the cylinder
    // stepper directly, so each flag would be silently
    // dropped (an invalid --profile was never validated,
    // `--ext banana` ran core-only, and a nonexistent
    // --ext-dir was never checked). Refuse each by name,
    // mirroring demo. All cases carry the bounded
    // `--frames 1` so a pre-fix run stays small.
    for (args, flags) in [
        (
            vec!["--profile", "banana", "live", "cylinder", "--frames", "1"],
            vec!["--profile (banana)"],
        ),
        (
            vec!["live", "cylinder", "--frames", "1", "--ext", "banana"],
            vec!["--ext (banana)"],
        ),
        (
            vec![
                "--ext-dir",
                "no-such-ext-root",
                "live",
                "cylinder",
                "--frames",
                "1",
            ],
            vec!["--ext-dir (no-such-ext-root)"],
        ),
        (
            vec![
                "--profile",
                "banana",
                "--ext-dir",
                "no-such-ext-root",
                "live",
                "cylinder",
                "--frames",
                "1",
                "--ext",
                "banana",
            ],
            vec![
                "--profile (banana)",
                "--ext (banana)",
                "--ext-dir (no-such-ext-root)",
            ],
        ),
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        for flag in flags {
            assert!(err.contains(flag), "{args:?} stderr names {flag}: {err}");
        }
        assert!(err.contains("live"), "{args:?} stderr names live: {err}");
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    // Control: a plain bounded live run still steps. Stdout
    // is JSON Lines (one row per frame), so parse the line
    // manually rather than assert_ok's whole-stdout parse.
    let out = run(&dir, &["live", "cylinder", "--frames", "1"]);
    assert!(
        out.status.success(),
        "live cylinder --frames 1: {}",
        stderr(&out)
    );
    let text = stdout(&out);
    let lines: Vec<&str> = text.lines().filter(|l| !l.trim().is_empty()).collect();
    assert_eq!(lines.len(), 1, "one JSON row per frame:\n{text}");
    let frame: Value = serde_json::from_str(lines[0]).expect("frame row is JSON");
    assert!(
        !frame["particles"].as_array().unwrap().is_empty(),
        "{frame}"
    );
    assert!(frame["sim_time_s"].as_f64().unwrap() > 0.0, "{frame}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn verify_and_report_group_empty_entry_is_named() {
    let dir = temp_dir("group-empty-entry");
    // An empty segment in --group (leading, trailing, or doubled comma)
    // must be named as an empty entry, mirroring --cases, instead of the
    // core parser's "unknown verify group ''".
    for args in [
        vec!["verify", "--group", ","],
        vec!["verify", "--group", "tier,"],
        vec!["verify", "--group", "tier,,demo"],
        vec!["report", "--group", ",tier"],
    ] {
        let out = run(&dir, &args);
        assert!(
            !out.status.success(),
            "{args:?} should fail\nstdout:\n{}\nstderr:\n{}",
            stdout(&out),
            stderr(&out)
        );
        let err = stderr(&out);
        assert!(
            err.contains("empty entry"),
            "{args:?} stderr names the empty entry: {err}"
        );
        assert!(
            !err.contains("unknown verify group ''"),
            "{args:?} stderr must not blame an unknown group: {err}"
        );
        assert!(stdout(&out).is_empty(), "{args:?} stdout: {}", stdout(&out));
    }
    let _ = std::fs::remove_dir_all(&dir);
}
