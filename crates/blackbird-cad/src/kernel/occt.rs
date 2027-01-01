// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! External OpenCASCADE worker through Python (`cadquery-ocp` / `OCP`) for
//! protocol `bb-geom/1`.
//!
//! FreeCAD (`freecadcmd`) exposes the same OCCT kernel; this worker exists so
//! the exact-geometry path can run where only Python OCCT bindings are
//! installed. It is a separate child process: no GPL/LGPL code is linked into
//! Blackbird (AGENTS.md section 4). The generated script embeds the request
//! and response paths as single-quoted Python literals.
//!
//! Units: protocol values are metres. The worker sets both STEP read/write
//! units to metres so every OCCT internal coordinate stays in SI metres.

use super::protocol::{KernelCapabilities, PROTOCOL_ID};

/// Backend label reported by this worker.
pub const OCCT_BACKEND: &str = "occt-python-external";

pub fn occt_capabilities() -> KernelCapabilities {
    KernelCapabilities {
        make_box: true,
        make_cylinder: true,
        boolean: true,
        fillet: true,
        chamfer: true,
        shell: true,
        step_import: true,
        step_export: true,
        tessellation: true,
        measurement: true,
        extrude_profile: true,
        extrude_wire: true,
        pocket: true,
        pocket_wire: true,
        hole: true,
        transform: true,
        mirror: true,
        pattern: true,
        revolve: true,
        sweep: true,
        loft: true,
        draft: true,
        topology: true,
        formats: vec![
            "step_ap214".to_string(),
            "step_ap242".to_string(),
            "stl".to_string(),
        ],
    }
}

fn py_string_literal(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('\'');
    for ch in s.chars() {
        match ch {
            '\\' => out.push_str("\\\\"),
            '\'' => out.push_str("\\'"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\x{:02x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('\'');
    out
}

/// Builds the self-contained Python OCCT driver for one request/response pair.
pub fn occt_driver_script(request_path: &str, response_path: &str) -> String {
    let script = include_str!("../../../../scripts/bb_occt_worker.py");
    script
        .replace("__REQUEST_PATH__", &py_string_literal(request_path))
        .replace("__RESPONSE_PATH__", &py_string_literal(response_path))
}

/// Builds the persistent `--stdio` Python OCCT session script (imports `OCP` once).
pub fn occt_persistent_driver_script() -> String {
    let script = include_str!("../../../../scripts/bb_occt_worker.py");
    script
        .replace("__REQUEST_PATH__", "None")
        .replace("__RESPONSE_PATH__", "None")
}

/// Driver protocol identity used in tests.
pub fn protocol_id() -> &'static str {
    PROTOCOL_ID
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn occt_driver_embeds_paths_and_operations() {
        let script = occt_driver_script("C:\\\\tmp\\\\a'b\\\\request.json", "/tmp/bb/resp.json");
        assert!(script.contains("REQUEST_PATH = 'C:\\\\\\\\tmp\\\\\\\\a\\'b\\\\\\\\request.json'"));
        assert!(script.contains("BRepAlgoAPI_Cut"));
        assert!(script.contains("write.step.unit"));
        assert!(script.contains("MakeThickSolidByJoin"));
        assert!(!script.contains("__REQUEST_PATH__"));
    }

    #[test]
    fn occt_capabilities_cover_the_exact_operations() {
        let caps = occt_capabilities();
        assert!(caps.extrude_profile && caps.pocket && caps.hole);
        assert!(caps.transform && caps.mirror && caps.pattern && caps.topology);
        assert_eq!(protocol_id(), PROTOCOL_ID);
    }
}
