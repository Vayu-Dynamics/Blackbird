// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! External FreeCAD (`freecadcmd`) backend: capability declaration, version
//! helper and the Python driver script for protocol `bb-geom/1`.
//!
//! The driver script is generated per request with the request/response file
//! paths embedded as single-quoted Python literals (see
//! [`crate::step_brep`] for the same escaping discipline). FreeCAD works in
//! millimetres internally; every dimension crossing the protocol is SI
//! metres and is converted at this boundary only.

use super::protocol::{KernelCapabilities, PROTOCOL_ID};

/// Executable name looked up on PATH when no explicit path is configured.
pub const FREECAD_EXE: &str = "freecadcmd";
/// Environment variable that overrides the FreeCAD executable path.
pub const FREECAD_EXE_ENV: &str = "BLACKBIRD_FREECAD_CMD";

/// Resolve the configured FreeCAD executable: environment override first,
/// then `freecadcmd` on PATH.
pub fn freecad_program() -> String {
    std::env::var(FREECAD_EXE_ENV)
        .ok()
        .filter(|s| !s.trim().is_empty())
        .unwrap_or_else(|| FREECAD_EXE.to_string())
}

/// Declared capabilities of the FreeCAD backend (external OCCT via FreeCAD).
pub fn freecad_capabilities() -> KernelCapabilities {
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
        // The FreeCAD driver does not yet implement these operations; a live
        // probe must not claim them.
        extrude_profile: false,
        extrude_wire: false,
        pocket: false,
        pocket_wire: false,
        hole: false,
        transform: false,
        mirror: false,
        pattern: false,
        revolve: false,
        sweep: false,
        loft: false,
        draft: false,
        topology: false,
        formats: vec![
            "step_ap214".to_string(),
            "step_ap242".to_string(),
            "step_ap203".to_string(),
            "stl".to_string(),
            "brep".to_string(),
        ],
    }
}

/// Version label reported by the driver when `FreeCAD.Version()` is
/// unavailable. Never presented as a verified FreeCAD version.
pub fn freecad_version() -> &'static str {
    "freecad-unknown"
}

/// Escapes a string as a single-quoted Python literal. Paths are passed to
/// the worker only through this function, never interpolated raw.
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

/// Builds the self-contained Python driver for one request/response pair.
/// `request_path` and `response_path` are absolute paths inside the request's
/// temporary workspace.
pub fn freecad_driver_script(request_path: &str, response_path: &str) -> String {
    let script = r#"# Blackbird geometry kernel worker -- protocol bb-geom/1
import json
import math
import os
import sys
import traceback

PROTOCOL = 'bb-geom/1'
BACKEND = 'freecad'
REQUEST_PATH = __REQUEST_PATH__
RESPONSE_PATH = __RESPONSE_PATH__

try:
    import FreeCAD
except Exception:
    FreeCAD = None

try:
    import Part
except Exception:
    Part = None

try:
    import MeshPart
except Exception:
    MeshPart = None


def backend_version():
    if FreeCAD is None:
        return None
    try:
        v = list(FreeCAD.Version())
        return '.'.join(str(x) for x in v[:3])
    except Exception:
        return None


def write_response(resp):
    with open(RESPONSE_PATH, 'w', encoding='utf-8') as f:
        json.dump(resp, f, indent=2)
        f.write('\n')


def failure(req, code, message, field=None, version=None):
    resp = {
        'protocol': PROTOCOL,
        'request_id': str(req.get('request_id', '')) if isinstance(req, dict) else '',
        'backend': BACKEND,
        'backend_version': version,
        'ok': False,
        'error': {'code': code, 'message': str(message)},
    }
    if field is not None:
        resp['error']['field'] = field
    return resp


def capabilities():
    return {
        'make_box': True,
        'make_cylinder': True,
        'boolean': True,
        'fillet': True,
        'chamfer': True,
        'shell': True,
        'step_import': True,
        'step_export': True,
        'tessellation': True,
        'measurement': True,
        'formats': ['step_ap214', 'step_ap242', 'step_ap203', 'stl', 'brep'],
    }


def measure(shape):
    try:
        bb = shape.BoundBox
        vol = float(shape.Volume) * 1e-9 if hasattr(shape, 'Volume') else None
        area = float(shape.Area) * 1e-6 if hasattr(shape, 'Area') else None
        return {
            'volume_m3': vol,
            'area_m2': area,
            'bbox_min_m': [bb.XMin * 1e-3, bb.YMin * 1e-3, bb.ZMin * 1e-3],
            'bbox_max_m': [bb.XMax * 1e-3, bb.YMax * 1e-3, bb.ZMax * 1e-3],
        }
    except Exception:
        return None


def check_number(op, key):
    value = float(op[key])
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError('%s must be finite and positive' % key)
    return value


def run(req):
    version = backend_version()
    op = req['operation']
    name = op.get('op')
    out = req.get('output') or {}
    out_step = out.get('step_path')
    out_stl = out.get('stl_path')

    if name == 'health':
        return {
            'protocol': PROTOCOL,
            'request_id': req['request_id'],
            'backend': BACKEND,
            'backend_version': version,
            'ok': True,
        }
    if name == 'capabilities':
        return {
            'protocol': PROTOCOL,
            'request_id': req['request_id'],
            'backend': BACKEND,
            'backend_version': version,
            'ok': True,
            'capabilities': capabilities(),
        }
    if Part is None:
        raise RuntimeError('FreeCAD Part module is not available in this freecadcmd build')
    if not out_step:
        raise ValueError('output.step_path is required')

    if name == 'make_box':
        w = check_number(op, 'width_m') * 1000.0
        h = check_number(op, 'height_m') * 1000.0
        d = check_number(op, 'depth_m') * 1000.0
        shape = Part.makeBox(w, h, d)
    elif name == 'make_cylinder':
        r = check_number(op, 'radius_m') * 1000.0
        h = check_number(op, 'height_m') * 1000.0
        shape = Part.makeCylinder(r, h)
    elif name == 'boolean':
        base = Part.read(op['base_step'])
        tool = Part.read(op['tool_step'])
        mode = op.get('mode')
        if mode == 'union':
            shape = base.fuse(tool)
        elif mode == 'cut':
            shape = base.cut(tool)
        elif mode == 'intersect':
            shape = base.common(tool)
        else:
            raise ValueError("unknown boolean mode '%s'" % mode)
    elif name == 'fillet':
        shape = Part.read(op['input_step'])
        radius = check_number(op, 'radius_m') * 1000.0
        shape = shape.makeFillet(radius, shape.Edges)
    elif name == 'chamfer':
        shape = Part.read(op['input_step'])
        distance = check_number(op, 'distance_m') * 1000.0
        shape = shape.makeChamfer(distance, shape.Edges)
    elif name == 'shell':
        shape = Part.read(op['input_step'])
        thickness = check_number(op, 'thickness_m') * 1000.0
        shape = shape.makeThickness([], -thickness, 1e-3)
    elif name == 'measure':
        shape = Part.read(op['input_step'])
        return {
            'protocol': PROTOCOL,
            'request_id': req['request_id'],
            'backend': BACKEND,
            'backend_version': version,
            'ok': True,
            'measured': measure(shape),
        }
    elif name == 'tessellate':
        if MeshPart is None:
            raise RuntimeError('FreeCAD MeshPart module is not available in this freecadcmd build')
        if not out_stl:
            raise ValueError('output.stl_path is required')
        shape = Part.read(op['input_step'])
        tess = req.get('tessellation') or {}
        linear = float(tess.get('linear_deflection_m', 0.001)) * 1000.0
        angular = float(tess.get('angular_deflection_rad', 0.25))
        mesh = MeshPart.meshFromShape(
            Shape=shape, LinearDeflection=linear, AngularDeflection=angular, Relative=False
        )
        mesh.write(out_stl)
        triangles = None
        try:
            triangles = int(mesh.CountFacets)
        except Exception:
            pass
        return {
            'protocol': PROTOCOL,
            'request_id': req['request_id'],
            'backend': BACKEND,
            'backend_version': version,
            'ok': True,
            'output_tessellation': out_stl,
            'tessellation_triangles': triangles,
            'measured': measure(shape),
        }
    else:
        raise ValueError("unsupported operation '%s'" % name)

    shape.exportStep(out_step)
    return {
        'protocol': PROTOCOL,
        'request_id': req['request_id'],
        'backend': BACKEND,
        'backend_version': version,
        'ok': True,
        'output_step': out_step,
        'measured': measure(shape),
    }


def main():
    req = {}
    version = backend_version()
    try:
        with open(REQUEST_PATH, 'r', encoding='utf-8') as f:
            req = json.load(f)
        if not isinstance(req, dict):
            raise ValueError('request JSON is not an object')
        resp = run(req)
    except KeyError as e:
        resp = failure(req, 'invalid_request', 'missing field: %s' % e, version=version)
    except ValueError as e:
        resp = failure(req, 'unsupported' if 'unsupported' in str(e).lower() else 'invalid_request', str(e), version=version)
    except Exception as e:
        tb = traceback.format_exc()
        resp = failure(req, 'backend_error', '%s\n%s' % (e, tb), version=version)
    write_response(resp)


main()
"#;
    script
        .replace("__REQUEST_PATH__", &py_string_literal(request_path))
        .replace("__RESPONSE_PATH__", &py_string_literal(response_path))
}

/// Driver script protocol identity used in tests.
pub fn protocol_id() -> &'static str {
    PROTOCOL_ID
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn driver_script_embeds_request_and_response_paths_safely() {
        let script = freecad_driver_script("C:\\tmp\\a'b\\request.json", "/tmp/bb/resp.json");
        assert!(script.contains("REQUEST_PATH = 'C:\\\\tmp\\\\a\\'b\\\\request.json'"));
        assert!(script.contains("RESPONSE_PATH = '/tmp/bb/resp.json'"));
        assert!(script.contains("PROTOCOL = 'bb-geom/1'"));
        assert!(script.contains("Part.makeBox"));
        assert!(script.contains("MeshPart.meshFromShape"));
        assert!(!script.contains("__REQUEST_PATH__"));
        assert!(!script.contains("__RESPONSE_PATH__"));
    }

    #[test]
    fn capabilities_declare_the_implemented_operations() {
        let caps = freecad_capabilities();
        assert!(caps.make_box && caps.make_cylinder && caps.boolean);
        assert!(caps.fillet && caps.chamfer && caps.shell);
        assert!(caps.step_import && caps.step_export && caps.tessellation);
        assert!(caps.measurement);
        assert_eq!(protocol_id(), PROTOCOL_ID);
    }
}
