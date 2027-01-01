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
    let script = r#"# Blackbird geometry kernel worker -- protocol bb-geom/1 (OpenCASCADE via OCP)
import json
import math
import sys
import traceback

PROTOCOL = 'bb-geom/1'
BACKEND = 'occt-python-external'
REQUEST_PATH = __REQUEST_PATH__
RESPONSE_PATH = __RESPONSE_PATH__

try:
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism, BRepPrimAPI_MakeRevol
    from OCP.BRepBuilderAPI import (
        BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace, BRepBuilderAPI_Transform,
        BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire,
    )
    from OCP.GC import GC_MakeArcOfCircle, GC_MakeCircle, GC_MakeEllipse
    from OCP.GeomAPI import GeomAPI_PointsToBSpline
    from OCP.TColgp import TColgp_Array1OfPnt
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse, BRepAlgoAPI_Cut, BRepAlgoAPI_Common
    from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet, BRepFilletAPI_MakeChamfer
    from OCP.BRepOffsetAPI import (
        BRepOffsetAPI_MakeThickSolid, BRepOffsetAPI_MakePipeShell,
        BRepOffsetAPI_ThruSections, BRepOffsetAPI_DraftAngle,
    )
    from OCP.BRepOffset import BRepOffset_Skin
    from OCP.GeomAbs import GeomAbs_Arc
    from OCP.gp import gp_Pnt, gp_Vec, gp_Ax1, gp_Ax2, gp_Dir, gp_Trsf, gp_Pln
    from OCP.STEPControl import STEPControl_Writer, STEPControl_Reader, STEPControl_AsIs
    from OCP.Interface import Interface_Static
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.StlAPI import StlAPI_Writer
    from OCP.TopExp import TopExp, TopExp_Explorer
    from OCP.TopAbs import TopAbs_FACE, TopAbs_EDGE, TopAbs_SOLID, TopAbs_REVERSED, TopAbs_FORWARD
    from OCP.TopoDS import TopoDS
    from OCP.BRepGProp import BRepGProp, BRepGProp_Face
    from OCP.GProp import GProp_GProps
    from OCP.BRepCheck import BRepCheck_Analyzer
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    from OCP.BRepAdaptor import BRepAdaptor_Surface, BRepAdaptor_Curve
    from OCP.BRepTools import BRepTools
    from OCP.TopTools import TopTools_IndexedMapOfShape, TopTools_IndexedDataMapOfShapeListOfShape
    OCP_ERROR = None
except Exception as exc:  # pragma: no cover - reported as a backend error
    OCP_ERROR = str(exc)


def write_response(resp):
    with open(RESPONSE_PATH, 'w', encoding='utf-8') as f:
        json.dump(resp, f, indent=2)
        f.write('\n')


def failure(req, code, message, field=None):
    resp = {
        'protocol': PROTOCOL,
        'request_id': str(req.get('request_id', '')) if isinstance(req, dict) else '',
        'backend': BACKEND,
        'backend_version': backend_version(),
        'ok': False,
        'error': {'code': code, 'message': str(message)},
    }
    if field is not None:
        resp['error']['field'] = field
    return resp


def backend_version():
    try:
        from OCP.Standard import Standard_Version
        return 'occt-' + str(Standard_Version.String_s())
    except Exception:
        return None


def set_units():
    Interface_Static.SetCVal_s('xstep.cascade.unit', 'M')
    Interface_Static.SetCVal_s('write.step.unit', 'M')


def read_step(path):
    reader = STEPControl_Reader()
    status = reader.ReadFile(path)
    if status != 1:
        raise RuntimeError('could not read STEP file %s (status %s)' % (path, status))
    reader.TransferRoots()
    shape = reader.OneShape()
    if shape is None or shape.IsNull():
        raise RuntimeError('STEP file %s produced a null shape' % path)
    return shape


def write_step(shape, path):
    writer = STEPControl_Writer()
    writer.Transfer(shape, STEPControl_AsIs)
    status = writer.Write(path)
    if int(status) != 1:
        raise RuntimeError('STEP write failed for %s (status %s)' % (path, status))


def positive(op, key):
    value = float(op[key])
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError('%s must be finite and positive' % key)
    return value


def profile_wire(profile, z):
    poly = BRepBuilderAPI_MakePolygon()
    for point in profile:
        poly.Add(gp_Pnt(float(point[0]), float(point[1]), z))
    poly.Close()
    if not poly.IsDone():
        raise ValueError('profile did not form a closed wire')
    return poly.Wire()


def prism(profile, depth, z0, direction):
    face = BRepBuilderAPI_MakeFace(profile_wire(profile, z0)).Face()
    vec = gp_Vec(0.0, 0.0, direction * depth)
    shape = BRepPrimAPI_MakePrism(face, vec).Shape()
    return shape


FRAME_ORTHO_TOL = 1e-9


def plane_frame(op):
    # Sketch-plane frame snapshot; absent means identity XY (old requests).
    # Validated defensively by name: never normalised or projected.
    raw = op.get('frame')
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise ValueError('frame must be an object with origin_m, x_axis, y_axis')

    def vec3(key, default):
        value = raw.get(key, default)
        try:
            items = [float(v) for v in value]
        except (TypeError, ValueError):
            raise ValueError('frame %s must be three finite numbers' % key)
        if len(items) != 3 or not all(math.isfinite(v) for v in items):
            raise ValueError('frame %s must be three finite numbers' % key)
        return items

    origin = vec3('origin_m', [0.0, 0.0, 0.0])
    x_axis = vec3('x_axis', [1.0, 0.0, 0.0])
    y_axis = vec3('y_axis', [0.0, 1.0, 0.0])
    for key, axis in (('x_axis', x_axis), ('y_axis', y_axis)):
        length = math.sqrt(sum(v * v for v in axis))
        if abs(length - 1.0) > FRAME_ORTHO_TOL:
            raise ValueError(
                'frame %s length is %.6e, expected 1' % (key, length))
    dot = sum(a * b for a, b in zip(x_axis, y_axis))
    if abs(dot) > FRAME_ORTHO_TOL:
        raise ValueError(
            'frame x_axis and y_axis are not orthogonal (dot %.6e)' % dot)
    normal = [
        x_axis[1] * y_axis[2] - x_axis[2] * y_axis[1],
        x_axis[2] * y_axis[0] - x_axis[0] * y_axis[2],
        x_axis[0] * y_axis[1] - x_axis[1] * y_axis[0],
    ]
    return origin, x_axis, y_axis, normal


def frame_point(frame, u, v):
    origin, x_axis, y_axis, _normal = frame
    return gp_Pnt(
        origin[0] + u * x_axis[0] + v * y_axis[0],
        origin[1] + u * x_axis[1] + v * y_axis[1],
        origin[2] + u * x_axis[2] + v * y_axis[2],
    )


def arc_point(center, radius, angle_deg, frame):
    a = math.radians(float(angle_deg))
    return frame_point(
        frame,
        float(center[0]) + radius * math.cos(a),
        float(center[1]) + radius * math.sin(a),
    )


def wire_from_segments(segments, frame):
    _origin, x_axis, _y_axis, normal = frame
    mw = BRepBuilderAPI_MakeWire()
    for seg in segments:
        kind = seg.get('kind')
        if kind == 'line':
            start = seg['start']
            end = seg['end']
            edge_builder = BRepBuilderAPI_MakeEdge(
                frame_point(frame, float(start[0]), float(start[1])),
                frame_point(frame, float(end[0]), float(end[1])),
            )
        elif kind == 'arc':
            center = seg['center']
            radius = float(seg['radius_m'])
            a0 = float(seg['start_deg'])
            a1 = float(seg['end_deg'])
            sweep = (a1 - a0) % 360.0
            if sweep <= 1e-9 or sweep >= 360.0 - 1e-9:
                raise ValueError('arc segment sweep must be strictly between 0 and 360 degrees')
            p0 = arc_point(center, radius, a0, frame)
            pm = arc_point(center, radius, a0 + 0.5 * sweep, frame)
            p1 = arc_point(center, radius, a1, frame)
            curve = GC_MakeArcOfCircle(p0, pm, p1).Value()
            edge_builder = BRepBuilderAPI_MakeEdge(curve)
        elif kind == 'circle':
            center = seg['center']
            radius = float(seg['radius_m'])
            if radius <= 0.0:
                raise ValueError('circle radius_m must be positive')
            axis = gp_Ax2(
                frame_point(frame, float(center[0]), float(center[1])),
                gp_Dir(*normal),
                gp_Dir(*x_axis),
            )
            circle = GC_MakeCircle(axis, radius).Value()
            edge_builder = BRepBuilderAPI_MakeEdge(circle)
        elif kind == 'ellipse':
            center = seg['center']
            rmaj = float(seg['major_radius_m'])
            rmin = float(seg['minor_radius_m'])
            rot = math.radians(float(seg.get('rotation_deg', 0.0)))
            ux = [x_axis[i] * math.cos(rot) + frame[2][i] * math.sin(rot) for i in range(3)]
            axis = gp_Ax2(
                frame_point(frame, float(center[0]), float(center[1])),
                gp_Dir(*normal),
                gp_Dir(*ux),
            )
            el = GC_MakeEllipse(axis, rmaj, rmin).Value()
            edge_builder = BRepBuilderAPI_MakeEdge(el)
        elif kind == 'spline':
            pts = seg['points']
            if seg.get('closed'):
                pts = list(pts) + [pts[0]]
            arr = TColgp_Array1OfPnt(1, len(pts))
            for idx, p in enumerate(pts, start=1):
                arr.SetValue(idx, frame_point(frame, float(p[0]), float(p[1])))
            bs = GeomAPI_PointsToBSpline(arr).Curve()
            edge_builder = BRepBuilderAPI_MakeEdge(bs)
        else:
            raise ValueError("unknown wire segment kind '%s'" % kind)
        if not edge_builder.IsDone():
            raise RuntimeError('wire edge construction failed for segment %r' % (seg,))
        mw.Add(edge_builder.Edge())
        if not mw.IsDone():
            raise RuntimeError('wire segments do not connect into one wire (segment %r)' % (seg,))
    if not mw.IsDone():
        raise RuntimeError('wire did not form a closed wire')
    return mw.Wire()


def segments_prism(segments, depth, frame, direction):
    face = BRepBuilderAPI_MakeFace(wire_from_segments(segments, frame)).Face()
    normal = frame[3]
    vec = gp_Vec(
        direction * depth * normal[0],
        direction * depth * normal[1],
        direction * depth * normal[2],
    )
    shape = BRepPrimAPI_MakePrism(face, vec).Shape()
    return shape


def bbox(shape):
    box = Bnd_Box()
    BRepBndLib.Add_s(shape, box)
    xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
    return [xmin, ymin, zmin], [xmax, ymax, zmax]


def count_solids(shape):
    exp = TopExp_Explorer(shape, TopAbs_SOLID)
    n = 0
    while exp.More():
        n += 1
        exp.Next()
    return n


def face_normal(face, fallback):
    try:
        u1, u2, v1, v2 = BRepTools.UVBounds_s(face)
        u = 0.5 * (u1 + u2)
        v = 0.5 * (v1 + v2)
        prop = BRepGProp_Face(face)
        from OCP.gp import gp_Pnt as _P, gp_Vec as _V
        p = _P()
        n = _V()
        prop.Normal(u, v, p, n)
        vec = [n.X(), n.Y(), n.Z()]
        length = math.sqrt(sum(c * c for c in vec))
        if length > 1e-12:
            # BRepGProp_Face.Normal already accounts for TopAbs_REVERSED
            # and returns the outward normal (verified empirically
            # 2026-12-26 with cadquery-ocp on a 1x2x3 box: every face's
            # Normal pointed away from the solid centre). Flipping again
            # for REVERSED faces made half a box's topology normals point
            # inward, so do NOT flip here.
            return [c / length for c in vec]
    except Exception:
        pass
    try:
        surf = BRepAdaptor_Surface(face)
        d = surf.Plane().Axis().Direction()
        vec = [d.X(), d.Y(), d.Z()]
        # Unlike BRepGProp_Face.Normal, the BRepAdaptor_Surface plane axis
        # does NOT account for face orientation (verified 2026-12-26: axis
        # +x for both x faces of the box), so the REVERSED flip is correct
        # and required on this fallback path.
        if face.Orientation() == TopAbs_REVERSED:
            vec = [-c for c in vec]
        return vec
    except Exception:
        return fallback


def topology(shape):
    faces_map = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, TopAbs_FACE, faces_map)
    edges_map = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, TopAbs_EDGE, edges_map)
    edge_faces = TopTools_IndexedDataMapOfShapeListOfShape()
    TopExp.MapShapesAndAncestors_s(shape, TopAbs_EDGE, TopAbs_FACE, edge_faces)

    def face_index(sub):
        return faces_map.FindIndex(sub)

    faces = []
    face_edge_ids = {}
    face_adjacent = {}
    for i in range(1, faces_map.Extent() + 1):
        face = TopoDS.Face_s(faces_map.FindKey(i))
        props = GProp_GProps()
        BRepGProp.SurfaceProperties_s(face, props)
        c = props.CentreOfMass()
        surf = BRepAdaptor_Surface(face)
        stype = str(surf.GetType()).split('.')[-1]
        fallback = [c.X(), c.Y(), c.Z()]
        length = math.sqrt(sum(v * v for v in fallback))
        fallback = [v / length for v in fallback] if length > 1e-12 else [0.0, 0.0, 1.0]
        normal = face_normal(face, fallback)
        edges_here = []
        eexp = TopExp_Explorer(face, TopAbs_EDGE)
        while eexp.More():
            edge = TopoDS.Edge_s(eexp.Current())
            eid = edges_map.FindIndex(edge)
            if eid > 0:
                edges_here.append(eid)
            eexp.Next()
        edges_here = sorted(set(edges_here))
        face_edge_ids[i] = edges_here
        adjacent = set()
        for eid in edges_here:
            edge = edges_map.FindKey(eid)
            if edge_faces.Contains(edge):
                lst = edge_faces.FindFromKey(edge)
                it = lst.cbegin() if hasattr(lst, 'cbegin') else None
                for other in lst:
                    oi = face_index(other)
                    if oi > 0 and oi != i:
                        adjacent.add(oi)
        face_adjacent[i] = sorted(adjacent)
        faces.append({
            'kernel_id': i,
            'surface_type': stype,
            'area_m2': float(props.Mass()),
            'centroid_m': [c.X(), c.Y(), c.Z()],
            'normal': normal,
            'edge_ids': edges_here,
            'adjacent_face_ids': sorted(adjacent),
        })

    edges = []
    for i in range(1, edges_map.Extent() + 1):
        edge = TopoDS.Edge_s(edges_map.FindKey(i))
        props = GProp_GProps()
        BRepGProp.LinearProperties_s(edge, props)
        c = props.CentreOfMass()
        curve = BRepAdaptor_Curve(edge)
        u1 = curve.FirstParameter()
        u2 = curve.LastParameter()
        um = 0.5 * (u1 + u2)
        p = gp_Pnt()
        d = gp_Vec()
        curve.D0(um, p)
        curve.D1(um, p, d)
        tan = [d.X(), d.Y(), d.Z()]
        length = math.sqrt(sum(v * v for v in tan))
        tan = [v / length for v in tan] if length > 1e-12 else [0.0, 0.0, 1.0]
        if edge.Orientation() == TopAbs_REVERSED:
            tan = [-v for v in tan]
        owners = []
        if edge_faces.Contains(edge):
            for other in edge_faces.FindFromKey(edge):
                oi = face_index(other)
                if oi > 0 and oi not in owners:
                    owners.append(oi)
        edges.append({
            'kernel_id': i,
            'curve_type': str(curve.GetType()).split('.')[-1],
            'length_m': float(props.Mass()),
            'midpoint_m': [c.X(), c.Y(), c.Z()],
            'tangent': tan,
            'face_ids': sorted(owners),
        })

    volume = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, volume)
    surface = GProp_GProps()
    BRepGProp.SurfaceProperties_s(shape, surface)
    bmin, bmax = bbox(shape)
    try:
        valid = bool(BRepCheck_Analyzer(shape).IsValid())
    except Exception:
        valid = False
    return {
        'valid': valid,
        'solid_count': count_solids(shape),
        'volume_m3': float(volume.Mass()),
        'area_m2': float(surface.Mass()),
        'bbox_min_m': bmin,
        'bbox_max_m': bmax,
        'faces': faces,
        'edges': edges,
    }


def tessellate(shape, out_stl, tess):
    """Write the display STL and its triangle-to-face provenance.

    Triangles are emitted face by face in the same indexed-map enumeration
    topology() uses for kernel_id, so triangle_face_ids[i] is by
    construction the kernel face id that produced STL triangle i. Face
    location transforms are applied to triangulation nodes and reversed
    faces get flipped winding so normals point out of the solid. If any
    face has no triangulation, provenance cannot be generated honestly:
    fall back to StlAPI_Writer and return None provenance (the explicit
    unavailable state; picking then refuses by name).
    """
    linear = float(tess.get('linear_deflection_m', 0.001))
    angular = float(tess.get('angular_deflection_rad', 0.25))
    BRepMesh_IncrementalMesh(shape, linear, False, angular, True)
    faces_map = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, TopAbs_FACE, faces_map)
    from OCP.TopLoc import TopLoc_Location
    from OCP.BRep import BRep_Tool
    triangles = []
    triangle_face_ids = []
    for i in range(1, faces_map.Extent() + 1):
        face = TopoDS.Face_s(faces_map.FindKey(i))
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is None or tri.NbTriangles() == 0:
            writer = StlAPI_Writer()
            writer.ASCIIMode = True
            if not writer.Write(shape, out_stl):
                raise RuntimeError('STL write failed for %s' % out_stl)
            total = 0
            for j in range(1, faces_map.Extent() + 1):
                other_loc = TopLoc_Location()
                other = BRep_Tool.Triangulation_s(
                    TopoDS.Face_s(faces_map.FindKey(j)), other_loc)
                if other is not None:
                    total += int(other.NbTriangles())
            return total, None
        trsf = loc.Transformation()
        nodes = []
        for n in range(1, tri.NbNodes() + 1):
            point = tri.Node(n).Transformed(trsf)
            nodes.append((point.X(), point.Y(), point.Z()))
        reversed_face = face.Orientation() == TopAbs_REVERSED
        for t in range(1, tri.NbTriangles() + 1):
            a, b, c = tri.Triangle(t).Get()
            if reversed_face:
                b, c = c, b
            triangles.append((nodes[a - 1], nodes[b - 1], nodes[c - 1]))
            triangle_face_ids.append(i)
    with open(out_stl, 'w', encoding='ascii') as f:
        f.write('solid blackbird-tessellation\n')
        for a, b, c in triangles:
            ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
            vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
            nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
            length = math.sqrt(nx * nx + ny * ny + nz * nz)
            if length > 0.0:
                nx, ny, nz = nx / length, ny / length, nz / length
            f.write(' facet normal %.17g %.17g %.17g\n' % (nx, ny, nz))
            f.write('  outer loop\n')
            for point in (a, b, c):
                f.write('   vertex %.17g %.17g %.17g\n' % point)
            f.write('  endloop\n endfacet\n')
        f.write('endsolid blackbird-tessellation\n')
    return len(triangles), triangle_face_ids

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
        'extrude_profile': True,
        'extrude_wire': True,
        'pocket': True,
        'pocket_wire': True,
        'hole': True,
        'transform': True,
        'mirror': True,
        'pattern': True,
        'revolve': True,
        'sweep': True,
        'loft': True,
        'draft': True,
        'topology': True,
        'formats': ['step_ap214', 'step_ap242', 'stl'],
    }


def rotation(axis, degrees):
    trsf = gp_Trsf()
    trsf.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(*axis)), math.radians(degrees))
    return trsf


def run(req):
    if OCP_ERROR is not None:
        raise RuntimeError('OpenCASCADE Python bindings (OCP) are unavailable: %s' % OCP_ERROR)
    set_units()
    op = req['operation']
    name = op.get('op')
    out = req.get('output') or {}
    out_step = out.get('step_path')
    out_stl = out.get('stl_path')

    if name == 'health':
        return {'protocol': PROTOCOL, 'request_id': req['request_id'], 'backend': BACKEND,
                'backend_version': backend_version(), 'ok': True}
    if name == 'capabilities':
        return {'protocol': PROTOCOL, 'request_id': req['request_id'], 'backend': BACKEND,
                'backend_version': backend_version(), 'ok': True, 'capabilities': capabilities()}
    if name not in ('tessellate', 'measure') and not out_step:
        raise ValueError('output.step_path is required')

    def solid_response(shape):
        write_step(shape, out_step)
        topo = topology(shape)
        return {
            'protocol': PROTOCOL, 'request_id': req['request_id'], 'backend': BACKEND,
            'backend_version': backend_version(), 'ok': True, 'output_step': out_step,
            'measured': {
                'volume_m3': topo['volume_m3'], 'area_m2': topo['area_m2'],
                'bbox_min_m': topo['bbox_min_m'], 'bbox_max_m': topo['bbox_max_m'],
            },
            'topology': topo,
        }

    if name == 'make_box':
        shape = BRepPrimAPI_MakeBox(positive(op, 'width_m'), positive(op, 'height_m'), positive(op, 'depth_m')).Shape()
    elif name == 'make_cylinder':
        shape = BRepPrimAPI_MakeCylinder(positive(op, 'radius_m'), positive(op, 'height_m')).Shape()
    elif name == 'extrude_profile':
        depth = positive(op, 'depth_m')
        if op.get('symmetric'):
            shape = prism(op['profile_xy_m'], depth, -0.5 * depth, 1.0)
        else:
            shape = prism(op['profile_xy_m'], depth, 0.0, 1.0)
    elif name == 'boolean':
        base = read_step(op['base_step'])
        tool = read_step(op['tool_step'])
        mode = op.get('mode')
        if mode == 'union':
            shape = BRepAlgoAPI_Fuse(base, tool).Shape()
        elif mode == 'cut':
            shape = BRepAlgoAPI_Cut(base, tool).Shape()
        elif mode == 'intersect':
            shape = BRepAlgoAPI_Common(base, tool).Shape()
        else:
            raise ValueError("unknown boolean mode '%s'" % mode)
    elif name == 'extrude_wire':
        depth = positive(op, 'depth_m')
        origin, x_axis, y_axis, normal = plane_frame(op)
        if op.get('symmetric'):
            origin = [o - 0.5 * depth * n for o, n in zip(origin, normal)]
        frame = (origin, x_axis, y_axis, normal)
        shape = segments_prism(op['segments'], depth, frame, 1.0)
    elif name == 'pocket' or name == 'pocket_wire' or name == 'hole':
        base = read_step(op['base_step'])
        bmin, bmax = bbox(base)
        ztop = bmax[2]
        through = bool(op.get('through_all'))
        if through:
            depth = (bmax[2] - bmin[2]) + 0.01 * max(1.0, bmax[2] - bmin[2])
            clearance = 0.005 * max(1.0, bmax[2] - bmin[2])
        else:
            depth = positive(op, 'depth_m')
            clearance = min(1e-4, 1e-3 * depth)
        if name == 'pocket':
            tool = prism(op['profile_xy_m'], depth + clearance, ztop + clearance, -1.0)
        elif name == 'pocket_wire':
            # Pocket wires keep the identity XY frame on the top face,
            # cut along -normal, exactly as before plane frames existed.
            pocket_frame = (
                [0.0, 0.0, ztop + clearance],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            )
            tool = segments_prism(op['segments'], depth + clearance, pocket_frame, -1.0)
        else:
            diameter = positive(op, 'diameter_m')
            cx, cy = op['center_xy_m']
            ax = gp_Ax2(gp_Pnt(float(cx), float(cy), ztop + clearance), gp_Dir(0.0, 0.0, -1.0))
            tool = BRepPrimAPI_MakeCylinder(ax, 0.5 * diameter, depth + clearance).Shape()
        shape = BRepAlgoAPI_Cut(base, tool).Shape()
    elif name == 'fillet' or name == 'chamfer':
        base = read_step(op['input_step'])
        value = positive(op, 'radius_m' if name == 'fillet' else 'distance_m')
        ids = op.get('edge_ids')
        builder = BRepFilletAPI_MakeFillet(base) if name == 'fillet' else BRepFilletAPI_MakeChamfer(base)
        edges_map = TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(base, TopAbs_EDGE, edges_map)
        if ids is None:
            eexp = TopExp_Explorer(base, TopAbs_EDGE)
            while eexp.More():
                builder.Add(value, TopoDS.Edge_s(eexp.Current()))
                eexp.Next()
        else:
            if not ids:
                raise ValueError('edge_ids must name at least one edge or be omitted for all edges')
            for eid in ids:
                if eid < 1 or eid > edges_map.Extent():
                    raise ValueError('edge id %s is outside 1..%s' % (eid, edges_map.Extent()))
                builder.Add(value, TopoDS.Edge_s(edges_map.FindKey(int(eid))))
        builder.Build()
        if not builder.IsDone():
            raise RuntimeError('%s operation did not complete' % name)
        result = builder.Shape()
        if result.IsNull():
            raise RuntimeError('%s operation produced a null shape' % name)
        shape = result
    elif name == 'shell':
        base = read_step(op['input_step'])
        thickness = positive(op, 'thickness_m')
        faces_to_remove = []
        faces_map = TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(base, TopAbs_FACE, faces_map)
        for fid in (op.get('opening_face_ids') or []):
            if fid < 1 or fid > faces_map.Extent():
                raise ValueError('face id %s is outside 1..%s' % (fid, faces_map.Extent()))
            faces_to_remove.append(faces_map.FindKey(int(fid)))
        builder = BRepOffsetAPI_MakeThickSolid()
        builder.MakeThickSolidByJoin(base, faces_to_remove, -thickness, 1e-6, BRepOffset_Skin,
                                     False, False, GeomAbs_Arc, False)
        builder.Build()
        if not builder.IsDone():
            raise RuntimeError('shell operation did not complete')
        result = builder.Shape()
        if result.IsNull():
            raise RuntimeError('shell operation produced a null shape')
        shape = result
    elif name == 'transform_solid':
        base = read_step(op['input_step'])
        trsf = gp_Trsf()
        trsf.SetScale(gp_Pnt(0.0, 0.0, 0.0), float(op['scale']))
        rx, ry, rz = [float(v) for v in op['rotate_deg']]
        trsf = rotation((1.0, 0.0, 0.0), rx).Multiplied(trsf)
        trsf = rotation((0.0, 1.0, 0.0), ry).Multiplied(trsf)
        trsf = rotation((0.0, 0.0, 1.0), rz).Multiplied(trsf)
        t = gp_Trsf()
        tx, ty, tz = [float(v) for v in op['translate_m']]
        t.SetTranslation(gp_Vec(tx, ty, tz))
        trsf = t.Multiplied(trsf)
        shape = BRepBuilderAPI_Transform(base, trsf, True).Shape()
    elif name == 'mirror_solid':
        base = read_step(op['input_step'])
        normal = {'xy': (0.0, 0.0, 1.0), 'xz': (0.0, 1.0, 0.0), 'yz': (1.0, 0.0, 0.0)}[op['plane']]
        trsf = gp_Trsf()
        trsf.SetMirror(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(*normal)))
        shape = BRepBuilderAPI_Transform(base, trsf, True).Shape()
    elif name == 'linear_pattern_solid':
        base = read_step(op['input_step'])
        count = int(op['count'])
        sx, sy, sz = [float(v) for v in op['spacing_m']]
        shape = base
        for i in range(1, count):
            trsf = gp_Trsf()
            trsf.SetTranslation(gp_Vec(sx * i, sy * i, sz * i))
            copy = BRepBuilderAPI_Transform(base, trsf, True).Shape()
            shape = BRepAlgoAPI_Fuse(shape, copy).Shape()
    elif name == 'revolve_profile':
        face = BRepBuilderAPI_MakeFace(profile_wire(op['profile_xy_m'], 0.0)).Face()
        ao = op['axis_origin_m']
        ad = op['axis_dir']
        ax1 = gp_Ax1(gp_Pnt(float(ao[0]), float(ao[1]), float(ao[2])), gp_Dir(float(ad[0]), float(ad[1]), float(ad[2])))
        angle_rad = math.radians(float(op['angle_deg']))
        builder = BRepPrimAPI_MakeRevol(face, ax1, angle_rad)
        builder.Build()
        if not builder.IsDone():
            raise RuntimeError('revolve_profile operation did not complete')
        shape = builder.Shape()
    elif name == 'sweep_profile':
        prof_wire = profile_wire(op['profile_xy_m'], 0.0)
        spine_poly = BRepBuilderAPI_MakePolygon()
        for pt in op['spine_points_m']:
            spine_poly.Add(gp_Pnt(float(pt[0]), float(pt[1]), float(pt[2])))
        pipe = BRepOffsetAPI_MakePipeShell(spine_poly.Wire())
        pipe.Add(prof_wire, False, False)
        pipe.Build()
        if not pipe.IsDone():
            raise RuntimeError('sweep_profile operation did not complete')
        pipe.MakeSolid()
        shape = pipe.Shape()
    elif name == 'loft_profiles':
        ruled = bool(op.get('ruled', True))
        loft = BRepOffsetAPI_ThruSections(True, ruled)
        for prof in op['profiles']:
            poly = BRepBuilderAPI_MakePolygon()
            for pt in prof:
                poly.Add(gp_Pnt(float(pt[0]), float(pt[1]), float(pt[2])))
            poly.Close()
            loft.AddWire(poly.Wire())
        loft.Build()
        if not loft.IsDone():
            raise RuntimeError('loft_profiles operation did not complete')
        shape = loft.Shape()
    elif name == 'draft_solid':
        base = read_step(op['input_step'])
        angle_rad = math.radians(float(op['angle_deg']))
        no = op['neutral_origin_m']
        nn = op['neutral_normal']
        pd = op['pull_dir']
        neutral = gp_Pln(gp_Pnt(float(no[0]), float(no[1]), float(no[2])), gp_Dir(float(nn[0]), float(nn[1]), float(nn[2])))
        pull = gp_Dir(float(pd[0]), float(pd[1]), float(pd[2]))
        draft = BRepOffsetAPI_DraftAngle(base)
        ids = op.get('face_ids')
        faces_map = TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(base, TopAbs_FACE, faces_map)
        if ids is None:
            for fid in range(1, faces_map.Extent() + 1):
                face = TopoDS.Face_s(faces_map.FindKey(fid))
                surf = BRepAdaptor_Surface(face)
                if abs(surf.Plane().Axis().Direction().Dot(pull)) < 1e-3 if surf.GetType() == 0 else False:
                    draft.Add(face, pull, angle_rad, neutral)
        else:
            for fid in ids:
                if fid < 1 or fid > faces_map.Extent():
                    raise ValueError('face id %s is outside 1..%s' % (fid, faces_map.Extent()))
                draft.Add(TopoDS.Face_s(faces_map.FindKey(int(fid))), pull, angle_rad, neutral)
        draft.Build()
        if not draft.IsDone():
            raise RuntimeError('draft_solid operation did not complete')
        shape = draft.Shape()
    elif name == 'measure':
        base = read_step(op['input_step'])
        topo = topology(base)
        return {'protocol': PROTOCOL, 'request_id': req['request_id'], 'backend': BACKEND,
                'backend_version': backend_version(), 'ok': True, 'topology': topo,
                'measured': {'volume_m3': topo['volume_m3'], 'area_m2': topo['area_m2'],
                             'bbox_min_m': topo['bbox_min_m'], 'bbox_max_m': topo['bbox_max_m']}}
    elif name == 'tessellate':
        if not out_stl:
            raise ValueError('output.stl_path is required')
        base = read_step(op['input_step'])
        tris, triangle_face_ids = tessellate(base, out_stl, req.get('tessellation') or {})
        resp = {'protocol': PROTOCOL, 'request_id': req['request_id'], 'backend': BACKEND,
                'backend_version': backend_version(), 'ok': True, 'output_tessellation': out_stl,
                'tessellation_triangles': tris}
        if triangle_face_ids is not None:
            # Topology of this same shape binds the provenance face ids to
            # the geometry they came from (protocol validation enforces it).
            resp['topology'] = topology(base)
            resp['tessellation_provenance'] = {'triangle_face_ids': triangle_face_ids}
        return resp
    else:
        raise ValueError("unsupported operation '%s'" % name)

    if shape is None or shape.IsNull():
        raise RuntimeError('operation produced a null shape')
    return solid_response(shape)


def main():
    req = {}
    try:
        with open(REQUEST_PATH, 'r', encoding='utf-8') as f:
            req = json.load(f)
        if not isinstance(req, dict):
            raise ValueError('request JSON is not an object')
        resp = run(req)
    except KeyError as e:
        resp = failure(req, 'invalid_request', 'missing field: %s' % e, field=str(e))
    except ValueError as e:
        code = 'unsupported' if 'unsupported' in str(e).lower() else 'invalid_request'
        resp = failure(req, code, str(e))
    except Exception as e:
        resp = failure(req, 'backend_error', '%s\n%s' % (e, traceback.format_exc()))
    write_response(resp)


main()
"#;
    script
        .replace("__REQUEST_PATH__", &py_string_literal(request_path))
        .replace("__RESPONSE_PATH__", &py_string_literal(response_path))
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
