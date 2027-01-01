# Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
# Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
# and the NOTICE attribution in modified copies.
# SPDX-License-Identifier: Apache-2.0

"""Blackbird external Gmsh volume-meshing worker (separate process, never linked).

Usage:
    <python-with-gmsh> scripts/bb_gmsh_worker.py <request.json> <response.json>

Request JSON (bb-mesh/1):
    {
      "protocol": "bb-mesh/1",
      "input_step": "<absolute path>",
      "output_msh": "<absolute path>",
      "global_size_m": 0.005,
      "min_size_m": 0.002,        # optional
      "max_size_m": 0.01,         # optional
      "growth_rate": 1.3,         # optional, finite, 1.0 < g <= 3.0
      "curvature_refinement": false,  # optional
      "local_refinements": [      # optional, keyed by surface group name
        {"group_name": "face_3", "target_size_m": 0.001}
      ]
    }

The worker imports the STEP file as an OpenCASCADE model, creates one physical
surface group per CAD face (`face_<tag>`), one physical volume group
(`volume`), generates a 3D mesh, and writes ASCII MSH 2.2. The response names
the surface groups and writes geometry metadata for each group so Rust can map
CAD faces to mesh node sets. The script never invents geometry: an import or
mesh failure writes ok=false with the actual error.

Mesh controls (plan 12H section 10.3): sizes must satisfy
min <= global <= max for whichever bounds are present. Gmsh has no single
global growth-rate option, so `growth_rate` only shapes the
Distance+Threshold size fields built for `local_refinements` (how fast the
target size grades from the local target back to the global size); with no
local refinements it is validated and recorded but does not change the mesh.
`curvature_refinement` maps to `Mesh.MeshSizeFromCurvature`, set explicitly
to 1 or 0 so the result does not depend on the Gmsh build's default.
"""
import json
import math
import os
import sys
import traceback

PROTOCOL = "bb-mesh/1"
GROWTH_RATE_MAX = 3.0
# Grading distance for a local refinement when no growth rate is given:
# the target size grades back to the global size over this many target
# sizes of distance from the refined surface.
LOCAL_GRADING_DISTANCE_TARGET_MULTIPLE = 10.0
# Gmsh's OpenCASCADE kernel works in millimetres: importing a STEP file
# converts the declared unit to mm, so a metre-declared 0.08 m part
# arrives as 80 units. Every size in the request (global/min/max/local)
# and every coordinate the solver reads back from the .msh is in metres,
# so the imported shape is scaled to metres before meshing. Without
# this, MeshSizeMin/Max in metres against a millimetre model asks for a
# mesh 1000x too fine (runaway memory). Scaling the geometry (rather
# than the sizes) also keeps the exported .msh coordinates and the
# surface-group area/centre/bbox metadata in metres.
OCC_IMPORT_MM_TO_M = 0.001


def normalize_imported_units(occ, imported):
    """Scale OCC-imported entities from millimetres to metres.

    `imported` is the (dim, tag) list from occ.importShapes. Only the
    highest-dimension entities are dilated: transforming a volume moves
    its faces/edges with it, so also dilating the sub-entities would
    scale them twice. Returns the entities that were scaled.
    """
    if not imported:
        raise RuntimeError("Gmsh imported no entities from STEP file")
    top_dim = max(dim for dim, _tag in imported)
    top = [(dim, tag) for dim, tag in imported if dim == top_dim]
    occ.dilate(top, 0.0, 0.0, 0.0,
               OCC_IMPORT_MM_TO_M, OCC_IMPORT_MM_TO_M, OCC_IMPORT_MM_TO_M)
    return top


def _finite_positive(value, key):
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ValueError("%s must be a number, got %r" % (key, value))
    if not math.isfinite(number) or number <= 0.0:
        raise ValueError("%s must be finite and positive, got %r" % (key, value))
    return number


def parse_controls(req):
    """Validate the section 10.3 mesh controls; refuse by field name.

    Runs before Gmsh is imported or initialised, so an invalid request
    never starts the mesher. Mirrors the Rust-side validation in
    MeshControls::validate (defence in depth: the worker is also driven
    by hand-written request files).
    """
    if "global_size_m" not in req:
        raise ValueError("global_size_m is required")
    global_size = _finite_positive(req["global_size_m"], "global_size_m")
    min_size = req.get("min_size_m")
    if min_size is not None:
        min_size = _finite_positive(min_size, "min_size_m")
    max_size = req.get("max_size_m")
    if max_size is not None:
        max_size = _finite_positive(max_size, "max_size_m")
    if min_size is not None and max_size is not None and min_size > max_size:
        raise ValueError(
            "min_size_m %g is larger than max_size_m %g" % (min_size, max_size))
    if min_size is not None and global_size < min_size:
        raise ValueError(
            "global_size_m %g is below min_size_m %g" % (global_size, min_size))
    if max_size is not None and global_size > max_size:
        raise ValueError(
            "global_size_m %g is above max_size_m %g" % (global_size, max_size))

    growth_rate = req.get("growth_rate")
    if growth_rate is not None:
        try:
            growth_rate = float(growth_rate)
        except (TypeError, ValueError):
            raise ValueError("growth_rate must be a number, got %r" % (growth_rate,))
        if not math.isfinite(growth_rate) or growth_rate <= 1.0 \
                or growth_rate > GROWTH_RATE_MAX:
            raise ValueError(
                "growth_rate must be finite and in (1.0, %g], got %r"
                % (GROWTH_RATE_MAX, growth_rate))

    curvature = req.get("curvature_refinement", False)
    if not isinstance(curvature, bool):
        raise ValueError(
            "curvature_refinement must be a boolean, got %r" % (curvature,))

    element_order = req.get("element_order", 1)
    if not isinstance(element_order, int) or isinstance(element_order, bool) \
            or element_order not in (1, 2):
        raise ValueError(
            "element_order must be 1 or 2, got %r" % (element_order,))

    local = req.get("local_refinements") or []
    if not isinstance(local, list):
        raise ValueError("local_refinements must be a list, got %r" % (local,))
    refinements = []
    seen_groups = set()
    for index, entry in enumerate(local):
        field = "local_refinements[%d]" % index
        if not isinstance(entry, dict):
            raise ValueError("%s must be an object, got %r" % (field, entry))
        group_name = entry.get("group_name")
        if not isinstance(group_name, str) or not group_name.strip():
            raise ValueError("%s.group_name must be a non-empty string" % field)
        if group_name in seen_groups:
            raise ValueError(
                "%s.group_name duplicates local refinement for surface group '%s'"
                % (field, group_name))
        seen_groups.add(group_name)
        if "target_size_m" not in entry:
            raise ValueError("%s.target_size_m is required" % field)
        target = _finite_positive(
            entry["target_size_m"], "%s.target_size_m" % field)
        if min_size is not None and target < min_size:
            raise ValueError(
                "%s.target_size_m %g is below min_size_m %g"
                % (field, target, min_size))
        if max_size is not None and target > max_size:
            raise ValueError(
                "%s.target_size_m %g is above max_size_m %g"
                % (field, target, max_size))
        refinements.append({"group_name": group_name, "target_size_m": target})

    return {
        "global_size_m": global_size,
        "min_size_m": min_size,
        "max_size_m": max_size,
        "growth_rate": growth_rate,
        "curvature_refinement": curvature,
        "element_order": element_order,
        "local_refinements": refinements,
    }


def write_response(path, resp):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(resp, f, indent=2)
        f.write("\n")


def detect_step_length_unit(step_path):
    """Stream the entire STEP file to locate its declared LENGTH_UNIT.

    STEP AP214/AP242 writers (OCCT, FreeCAD, SolidWorks) emit LENGTH_UNIT near
    the END of the DATA section, so reading only a fixed prefix truncates large
    assemblies (>2 MB) and silently misses millimetre declarations.
    """
    with open(step_path, "r", encoding="utf-8", errors="ignore") as sf:
        prev = ""
        for chunk in iter(lambda: sf.read(262_144), ""):
            buf = prev + chunk.upper()
            if ".MILLI.,.METRE." in buf:
                return "MM"
            if ".CENTI.,.METRE." in buf:
                return "CM"
            if ".MICRO.,.METRE." in buf:
                return "UM"
            if "CONVERSION_BASED_UNIT('INCH'" in buf or "CONVERSION_BASED_UNIT( 'INCH'" in buf:
                return "IN"
            if "CONVERSION_BASED_UNIT('FOOT'" in buf or "CONVERSION_BASED_UNIT( 'FOOT'" in buf:
                return "FT"
            if "SI_UNIT($,.METRE.)" in buf:
                return "M"
            prev = buf[-256:]
    return "UNKNOWN"


def main():
    if len(sys.argv) != 3:
        print("usage: bb_gmsh_worker.py <request.json> <response.json>", file=sys.stderr)
        return 2
    request_path, response_path = sys.argv[1], sys.argv[2]
    req = {}
    try:
        with open(request_path, "r", encoding="utf-8") as f:
            req = json.load(f)
        if not isinstance(req, dict):
            raise ValueError("request JSON is not an object")
        if req.get("protocol") != PROTOCOL:
            raise ValueError("unsupported protocol '%s' (expected %s)" % (req.get("protocol"), PROTOCOL))
        # Validate controls before importing/initialising Gmsh: a bad
        # size ordering or growth rate is refused by name and never
        # starts the mesher.
        controls = parse_controls(req)
        import gmsh

        step_path = req["input_step"]
        out_msh = req["output_msh"]
        if not os.path.isfile(step_path):
            raise ValueError("input STEP does not exist: %s" % step_path)
        if not os.path.isdir(os.path.dirname(out_msh) or "."):
            raise ValueError("output directory does not exist: %s" % os.path.dirname(out_msh))

        gmsh.initialize()
        gmsh.option.setNumber("General.Terminal", 0)
        detected_step_unit = detect_step_length_unit(step_path)
        gmsh.model.add("blackbird")
        imported = gmsh.model.occ.importShapes(step_path)
        # Scale MM inputs via origin/main's normalize_imported_units helper only
        # when the STEP file actually declares millimetres (avoids shrinking
        # SI_UNIT($,.METRE.) files by 1000x).
        if detected_step_unit == "MM":
            normalize_imported_units(gmsh.model.occ, imported)
        gmsh.model.occ.synchronize()
        scale_to_m = {
            "CM": 1e-2,
            "UM": 1e-6,
            "IN": 0.0254,
            "FT": 0.3048,
        }.get(detected_step_unit)
        if scale_to_m is not None:
            vols_raw = gmsh.model.getEntities(3)
            if vols_raw:
                gmsh.model.occ.dilate(vols_raw, 0.0, 0.0, 0.0, scale_to_m, scale_to_m, scale_to_m)
                gmsh.model.occ.synchronize()
        volumes = gmsh.model.getEntities(3)
        if not volumes:
            raise RuntimeError("Gmsh imported no volumes from '%s'" % step_path)
        surfaces = gmsh.model.getEntities(2)
        if not surfaces:
            raise RuntimeError("Gmsh imported no surfaces from '%s'" % step_path)

        global_size = controls["global_size_m"]
        max_size = controls["max_size_m"] or global_size
        gmsh.option.setNumber("Mesh.MeshSizeMax", max_size)
        refinement_active = controls["curvature_refinement"] \
            or bool(controls["local_refinements"])
        if controls["min_size_m"] is not None:
            gmsh.option.setNumber("Mesh.MeshSizeMin", controls["min_size_m"])
        elif refinement_active:
            # Do not pin the minimum to the global size: that would clamp
            # away exactly the finer sizes curvature/local refinement ask
            # for. 0 is Gmsh's "no lower bound".
            gmsh.option.setNumber("Mesh.MeshSizeMin", 0.0)
        else:
            # Back-compatible default: no refinement controls and no
            # explicit minimum means a near-uniform global-size mesh.
            gmsh.option.setNumber("Mesh.MeshSizeMin", global_size)
        # Explicit in both directions so the mesh does not depend on the
        # Gmsh build's default for this option.
        gmsh.option.setNumber(
            "Mesh.MeshSizeFromCurvature",
            1.0 if controls["curvature_refinement"] else 0.0)

        surface_groups = {}
        for _, tag in surfaces:
            name = "face_%d" % tag
            gmsh.model.addPhysicalGroup(2, [tag], tag, name=name)
            mass = gmsh.model.occ.getMass(2, tag)
            com = gmsh.model.occ.getCenterOfMass(2, tag)
            bbox = gmsh.model.getBoundingBox(2, tag)
            surface_groups[name] = {
                "tag": tag,
                "area_m2": float(mass),
                "center_of_mass_m": [float(c) for c in com],
                "bbox": [float(v) for v in bbox],
            }
        volume_tag = 1000000
        gmsh.model.addPhysicalGroup(3, [tag for _, tag in volumes], volume_tag, name="volume")

        background_tag = None
        if controls["local_refinements"]:
            # Gmsh-native size fields: one Distance+Threshold pair per
            # refined surface group, combined with Min and set as the
            # background mesh. An unknown group name is refused by name;
            # a refinement is never silently dropped.
            threshold_tags = []
            for refinement in controls["local_refinements"]:
                group_name = refinement["group_name"]
                if group_name not in surface_groups:
                    raise ValueError(
                        "local refinement surface group '%s' does not exist; "
                        "available groups: %s"
                        % (group_name, sorted(surface_groups)))
                target = refinement["target_size_m"]
                distance_tag = gmsh.model.mesh.field.add("Distance")
                gmsh.model.mesh.field.setNumbers(
                    distance_tag, "SurfacesList",
                    [surface_groups[group_name]["tag"]])
                threshold_tag = gmsh.model.mesh.field.add("Threshold")
                gmsh.model.mesh.field.setNumber(
                    threshold_tag, "InField", distance_tag)
                gmsh.model.mesh.field.setNumber(threshold_tag, "SizeMin", target)
                gmsh.model.mesh.field.setNumber(
                    threshold_tag, "SizeMax", global_size)
                gmsh.model.mesh.field.setNumber(threshold_tag, "DistMin", 0.0)
                growth = controls["growth_rate"]
                if growth is not None:
                    # Grading distance implied by the growth rate: sizes
                    # grow geometrically from target to global, so the
                    # distance covered is |global - target| / (g - 1).
                    # Floored at one target size so DistMax > DistMin
                    # even when target is close to the global size.
                    dist_max = max(
                        abs(global_size - target) / (growth - 1.0), target)
                else:
                    dist_max = LOCAL_GRADING_DISTANCE_TARGET_MULTIPLE * target
                gmsh.model.mesh.field.setNumber(threshold_tag, "DistMax", dist_max)
                threshold_tags.append(threshold_tag)
            if len(threshold_tags) == 1:
                background_tag = threshold_tags[0]
            else:
                background_tag = gmsh.model.mesh.field.add("Min")
                gmsh.model.mesh.field.setNumbers(
                    background_tag, "FieldsList", threshold_tags)
            gmsh.model.mesh.field.setAsBackgroundMesh(background_tag)
            # The background field is the size authority; stop Gmsh from
            # also extending boundary/point sizes into the volume, which
            # would fight the field. Curvature stays as requested above.
            gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 0.0)
            gmsh.option.setNumber("Mesh.MeshSizeFromPoints", 0.0)

        gmsh.option.setNumber("Mesh.ElementOrder", float(controls["element_order"]))
        bl_mode = None
        if req.get("boundary_layer"):
            bl = req["boundary_layer"]
            first_h = float(bl.get("first_layer_m", 0.0))
            ratio = float(bl.get("growth_ratio", 1.2))
            layers = int(bl.get("num_layers", 5))
            if not (first_h > 0.0 and ratio > 1.0 and layers >= 1):
                raise ValueError(
                    "boundary_layer requires first_layer_m > 0, growth_ratio > 1, num_layers >= 1"
                )
            wall_names = bl.get("wall_groups") or []
            wall_tags = [surface_groups[n]["tag"] for n in wall_names if n in surface_groups]
            if not wall_tags:
                raise ValueError("boundary_layer wall_groups matched no imported surfaces")
            bl_thick = first_h * ((ratio ** layers - 1.0) / (ratio - 1.0))
            # Gmsh's BoundaryLayer field operates on 2D CurvesList only; for 3D
            # OCC volumes we build an explicit Distance(SurfacesList)+Threshold
            # geometric grading field (and combine with any local field via Min)
            # and record the exact mode honestly in the response JSON.
            dist_f = gmsh.model.mesh.field.add("Distance")
            gmsh.model.mesh.field.setNumbers(dist_f, "SurfacesList", wall_tags)
            gmsh.model.mesh.field.setNumber(dist_f, "Sampling", 100)
            thr_f = gmsh.model.mesh.field.add("Threshold")
            gmsh.model.mesh.field.setNumber(thr_f, "InField", dist_f)
            gmsh.model.mesh.field.setNumber(thr_f, "SizeMin", first_h)
            gmsh.model.mesh.field.setNumber(thr_f, "SizeMax", global_size)
            gmsh.model.mesh.field.setNumber(thr_f, "DistMin", first_h)
            gmsh.model.mesh.field.setNumber(thr_f, "DistMax", bl_thick)
            if background_tag is None:
                gmsh.model.mesh.field.setAsBackgroundMesh(thr_f)
            else:
                min_f = gmsh.model.mesh.field.add("Min")
                gmsh.model.mesh.field.setNumbers(min_f, "FieldsList", [background_tag, thr_f])
                gmsh.model.mesh.field.setAsBackgroundMesh(min_f)
            gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 0.0)
            gmsh.option.setNumber("Mesh.MeshSizeFromPoints", 0.0)
            bl_mode = "3d_distance_threshold_inflation"
        gmsh.model.mesh.generate(3)
        optimize = bool(req.get("optimize", True))
        if optimize:
            try:
                gmsh.model.mesh.optimize("Netgen")
            except Exception:
                gmsh.model.mesh.optimize("")
        msh_ver = float(req.get("msh_version", 2.2))
        if msh_ver not in (2.2, 4.1):
            raise ValueError("unsupported msh_version %s (expected 2.2 or 4.1)" % msh_ver)
        gmsh.option.setNumber("Mesh.MshFileVersion", msh_ver)
        gmsh.option.setNumber("Mesh.Binary", 0)
        gmsh.option.setNumber("Mesh.SaveAll", 0)
        gmsh.write(out_msh)
        gmsh.finalize()

        if not os.path.isfile(out_msh):
            raise RuntimeError("Gmsh finished but wrote no output: %s" % out_msh)
        resp = {
            "protocol": PROTOCOL,
            "ok": True,
            "gmsh_version": str(gmsh.__version__),
            "detected_step_unit": detected_step_unit,
            "msh_version": msh_ver,
            "optimized": optimize,
            "boundary_layer_mode": bl_mode,
            "output_msh": out_msh,
            "volume_count": len(volumes),
            "model_units": "m",
            "surface_groups": surface_groups,
        }
    except Exception as exc:
        resp = {
            "protocol": PROTOCOL,
            "ok": False,
            "error": str(exc),
            "traceback": traceback.format_exc(),
        }
    write_response(response_path, resp)
    return 0


if __name__ == "__main__":
    sys.exit(main())
