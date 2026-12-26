# Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
# Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
# (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
# Kalpajit Bepary or Vayu Dynamics governs your use.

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
      "max_size_m": 0.01          # optional
    }

The worker imports the STEP file as an OpenCASCADE model, creates one physical
surface group per CAD face (`face_<tag>`), one physical volume group
(`volume`), generates a 3D mesh, and writes ASCII MSH 2.2. The response names
the surface groups and writes geometry metadata for each group so Rust can map
CAD faces to mesh node sets. The script never invents geometry: an import or
mesh failure writes ok=false with the actual error.
"""
import json
import os
import sys
import traceback

PROTOCOL = "bb-mesh/1"


def write_response(path, resp):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(resp, f, indent=2)
        f.write("\n")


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
        import gmsh

        step_path = req["input_step"]
        out_msh = req["output_msh"]
        if not os.path.isfile(step_path):
            raise ValueError("input STEP does not exist: %s" % step_path)
        if not os.path.isdir(os.path.dirname(out_msh) or "."):
            raise ValueError("output directory does not exist: %s" % os.path.dirname(out_msh))
        for key in ("global_size_m", "min_size_m", "max_size_m"):
            if key in req and req[key] is not None:
                value = float(req[key])
                if not (value > 0.0) or value != value or value == float("inf"):
                    raise ValueError("%s must be finite and positive" % key)

        gmsh.initialize()
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.model.add("blackbird")
        gmsh.model.occ.importShapes(step_path)
        gmsh.model.occ.synchronize()
        volumes = gmsh.model.getEntities(3)
        if not volumes:
            raise RuntimeError("Gmsh imported no volumes from '%s'" % step_path)
        surfaces = gmsh.model.getEntities(2)
        if not surfaces:
            raise RuntimeError("Gmsh imported no surfaces from '%s'" % step_path)

        max_size = float(req.get("max_size_m") or req["global_size_m"])
        gmsh.option.setNumber("Mesh.MeshSizeMax", max_size)
        min_size = req.get("min_size_m") or req["global_size_m"]
        gmsh.option.setNumber("Mesh.MeshSizeMin", float(min_size))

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

        gmsh.model.mesh.generate(3)
        gmsh.option.setNumber("Mesh.MshFileVersion", 2.2)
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
            "output_msh": out_msh,
            "volume_count": len(volumes),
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
