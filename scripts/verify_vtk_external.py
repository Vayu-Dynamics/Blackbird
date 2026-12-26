#!/usr/bin/env python3
# Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
# Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
# (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
# Kalpajit Bepary or Vayu Dynamics governs your use.

"""B5 external verification: open Blackbird's VTK exports with outside readers.

The Rust gate tests prove spec conformance with independent in-test parsers;
this script proves the other half — that real external tools open the files
and see the same points, cells, cell types and field arrays.

Generate the sample files first (the gate tests dump them when the env var
is set), then run this script with a Python that has `vtk` and/or `meshio`:

    mkdir -p /tmp/blackbird-vtk
    BLACKBIRD_VTK_DUMP_DIR=/tmp/blackbird-vtk \\
        cargo test -p blackbird-solvers --lib vtk_legacy
    BLACKBIRD_VTK_DUMP_DIR=/tmp/blackbird-vtk \\
        cargo test -p blackbird-ui --lib vtu_
    pip install vtk meshio   # external readers, not Blackbird dependencies
    python3 scripts/verify_vtk_external.py /tmp/blackbird-vtk

Expected samples: blackbird_rans_2d.vtk (72 quad cells, pressure/velocity),
blackbird_rans_3d.vtk (1 tetrahedron + 1 hexahedron), blackbird_field.vtu
(12 hexahedron cells, velocity/density/pressure). Exit code is non-zero if
any reader that is installed rejects a file or sees different counts/types.
A reader that is not installed is reported as skipped, never as passed.
"""

import sys
from pathlib import Path

EXPECTED = {
    "blackbird_rans_2d.vtk": {
        "points": 91,
        "cells": 72,
        "cell_types": {9},  # VTK_QUAD
        "cell_arrays": {"pressure": 1, "velocity": 3},
    },
    "blackbird_rans_3d.vtk": {
        "points": 12,
        "cells": 2,
        "cell_types": {10, 12},  # VTK_TETRA, VTK_HEXAHEDRON
        "cell_arrays": {"pressure": 1, "velocity": 3},
    },
    "blackbird_field.vtu": {
        "points": 36,
        "cells": 12,
        "cell_types": {12},  # VTK_HEXAHEDRON
        "cell_arrays": {"velocity": 3, "density": 1, "pressure": 1},
    },
}

# meshio cell-block names for the VTK types above.
MESHIO_TYPES = {9: "quad", 10: "tetra", 12: "hexahedron"}


def check_vtk(path: Path, want: dict) -> list[str]:
    import vtk
    from vtk.util.numpy_support import vtk_to_numpy

    if path.suffix == ".vtu":
        reader = vtk.vtkXMLUnstructuredGridReader()
    else:
        reader = vtk.vtkUnstructuredGridReader()
        reader.ReadAllScalarsOn()
        reader.ReadAllVectorsOn()
    reader.SetFileName(str(path))
    reader.Update()
    if reader.GetErrorCode() != 0:
        return [f"vtk reader error code {reader.GetErrorCode()}"]
    grid = reader.GetOutput()
    problems = []
    if grid.GetNumberOfPoints() != want["points"]:
        problems.append(f"points {grid.GetNumberOfPoints()} != {want['points']}")
    if grid.GetNumberOfCells() != want["cells"]:
        problems.append(f"cells {grid.GetNumberOfCells()} != {want['cells']}")
    types = {grid.GetCellType(i) for i in range(grid.GetNumberOfCells())}
    if types != want["cell_types"]:
        problems.append(f"cell types {sorted(types)} != {sorted(want['cell_types'])}")
    cell_data = grid.GetCellData()
    for name, components in want["cell_arrays"].items():
        array = cell_data.GetArray(name)
        if array is None:
            problems.append(f"missing cell array {name!r}")
            continue
        if array.GetNumberOfTuples() != want["cells"]:
            problems.append(
                f"{name} tuples {array.GetNumberOfTuples()} != {want['cells']}"
            )
        if array.GetNumberOfComponents() != components:
            problems.append(
                f"{name} components {array.GetNumberOfComponents()} != {components}"
            )
    # Geometry sanity an outside viewer would rely on: finite bounds and a
    # positive total cell size (area in 2D, volume in 3D).
    bounds = grid.GetBounds()
    if not all(abs(b) != float("inf") for b in bounds):
        problems.append(f"non-finite bounds {bounds}")
    size = vtk.vtkCellSizeFilter()
    size.SetInputData(grid)
    size.ComputeAreaOn()
    size.ComputeVolumeOn()
    size.Update()
    out = size.GetOutput().GetCellData()
    measure = out.GetArray("Volume")
    total = float(vtk_to_numpy(measure).sum()) if measure is not None else 0.0
    if total <= 0.0:
        area = out.GetArray("Area")
        total = float(vtk_to_numpy(area).sum()) if area is not None else 0.0
    if total <= 0.0:
        problems.append("total cell area/volume is not positive")
    print(
        f"  vtk: {grid.GetNumberOfPoints()} points, {grid.GetNumberOfCells()} cells, "
        f"types {sorted(types)}, arrays {sorted(want['cell_arrays'])}, "
        f"bounds {[round(b, 4) for b in bounds]}, cell-size sum {total:.6g}"
    )
    return problems


def check_meshio(path: Path, want: dict) -> list[str]:
    import meshio

    mesh = meshio.read(str(path))
    problems = []
    if len(mesh.points) != want["points"]:
        problems.append(f"points {len(mesh.points)} != {want['points']}")
    blocks = {block.type: len(block.data) for block in mesh.cells}
    if sum(blocks.values()) != want["cells"]:
        problems.append(f"cells {blocks} != {want['cells']} total")
    want_blocks = {MESHIO_TYPES[t] for t in want["cell_types"]}
    if set(blocks) != want_blocks:
        problems.append(f"cell blocks {sorted(blocks)} != {sorted(want_blocks)}")
    for name, components in want["cell_arrays"].items():
        if name not in mesh.cell_data:
            problems.append(f"missing cell array {name!r}")
            continue
        tuples = sum(len(block) for block in mesh.cell_data[name])
        if tuples != want["cells"]:
            problems.append(f"{name} tuples {tuples} != {want['cells']}")
        shape = mesh.cell_data[name][0].shape
        got_components = shape[1] if len(shape) > 1 else 1
        if got_components != components:
            problems.append(f"{name} components {got_components} != {components}")
    print(
        f"  meshio: {len(mesh.points)} points, cells {blocks}, "
        f"cell_data {sorted(mesh.cell_data)}"
    )
    return problems


def main() -> int:
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    sample_dir = Path(sys.argv[1])
    readers = []
    for name, checker in (("vtk", check_vtk), ("meshio", check_meshio)):
        try:
            __import__(name)
            readers.append((name, checker))
        except ImportError:
            print(f"{name}: NOT INSTALLED (skipped, not passed)")
    if not readers:
        print("no external reader installed; nothing was verified")
        return 1
    failures = 0
    for filename, want in EXPECTED.items():
        path = sample_dir / filename
        print(f"{filename}:")
        if not path.is_file():
            print(f"  MISSING sample file {path} (see header for how to dump it)")
            failures += 1
            continue
        for name, checker in readers:
            try:
                problems = checker(path, want)
            except Exception as exc:  # a reader crash is a failed verification
                problems = [f"{type(exc).__name__}: {exc}"]
            for problem in problems:
                print(f"  FAIL [{name}] {problem}")
                failures += 1
    if failures:
        print(f"external verification FAILED ({failures} problem(s))")
        return 1
    print("external verification passed for every installed reader")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
