# Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
# Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
# and the NOTICE attribution in modified copies.
# SPDX-License-Identifier: Apache-2.0

"""Unit regression tests for the Gmsh worker (no Gmsh install needed).

Gmsh's OCC kernel imports STEP in millimetres while the request sizes
and the solver's mesh coordinates are metres. A metre-declared STEP
(0.08 m bracket) therefore arrived as an 80-unit model meshed at
0.002-0.006 sizes: 1000x too fine, runaway memory. The worker scales
the imported shape to metres before meshing; these tests pin that
scale and that only top-dimension entities are dilated once.
"""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bb_gmsh_worker as worker  # noqa: E402


class FakeOcc:
    def __init__(self):
        self.dilate_calls = []

    def dilate(self, dim_tags, x, y, z, dx, dy, dz):
        self.dilate_calls.append((list(dim_tags), (x, y, z), (dx, dy, dz)))


class NormalizeImportedUnitsTests(unittest.TestCase):
    def test_metre_step_imported_as_mm_scales_back_to_metres(self):
        occ = FakeOcc()
        # importShapes returns every entity; the volume is top-dim.
        imported = [(3, 1), (2, 1), (2, 2), (1, 1), (0, 1)]
        scaled = worker.normalize_imported_units(occ, imported)
        self.assertEqual(scaled, [(3, 1)])
        self.assertEqual(len(occ.dilate_calls), 1)
        dim_tags, centre, factors = occ.dilate_calls[0]
        self.assertEqual(dim_tags, [(3, 1)])
        self.assertEqual(centre, (0.0, 0.0, 0.0))
        self.assertEqual(factors, (0.001, 0.001, 0.001))
        # 80 mm units (0.08 m bracket) -> 0.08 m model for the solver.
        self.assertAlmostEqual(80.0 * factors[0], 0.08)

    def test_multiple_volumes_all_scaled_faces_not_double_scaled(self):
        occ = FakeOcc()
        scaled = worker.normalize_imported_units(
            occ, [(3, 1), (3, 2), (2, 5)])
        self.assertEqual(scaled, [(3, 1), (3, 2)])
        self.assertEqual(len(occ.dilate_calls), 1)

    def test_empty_import_refused(self):
        with self.assertRaises(RuntimeError):
            worker.normalize_imported_units(FakeOcc(), [])

    def test_request_sizes_stay_in_metres(self):
        controls = worker.parse_controls({
            "global_size_m": 0.005,
            "min_size_m": 0.002,
            "max_size_m": 0.01,
        })
        self.assertEqual(controls["global_size_m"], 0.005)
        self.assertEqual(controls["min_size_m"], 0.002)
        self.assertEqual(controls["max_size_m"], 0.01)


if __name__ == "__main__":
    unittest.main()
