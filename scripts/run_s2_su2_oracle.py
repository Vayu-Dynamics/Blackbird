#!/usr/bin/env python3
# Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
# Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
# and the NOTICE attribution in modified copies.
# SPDX-License-Identifier: Apache-2.0
"""External SU2 subprocess oracle harness for Gate S2 (Ladson TM-4074 NACA 0012).

SU2 is GPL-licensed and is invoked ONLY as an external subprocess validator;
no SU2 code is linked, vendored, or copied into Blackbird.
Reference anchor: Ladson (1988) NASA TM-4074, Re = 6e6, alpha = 0 deg,
tripped boundary layer: Cl = -0.007, Cd = 0.00809 (80.9 drag counts).
"""
import json
import shutil
import subprocess
import sys
from pathlib import Path

LADSON_CD_REF = 0.00809
LADSON_CL_REF = -0.007


def main() -> int:
    su2 = shutil.which("SU2_CFD")
    if not su2:
        print(
            json.dumps(
                {
                    "oracle": "SU2_CFD",
                    "available": False,
                    "reason": "SU2_CFD not found on PATH; install SU2 on Linux/cloud to run external S2 cross-check",
                    "reference": {"cl": LADSON_CL_REF, "cd": LADSON_CD_REF},
                },
                indent=2,
            )
        )
        return 0
    if len(sys.argv) < 2:
        print("usage: run_s2_su2_oracle.py <naca0012_ladson.cfg>", file=sys.stderr)
        return 2
    cfg_path = Path(sys.argv[1]).resolve()
    res = subprocess.run([su2, str(cfg_path)], capture_output=True, text=True)
    print(
        json.dumps(
            {
                "oracle": "SU2_CFD",
                "available": True,
                "returncode": res.returncode,
                "config": str(cfg_path),
                "reference": {"cl": LADSON_CL_REF, "cd": LADSON_CD_REF},
            },
            indent=2,
        )
    )
    return res.returncode


if __name__ == "__main__":
    raise SystemExit(main())
