#!/usr/bin/env bash
# Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
# Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
# and the NOTICE attribution in modified copies.
# SPDX-License-Identifier: Apache-2.0
#
# Reproducible Linux cloud runner for Gate S4 (3D D3Q19 external LBM cylinder
# drag at Re = 25,000, reference Cd = 1.2 +/- 5%).
# Target hardware: 1x RTX 4090 (24 GB) or A100 (40/80 GB) with Vulkan driver.
# Usage: ./scripts/run_s4_cloud.sh
set -euo pipefail

mkdir -p evidence
echo "=== Blackbird S4 Cloud LBM Runner ==="
command -v vulkaninfo >/dev/null && vulkaninfo --summary | head -n 20 || echo "vulkaninfo not installed"
cargo test --release --package blackbird-gpu --test cylinder_drag_grid_study -- --ignored --nocapture | tee evidence/s4_resolved_lbm.log
