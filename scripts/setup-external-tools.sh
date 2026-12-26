#!/usr/bin/env bash
# Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
# Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
# (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
# Kalpajit Bepary or Vayu Dynamics governs your use.

# Installs the optional external engineering tools used by Blackbird's exact
# CAD and CAE workflow into a project-local Python virtual environment.
# Linux/macOS counterpart of scripts/setup-external-tools.ps1.
#
#   ./scripts/setup-external-tools.sh
#   export BLACKBIRD_PYTHON="$PWD/.tools/venv/bin/python"
#   export BLACKBIRD_GMSH_PYTHON="$PWD/.tools/venv/bin/python"
#
# The tools are external processes only; no GPL/LGPL code is linked into
# Blackbird. Pinned versions match the recorded validation runs
# (gmsh 5.0.0, cadquery-ocp 7.9.3.1). FreeCAD is optional: if `freecadcmd`
# is on PATH it is used first for the bb-geom/1 protocol.
#
# Headless Linux note: the gmsh wheel links libGLU.so.1 even for meshing-only
# use. If it is missing and you cannot install libglu1-mesa, a stub providing
# the single referenced glu symbol is enough for headless meshing (the GUI
# must not be opened with it):
#   echo 'void gluUnProject(void){}' > /tmp/glu_stub.c
#   gcc -shared -fPIC -o /tmp/libGLU.so.1 /tmp/glu_stub.c
#   export LD_LIBRARY_PATH=/tmp:$LD_LIBRARY_PATH
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
tools_dir="${1:-$repo_root/.tools}"
venv_dir="$tools_dir/venv"
python="$venv_dir/bin/python"

if [ ! -x "$python" ]; then
    echo "Creating virtual environment at $venv_dir"
    python3 -m venv "$venv_dir"
fi

echo "Installing gmsh==5.0.0"
"$python" -m pip install --disable-pip-version-check "gmsh==5.0.0"

if [ "${BLACKBIRD_SKIP_OCCT:-0}" != "1" ]; then
    echo "Installing cadquery-ocp==7.9.3.1 (OpenCASCADE Python bindings)"
    "$python" -m pip install --disable-pip-version-check "cadquery-ocp==7.9.3.1"
fi

echo "Checking imports"
"$python" -c "import gmsh; print('gmsh', gmsh.__version__)"
if [ "${BLACKBIRD_SKIP_OCCT:-0}" != "1" ]; then
    "$python" -c "import OCP; print('OCP available')"
fi

echo
echo "Done. Set these variables before running the exact workflow:"
echo "  export BLACKBIRD_PYTHON=\"$python\""
echo "  export BLACKBIRD_GMSH_PYTHON=\"$python\""
echo
echo "Optional, for the CalculiX independent-comparison test"
echo "(exact_plate_calculix_independent_comparison): install CalculiX"
echo "separately (e.g. your distro's calculix-ccx package) and set"
echo "  export BLACKBIRD_CCX=\"/path/to/ccx\""
echo "or put ccx on PATH. This script does not install CalculiX."
