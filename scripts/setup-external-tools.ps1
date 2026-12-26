# Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
# Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
# (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
# Kalpajit Bepary or Vayu Dynamics governs your use.

# Installs the optional external engineering tools used by Blackbird's exact
# CAD and CAE workflow into a project-local Python virtual environment.
#
#   .\scripts\setup-external-tools.ps1
#   $env:BLACKBIRD_PYTHON = "<repo>\.tools\venv\Scripts\python.exe"
#
# The tools are external processes only; no GPL/LGPL code is linked into
# Blackbird. Pinned versions match the ones used for the recorded validation
# runs (gmsh 5.0.0, cadquery-ocp 7.9.3.1). FreeCAD is optional: if
# `freecadcmd` is on PATH it is used first for the bb-geom/1 protocol.
param(
    [string]$ToolsDir = "",
    [switch]$SkipOcct
)

$ErrorActionPreference = "Stop"

if ([string]::IsNullOrWhiteSpace($ToolsDir)) {
    $repoRoot = Split-Path -Parent $PSScriptRoot
    $ToolsDir = Join-Path $repoRoot ".tools"
}
$venvDir = Join-Path $ToolsDir "venv"
$python = if ($IsWindows -or $env:OS -eq "Windows_NT") {
    Join-Path $venvDir "Scripts\python.exe"
} else {
    Join-Path $venvDir "bin/python"
}

if (-not (Test-Path $python)) {
    Write-Host "Creating virtual environment at $venvDir"
    python -m venv $venvDir
}

Write-Host "Installing gmsh==5.0.0"
& $python -m pip install --disable-pip-version-check "gmsh==5.0.0"
if ($LASTEXITCODE -ne 0) { throw "pip install gmsh failed" }

if (-not $SkipOcct) {
    Write-Host "Installing cadquery-ocp==7.9.3.1 (OpenCASCADE Python bindings)"
    & $python -m pip install --disable-pip-version-check "cadquery-ocp==7.9.3.1"
    if ($LASTEXITCODE -ne 0) { throw "pip install cadquery-ocp failed" }
}

Write-Host "Checking imports"
& $python -c "import gmsh; print('gmsh', gmsh.__version__)"
& $python -c "import OCP; print('OCP available')"

Write-Host ""
Write-Host "Done. Set these variables before running the exact workflow:"
Write-Host "  `$env:BLACKBIRD_PYTHON = `"$python`""
Write-Host "  `$env:BLACKBIRD_GMSH_PYTHON = `"$python`""
