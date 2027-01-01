# Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
# Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
# and the NOTICE attribution in modified copies.
# SPDX-License-Identifier: Apache-2.0

param(
    [string]$Exe = "target\release\blackbird.exe",
    [string]$UiExe = "target\release\blackbird-ui.exe",
    [string]$OutDir = "dist",
    [string]$Version = "",
    [switch]$SkipBuild,
    [switch]$SkipUi
)

# Package the Windows alpha bundle: blackbird CLI exe + optional blackbird-ui
# GUI exe + quickstart + README + example scenes + licence files, staged under
# $OutDir\blackbird-alpha-win-x64 and zipped to
# $OutDir\blackbird-alpha-<version>-win-x64.zip.
# Prints one JSON summary on stdout. Exits non-zero on any failure.
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
Push-Location $root
try {
    if (-not $Version) {
        $cargo = Get-Content Cargo.toml -Raw
        if ($cargo -match '(?ms)\[workspace\.package\].*?version\s*=\s*"([^"]+)"') { $Version = $Matches[1] }
        elseif ($cargo -match '(?m)^version\s*=\s*"([^"]+)"') { $Version = $Matches[1] }
    }
    if (-not $Version) { throw "Could not read workspace version from Cargo.toml; pass -Version." }

    if (-not (Test-Path -LiteralPath $Exe)) {
        if ($SkipBuild) { throw "Executable not found: $Exe (and -SkipBuild was given)" }
        & "$PSScriptRoot\cargo-msvc.ps1" build --release --locked -p blackbird-cli --bin blackbird
        if ($LASTEXITCODE -ne 0) { throw "cargo build failed with exit code $LASTEXITCODE" }
    }

    $exePath = (Resolve-Path -LiteralPath $Exe).Path
    $verOut = (& $exePath --version) -join " "
    $sha = (Get-FileHash -Algorithm SHA256 -LiteralPath $exePath).Hash.ToLowerInvariant()

    $includeUi = -not $SkipUi
    $uiPath = $null
    $uiVerOut = $null
    $uiSha = $null
    if ($includeUi) {
        if (-not (Test-Path -LiteralPath $UiExe)) {
            if ($SkipBuild) { throw "GUI executable not found: $UiExe (and -SkipBuild was given; pass -SkipUi for a CLI-only bundle)" }
            & "$PSScriptRoot\cargo-msvc.ps1" build --release --locked -p blackbird-ui --bin blackbird-ui
            if ($LASTEXITCODE -ne 0) { throw "cargo build (UI) failed with exit code $LASTEXITCODE" }
        }
        if (-not (Test-Path -LiteralPath $UiExe)) { throw "GUI executable not found after build: $UiExe" }
        $uiPath = (Resolve-Path -LiteralPath $UiExe).Path
        $uiVerOut = (& $uiPath --version) -join " "
        if ($LASTEXITCODE -ne 0) { throw "blackbird-ui --version failed with exit code $LASTEXITCODE" }
        $uiSha = (Get-FileHash -Algorithm SHA256 -LiteralPath $uiPath).Hash.ToLowerInvariant()
    }

    $stageName = "blackbird-alpha-win-x64"
    $stage = Join-Path $OutDir $stageName
    if (Test-Path -LiteralPath $stage) { Remove-Item -Recurse -Force -LiteralPath $stage }
    New-Item -ItemType Directory -Path (Join-Path $stage "examples") -Force | Out-Null

    Copy-Item -LiteralPath $exePath -Destination (Join-Path $stage "blackbird.exe")
    Copy-Item -LiteralPath "docs\ALPHA_QUICKSTART.md" -Destination (Join-Path $stage "QUICKSTART.md")
    Copy-Item -LiteralPath "README.md" -Destination (Join-Path $stage "README.md")
    Copy-Item -LiteralPath "crates\blackbird-core\templates\first_flight_naca0012.json" -Destination (Join-Path $stage "examples\first_flight_naca0012.json")
    Copy-Item -LiteralPath "cases\wing_vlm_re1e6\scene.json" -Destination (Join-Path $stage "examples\wing_vlm_re1e6.json")
    # Runtime data + docs the bundle itself references: structures scenes load
    # materials/*.json from beside the scene or the CWD (not embedded), and
    # QUICKSTART/README point at docs/*.md, Mods.md and the scripting example.
    foreach ($d in @("materials", "docs", "scripts\examples")) {
        New-Item -ItemType Directory -Path (Join-Path $stage $d) -Force | Out-Null
    }
    Copy-Item -Path "materials\*.json" -Destination (Join-Path $stage "materials") -ErrorAction Stop
    foreach ($d in @("KNOWN_LIMITATIONS", "MODULE_MAP", "VALIDATION_GATES", "KERNEL_MODS", "SCRIPTING")) {
        Copy-Item -LiteralPath "docs\$d.md" -Destination (Join-Path $stage "docs\$d.md") -ErrorAction Stop
    }
    Copy-Item -LiteralPath "Mods.md" -Destination (Join-Path $stage "Mods.md") -ErrorAction Stop
    Copy-Item -LiteralPath "scripts\examples\polar_sweep.rn" -Destination (Join-Path $stage "scripts\examples\polar_sweep.rn") -ErrorAction Stop
    foreach ($f in @("LICENSE", "NOTICE")) {
        if (Test-Path -LiteralPath $f) { Copy-Item -LiteralPath $f -Destination (Join-Path $stage $f) }
    }

    $enc = New-Object System.Text.UTF8Encoding($false)
    if ($includeUi) {
        # Bundled UI fonts are SIL OFL 1.1: ship licence + copyright, fail loudly.
        New-Item -ItemType Directory -Path (Join-Path $stage "licenses\fonts") -Force | Out-Null
        Copy-Item -LiteralPath "crates\blackbird-ui\assets\fonts\OFL.txt" -Destination (Join-Path $stage "licenses\fonts\OFL.txt") -ErrorAction Stop
        Copy-Item -LiteralPath "crates\blackbird-ui\assets\fonts\NOTICE.md" -Destination (Join-Path $stage "licenses\fonts\NOTICE.md") -ErrorAction Stop
        Copy-Item -LiteralPath $uiPath -Destination (Join-Path $stage "blackbird-ui.exe")
        $launch = "@echo off`r`nstart `"`" `"%~dp0blackbird-ui.exe`" %*`r`n"
        [System.IO.File]::WriteAllText((Join-Path $stage "launch-gui.cmd"), $launch, $enc)
    }

    $manifest = [ordered]@{
        package        = $stageName
        version        = $Version
        version_output = $verOut
        exe_sha256     = $sha
        exe_bytes      = (Get-Item -LiteralPath (Join-Path $stage "blackbird.exe")).Length
        platform       = "windows-x64 (MSVC)"
        ui_included    = $includeUi
    }
    if ($includeUi) {
        $manifest["ui_version_output"] = $uiVerOut
        $manifest["ui_exe_sha256"] = $uiSha
        $manifest["ui_exe_bytes"] = (Get-Item -LiteralPath (Join-Path $stage "blackbird-ui.exe")).Length
    } else {
        $manifest["ui_note"] = "CLI-only bundle (-SkipUi); build blackbird-ui from source for the GUI"
    }
    [System.IO.File]::WriteAllText((Join-Path $stage "VERSION.json"), (($manifest | ConvertTo-Json -Depth 4) + "`n"), $enc)

    $zip = Join-Path $OutDir ("blackbird-alpha-{0}-win-x64.zip" -f $Version)
    if (Test-Path -LiteralPath $zip) { Remove-Item -Force -LiteralPath $zip }
    Compress-Archive -Path $stage -DestinationPath $zip -CompressionLevel Optimal

    $zipPath = (Resolve-Path -LiteralPath $zip).Path
    $stageAbs = (Resolve-Path -LiteralPath $stage).Path
    $summary = [ordered]@{
        zip            = $zipPath
        zip_bytes      = (Get-Item -LiteralPath $zipPath).Length
        zip_sha256     = (Get-FileHash -Algorithm SHA256 -LiteralPath $zipPath).Hash.ToLowerInvariant()
        # Sidecar checksum next to the zip (written below before output)
        exe_sha256     = $sha
        version        = $verOut
        ui_included    = $includeUi
        ui_version     = $uiVerOut
        ui_exe_sha256  = $uiSha
        files          = @(Get-ChildItem -Recurse -File -LiteralPath $stage | ForEach-Object { $_.FullName.Substring($stageAbs.Length + 1) } | Sort-Object)
    }
    # Sidecar so a downloader can verify without trusting files inside the zip.
    [System.IO.File]::WriteAllText("$zipPath.sha256", ("{0}  {1}`n" -f $summary.zip_sha256, (Split-Path -Leaf $zipPath)), $enc)
    $summary | ConvertTo-Json -Depth 4
} finally {
    Pop-Location
}
