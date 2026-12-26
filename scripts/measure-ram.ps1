#requires -Version 5.1
# Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
# Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
# (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
# Kalpajit Bepary or Vayu Dynamics governs your use.

<#
.SYNOPSIS
  Measure Blackbird process peak working set for the same workload under
  the four boot profiles (kernel-only, kernel + one mod, full standard).

.DESCRIPTION
  The domain crates are statically linked into every binary, so the
  "kernel-only" figure here is the standard release binary run with
  `--profile core` (the extension host is skipped entirely: `ExtFlags::boot`
  returns None, so no discovery, no slot table lookup, no module load).
  "kernel + one mod" loads exactly one discovered extension with `--ext`.
  "full" is the default `standard` profile, which loads every discovered
  extension (this repo ships `user.demo` (Rune) and `user.native` (.dll)).

  Windows does not hand a parent process the peak working set of a child
  after it exits (`Process.PeakWorkingSet64` reads 0 once the child is
  gone), so the harness polls the live process every 2 ms. The reported
  peak is the maximum observed `PeakWorkingSet64` while the child was
  alive; the kernel-side peak is monotonic, so the last observation is the
  high-water mark (a run takes ~1 s, so there are hundreds of samples).

  Each case is run $Runs times and the median, minimum and maximum peak
  are reported in MB. Run from the repository root:

      powershell -ExecutionPolicy Bypass -File scripts\measure-ram.ps1

  Pass -Exe to point at a different binary (for example a `core-only`
  feature build); the default looks in $env:CARGO_TARGET_DIR\release, then
  target\release, under the repository root.
#>
param(
    [string]$Exe = "",
    [string]$Scene = "cases/wing_vlm_re1e6/scene.json",
    [int]$Runs = 5,
    [string]$OutJson = ""
)

$ErrorActionPreference = "Stop"

$repo = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
Set-Location $repo

if ([string]::IsNullOrWhiteSpace($Exe)) {
    $candidates = @()
    if ($env:CARGO_TARGET_DIR) {
        $candidates += (Join-Path $env:CARGO_TARGET_DIR "release\blackbird.exe")
    }
    $candidates += (Join-Path $repo "target\release\blackbird.exe")
    $candidates += (Join-Path $repo "dist\windows\blackbird.exe")
    $found = $candidates | Where-Object { Test-Path $_ } | Select-Object -First 1
    if (-not $found) {
        throw "no blackbird.exe found in: $($candidates -join ', '); pass -Exe <path>"
    }
    $Exe = $found
}
$Exe = (Resolve-Path $Exe).Path
if (-not (Test-Path $Scene)) {
    throw "scene not found: $Scene (run from the repository root or pass -Scene)"
}
$Scene = (Resolve-Path $Scene).Path

$tmp = Join-Path ([System.IO.Path]::GetTempPath()) ("blackbird-ram-{0}" -f $PID)
New-Item -ItemType Directory -Force -Path $tmp | Out-Null

function Invoke-Measured {
    param([string]$exe, [string[]]$arguments)
    $outFile = Join-Path $tmp "out.txt"
    $errFile = Join-Path $tmp "err.txt"
    if (Test-Path $outFile) { Remove-Item $outFile -Force }
    if (Test-Path $errFile) { Remove-Item $errFile -Force }
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $p = Start-Process -FilePath $exe -ArgumentList $arguments -PassThru -NoNewWindow `
        -RedirectStandardOutput $outFile -RedirectStandardError $errFile
    # PowerShell 5.1 leaves ExitCode $null after WaitForExit unless the
    # process handle was opened first.
    $null = $p.Handle
    $peak = 0L
    while (-not $p.HasExited) {
        try {
            $ws = $p.PeakWorkingSet64
            if ($ws -gt $peak) { $peak = $ws }
        } catch { break }
        Start-Sleep -Milliseconds 2
    }
    $p.WaitForExit()
    $sw.Stop()
    return [pscustomobject]@{
        ExitCode     = $p.ExitCode
        PeakMB       = [math]::Round($peak / 1MB, 1)
        ElapsedMs    = [math]::Round($sw.Elapsed.TotalMilliseconds, 0)
    }
}

# Ordered so the JSON output keeps that order (kernel first, full last).
$cases = [ordered]@{
    "startup_only"            = @("--version")
    "kernel_only"             = @("--profile", "core", "run", $Scene)
    "kernel_plus_rune_mod"    = @("--ext", "user.demo", "run", $Scene)
    "kernel_plus_native_mod"  = @("--ext", "user.native", "run", $Scene)
    "scene_auto"              = @("--profile", "auto", "run", $Scene)
    "full_standard"           = @("run", $Scene)
}

$exeSizeMB = [math]::Round((Get-Item $Exe).Length / 1MB, 1)
$report = [ordered]@{
    exe      = $Exe
    exe_mb   = $exeSizeMB
    scene    = $Scene
    runs     = $Runs
    method   = "peak working set polled every 2 ms while the child is alive; median of $Runs runs; same scene and exe for every profile"
    cases    = @()
}

foreach ($name in $cases.Keys) {
    $arguments = $cases[$name]
    $peaks = @()
    $times = @()
    $exit = 0
    for ($i = 0; $i -lt $Runs; $i++) {
        $r = Invoke-Measured -exe $Exe -arguments $arguments
        if ($r.ExitCode -ne 0) {
            $exit = $r.ExitCode
            break
        }
        $peaks += $r.PeakMB
        $times += $r.ElapsedMs
    }
    if ($peaks.Count -eq 0) {
        $report.cases += [ordered]@{
            name = $name
            args = ($arguments -join " ")
            error = "exit code $exit (no measurement)"
        }
        continue
    }
    $sorted = $peaks | Sort-Object
    $median = $sorted[[int]([math]::Floor($sorted.Count / 2))]
    $sortedT = $times | Sort-Object
    $medianT = $sortedT[[int]([math]::Floor($sortedT.Count / 2))]
    $report.cases += [ordered]@{
        name       = $name
        args       = ($arguments -join " ")
        peak_mb    = [double]$median
        peak_min   = [double]($sorted[0])
        peak_max   = [double]($sorted[$sorted.Count - 1])
        elapsed_ms = [int]$medianT
        samples_mb = @($peaks)
    }
}

Remove-Item $tmp -Recurse -Force -ErrorAction SilentlyContinue

$json = $report | ConvertTo-Json -Depth 6
if ($OutJson) {
    $full = if ([System.IO.Path]::IsPathRooted($OutJson)) { $OutJson } else { Join-Path $repo $OutJson }
    [System.IO.File]::WriteAllText($full, $json + "`n", (New-Object System.Text.UTF8Encoding($false)))
}

$report.cases | Format-Table name, peak_mb, peak_min, peak_max, elapsed_ms -AutoSize | Out-String | Write-Host
Write-Host ("exe {0} ({1} MB); scene {2}; median of {3} runs; peak working set MB" -f $Exe, $exeSizeMB, $Scene, $Runs)
Write-Host ""
Write-Host "JSON:"
Write-Host $json
