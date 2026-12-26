# Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
# Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
# (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
# Kalpajit Bepary or Vayu Dynamics governs your use.

param(
    [string]$Blackbird = "target\release\blackbird.exe",
    [string]$UiExe = "target\release\blackbird-ui.exe",
    [int]$Runs = 5,
    [string]$OutFile = ""
)

# Profile Blackbird on this host: startup, solves, peak working set, binary
# sizes. Prints one JSON summary to stdout (and optionally writes it to
# -OutFile). A working-set figure that cannot be read is null, never 0.
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
Push-Location $root
try {
    if ($Runs -lt 1) { throw "-Runs must be at least 1" }
    foreach ($pair in @(@("calculator", $Blackbird), @("calculator", $UiExe))) {
        if (-not (Test-Path -LiteralPath $pair[1])) { throw "executable not found: $($pair[1])" }
    }
    $cd = $Blackbird
    $ui = $UiExe
    $firstFlight = "crates\blackbird-core\templates\first_flight_naca0012.json"
    $wingScene = "cases\wing_vlm_re1e6\scene.json"
    $work = (Get-Location).Path

    function Measure-One {
        param([string]$Exe, [string]$Arguments)
        $psi = New-Object System.Diagnostics.ProcessStartInfo
        $psi.FileName = (Resolve-Path -LiteralPath $Exe).Path
        $psi.Arguments = $Arguments
        $psi.WorkingDirectory = $work
        $psi.UseShellExecute = $false
        $psi.RedirectStandardOutput = $true
        $psi.RedirectStandardError = $true
        $psi.CreateNoWindow = $true
        $sw = [System.Diagnostics.Stopwatch]::StartNew()
        $p = [System.Diagnostics.Process]::Start($psi)
        $outTask = $p.StandardOutput.ReadToEndAsync()
        $errTask = $p.StandardError.ReadToEndAsync()
        $p.WaitForExit()
        $sw.Stop()
        $null = $outTask.Result
        $null = $errTask.Result
        $peak = $null
        try { $peak = $p.PeakWorkingSet64 } catch { $peak = $null }
        $code = $p.ExitCode
        $p.Dispose()
        [pscustomobject]@{
            elapsed_ms = [math]::Round($sw.Elapsed.TotalMilliseconds, 1)
            peak_ws_mb = if ($null -ne $peak) { [math]::Round($peak / 1MB, 1) } else { $null }
            exit_code = $code
        }
    }

    function Measure-Scenario {
        param([string]$Name, [string]$Exe, [string]$Arguments)
        $rows = @()
        for ($i = 0; $i -lt $Runs; $i++) {
            $rows += Measure-One -Exe $Exe -Arguments $Arguments
        }
        $times = @($rows | ForEach-Object { $_.elapsed_ms } | Sort-Object)
        $peaks = @($rows | Where-Object { $null -ne $_.peak_ws_mb } | ForEach-Object { $_.peak_ws_mb } | Sort-Object)
        $median = $times[[int][math]::Floor($times.Count / 2)]
        $peakMedian = if ($peaks.Count -gt 0) { $peaks[[int][math]::Floor($peaks.Count / 2)] } else { $null }
        [ordered]@{
            name = $Name
            runs = $Runs
            exit_codes = @($rows | ForEach-Object { $_.exit_code })
            median_ms = $median
            min_ms = $times[0]
            max_ms = $times[$times.Count - 1]
            peak_working_set_mb_median = $peakMedian
            peak_working_set_mb_max = if ($peaks.Count -gt 0) { $peaks[$peaks.Count - 1] } else { $null }
        }
    }

    $scenarios = @(
        Measure-Scenario "cli_version" $cd "--version"
        Measure-Scenario "ui_version" $ui "--version"
        Measure-Scenario "panel_first_flight" $cd ('run "{0}"' -f $firstFlight)
        Measure-Scenario "vlm_wing_re1e6" $cd ('run "{0}"' -f $wingScene)
        Measure-Scenario "polar_naca0012_0_8_step2" $cd "polar --airfoil 0012 --alpha-start 0 --alpha-end 8 --alpha-step 2"
        Measure-Scenario "verify_list_groups" $cd "verify --list-groups"
    )

    $commit = $null
    try { $commit = ((& git rev-parse HEAD) -join "").Trim() } catch { $commit = $null }
    $cpu = $null
    try { $cpu = ((Get-CimInstance Win32_Processor | Select-Object -First 1).Name).Trim() } catch { $cpu = $null }
    $ramGb = $null
    try { $ramGb = [math]::Round((Get-CimInstance Win32_ComputerSystem).TotalPhysicalMemory / 1GB, 1) } catch { $ramGb = $null }
    $os = $null
    try { $os = (Get-CimInstance Win32_OperatingSystem).Caption } catch { $os = [System.Environment]::OSVersion.VersionString }

    $summary = [ordered]@{
        generated_local = (Get-Date).ToString("yyyy-MM-dd HH:mm:ss")
        hostname = $env:COMPUTERNAME
        os = $os
        cpu = $cpu
        ram_gb = $ramGb
        commit = $commit
        binary_bytes = [ordered]@{
            blackbird = (Get-Item -LiteralPath $cd).Length
            blackbird_ui = (Get-Item -LiteralPath $ui).Length
        }
        scenarios = $scenarios
    }
    $json = $summary | ConvertTo-Json -Depth 6
    if ($OutFile) {
        $enc = New-Object System.Text.UTF8Encoding($false)
        [System.IO.File]::WriteAllText($OutFile, $json + "`n", $enc)
    }
    $json
} finally {
    Pop-Location
}