param(
    [string]$Exe = "target\release\blackbird.exe",
    [string]$OutDir = "dist",
    [string]$Version = "",
    [switch]$SkipBuild
)

# Package the Windows alpha bundle: blackbird CLI exe + quickstart + README +
# example scenes + licence files, staged under $OutDir\blackbird-alpha-win-x64
# and zipped to $OutDir\blackbird-alpha-<version>-win-x64.zip.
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

    $stageName = "blackbird-alpha-win-x64"
    $stage = Join-Path $OutDir $stageName
    if (Test-Path -LiteralPath $stage) { Remove-Item -Recurse -Force -LiteralPath $stage }
    New-Item -ItemType Directory -Path (Join-Path $stage "examples") -Force | Out-Null

    Copy-Item -LiteralPath $exePath -Destination (Join-Path $stage "blackbird.exe")
    Copy-Item -LiteralPath "docs\ALPHA_QUICKSTART.md" -Destination (Join-Path $stage "QUICKSTART.md")
    Copy-Item -LiteralPath "README.md" -Destination (Join-Path $stage "README.md")
    Copy-Item -LiteralPath "crates\blackbird-core\templates\first_flight_naca0012.json" -Destination (Join-Path $stage "examples\first_flight_naca0012.json")
    Copy-Item -LiteralPath "cases\wing_vlm_re1e6\scene.json" -Destination (Join-Path $stage "examples\wing_vlm_re1e6.json")
    foreach ($f in @("LICENSE-MIT", "LICENSE-APACHE", "NOTICE")) {
        if (Test-Path -LiteralPath $f) { Copy-Item -LiteralPath $f -Destination (Join-Path $stage $f) }
    }

    $manifest = [ordered]@{
        package        = $stageName
        version        = $Version
        version_output = $verOut
        exe_sha256     = $sha
        exe_bytes      = (Get-Item -LiteralPath (Join-Path $stage "blackbird.exe")).Length
        platform       = "windows-x64 (MSVC)"
    }
    $enc = New-Object System.Text.UTF8Encoding($false)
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
        exe_sha256     = $sha
        version        = $verOut
        files          = @(Get-ChildItem -Recurse -File -LiteralPath $stage | ForEach-Object { $_.FullName.Substring($stageAbs.Length + 1) } | Sort-Object)
    }
    $summary | ConvertTo-Json -Depth 4
} finally {
    Pop-Location
}
