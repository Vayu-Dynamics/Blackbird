#!/usr/bin/env bash
# Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
# Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
# and the NOTICE attribution in modified copies.
# SPDX-License-Identifier: Apache-2.0

# Package the Linux alpha tarball: blackbird CLI exe + optional blackbird-ui
# GUI exe + quickstart + README + example scenes + licence files, staged under
# $OUT_DIR/blackbird-alpha-linux-x64 and archived to
# $OUT_DIR/blackbird-alpha-<version>-linux-x64.tar.gz.
#
# Usage: scripts/package-alpha.sh [path-to-blackbird] [out-dir]
# Env:   BLACKBIRD_UI=<path-to-blackbird-ui>  (default target/release/blackbird-ui)
#        BLACKBIRD_SKIP_UI=1                  (CLI-only bundle)
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
EXE="${1:-target/release/blackbird}"
OUT_DIR="${2:-dist}"
UI_EXE="${BLACKBIRD_UI:-target/release/blackbird-ui}"
SKIP_UI="${BLACKBIRD_SKIP_UI:-0}"
cd "$ROOT"

VERSION="${BLACKBIRD_VERSION:-}"
if [ -z "$VERSION" ]; then
  VERSION="$(sed -n 's/^version = "\(.*\)"/\1/p' Cargo.toml | head -n 1)"
fi
if [ -z "$VERSION" ]; then
  echo "could not read workspace version from Cargo.toml" >&2
  exit 1
fi
if [ ! -f "$EXE" ]; then
  echo "executable not found: $EXE (build first: cargo build --release --locked -p blackbird-cli --bin blackbird)" >&2
  exit 1
fi

EXE_ABS="$(cd "$(dirname "$EXE")" && pwd)/$(basename "$EXE")"
VER_OUT="$("$EXE_ABS" --version)"
SHA="$(sha256sum "$EXE_ABS" | awk '{print $1}')"

INCLUDE_UI=1
UI_ABS=""
UI_VER_OUT=""
UI_SHA=""
if [ "$SKIP_UI" = "1" ]; then
  INCLUDE_UI=0
else
  if [ ! -f "$UI_EXE" ]; then
    echo "GUI executable not found: $UI_EXE (build first: cargo build --release --locked -p blackbird-ui --bin blackbird-ui; or set BLACKBIRD_SKIP_UI=1 for a CLI-only bundle)" >&2
    exit 1
  fi
  UI_ABS="$(cd "$(dirname "$UI_EXE")" && pwd)/$(basename "$UI_EXE")"
  UI_VER_OUT="$("$UI_ABS" --version)"
  UI_SHA="$(sha256sum "$UI_ABS" | awk '{print $1}')"
fi

STAGE_NAME="blackbird-alpha-linux-x64"
STAGE="$OUT_DIR/$STAGE_NAME"
rm -rf "$STAGE"
mkdir -p "$STAGE/examples"
cp "$EXE_ABS" "$STAGE/blackbird"
chmod +x "$STAGE/blackbird"
cp docs/ALPHA_QUICKSTART.md "$STAGE/QUICKSTART.md"
cp README.md "$STAGE/README.md"
cp crates/blackbird-core/templates/first_flight_naca0012.json "$STAGE/examples/first_flight_naca0012.json"
cp cases/wing_vlm_re1e6/scene.json "$STAGE/examples/wing_vlm_re1e6.json"
# Runtime data + docs the bundle itself references: structures scenes load
# materials/*.json from beside the scene or the CWD (not embedded), and
# QUICKSTART/README point at docs/*.md, Mods.md and the scripting example.
# Fail loudly if any is missing rather than shipping a broken first run.
mkdir -p "$STAGE/materials" "$STAGE/docs" "$STAGE/scripts/examples"
cp materials/*.json "$STAGE/materials/"
for d in KNOWN_LIMITATIONS MODULE_MAP VALIDATION_GATES KERNEL_MODS SCRIPTING; do
  cp "docs/$d.md" "$STAGE/docs/$d.md"
done
cp Mods.md "$STAGE/Mods.md"
cp scripts/examples/polar_sweep.rn "$STAGE/scripts/examples/polar_sweep.rn"
for f in LICENSE NOTICE; do
  if [ -f "$f" ]; then cp "$f" "$STAGE/$f"; fi
done

EXE_BYTES="$(wc -c < "$STAGE/blackbird" | tr -d ' ')"
if [ "$INCLUDE_UI" = "1" ]; then
  # Bundled UI fonts are SIL OFL 1.1: ship their licence + copyright.
  # Fail loudly if missing (unlike the silent-skip licence loop above).
  mkdir -p "$STAGE/licenses/fonts"
  cp crates/blackbird-ui/assets/fonts/OFL.txt "$STAGE/licenses/fonts/OFL.txt"
  cp crates/blackbird-ui/assets/fonts/NOTICE.md "$STAGE/licenses/fonts/NOTICE.md"
  cp "$UI_ABS" "$STAGE/blackbird-ui"
  chmod +x "$STAGE/blackbird-ui"
  UI_BYTES="$(wc -c < "$STAGE/blackbird-ui" | tr -d ' ')"
  cat > "$STAGE/launch-gui.sh" <<'LAUNCH'
#!/usr/bin/env bash
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec "$DIR/blackbird-ui" "$@"
LAUNCH
  chmod +x "$STAGE/launch-gui.sh"
  cat > "$STAGE/blackbird.desktop" <<'DESKTOP'
[Desktop Entry]
Type=Application
Name=Blackbird
Comment=Aerodynamics and fluid-dynamics simulator
Exec=sh -c 'cd "$(dirname "%k")" && exec ./blackbird-ui %F'
Icon=blackbird
Terminal=false
Categories=Science;Engineering;
DESKTOP
  cat > "$STAGE/blackbird.svg" <<'SVG'
<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 64 64">
  <rect width="64" height="64" rx="12" fill="#1f2937"/>
  <path d="M8 40 C22 26 42 22 56 24 C44 30 34 34 26 44 Z" fill="#38bdf8"/>
  <circle cx="46" cy="20" r="4" fill="#fbbf24"/>
</svg>
SVG
fi

UI_FIELDS=""
if [ "$INCLUDE_UI" = "1" ]; then
  UI_FIELDS=",
  \"ui_version_output\": \"$UI_VER_OUT\",
  \"ui_exe_sha256\": \"$UI_SHA\",
  \"ui_exe_bytes\": $UI_BYTES"
fi

cat > "$STAGE/VERSION.json" <<EOF
{
  "package": "$STAGE_NAME",
  "version": "$VERSION",
  "version_output": "$VER_OUT",
  "exe_sha256": "$SHA",
  "exe_bytes": $EXE_BYTES,
  "platform": "linux-x64",
  "ui_included": $([ "$INCLUDE_UI" = "1" ] && echo true || echo false)$UI_FIELDS
}
EOF

TAR="$OUT_DIR/blackbird-alpha-$VERSION-linux-x64.tar.gz"
rm -f "$TAR"
tar -C "$OUT_DIR" -czf "$TAR" "$STAGE_NAME"

TAR_BYTES="$(wc -c < "$TAR" | tr -d ' ')"
TAR_SHA="$(sha256sum "$TAR" | awk '{print $1}')"
# Sidecar so a downloader can verify without trusting package.json/VERSION.json
# inside the archive: `sha256sum -c blackbird-alpha-<version>-linux-x64.tar.gz.sha256`
printf '%s  %s\n' "$TAR_SHA" "$(basename "$TAR")" > "$TAR.sha256"
echo "{"
echo "  \"tar\": \"$ROOT/$TAR\","
echo "  \"tar_bytes\": $TAR_BYTES,"
echo "  \"tar_sha256\": \"$TAR_SHA\","
echo "  \"exe_sha256\": \"$SHA\","
echo "  \"version\": \"$VER_OUT\","
echo "  \"ui_included\": $([ "$INCLUDE_UI" = "1" ] && echo true || echo false),"
echo "  \"ui_version\": \"$UI_VER_OUT\""
echo "}"
