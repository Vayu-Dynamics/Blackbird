#!/usr/bin/env bash
# Package the Linux alpha tarball: blackbird CLI exe + quickstart + README +
# example scenes + licence files, staged under $OUT_DIR/blackbird-alpha-linux-x64
# and archived to $OUT_DIR/blackbird-alpha-<version>-linux-x64.tar.gz.
# Usage: scripts/package-alpha.sh [path-to-blackbird] [out-dir]
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
EXE="${1:-target/release/blackbird}"
OUT_DIR="${2:-dist}"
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
for f in LICENSE-MIT LICENSE-APACHE NOTICE; do
  if [ -f "$f" ]; then cp "$f" "$STAGE/$f"; fi
done

EXE_BYTES="$(wc -c < "$STAGE/blackbird" | tr -d ' ')"
cat > "$STAGE/VERSION.json" <<EOF
{
  "package": "$STAGE_NAME",
  "version": "$VERSION",
  "version_output": "$VER_OUT",
  "exe_sha256": "$SHA",
  "exe_bytes": $EXE_BYTES,
  "platform": "linux-x64"
}
EOF

TAR="$OUT_DIR/blackbird-alpha-$VERSION-linux-x64.tar.gz"
rm -f "$TAR"
tar -C "$OUT_DIR" -czf "$TAR" "$STAGE_NAME"

TAR_BYTES="$(wc -c < "$TAR" | tr -d ' ')"
TAR_SHA="$(sha256sum "$TAR" | awk '{print $1}')"
echo "{"
echo "  \"tar\": \"$ROOT/$TAR\","
echo "  \"tar_bytes\": $TAR_BYTES,"
echo "  \"tar_sha256\": \"$TAR_SHA\","
echo "  \"exe_sha256\": \"$SHA\","
echo "  \"version\": \"$VER_OUT\""
echo "}"
