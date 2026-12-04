#!/usr/bin/env bash
# Builds the dashboard, cross-compiles everything for the Orange Pi 5 and produces
# dist/orion-vision-<version>-linux-arm64.tar.gz
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"; cd "$ROOT"
. scripts/env.sh
VERSION="$(git describe --tags --always --dirty 2>/dev/null || echo dev)"
[ -f .deps/aarch64/lib/libturbojpeg.a ] || scripts/bootstrap-deps.sh aarch64
if [ -f web/package.json ]; then (cd web && npm ci --no-audit --no-fund && npm run build); fi
cmake -S . -B build/release-arm64 -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE=cmake/aarch64-zig.cmake -DORION_BUILD_TESTS=ON -DORION_VERSION="$VERSION"
cmake --build build/release-arm64
STAGE="build/stage/orion-vision-$VERSION"; rm -rf "$STAGE"; mkdir -p "$STAGE/bin" dist
for b in oriond orion-bench; do
  f="$(find build/release-arm64 -name "$b" -type f -perm -u+x | head -1)"
  [ -n "$f" ] && { cp "$f" "$STAGE/bin/"; zig objcopy --strip-debug "$STAGE/bin/$b" "$STAGE/bin/$b.s" 2>/dev/null && mv "$STAGE/bin/$b.s" "$STAGE/bin/$b" && chmod +x "$STAGE/bin/$b" || true; }
done
[ -d tools ] && { mkdir -p "$STAGE/share"; cp -r tools "$STAGE/share/tools"; }
cp packaging/install.sh packaging/orion.service "$STAGE/"
cp LICENSE "$STAGE/"
mkdir -p "$STAGE/share/licenses"
for d in detector daemon calib; do [ -f "$d/THIRD_PARTY.md" ] && cp "$d/THIRD_PARTY.md" "$STAGE/share/licenses/THIRD_PARTY-$d.md"; done
echo "$VERSION" > "$STAGE/VERSION"
tar -C build/stage -czf "dist/orion-vision-$VERSION-linux-arm64.tar.gz" "orion-vision-$VERSION"
ls -lh "dist/orion-vision-$VERSION-linux-arm64.tar.gz"
