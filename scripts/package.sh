#!/usr/bin/env bash
# Builds the dashboard, cross-compiles everything for the Orange Pi 5 and produces
# dist/hyperion-vision-<version>-linux-arm64.tar.gz
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"; cd "$ROOT"
. scripts/env.sh
VERSION="$(git describe --tags --always --dirty 2>/dev/null || echo dev)"
[ -f .deps/aarch64/lib/libturbojpeg.a ] || scripts/bootstrap-deps.sh aarch64
if [ -f web/package.json ]; then (cd web && npm ci --no-audit --no-fund && npm run build); fi
cmake -S . -B build/release-arm64 -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE=cmake/aarch64-zig.cmake -DHYPERION_BUILD_TESTS=ON -DHYPERION_VERSION="$VERSION"
cmake --build build/release-arm64
STAGE="build/stage/hyperion-vision-$VERSION"; rm -rf "$STAGE"; mkdir -p "$STAGE/bin" dist
for b in hyperiond hyperion-bench; do
  f="$(find build/release-arm64 -name "$b" -type f -perm -u+x | head -1)"
  [ -n "$f" ] && { cp "$f" "$STAGE/bin/"; zig objcopy --strip-debug "$STAGE/bin/$b" "$STAGE/bin/$b.s" 2>/dev/null && mv "$STAGE/bin/$b.s" "$STAGE/bin/$b" && chmod +x "$STAGE/bin/$b" || true; }
done
[ -d tools ] && { mkdir -p "$STAGE/share"; cp -r tools "$STAGE/share/tools"; }
cp packaging/install.sh packaging/hyperion.service "$STAGE/"
echo "$VERSION" > "$STAGE/VERSION"
tar -C build/stage -czf "dist/hyperion-vision-$VERSION-linux-arm64.tar.gz" "hyperion-vision-$VERSION"
ls -lh "dist/hyperion-vision-$VERSION-linux-arm64.tar.gz"
