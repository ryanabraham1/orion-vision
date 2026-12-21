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
# The NPU worker (object detection) is a separate small program linked against glibc: it loads
# Rockchip's runtime library, which the static musl oriond cannot.
ORION_ZIG_TARGET=aarch64-linux-gnu.2.31 cmake -S npu -B build/release-npu-arm64 -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE="$ROOT/cmake/aarch64-zig.cmake" -DORION_BUILD_TESTS=OFF
ORION_ZIG_TARGET=aarch64-linux-gnu.2.31 cmake --build build/release-npu-arm64
cp build/release-npu-arm64/orion-npu "$STAGE/bin/"
ORION_ZIG_TARGET=aarch64-linux-gnu.2.31 zig objcopy --strip-debug "$STAGE/bin/orion-npu" "$STAGE/bin/orion-npu.s" 2>/dev/null &&
  mv "$STAGE/bin/orion-npu.s" "$STAGE/bin/orion-npu" && chmod +x "$STAGE/bin/orion-npu" || rm -f "$STAGE/bin/orion-npu.s"
# Rockchip's NPU runtime library (closed source, Rockchip's own licence) goes into the package with
# its licence text, so object detection works on a coprocessor that has never been online. It is
# downloaded here from Rockchip's repository at a pinned version and SHA-256; it is not in this
# repository. ORION_BUNDLE_RKNN_RUNTIME=0 builds a package without it (install.sh then downloads it
# on the coprocessor).
if [ "${ORION_BUNDLE_RKNN_RUNTIME:-1}" != 0 ]; then
  packaging/fetch-rknn-runtime.sh "$STAGE/lib"
  [ -f "$STAGE/lib/librknnrt.so" ] && [ -f "$STAGE/lib/librknnrt.LICENSE.txt" ] ||
    { echo "package: Rockchip's runtime or its licence text is missing (ORION_BUNDLE_RKNN_RUNTIME=0 builds without)" >&2; exit 1; }
fi
[ -d tools ] && { mkdir -p "$STAGE/share"; cp -r tools "$STAGE/share/tools"; }
cp packaging/install.sh packaging/orion.service packaging/fetch-rknn-runtime.sh packaging/orion-update \
  packaging/image/files/usr/local/sbin/orion-set-ip "$STAGE/"
cp LICENSE "$STAGE/"
mkdir -p "$STAGE/share/licenses"
for d in detector daemon calib npu; do [ -f "$d/THIRD_PARTY.md" ] && cp "$d/THIRD_PARTY.md" "$STAGE/share/licenses/THIRD_PARTY-$d.md"; done
echo "$VERSION" > "$STAGE/VERSION"
tar -C build/stage -czf "dist/orion-vision-$VERSION-linux-arm64.tar.gz" "orion-vision-$VERSION"
ls -lh "dist/orion-vision-$VERSION-linux-arm64.tar.gz"
