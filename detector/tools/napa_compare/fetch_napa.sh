#!/usr/bin/env bash
# Fetches NAPA (https://github.com/zwatx/NAPA, GPL-3.0-only) at a pinned commit into build/napa/src,
# builds its C core with the authors' release flags (their CMakeLists Release: -O3 -fno-wrapv, the same
# as setup.py's wheel build) and links the NAPA variant of runner.cpp against it:
#   build/napa/napa-pgm-runner
# Nothing from NAPA is copied into this repository; the resulting binary is for local comparison only
# (it is GPL-3.0 as a combined work) and is never installed or shipped.
#
#   detector/tools/napa_compare/fetch_napa.sh [extra C flags for NAPA, e.g. -march=x86-64-v3]
set -euo pipefail
NAPA_REPO=https://github.com/zwatx/NAPA
NAPA_COMMIT=a9311ea76d1be809c56e2d3ad3807a34e593317d   # v0.6.2
root="$(cd "$(dirname "$0")/../../.." && pwd)"
out="$root/build/napa"
src="$out/src"
extra="${1:-}"
suffix="${2:-}"
mkdir -p "$out"
if [ ! -d "$src/.git" ]; then
  git clone --quiet "$NAPA_REPO" "$src"
fi
git -C "$src" fetch --quiet origin "$NAPA_COMMIT" 2>/dev/null || true
git -C "$src" checkout --quiet "$NAPA_COMMIT"
bdir="$out/build$suffix"
cmake -S "$src" -B "$bdir" -G Ninja -DCMAKE_BUILD_TYPE=Release ${extra:+-DCMAKE_C_FLAGS="$extra"} >/dev/null
cmake --build "$bdir" >/dev/null
lib="$(find "$bdir" -maxdepth 1 -name 'libnapa.a' | head -1)"
[ -n "$lib" ] || { echo "libnapa.a not built" >&2; exit 1; }
"${CXX:-c++}" -O2 -std=c++20 -Wall -Wextra -DORION_RUNNER_NAPA $extra \
  -I"$src/src/napa_vision/_native" "$root/detector/tools/napa_compare/runner.cpp" "$lib" -lpthread -lm \
  -o "$out/napa-pgm-runner$suffix"
echo "built $out/napa-pgm-runner$suffix (NAPA $(git -C "$src" describe --always --tags 2>/dev/null || echo "$NAPA_COMMIT"), C flags: -O3 -fno-wrapv $extra)"
