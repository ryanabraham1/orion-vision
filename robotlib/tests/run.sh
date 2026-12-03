#!/usr/bin/env bash
# Builds and runs the robot-library tests against real WPILib (downloaded to .deps/wpilib).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"; W="$ROOT/.deps/wpilib"; V=2026.2.2
if [ ! -f "$W/linux/x86-64/shared/libntcore.so" ]; then
  mkdir -p "$W" && cd "$W"
  for m in ntcore wpiutil wpimath wpinet; do for c in headers linuxx86-64; do
    f=$m-cpp-$V-$c.zip
    curl -fsSL -o "$f" "https://frcmaven.wpi.edu/artifactory/release/edu/wpi/first/$m/$m-cpp/$V/$f"
    if [ "$c" = headers ]; then d=include; else d=.; fi
    python3 -c "import zipfile,sys;zipfile.ZipFile(sys.argv[1]).extractall(sys.argv[2])" "$f" "$d"
  done; done
fi
OUT="$ROOT/build/robotlib"; mkdir -p "$OUT"
L="$W/linux/x86-64/shared"
g++ -std=c++20 -O1 -Wall -Wextra -Wno-unused-parameter -I"$ROOT/robotlib/include" -isystem "$W/include" \
  "$ROOT/robotlib/tests/test_robotlib.cpp" -o "$OUT/test_robotlib" \
  -L"$L" -lntcore -lwpinet -lwpimath -lwpiutil -Wl,-rpath,"$L" -lpthread
"$OUT/test_robotlib"
