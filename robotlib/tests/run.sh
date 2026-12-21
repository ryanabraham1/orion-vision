#!/usr/bin/env bash
# Builds and runs the robot-library tests against real WPILib (downloaded to .deps/wpilib).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
# Usage: run.sh [2026|2027]   (default: both)
if [ $# -eq 0 ]; then "$0" 2026; "$0" 2027; exit 0; fi
if [ "$1" = 2027 ]; then
  W="$ROOT/.deps/wpilib2027"; V=2027.0.0-alpha-6; REPO=release-2027/org/wpilib; MODS="wpilibc hal ntcore wpiutil wpimath wpinet datalog"
else
  W="$ROOT/.deps/wpilib"; V=2026.2.2; REPO=release/edu/wpi/first; MODS="wpilibc hal ntcore wpiutil wpimath wpinet"
fi
# wpilibc + hal: DriverStation (OrionRobotState::UpdateFromDriverStation), driven by the sim HAL.
if [ ! -f "$W/linux/x86-64/shared/libwpilibc.so" ]; then
  mkdir -p "$W" && cd "$W"
  for m in $MODS; do for c in headers linuxx86-64; do
    f=$m-cpp-$V-$c.zip
    curl -fsSL -o "$f" "https://frcmaven.wpi.edu/artifactory/$REPO/$m/$m-cpp/$V/$f"
    if [ "$c" = headers ]; then d=include; else d=.; fi
    python3 -c "import zipfile,sys;zipfile.ZipFile(sys.argv[1]).extractall(sys.argv[2])" "$f" "$d"
  done; done
fi
OUT="$ROOT/build/robotlib-$1"; mkdir -p "$OUT"
L="$W/linux/x86-64/shared"
g++ -std=c++20 -O1 -Wall -Wextra -Wno-unused-parameter -I"$ROOT/robotlib/include" -isystem "$W/include" \
  "$ROOT/robotlib/tests/test_robotlib.cpp" -o "$OUT/test_robotlib" \
  -L"$L" $(for m in ${MODS/hal/wpiHal}; do printf -- "-l%s " "$m"; done) -Wl,-rpath,"$L" -lpthread
echo "WPILib $V:"; "$OUT/test_robotlib"
