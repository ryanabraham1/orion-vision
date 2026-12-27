#!/usr/bin/env bash
# Builds and runs the robot-library tests against real WPILib (downloaded to .deps/wpilib).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
# Usage: run.sh [2026|2027]   (default: both)
if [ $# -eq 0 ]; then "$0" 2026; "$0" 2027; exit 0; fi
if [ "$1" = 2027 ]; then
  W="$ROOT/.deps/wpilib2027"; V=2027.1-1.0-beta; GROUP=org/wpilib; STD=c++23
  MODS="wpilibc hal ntcore telemetry tunables fields datalog wpimath wpinet wpiutil"
else
  W="$ROOT/.deps/wpilib"; V=2026.2.2; GROUP=edu/wpi/first; STD=c++20
  MODS="wpilibc hal ntcore wpiutil wpimath wpinet"
fi
# wpilibc + hal: DriverStation (OrionRobotState::UpdateFromDriverStation), driven by the sim HAL.
if [ "$(cat "$W/version" 2>/dev/null)" != "$V" ]; then
  # An older download has other headers and libraries: never mix the two.
  rm -rf "$W"; mkdir -p "$W"; cd "$W"
  get() {  # module version
    for c in headers linuxx86-64; do
      f=$1-cpp-$2-$c.zip
      curl -fsSL --retry 3 -o "$f" "https://frcmaven.wpi.edu/artifactory/release/$GROUP/$1/$1-cpp/$2/$f"
      if [ "$c" = headers ]; then d=include; else d=.; fi
      python3 -c "import zipfile,sys;zipfile.ZipFile(sys.argv[1]).extractall(sys.argv[2])" "$f" "$d"
    done
  }
  for m in $MODS; do get "$m" "$V"; done
  if [ "$1" = 2027 ]; then get mrclib 2027.1.3; fi   # needed by hal, versioned on its own
  echo "$V" > version
fi
OUT="$ROOT/build/robotlib-$1"; mkdir -p "$OUT"
L="$W/linux/x86-64/shared"
g++ -std=$STD -O1 -Wall -Wextra -Wno-unused-parameter -I"$ROOT/robotlib/include" -isystem "$W/include" \
  "$ROOT/robotlib/tests/test_robotlib.cpp" -o "$OUT/test_robotlib" \
  -L"$L" $(for m in ${MODS/hal/wpiHal}; do printf -- "-l%s " "$m"; done) -Wl,-rpath,"$L" -Wl,-rpath-link,"$L" -lpthread
echo "WPILib $V:"; "$OUT/test_robotlib"
