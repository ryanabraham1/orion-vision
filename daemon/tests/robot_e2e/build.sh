#!/usr/bin/env bash
# Builds the simulated robot program (robot_sim.cpp + robotlib) against real WPILib.
#   build.sh 2026|2027   -> build/robot-e2e-<gen>/robot_sim
# WPILib is fetched into .deps/wpilib (2026.2.2) / .deps/wpilib2027 (2027.1-1.0-beta) by
# robotlib/tests/run.sh; this script only uses what is already there.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
GEN="${1:?usage: build.sh 2026|2027}"
if [ "$GEN" = 2027 ]; then
  W="$ROOT/.deps/wpilib2027"; MODS="ntcore wpiutil wpimath wpinet datalog"; STD=c++23
else
  W="$ROOT/.deps/wpilib"; MODS="ntcore wpiutil wpimath wpinet"; STD=c++20
fi
L="$W/linux/x86-64/shared"
# libwpilibc: orionlib includes the DriverStation header, which older downloads do not have.
if [ ! -f "$L/libntcore.so" ] || [ ! -f "$L/libwpilibc.so" ]; then
  echo "WPILib $GEN not found in $W — run robotlib/tests/run.sh $GEN once to download it" >&2
  exit 77
fi
OUT="$ROOT/build/robot-e2e-$GEN"; mkdir -p "$OUT"
g++ -std=$STD -O1 -Wall -Wextra -Wno-unused-parameter -I"$ROOT/robotlib/include" -isystem "$W/include" \
  "$ROOT/daemon/tests/robot_e2e/robot_sim.cpp" -o "$OUT/robot_sim" \
  -L"$L" $(for m in $MODS; do printf -- "-l%s " "$m"; done) -Wl,-rpath,"$L" -Wl,-rpath-link,"$L" -lpthread
echo "$OUT/robot_sim"
