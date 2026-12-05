#!/usr/bin/env bash
# Orion vs NAPA head-to-head on identical PGM frames. See README.md.
#
#   detector/tools/napa_compare/run_compare.sh [build dir (default build/orion-host)]
#
# Env: SCENE_FRAMES (100), SCENE_PASSES (5), DATASET_FRAMES (600), DATASET_PASSES (2),
#      CPUS1 (4), CPUS2 (4,5)  -- pick two physical cores (not SMT siblings) that are otherwise idle.
set -euo pipefail
root="$(cd "$(dirname "$0")/../../.." && pwd)"
bdir="${1:-$root/build/orion-host}"
out="$root/build/napa"
frames="$out/frames"
res="$out/results"
SCENE_FRAMES="${SCENE_FRAMES:-100}"
SCENE_PASSES="${SCENE_PASSES:-5}"
DATASET_FRAMES="${DATASET_FRAMES:-600}"
DATASET_PASSES="${DATASET_PASSES:-2}"
CPUS1="${CPUS1:-4}"
CPUS2="${CPUS2:-4,5}"
orion="$bdir/detector/tools/orion-pgm-runner"
napa="$out/napa-pgm-runner"
napa_v3="$out/napa-pgm-runner-v3"
[ -x "$orion" ] || { echo "build orion-pgm-runner first: ninja -C $bdir orion-pgm-runner orion-bench orion-dataset" >&2; exit 1; }
[ -x "$napa" ] || "$root/detector/tools/napa_compare/fetch_napa.sh"
[ -x "$napa_v3" ] || "$root/detector/tools/napa_compare/fetch_napa.sh" "-march=x86-64-v3" "-v3" || true
mkdir -p "$frames" "$res"

# Frames: bench scenes at the ThriftyCam / Orange Pi camera resolution, plus the accuracy set.
for s in typical clutter far noisy; do
  if [ ! -f "$frames/$s/$(printf %05d $((SCENE_FRAMES - 1))).pgm" ]; then
    mkdir -p "$frames/$s"
    "$bdir/detector/tools/orion-bench" --scene "$s" --width 1600 --height 1304 --distinct "$SCENE_FRAMES" --seed 42 \
      --export "$frames/$s" >/dev/null
  fi
done
if [ ! -f "$frames/dataset/$(printf %05d $((DATASET_FRAMES - 1))).pgm" ]; then
  "$bdir/detector/tools/orion-dataset" --out "$frames/dataset" --frames "$DATASET_FRAMES" --seed 1 >/dev/null
fi

# Configs: name|runner|args. Orion's daemon defaults: threads 2, max_hamming 1, min margin 30.
#  main   = origin/main defaults (decimate 1.0, min_white_black_diff 5)
#  branch = fix/opi5-perf-ssh-recording as pushed (decimate 1.5, min_white_black_diff 25)
#  d1w25  = decimate 1.0 + min_white_black_diff 25
configs=(
  "orion-main|$orion|--set decimate=1,min_wb_diff=5"
  "orion-branch|$orion|--set decimate=1.5,min_wb_diff=25"
  "orion-d1w25|$orion|--set decimate=1,min_wb_diff=25"
  "napa-default|$napa|"
)
[ -x "$napa_v3" ] && configs+=("napa-default-v3|$napa_v3|")

run_set() {   # set_name count passes
  local set="$1" count="$2" passes="$3" runs=()
  for th in 1 2; do
    local cpus="$CPUS1"; [ "$th" = 2 ] && cpus="$CPUS2"
    for c in "${configs[@]}"; do
      IFS='|' read -r name bin args <<<"$c"
      local tag="$name-${th}t"
      # shellcheck disable=SC2086
      "$bin" --dir "$frames/$set" --count "$count" --threads "$th" --cpus "$cpus" --warmup 1 --passes "$passes" \
        $args --dets "$res/$set.$tag.dets" --times "$res/$set.$tag.times" | sed "s/^/[$set $tag] /"
      runs+=(--run "$tag:$res/$set.$tag.dets:$res/$set.$tag.times")
    done
  done
  echo
  echo "=== $set ($count frames, $(head -1 "$frames/$set/00000.txt" | awk '{print $3"x"$4}'))"
  python3 "$root/detector/tools/napa_compare/score.py" --frames "$frames/$set" --count "$count" "${runs[@]}" \
    --common-with napa-default-1t --json "$res/$set.json"
  echo
}

echo "CPU: $(lscpu | sed -n 's/^Model name: *//p'); cpus 1T=$CPUS1 2T=$CPUS2; governor $(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null || echo ?)"
for s in typical clutter far noisy; do run_set "$s" "$SCENE_FRAMES" "$SCENE_PASSES"; done
run_set dataset "$DATASET_FRAMES" "$DATASET_PASSES"
