# Source this: `. scripts/env.sh` — puts the locally installed toolchains on PATH.
export ORION_OPT="${ORION_OPT:-$HOME/.local/opt}"
export PATH="$ORION_OPT/node/bin:$ORION_OPT/zig:$ORION_OPT/qemu/usr/bin:$PATH"
