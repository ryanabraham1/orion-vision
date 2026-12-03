# Source this: `. scripts/env.sh` — puts the locally installed toolchains on PATH.
export HYPERION_OPT="${HYPERION_OPT:-$HOME/.local/opt}"
export PATH="$HYPERION_OPT/node/bin:$HYPERION_OPT/zig:$HYPERION_OPT/qemu/usr/bin:$PATH"
