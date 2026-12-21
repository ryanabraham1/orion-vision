# Working in this repo

Read `docs/ARCHITECTURE.md` first — it defines ownership of each directory, the build
toolchain (`. scripts/env.sh`), and the contracts (`detector/include/orion/detector.h`,
`docs/API.md`, `docs/NT_SCHEMA.md`).

- Build dirs: `build/<component>-<variant>`. Deps: `.deps/` (never delete).
- Commit only paths you own; never `git add -A`; always push after committing.
- No cameras, no ARM hardware, no sudo on the dev machine. ARM binaries run under `qemu-aarch64`.
