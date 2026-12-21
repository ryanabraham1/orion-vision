# Two-core JPEG decode

The MJPEG decoder `oriond` uses: it decodes each frame on both of a camera's CPU cores and gives
the same pixels as libjpeg-turbo, which stays behind it for any frame it does not accept. It is
**on by default**. It has been measured on the development host and on CI's x86-64 and arm64
runners, never on an Orange Pi (see "What was not" for what that leaves open).

## Turning it off and on

Per camera: in the dashboard, Cameras, "Speed" tab, "Two-core JPEG decode"; or
`PUT /api/v1/cameras/{id}/config` with `{"jpegDecoder": "turbo"}` (libjpeg-turbo alone) or
`{"jpegDecoder": "parallel"}`. The capture thread restarts. `CameraStatus.decoder` reads
`parallel (2 threads)` or `libjpeg-turbo`, and `latencyMs.decode` shows the effect after about
9 seconds (the latency figures are medians over the last 512 frames). The Speed tab shows both.
A config saved before the setting existed gets the default.

- A camera whose CPU plan is a single core gets `parallel (1 thread)`: the same decoder without the
  second thread.
- An x86-64 CPU without AVX2 cannot run it and keeps libjpeg-turbo.
- Formats other than MJPEG are not affected.

## Why decode

`docs/FUTURE_STRATEGIES.md` puts JPEG decode at several milliseconds per frame against about
1.4 ms for detection, and the detector has little headroom left. Decode runs on one core while the
camera's second core has nothing to do. Baseline JPEG has no entry points in its bit stream, which
is why libjpeg-turbo decodes it on one thread.

## How it works

Huffman streams self-synchronise: a decoder started at an arbitrary bit soon falls into step with
the real code boundaries. That property is known (Klein and Wiseman 2003; GPU decoders such as
arXiv 2111.09219 use it). `daemon/src/decode/specjpeg.cpp` builds a two-thread CPU decoder on it
with an exact join. A short web search found no existing one; the search was not exhaustive.

1. The second thread starts about a third of the way into the entropy data, guessing that it sits
   at the start of an MCU. It decodes blocks into a sparse coefficient store, logs the bit position
   at which each of its MCUs started, and keeps DC values relative to its own zero predictor.
2. The first thread decodes from the true start, Huffman and inverse DCT together. Once past the
   other's start it looks up its own bit position in that log at every MCU boundary. A match means
   both threads read the same bits from the same decoder state, so everything the second thread
   decoded from that entry on is exactly what the first would have decoded. No heuristic is
   involved.
3. The first thread stops parsing and publishes the join: the log index, the absolute MCU number
   and the DC offset. Both threads then run the inverse DCT over the second thread's blocks, one
   from the front and one from the back, claiming chunks of 64 MCUs with a compare-and-swap.
4. If the streams never meet, or the second thread hits an invalid code or stops short, the first
   carries on alone from the state it saved. A wrong guess costs time and never pixels.

Streams with restart markers do not need the guess: they are split at a marker.

The single-thread path is also faster than libjpeg-turbo's: a combined run/size/magnitude table for
AC symbols, a one-compare path for empty blocks (flat areas, and all chroma on a mono sensor), an
inverse DCT that skips empty columns and rows, and no chroma work at all. The inverse DCT is the
exact integer one libjpeg-turbo uses (`JDCT_ISLOW`), in AVX2 and NEON versions that are checked
against a scalar reference.

### In the daemon

`make_luma_decoder("parallel")` (`daemon/src/decode/jpeg.cpp`) puts this decoder in front of
libjpeg-turbo. A frame it does not accept, because it is not baseline 8-bit Huffman JPEG or because
it is damaged, is decoded again by libjpeg-turbo, whose verdict stands. No frame libjpeg-turbo
accepts is lost, and a damaged frame costs one extra parse. (In the damaged-stream test below the
fast path also accepted no frame that libjpeg-turbo rejects.) After 30 declined
frames in a row that libjpeg-turbo decoded, the fast path is switched off for that camera until it
is reopened, with a warning in the log.

The second thread is created by the capture thread after that thread is pinned, so it inherits the
camera's CPUs and its `SCHED_FIFO` priority. It sleeps between frames.

## Results

Host only: Ryzen 9 PRO 8945HS, two pinned physical cores, 1600x1304 frames from the bench scenes
encoded as a camera would send them (no Huffman tables in the stream), gcc 15. The baseline is
libjpeg-turbo 3.1.0 **with SIMD**, configured as the daemon configures it. p50 over 40 frames,
3 passes, back to back (`jpeg_bench`):

| stream | size | libjpeg-turbo | parallel, 1 thread | parallel, 2 threads |
|---|---|---|---|---|
| typical, q90 4:2:2 | 172 KB | 1.92 ms | 1.52 ms (1.27x) | 0.89 ms (2.16x) |
| noisy, q90 4:2:2 | 191 KB | 2.12 ms | 1.71 ms (1.24x) | 1.01 ms (2.10x) |
| clutter, q90 4:2:2 | 315 KB | 2.63 ms | 2.15 ms (1.22x) | 1.20 ms (2.20x) |
| far, q90 4:2:2 | 154 KB | 1.87 ms | 1.47 ms (1.28x) | 0.85 ms (2.20x) |
| noisy, q92 4:2:0 | 192 KB | 2.07 ms | 1.73 ms (1.19x) | 1.01 ms (2.04x) |

Paced at 60 fps, where both cores idle between frames and the second thread is woken for each
frame, everything is slower on this laptop (powersave governor) and the gain is smaller:

| stream | libjpeg-turbo | parallel, 1 thread | parallel, 2 threads |
|---|---|---|---|
| typical | 2.53 ms | 2.27 ms (1.12x) | 1.63 ms (1.55x) |
| noisy | 2.77 ms | 2.53 ms (1.10x) | 1.90 ms (1.46x) |
| clutter | 3.21 ms | 2.91 ms (1.10x) | 1.86 ms (1.72x) |

In `oriond` (synthetic 1600x1304 MJPEG camera, 60 fps, 273 KB frames, medians of `latencyMs`,
each decoder measured twice):

| build | decoder | decode | detect | total |
|---|---|---|---|---|
| libjpeg-turbo with SIMD | libjpeg-turbo | 3.30 ms | 1.31 ms | 22.36 ms |
| libjpeg-turbo with SIMD | parallel | 2.08 ms | 0.80 ms | 20.67 ms |
| `.deps/host` (no SIMD) | libjpeg-turbo | 5.66 ms | 1.30 ms | 24.70 ms |
| `.deps/host` (no SIMD) | parallel | 2.09 ms | 0.90 ms | 20.87 ms |

Exposure (1.0 ms) and transfer (16.7 ms, the synthetic camera's model) are in every total and are
not software. The first two rows are the comparison that matters, because the Pi build of
libjpeg-turbo has SIMD; the host's default build does not (`nasm` is not installed). Detect also
reads lower with the parallel decoder. The likely reason is that the camera's second core is
already awake when detection starts; this was not investigated.

On real ARM hardware: GitHub's `ubuntu-24.04-arm` runner (4 vCPUs, a cloud server core, not a
Cortex-A76), native build, libjpeg-turbo with NEON, unpinned. CI runs this on every push
("JPEG decode benchmark" step); these are from the first run:

| stream | libjpeg-turbo | parallel, 1 thread | parallel, 2 threads |
|---|---|---|---|
| typical, back to back | 3.56 ms | 2.48 ms (1.44x) | 1.37 ms (2.59x) |
| typical, paced at 60 fps | 3.74 ms | 2.54 ms (1.48x) | 1.42 ms (2.64x) |
| clutter, back to back | 4.62 ms | 3.32 ms (1.39x) | 1.84 ms (2.51x) |
| clutter, paced at 60 fps | 4.76 ms | 3.36 ms (1.42x) | 1.90 ms (2.51x) |

The x86-64 runner in the same run gave 2.76 ms, 2.19 ms (1.26x) and 1.27 ms (2.18x) for the
typical stream back to back.

Other observations:

- The second thread fell into step after 1 to 2 MCUs (median; 19 at most in any run), about 20 to
  70 bytes, on every frame of the back-to-back runs. The split point adapts and settles near 0.33.
- A clang build of the same source was faster than the gcc one: 1.29 ms on one thread and 0.78 ms
  on two for the typical stream. The Pi build uses clang (zig).
- The gain is in wall time, not CPU time: two threads spend more CPU in total than one.

## What was checked

- Pixel-for-pixel equal to libjpeg-turbo on every valid frame tried, one and two threads: 4:2:2,
  4:2:0, 4:4:4, grayscale, real chroma content, streams with and without Huffman tables, restart
  intervals of 5 to 100 MCUs, sizes that are not multiples of 8 or 16, qualities 50 to 97, and the
  typical, noisy, clutter, far and dataset scenes. A subset is in `daemon/tests/test_decode.cpp`.
- 30,000 damaged streams (truncation, bit flips, random spans, deleted bytes) over 15 scene and
  encoding combinations, the decoder on its own against libjpeg-turbo: 3,465 accepted by both with
  equal pixels, 25,987 rejected by both, 534 rejected only by this decoder, none accepted only by
  this decoder.
- The 534: 504 have a block that runs past 64 coefficients and 30 an invalid Huffman code. Both are
  impossible in a valid stream; libjpeg-turbo's fast path does not check for either. In the daemon
  these frames go to libjpeg-turbo and are accepted as before.
- 14 streams were accepted by both with different pixels in one 8x8 block. In all 14 the block's
  coefficients are outside what an encoder can produce, and libjpeg-turbo's own SIMD and C inverse
  DCTs disagree with each other on the same block.
- AddressSanitizer with UBSan, and ThreadSanitizer: no reports, valid frames and damaged streams.
- aarch64 build (the NEON inverse DCT) under `qemu-aarch64`: equal pixels on every valid frame, same
  damaged-stream behaviour. This verifies correctness only; qemu timings mean nothing.
- On CI's arm64 runner (real hardware): the daemon's unit tests pass, and `jpeg_bench` gives equal
  pixels on 40/40 frames per scene with one and two threads; of 1,000 damaged streams none was
  accepted that libjpeg-turbo rejects and none decoded to different pixels.
- `daemon/tests/e2e.py` switches a live camera to the parallel decoder and back: same tags, no
  corrupt frames.

The damaged-stream test found one real bug, fixed before any of the numbers above: damage can form
a restart marker (0xFF then 0xD0..0xD7) where none belongs. It was skipped, the Huffman stream fell
back into step, and the frame was accepted with wrong pixels (3 of 6,000 streams).

Independent of this decoder, the same test shows that baseline JPEG has no integrity check: of the
3,465 damaged frames both decoders accept, 1,089 have more than 10 % of their pixels wrong.

## What was not

- No measurement on a Cortex-A76 or on an Orange Pi. The arm64 CI runner uses the same NEON code
  paths, but it is a different core in a cloud VM with different caches, wake-up costs and
  scheduling, so its ratios may not carry over.
- Frames are rendered scenes encoded by libjpeg-turbo, not MJPEG from a real camera.
- Two cameras decoding at once on a Pi, and decode overlapping a slow detection of the previous
  frame, were not measured.

Why it is the default all the same: what is unmeasured is how much time it saves on the Pi, not
whether the picture is right. The pixels are checked against libjpeg-turbo, a frame it does not
accept is decoded by libjpeg-turbo as before, and a camera whose frames it never accepts is
handed to libjpeg-turbo alone after 30 such frames, until it is reopened. With both of its threads
forced onto one core (`jpeg_bench --cpus 4`, typical scene, development host) a frame took 1.70 ms,
against 1.37 ms for its one-thread mode and 4.07 ms for the host's libjpeg-turbo, which has no
SIMD (the SIMD build took 1.92 ms in the table above, a separate run). In `oriond` on the host,
switching one 1600x1200 60 fps camera between the two decoders three times each, both held
60 fps with no dropped frames; decode was 1.5 to 2.0 ms against 5.3 to 5.5 ms (no SIMD).

## Reproducing

```
. scripts/env.sh
cmake -S . -B build/host -G Ninja -DCMAKE_BUILD_TYPE=Release -DORION_BUILD_TESTS=ON
ninja -C build/host jpeg_bench
build/host/daemon/tests/jpeg_bench --dir <directory of %05d.pgm frames> --count 40 --passes 3 --cpus 4,5
```

`jpeg_bench` options: `--subsamp gray|444|422|420`, `--quality N`, `--restart MCUS`, `--keep-dht`,
`--chroma`, `--crop WxH`, `--fuzz N`, `--fuzz-dump PREFIX`, `--paced FPS`, `--spin US`,
`--rows y0:y1`. For a baseline with SIMD on a host without `nasm`, point CMake at a SIMD build of
libjpeg-turbo with `-Dlibjpeg-turbo_DIR=<prefix>/lib/cmake/libjpeg-turbo`.

## Next steps

1. Measure on the Orange Pi with real camera frames: `latencyMs.decode` with the Speed tab's
   switch on and off, one and two cameras. If it saves less than about 1 ms there, the code is
   not worth keeping.
2. Decode only the rows the tracker asks for (`set_rows` already skips the inverse DCT outside a
   window; parsing still covers the whole stream).
