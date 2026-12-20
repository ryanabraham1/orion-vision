// specjpeg: luma-only baseline JPEG decode on two cores. Background and measurements:
// docs/PARALLEL_JPEG.md.
//
// A baseline JPEG's entropy-coded data is one long Huffman bit stream with no index, so normal
// decoders read it on one core. Here a second thread starts in the middle of the stream, in a
// guessed decoder state. Huffman streams re-synchronise by themselves after a few code words, so
// that thread is soon decoding the real blocks, without knowing which blocks they are. When the
// first thread reaches the same bit position at a block boundary the two streams are provably the
// same from there on: the first thread stops parsing, tells the second which block it had reached
// and what the DC predictor was, and both threads run the inverse DCT for the second half.
//
// Output is bit-identical to libjpeg-turbo's JCS_GRAYSCALE / JDCT_ISLOW decode. Streams with
// restart markers are split at a marker instead (no speculation needed).
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace specjpeg {

enum class Result {
  Ok,
  Corrupt,       // truncated or invalid entropy data
  Unsupported,   // progressive, arithmetic, 12-bit, multi-scan, CMYK ...: use another decoder
};

struct Options {
  int threads = 2;                  // 1 or 2
  double split = 0.36;              // where the second thread starts, as a fraction of the entropy data
  bool adaptive_split = true;       // move the split from the previous frame's timing
  int spin_us = 0;                  // how long the worker spins for the next frame before sleeping
  uint32_t min_entropy_bytes = 8192;   // smaller streams are decoded on one thread
};

struct Stats {
  int threads = 1;              // threads that produced pixels for this frame
  bool restart_split = false;   // split at a restart marker
  bool speculated = false;      // the second thread started mid-stream
  bool synced = false;          // ... and the first thread met its stream
  bool fell_back = false;       // the second thread's work was discarded
  uint32_t total_mcus = 0;
  uint32_t entropy_bytes = 0;   // after removing byte stuffing
  uint32_t split_byte = 0;
  uint32_t sync_byte = 0;
  uint32_t sync_mcu = 0;        // first MCU taken from the second thread
  uint32_t garbage_mcus = 0;    // MCUs the second thread parsed before it was in step
  uint32_t resyncs = 0;         // invalid codes the second thread recovered from before that
  double split_used = 0;
  double us_prep = 0;           // header parse, tables, byte unstuffing
  double us_first = 0;          // first thread, start to sync (or to the end)
  double us_second_parse = 0;   // second thread, wake-up to end of parsing
  double us_total = 0;
};

class Decoder {
 public:
  explicit Decoder(const Options& opt = {});
  ~Decoder();
  Decoder(const Decoder&) = delete;
  Decoder& operator=(const Decoder&) = delete;

  /// Decode the luma plane into dst (width x height, `stride` bytes per row). The frame size must
  /// match the JPEG's. Never reads outside [jpeg, jpeg + size) and never writes outside dst.
  Result decode(const uint8_t* jpeg, size_t size, uint8_t* dst, ptrdiff_t stride, int width, int height,
                std::string* err = nullptr);

  /// Frame size from the header only.
  static bool header(const uint8_t* jpeg, size_t size, int& width, int& height);

  const Stats& stats() const;
  /// False on an x86-64 CPU without AVX2: the decoder must not be used there.
  static bool available();
  /// "avx2", "neon" or "scalar": which inverse DCT this build uses.
  static const char* simd();
  /// The SIMD inverse DCT against the scalar reference on random blocks.
  static bool idct_self_test(int blocks);
  void set_split(double f);
  /// Only rows [y0, y1) are needed: blocks outside are parsed (the bit stream has no index) but
  /// not transformed, and their pixels are left untouched. Default: the whole frame.
  void set_rows(int y0, int y1);

 private:
  struct Impl;
  std::unique_ptr<Impl> p_;
};

}  // namespace specjpeg
