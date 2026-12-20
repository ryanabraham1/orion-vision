// See specjpeg.h and docs/PARALLEL_JPEG.md. One translation unit, no dependencies beyond the C++ library.
#include "specjpeg.h"

#if defined(__x86_64__)
#include <immintrin.h>
#elif defined(__aarch64__)
#include <arm_neon.h>
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <thread>
#include <vector>

namespace specjpeg {
namespace {

// ---------------------------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------------------------

inline void cpu_relax() {
#if defined(__x86_64__) || defined(__i386__)
  __builtin_ia32_pause();
#elif defined(__aarch64__)
  __asm__ __volatile__("yield");
#endif
}

inline double now_us() {
  using namespace std::chrono;
  return duration<double, std::micro>(steady_clock::now().time_since_epoch()).count();
}

constexpr int FB = 10;            // look-ahead bits of the fast Huffman tables
constexpr size_t PAD = 4096;      // zero bytes after the entropy data (one MCU can never read past it)
constexpr uint32_t CH = 64;       // MCUs per IDCT work unit in the shared second part

// Zigzag index -> natural (row-major) index; 16 extra entries so a run that overshoots the block
// (corrupt data) stays inside the block.
constexpr uint8_t kZigzag[64 + 16] = {
    0,  1,  8,  16, 9,  2,  3,  10, 17, 24, 32, 25, 18, 11, 4,  5,  12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,
    6,  7,  14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31,
    39, 46, 53, 60, 61, 54, 47, 55, 62, 63, 63, 63, 63, 63, 63, 63, 63, 63, 63, 63, 63, 63, 63, 63, 63, 63};

// Standard Huffman tables (ITU-T T.81 Annex K.3). Motion-JPEG frames from UVC cameras usually
// carry no DHT segment and mean these.
constexpr uint8_t kStdDcLumBits[16] = {0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0};
constexpr uint8_t kStdDcChrBits[16] = {0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0};
constexpr uint8_t kStdDcVals[12] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
constexpr uint8_t kStdAcLumBits[16] = {0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d};
constexpr uint8_t kStdAcLumVals[162] = {
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07, 0x22, 0x71,
    0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0, 0x24, 0x33, 0x62, 0x72,
    0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x34, 0x35, 0x36, 0x37,
    0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59,
    0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83,
    0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3,
    0xa4, 0xa5, 0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
    0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa};
constexpr uint8_t kStdAcChrBits[16] = {0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77};
constexpr uint8_t kStdAcChrVals[162] = {
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71, 0x13, 0x22,
    0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0, 0x15, 0x62, 0x72, 0xd1,
    0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x35, 0x36,
    0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58,
    0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a,
    0x82, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a,
    0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba,
    0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
    0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa};

// ---------------------------------------------------------------------------------------------
// Bit reader over the unstuffed entropy data (MSB first, 64-bit window)
// ---------------------------------------------------------------------------------------------

struct BitReader {
  const uint8_t* base = nullptr;
  const uint8_t* p = nullptr;   // next byte to load
  uint64_t acc = 0;             // window, valid bits at the top
  int cnt = 0;                  // number of valid bits accounted for

  void init(const uint8_t* b, size_t byte_off) {
    base = b;
    p = b + byte_off;
    acc = 0;
    cnt = 0;
  }
  void seek_bits(uint64_t bit) {
    init(base, size_t(bit >> 3));
    refill();
    skip(int(bit & 7));
  }
  // After this at least 56 bits are valid. Bytes loaded past `cnt` are loaded again next time.
  [[gnu::always_inline]] void refill() {
    uint64_t v;
    std::memcpy(&v, p, 8);
    v = __builtin_bswap64(v);
    acc |= v >> cnt;
    p += (63 - cnt) >> 3;
    cnt |= 56;
  }
  [[gnu::always_inline]] uint32_t peek(int n) const { return uint32_t(acc >> (64 - n)); }   // 1 <= n <= 32
  [[gnu::always_inline]] void skip(int n) {
    acc <<= n;
    cnt -= n;
  }
  uint64_t pos() const { return uint64_t(p - base) * 8 - uint64_t(cnt); }
};

// ---------------------------------------------------------------------------------------------
// Huffman tables
// ---------------------------------------------------------------------------------------------

struct Huff {
  uint32_t code0 = 0;       // the code of symbol 0 and its length (0: symbol 0 has no code)
  int len0 = 0;
  uint16_t fast[1 << FB];   // (length << 8) | symbol for codes of <= FB bits, else 0
  int32_t maxcode[18];      // largest code of each length, -1 if none
  int32_t valoff[18];       // index of that length's first symbol minus its first code
  uint8_t vals[256];
  bool present = false;
};

// For AC symbols: the code and, when they fit in FB bits together, its magnitude bits.
//   bits 0-7  bits to consume (0: code longer than FB bits)
//   bits 8-11 zero run
//   bits 12-15 magnitude bits still to read
//   bits 16-31 the coefficient, when it was decoded from the look-ahead (never 0 then)
struct AcTab {
  uint32_t e[1 << FB];
};

inline int extend(uint32_t bits, int s) { return bits < (1u << (s - 1)) ? int(bits) - (1 << s) + 1 : int(bits); }

bool build_huff(Huff& h, const uint8_t counts[16], const uint8_t* syms, int nsyms) {
  int total = 0;
  for (int i = 0; i < 16; ++i) total += counts[i];
  if (total > 256 || total > nsyms) return false;
  std::memset(h.fast, 0, sizeof h.fast);
  std::memcpy(h.vals, syms, size_t(total));
  h.code0 = 0;
  h.len0 = 0;
  uint32_t code = 0;
  int k = 0;
  for (int l = 1; l <= 16; ++l) {
    int n = counts[l - 1];
    h.valoff[l] = k - int(code);
    if (n) {
      if (code + uint32_t(n) > (1u << l)) return false;
      for (int i = 0; i < n; ++i, ++k, ++code) {
        if (syms[k] == 0) {
          h.code0 = code;
          h.len0 = l;
        }
        if (l <= FB) {
          uint32_t first = code << (FB - l);
          for (uint32_t j = 0; j < (1u << (FB - l)); ++j) h.fast[first + j] = uint16_t((l << 8) | syms[k]);
        }
      }
      h.maxcode[l] = int32_t(code) - 1;
    } else {
      h.maxcode[l] = -1;
    }
    code <<= 1;
  }
  h.present = true;
  return true;
}

void build_ac(const Huff& h, AcTab& t) {
  for (uint32_t x = 0; x < (1u << FB); ++x) {
    uint32_t f = h.fast[x];
    if (!f) {
      t.e[x] = 0;
      continue;
    }
    uint32_t l = f >> 8, sym = f & 255, r = sym >> 4, s = sym & 15;
    if (s && l + s <= FB) {
      uint32_t bits = (x >> (FB - l - s)) & ((1u << s) - 1);
      int v = extend(bits, int(s));
      t.e[x] = (uint32_t(uint16_t(int16_t(v))) << 16) | (r << 8) | (l + s);
    } else {
      t.e[x] = (s << 12) | (r << 8) | l;
    }
  }
}

// Codes longer than FB bits.
[[gnu::noinline]] bool slow_symbol(const Huff& h, const BitReader& br, int& sym, int& len) {
  uint32_t c16 = br.peek(16);
  for (int l = FB + 1; l <= 16; ++l) {
    int32_t c = int32_t(c16 >> (16 - l));
    if (c <= h.maxcode[l]) {
      sym = h.vals[(h.valoff[l] + c) & 255];
      len = l;
      return true;
    }
  }
  return false;
}

// The bits of a block that changes nothing: DC difference 0, then end of block. Flat areas, and
// the chroma of a monochrome sensor, are runs of these.
struct Empty {
  uint32_t pat = 0;
  int len = 0;   // 0: not usable
};
Empty make_empty(const Huff& dc, const Huff& ac) {
  Empty e;
  if (dc.len0 && ac.len0) {
    e.len = dc.len0 + ac.len0;
    e.pat = (dc.code0 << ac.len0) | ac.code0;
  }
  return e;
}

// One 8x8 block. Sink::put(k, v) receives coefficient v at zigzag index k (1 <= k < 80).
// Returns false for an invalid code or a block that overruns 64 coefficients.
template <class Sink>
[[gnu::always_inline]] inline bool decode_block(BitReader& br, const Huff& dc, const Huff& ach, const AcTab& ac,
                                                Empty empty, int32_t& diff_out, Sink& sink) {
  br.refill();
  if (empty.len && br.peek(empty.len) == empty.pat) {
    br.skip(empty.len);
    diff_out = 0;
    return true;
  }
  int l, s;
  uint32_t f = dc.fast[br.peek(FB)];
  if (f) [[likely]] {
    l = int(f >> 8);
    s = int(f & 255);
  } else if (!slow_symbol(dc, br, s, l)) {
    return false;
  }
  br.skip(l);
  if (s > 11) return false;
  int32_t diff = 0;
  if (s) {
    uint32_t b = br.peek(s);
    br.skip(s);
    diff = extend(b, s);
  }
  diff_out = diff;
  int k = 1;
  do {
    br.refill();
    uint32_t e = ac.e[br.peek(FB)];
    uint32_t len = e & 255;
    int r, sz;
    if (len) [[likely]] {
      br.skip(int(len));
      r = int((e >> 8) & 15);
      int v = int16_t(e >> 16);
      if (v) {
        k += r;
        sink.put(k, v);
        ++k;
        continue;
      }
      sz = int((e >> 12) & 15);
    } else {
      int sym;
      if (!slow_symbol(ach, br, sym, l)) return false;
      br.skip(l);
      r = sym >> 4;
      sz = sym & 15;
    }
    if (sz) {
      k += r;
      uint32_t b = br.peek(sz);
      br.skip(sz);
      sink.put(k, extend(b, sz));
      ++k;
    } else {
      if (r != 15) break;   // end of block
      k += 16;
    }
  } while (k < 64);
  return k <= 64;
}

// ---------------------------------------------------------------------------------------------
// Inverse DCT: the integer "islow" algorithm of the IJG library (jidctint.c): same constants, same
// pass order (columns, then rows) and the same rounding, so pixels are bit-identical to libjpeg /
// libjpeg-turbo with JDCT_ISLOW.
//
// Each output of a pass is written as a sum of input * constant terms (the IJG code shares
// sub-expressions; expanding them changes nothing in integer arithmetic). With 16-bit inputs no
// intermediate exceeds 32 bits, so the scalar, AVX2 and NEON versions agree for every input,
// including garbage. Defined behaviour for out-of-range data: the column pass keeps the low 16
// bits of each result, the final pixel is clamped to 0..255.
// ---------------------------------------------------------------------------------------------

// even part
constexpr int16_t kE2a = 10703, kE6a = 4433;    // tmp3 = in2 * (0.541 + 0.765) + in6 * 0.541
constexpr int16_t kE2b = 4433, kE6b = -10704;   // tmp2 = in2 * 0.541 + in6 * (0.541 - 1.848)
// odd part: o0 pairs with tmp13 (outputs 3, 4), o1 with tmp12 (2, 5), o2 with tmp11 (1, 6), o3 with tmp10 (0, 7)
constexpr int16_t kO0[4] = {-11363, 9633, -6436, 2260};    // coefficients of in7, in5, in3, in1
constexpr int16_t kO1[4] = {9633, 2261, -11362, 6437};
constexpr int16_t kO2[4] = {-6436, -11362, -2259, 9633};
constexpr int16_t kO3[4] = {2260, 6437, 9633, 11363};

// Reference implementation (natural coefficient order); also the fallback without SIMD.
inline void idct_pass_scalar(const int16_t in[8], int32_t out[8], int32_t rnd, int shift) {
  int32_t tmp3 = in[2] * kE2a + in[6] * kE6a, tmp2 = in[2] * kE2b + in[6] * kE6b;
  int32_t tmp0 = (in[0] + in[4]) * 8192 + rnd, tmp1 = (in[0] - in[4]) * 8192 + rnd;
  int32_t tmp10 = tmp0 + tmp3, tmp13 = tmp0 - tmp3, tmp11 = tmp1 + tmp2, tmp12 = tmp1 - tmp2;
  auto odd = [&](const int16_t k[4]) { return in[7] * k[0] + in[5] * k[1] + in[3] * k[2] + in[1] * k[3]; };
  int32_t o0 = odd(kO0), o1 = odd(kO1), o2 = odd(kO2), o3 = odd(kO3);
  out[0] = (tmp10 + o3) >> shift;
  out[7] = (tmp10 - o3) >> shift;
  out[1] = (tmp11 + o2) >> shift;
  out[6] = (tmp11 - o2) >> shift;
  out[2] = (tmp12 + o1) >> shift;
  out[5] = (tmp12 - o1) >> shift;
  out[3] = (tmp13 + o0) >> shift;
  out[4] = (tmp13 - o0) >> shift;
}

void idct_islow_scalar(const int16_t* blk, uint8_t* dst, ptrdiff_t stride) {
  int16_t ws[64], in[8];
  int32_t out[8];
  for (int c = 0; c < 8; ++c) {
    for (int r = 0; r < 8; ++r) in[r] = blk[r * 8 + c];
    idct_pass_scalar(in, out, 1 << 10, 11);
    for (int r = 0; r < 8; ++r) ws[r * 8 + c] = int16_t(uint16_t(out[r]));
  }
  for (int r = 0; r < 8; ++r) {
    idct_pass_scalar(ws + r * 8, out, (1 << 17) + (128 << 18), 18);   // rounding and the +128 level shift
    for (int c = 0; c < 8; ++c) dst[r * stride + c] = uint8_t(out[c] < 0 ? 0 : out[c] > 255 ? 255 : out[c]);
  }
}

#if defined(__x86_64__)
#define SPECJPEG_SIMD "avx2"
// The AVX2 code and the loops it is inlined into are compiled with function target attributes,
// not a file-wide -mavx2, so nothing else in this file (in particular no template instantiation
// shared with the rest of the program) needs AVX2. A CPU without it must not call the decoder:
// see Decoder::available().
#define SPECJPEG_AVX2 gnu::target("avx2")
#define SPECJPEG_HOT [[gnu::target("avx2")]]

// Coefficient storage for this version: four 16-word groups, group g = rows g and g + 4 with
// their words interleaved per column, so each group loads as the (in_g, in_g+4) pairs that
// pmaddwd wants and the column pass needs no shuffles at all.
constexpr int storage_index(int n) { return ((n >> 3) & 3) * 16 + 2 * (n & 7) + (n >> 5); }

[[SPECJPEG_AVX2, gnu::always_inline]] inline __m256i kpair(int16_t a, int16_t b) {
  return _mm256_set1_epi32(int32_t((uint32_t(uint16_t(b)) << 16) | uint16_t(a)));
}
// p04..p37: per lane the words (in0, in4), (in1, in5), (in2, in6), (in3, in7). Results in x[0..7].
[[SPECJPEG_AVX2, gnu::always_inline]] inline __m256i odd_sum(__m256i p15, __m256i p37, const int16_t k[4]) {
  return _mm256_add_epi32(_mm256_madd_epi16(p15, kpair(k[3], k[1])), _mm256_madd_epi16(p37, kpair(k[2], k[0])));
}
template <int SHIFT>
[[SPECJPEG_AVX2, gnu::always_inline]] inline void idct_pass_simd(__m256i p04, __m256i p15, __m256i p26, __m256i p37, int32_t round,
                                                  __m256i x[8]) {
  const __m256i rnd = _mm256_set1_epi32(round);
  const __m256i tmp3 = _mm256_madd_epi16(p26, kpair(kE2a, kE6a)), tmp2 = _mm256_madd_epi16(p26, kpair(kE2b, kE6b));
  const __m256i tmp0 = _mm256_add_epi32(_mm256_madd_epi16(p04, kpair(8192, 8192)), rnd);
  const __m256i tmp1 = _mm256_add_epi32(_mm256_madd_epi16(p04, kpair(8192, -8192)), rnd);
  const __m256i tmp10 = _mm256_add_epi32(tmp0, tmp3), tmp13 = _mm256_sub_epi32(tmp0, tmp3);
  const __m256i tmp11 = _mm256_add_epi32(tmp1, tmp2), tmp12 = _mm256_sub_epi32(tmp1, tmp2);
  const __m256i o0 = odd_sum(p15, p37, kO0), o1 = odd_sum(p15, p37, kO1), o2 = odd_sum(p15, p37, kO2),
                o3 = odd_sum(p15, p37, kO3);
  x[0] = _mm256_srai_epi32(_mm256_add_epi32(tmp10, o3), SHIFT);
  x[7] = _mm256_srai_epi32(_mm256_sub_epi32(tmp10, o3), SHIFT);
  x[1] = _mm256_srai_epi32(_mm256_add_epi32(tmp11, o2), SHIFT);
  x[6] = _mm256_srai_epi32(_mm256_sub_epi32(tmp11, o2), SHIFT);
  x[2] = _mm256_srai_epi32(_mm256_add_epi32(tmp12, o1), SHIFT);
  x[5] = _mm256_srai_epi32(_mm256_sub_epi32(tmp12, o1), SHIFT);
  x[3] = _mm256_srai_epi32(_mm256_add_epi32(tmp13, o0), SHIFT);
  x[4] = _mm256_srai_epi32(_mm256_sub_epi32(tmp13, o0), SHIFT);
}
// blk: dequantised coefficients in storage order. Writes 8x8 pixels.
[[SPECJPEG_AVX2, gnu::always_inline]] inline void idct_islow(const int16_t* blk, uint8_t* dst, ptrdiff_t stride, int /*orn*/) {
  const __m256i* b = reinterpret_cast<const __m256i*>(blk);
  __m256i x[8];
  // Columns: lane = column, x[r] = workspace row r.
  idct_pass_simd<11>(_mm256_loadu_si256(b), _mm256_loadu_si256(b + 1), _mm256_loadu_si256(b + 2), _mm256_loadu_si256(b + 3),
                     1 << 10, x);
  // Rows want, per lane = row, the word pairs (ws[r][c], ws[r][c + 4]): first pair up the two
  // halves of each row (rows r and r + 4 share a register), then transpose 4x4 double words.
  __m256i y[4];
  for (int r = 0; r < 4; ++r) {
    __m256i lo = _mm256_permute2x128_si256(x[r], x[r + 4], 0x20);   // columns 0-3 of rows r | r + 4
    __m256i hi = _mm256_permute2x128_si256(x[r], x[r + 4], 0x31);   // columns 4-7
    y[r] = _mm256_blend_epi16(lo, _mm256_slli_epi32(hi, 16), 0xAA);
  }
  const __m256i ta = _mm256_unpacklo_epi32(y[0], y[1]), tb = _mm256_unpackhi_epi32(y[0], y[1]);
  const __m256i tc = _mm256_unpacklo_epi32(y[2], y[3]), td = _mm256_unpackhi_epi32(y[2], y[3]);
  // x[k] = pixel column k, lanes = rows 0..7; the rounding constant carries the +128 level shift.
  idct_pass_simd<18>(_mm256_unpacklo_epi64(ta, tc), _mm256_unpackhi_epi64(ta, tc), _mm256_unpacklo_epi64(tb, td),
                     _mm256_unpackhi_epi64(tb, td), (1 << 17) + (128 << 18), x);
  const __m256i e = _mm256_packus_epi16(_mm256_packs_epi32(x[0], x[1]), _mm256_packs_epi32(x[2], x[3]));
  const __m256i f = _mm256_packus_epi16(_mm256_packs_epi32(x[4], x[5]), _mm256_packs_epi32(x[6], x[7]));
  // Per 128-bit half: byte k * 4 + i is column k of row i (or i + 4). Regroup by row.
  const __m256i sh = _mm256_setr_epi8(0, 4, 8, 12, 1, 5, 9, 13, 2, 6, 10, 14, 3, 7, 11, 15, 0, 4, 8, 12, 1, 5, 9, 13, 2, 6,
                                      10, 14, 3, 7, 11, 15);
  const __m256i es = _mm256_shuffle_epi8(e, sh), fs = _mm256_shuffle_epi8(f, sh);
  const __m256i l = _mm256_unpacklo_epi32(es, fs), h = _mm256_unpackhi_epi32(es, fs);   // rows 0,1 | 4,5 and 2,3 | 6,7
  const __m128i l0 = _mm256_castsi256_si128(l), l1 = _mm256_extracti128_si256(l, 1);
  const __m128i h0 = _mm256_castsi256_si128(h), h1 = _mm256_extracti128_si256(h, 1);
  _mm_storel_epi64(reinterpret_cast<__m128i*>(dst), l0);
  _mm_storeh_pi(reinterpret_cast<__m64*>(dst + stride), _mm_castsi128_ps(l0));
  _mm_storel_epi64(reinterpret_cast<__m128i*>(dst + 2 * stride), h0);
  _mm_storeh_pi(reinterpret_cast<__m64*>(dst + 3 * stride), _mm_castsi128_ps(h0));
  _mm_storel_epi64(reinterpret_cast<__m128i*>(dst + 4 * stride), l1);
  _mm_storeh_pi(reinterpret_cast<__m64*>(dst + 5 * stride), _mm_castsi128_ps(l1));
  _mm_storel_epi64(reinterpret_cast<__m128i*>(dst + 6 * stride), h1);
  _mm_storeh_pi(reinterpret_cast<__m64*>(dst + 7 * stride), _mm_castsi128_ps(h1));
}

#elif defined(__aarch64__)
#define SPECJPEG_SIMD "neon"
#define SPECJPEG_HOT

constexpr int storage_index(int n) { return n; }   // natural order: one register per row

// Pixel columns c[0..7] (16 bits per row, already with the level shift and before the final
// rounding shift by 2) -> 8 rows of bytes.
[[gnu::always_inline]] inline void store_columns(const int16x8_t c[8], uint8_t* dst, ptrdiff_t stride) {
  const uint8x16_t p = vqrshrun_high_n_s16(vqrshrun_n_s16(c[0], 2), c[4], 2);   // column 0 | column 4
  const uint8x16_t q = vqrshrun_high_n_s16(vqrshrun_n_s16(c[1], 2), c[5], 2);
  const uint8x16_t r = vqrshrun_high_n_s16(vqrshrun_n_s16(c[2], 2), c[6], 2);
  const uint8x16_t s = vqrshrun_high_n_s16(vqrshrun_n_s16(c[3], 2), c[7], 2);
  const uint16x8_t t0 = vreinterpretq_u16_u8(vtrn1q_u8(p, q)), t1 = vreinterpretq_u16_u8(vtrn2q_u8(p, q));
  const uint16x8_t t2 = vreinterpretq_u16_u8(vtrn1q_u8(r, s)), t3 = vreinterpretq_u16_u8(vtrn2q_u8(r, s));
  const uint32x4_t u0 = vreinterpretq_u32_u16(vtrn1q_u16(t0, t2)), u2 = vreinterpretq_u32_u16(vtrn2q_u16(t0, t2));
  const uint32x4_t u1 = vreinterpretq_u32_u16(vtrn1q_u16(t1, t3)), u3 = vreinterpretq_u32_u16(vtrn2q_u16(t1, t3));
  // u_i: double words (row i cols 0-3, row i+4 cols 0-3, row i cols 4-7, row i+4 cols 4-7)
  auto row = [](uint32x4_t v) { return vreinterpret_u8_u32(vget_low_u32(v)); };
  vst1_u8(dst, row(vuzp1q_u32(u0, u0)));
  vst1_u8(dst + stride, row(vuzp1q_u32(u1, u1)));
  vst1_u8(dst + 2 * stride, row(vuzp1q_u32(u2, u2)));
  vst1_u8(dst + 3 * stride, row(vuzp1q_u32(u3, u3)));
  vst1_u8(dst + 4 * stride, row(vuzp2q_u32(u0, u0)));
  vst1_u8(dst + 5 * stride, row(vuzp2q_u32(u1, u1)));
  vst1_u8(dst + 6 * stride, row(vuzp2q_u32(u2, u2)));
  vst1_u8(dst + 7 * stride, row(vuzp2q_u32(u3, u3)));
}

struct W32 {   // 8 lanes of int32
  int32x4_t lo, hi;
};
[[gnu::always_inline]] inline W32 add(W32 a, W32 b) { return {vaddq_s32(a.lo, b.lo), vaddq_s32(a.hi, b.hi)}; }
[[gnu::always_inline]] inline W32 sub(W32 a, W32 b) { return {vsubq_s32(a.lo, b.lo), vsubq_s32(a.hi, b.hi)}; }
[[gnu::always_inline]] inline W32 mul1(int16x8_t a, int16_t ka) {
  return {vmull_n_s16(vget_low_s16(a), ka), vmull_high_n_s16(a, ka)};
}
[[gnu::always_inline]] inline W32 lin2(int16x8_t a, int16_t ka, int16x8_t b, int16_t kb) {
  return {vmlal_n_s16(vmull_n_s16(vget_low_s16(a), ka), vget_low_s16(b), kb),
          vmlal_high_n_s16(vmull_high_n_s16(a, ka), b, kb)};
}
[[gnu::always_inline]] inline W32 acc2(W32 x, int16x8_t a, int16_t ka, int16x8_t b, int16_t kb) {
  return {vmlal_n_s16(vmlal_n_s16(x.lo, vget_low_s16(a), ka), vget_low_s16(b), kb),
          vmlal_high_n_s16(vmlal_high_n_s16(x.hi, a, ka), b, kb)};
}
// (a + b) >> 16 and (a - b) >> 16, 8 lanes, in one instruction per half.
[[gnu::always_inline]] inline int16x8_t addhi(W32 a, W32 b) { return vaddhn_high_s32(vaddhn_s32(a.lo, b.lo), a.hi, b.hi); }
[[gnu::always_inline]] inline int16x8_t subhi(W32 a, W32 b) { return vsubhn_high_s32(vsubhn_s32(a.lo, b.lo), a.hi, b.hi); }

// Row pass on 8 lanes, outputs as 16-bit pixel columns before the last shift by 2: the constant
// added to the even part is the +128 level shift (the rounding is in the final narrowing shift).
[[gnu::always_inline]] inline void row_pass_full(const int16x8_t in[8], int16x8_t c[8]) {
  const int32x4_t bias = vdupq_n_s32(128 << 18);
  const W32 tmp3 = lin2(in[2], kE2a, in[6], kE6a), tmp2 = lin2(in[2], kE2b, in[6], kE6b);
  const W32 tmp0 = {vaddq_s32(vshlq_n_s32(vaddl_s16(vget_low_s16(in[0]), vget_low_s16(in[4])), 13), bias),
                    vaddq_s32(vshlq_n_s32(vaddl_high_s16(in[0], in[4]), 13), bias)};
  const W32 tmp1 = {vaddq_s32(vshlq_n_s32(vsubl_s16(vget_low_s16(in[0]), vget_low_s16(in[4])), 13), bias),
                    vaddq_s32(vshlq_n_s32(vsubl_high_s16(in[0], in[4]), 13), bias)};
  const W32 tmp10 = add(tmp0, tmp3), tmp13 = sub(tmp0, tmp3), tmp11 = add(tmp1, tmp2), tmp12 = sub(tmp1, tmp2);
  auto odd = [&](const int16_t k[4]) { return acc2(lin2(in[7], k[0], in[5], k[1]), in[3], k[2], in[1], k[3]); };
  const W32 o0 = odd(kO0), o1 = odd(kO1), o2 = odd(kO2), o3 = odd(kO3);
  c[0] = addhi(tmp10, o3);
  c[7] = subhi(tmp10, o3);
  c[1] = addhi(tmp11, o2);
  c[6] = subhi(tmp11, o2);
  c[2] = addhi(tmp12, o1);
  c[5] = subhi(tmp12, o1);
  c[3] = addhi(tmp13, o0);
  c[4] = subhi(tmp13, o0);
}
// The same with in[4..7] = 0 (workspace columns 4-7 are zero when the coefficient columns are).
[[gnu::always_inline]] inline void row_pass_narrow(const int16x8_t in[4], int16x8_t c[8]) {
  const int32x4_t bias = vdupq_n_s32(128 << 18);
  const W32 tmp3 = mul1(in[2], kE2a), tmp2 = mul1(in[2], kE2b);
  const W32 tmp0 = {vaddq_s32(vshll_n_s16(vget_low_s16(in[0]), 13), bias), vaddq_s32(vshll_high_n_s16(in[0], 13), bias)};
  const W32 tmp10 = add(tmp0, tmp3), tmp13 = sub(tmp0, tmp3), tmp11 = add(tmp0, tmp2), tmp12 = sub(tmp0, tmp2);
  auto odd = [&](const int16_t k[4]) { return lin2(in[3], k[2], in[1], k[3]); };
  const W32 o0 = odd(kO0), o1 = odd(kO1), o2 = odd(kO2), o3 = odd(kO3);
  c[0] = addhi(tmp10, o3);
  c[7] = subhi(tmp10, o3);
  c[1] = addhi(tmp11, o2);
  c[6] = subhi(tmp11, o2);
  c[2] = addhi(tmp12, o1);
  c[5] = subhi(tmp12, o1);
  c[3] = addhi(tmp13, o0);
  c[4] = subhi(tmp13, o0);
}

// Column pass, 8 lanes (columns): r[i] = coefficient row i in, workspace row i out.
[[gnu::always_inline]] inline void col_pass_full(int16x8_t r[8]) {
  const W32 tmp3 = lin2(r[2], kE2a, r[6], kE6a), tmp2 = lin2(r[2], kE2b, r[6], kE6b);
  const W32 tmp0 = {vshlq_n_s32(vaddl_s16(vget_low_s16(r[0]), vget_low_s16(r[4])), 13),
                    vshlq_n_s32(vaddl_high_s16(r[0], r[4]), 13)};
  const W32 tmp1 = {vshlq_n_s32(vsubl_s16(vget_low_s16(r[0]), vget_low_s16(r[4])), 13),
                    vshlq_n_s32(vsubl_high_s16(r[0], r[4]), 13)};
  const W32 tmp10 = add(tmp0, tmp3), tmp13 = sub(tmp0, tmp3), tmp11 = add(tmp1, tmp2), tmp12 = sub(tmp1, tmp2);
  auto odd = [&](const int16_t k[4]) { return acc2(lin2(r[7], k[0], r[5], k[1]), r[3], k[2], r[1], k[3]); };
  const W32 o0 = odd(kO0), o1 = odd(kO1), o2 = odd(kO2), o3 = odd(kO3);
  auto nar = [](W32 x) { return vrshrn_high_n_s32(vrshrn_n_s32(x.lo, 11), x.hi, 11); };
  r[0] = nar(add(tmp10, o3));
  r[7] = nar(sub(tmp10, o3));
  r[1] = nar(add(tmp11, o2));
  r[6] = nar(sub(tmp11, o2));
  r[2] = nar(add(tmp12, o1));
  r[5] = nar(sub(tmp12, o1));
  r[3] = nar(add(tmp13, o0));
  r[4] = nar(sub(tmp13, o0));
}
[[gnu::always_inline]] inline void transpose8(int16x8_t r[8]) {
  int16x8_t a0 = vtrn1q_s16(r[0], r[1]), a1 = vtrn2q_s16(r[0], r[1]), a2 = vtrn1q_s16(r[2], r[3]), a3 = vtrn2q_s16(r[2], r[3]);
  int16x8_t a4 = vtrn1q_s16(r[4], r[5]), a5 = vtrn2q_s16(r[4], r[5]), a6 = vtrn1q_s16(r[6], r[7]), a7 = vtrn2q_s16(r[6], r[7]);
  auto t1 = [](int16x8_t x, int16x8_t y) { return vtrn1q_s32(vreinterpretq_s32_s16(x), vreinterpretq_s32_s16(y)); };
  auto t2 = [](int16x8_t x, int16x8_t y) { return vtrn2q_s32(vreinterpretq_s32_s16(x), vreinterpretq_s32_s16(y)); };
  int32x4_t b0 = t1(a0, a2), b2 = t2(a0, a2), b1 = t1(a1, a3), b3 = t2(a1, a3);
  int32x4_t b4 = t1(a4, a6), b6 = t2(a4, a6), b5 = t1(a5, a7), b7 = t2(a5, a7);
  auto q1 = [](int32x4_t x, int32x4_t y) {
    return vreinterpretq_s16_s64(vtrn1q_s64(vreinterpretq_s64_s32(x), vreinterpretq_s64_s32(y)));
  };
  auto q2 = [](int32x4_t x, int32x4_t y) {
    return vreinterpretq_s16_s64(vtrn2q_s64(vreinterpretq_s64_s32(x), vreinterpretq_s64_s32(y)));
  };
  r[0] = q1(b0, b4);
  r[4] = q2(b0, b4);
  r[1] = q1(b1, b5);
  r[5] = q2(b1, b5);
  r[2] = q1(b2, b6);
  r[6] = q2(b2, b6);
  r[3] = q1(b3, b7);
  r[7] = q2(b3, b7);
}
// Column pass on columns 0-3 only (4 lanes), then the transpose into r[0..3] = workspace
// columns 0-3 with lanes = rows.
[[gnu::always_inline]] inline void col_pass_narrow(const int16_t* blk, int16x8_t r[4]) {
  int16x4_t in[8];
  for (int i = 0; i < 8; ++i) in[i] = vld1_s16(blk + i * 8);
  auto l2 = [](int16x4_t a, int16_t ka, int16x4_t b, int16_t kb) { return vmlal_n_s16(vmull_n_s16(a, ka), b, kb); };
  const int32x4_t tmp3 = l2(in[2], kE2a, in[6], kE6a), tmp2 = l2(in[2], kE2b, in[6], kE6b);
  const int32x4_t tmp0 = vshlq_n_s32(vaddl_s16(in[0], in[4]), 13), tmp1 = vshlq_n_s32(vsubl_s16(in[0], in[4]), 13);
  const int32x4_t tmp10 = vaddq_s32(tmp0, tmp3), tmp13 = vsubq_s32(tmp0, tmp3);
  const int32x4_t tmp11 = vaddq_s32(tmp1, tmp2), tmp12 = vsubq_s32(tmp1, tmp2);
  auto odd = [&](const int16_t k[4]) {
    return vmlal_n_s16(vmlal_n_s16(l2(in[7], k[0], in[5], k[1]), in[3], k[2]), in[1], k[3]);
  };
  const int32x4_t o0 = odd(kO0), o1 = odd(kO1), o2 = odd(kO2), o3 = odd(kO3);
  // q[i] = workspace rows i | i + 4, columns 0-3
  const int16x8_t q0 = vrshrn_high_n_s32(vrshrn_n_s32(vaddq_s32(tmp10, o3), 11), vsubq_s32(tmp13, o0), 11);
  const int16x8_t q1 = vrshrn_high_n_s32(vrshrn_n_s32(vaddq_s32(tmp11, o2), 11), vsubq_s32(tmp12, o1), 11);
  const int16x8_t q2 = vrshrn_high_n_s32(vrshrn_n_s32(vaddq_s32(tmp12, o1), 11), vsubq_s32(tmp11, o2), 11);
  const int16x8_t q3 = vrshrn_high_n_s32(vrshrn_n_s32(vaddq_s32(tmp13, o0), 11), vsubq_s32(tmp10, o3), 11);
  const int32x4_t ta = vreinterpretq_s32_s16(vtrn1q_s16(q0, q1)), tb = vreinterpretq_s32_s16(vtrn2q_s16(q0, q1));
  const int32x4_t tc = vreinterpretq_s32_s16(vtrn1q_s16(q2, q3)), td = vreinterpretq_s32_s16(vtrn2q_s16(q2, q3));
  r[0] = vreinterpretq_s16_s32(vtrn1q_s32(ta, tc));
  r[2] = vreinterpretq_s16_s32(vtrn2q_s32(ta, tc));
  r[1] = vreinterpretq_s16_s32(vtrn1q_s32(tb, td));
  r[3] = vreinterpretq_s16_s32(vtrn2q_s32(tb, td));
}
// orn: OR of the storage indices of the non-zero AC coefficients (bit 2 clear: columns 4-7 empty).
[[gnu::always_inline]] inline void idct_islow(const int16_t* blk, uint8_t* dst, ptrdiff_t stride, int orn) {
  int16x8_t r[8], c[8];
  if ((orn & 4) == 0) {
    col_pass_narrow(blk, r);
    row_pass_narrow(r, c);
  } else {
    for (int i = 0; i < 8; ++i) r[i] = vld1q_s16(blk + i * 8);
    col_pass_full(r);
    transpose8(r);
    row_pass_full(r, c);
  }
  store_columns(c, dst, stride);
}

#else
#define SPECJPEG_SIMD "scalar"
#define SPECJPEG_HOT
constexpr int storage_index(int n) { return n; }
[[gnu::always_inline]] inline void idct_islow(const int16_t* blk, uint8_t* dst, ptrdiff_t stride, int /*orn*/) {
  idct_islow_scalar(blk, dst, stride);
}
#endif

// Zigzag index -> index in the coefficient block as this build stores it.
struct OrderTable {
  uint8_t v[64 + 16];
};
constexpr OrderTable make_order() {
  OrderTable t{};
  for (int k = 0; k < 64 + 16; ++k) t.v[k] = uint8_t(storage_index(kZigzag[k]));
  return t;
}
constexpr OrderTable kOrder = make_order();

struct DenseSink {   // dequantised coefficients, storage order
  int16_t* blk;
  const uint16_t* q;
  int orn = 0;        // OR of the storage indices written (0: DC only)
  [[gnu::always_inline]] void put(int k, int v) {
    int n = kOrder.v[k];
    blk[n] = int16_t(uint16_t(v) * q[n]);
    orn |= n;
  }
};
struct SparseSink {   // (storage index, value) triples, 3 bytes each
  uint8_t* sp;
  [[gnu::always_inline]] void put(int k, int v) {
    sp[0] = kOrder.v[k];
    int16_t w = int16_t(v);
    std::memcpy(sp + 1, &w, 2);
    sp += 3;
  }
};
struct SkipSink {
  [[gnu::always_inline]] void put(int, int) {}
};

[[gnu::always_inline]] inline void fill_dc(int16_t dcq, uint8_t* dst, ptrdiff_t stride) {
  int v = ((int(dcq) + 4) >> 3) + 128;
  v = v < 0 ? 0 : v > 255 ? 255 : v;
  uint64_t w = uint64_t(v) * 0x0101010101010101ull;
  for (int i = 0; i < 8; ++i) std::memcpy(dst + i * stride, &w, 8);
}

// ---------------------------------------------------------------------------------------------
// Headers
// ---------------------------------------------------------------------------------------------

struct Frame {
  int width = 0, height = 0, ncomp = 0;
  int h0 = 1, v0 = 1;          // luma blocks per MCU, horizontally / vertically
  int nluma = 1;               // h0 * v0
  uint32_t mcus_x = 0, mcus_y = 0, total_mcus = 0;
  int nblk = 0;                // blocks per MCU
  uint8_t blk_comp[10] = {};
  int dc_tab[3] = {}, ac_tab[3] = {};
  uint16_t qn[64] = {};        // luma quantisation table, in coefficient storage order
  uint32_t restart_interval = 0;
  size_t ent_begin = 0;        // offset of the entropy-coded data in the file
};

inline uint32_t be16(const uint8_t* p) { return (uint32_t(p[0]) << 8) | p[1]; }

Result parse_headers(const uint8_t* d, size_t n, Frame& f, Huff dc[4], Huff ac[4], std::string* err) {
  auto fail = [&](Result r, const char* m) {
    if (err) *err = m;
    return r;
  };
  if (!d || n < 4 || d[0] != 0xFF || d[1] != 0xD8) return fail(Result::Corrupt, "not a JPEG (no SOI)");
  uint16_t qt[4][64];
  bool qt_present[4] = {false, false, false, false};
  int comp_id[3] = {}, comp_hv[3] = {}, comp_tq[3] = {};
  bool have_sof = false;
  for (int i = 0; i < 4; ++i) dc[i].present = ac[i].present = false;
  size_t i = 2;
  for (;;) {
    while (i < n && d[i] != 0xFF) ++i;   // extraneous bytes before a marker
    while (i < n && d[i] == 0xFF) ++i;   // fill bytes
    if (i >= n) return fail(Result::Corrupt, "no scan before the end of the data");
    uint8_t m = d[i++];
    if (m == 0x00 || m == 0x01 || m == 0xD8 || (m >= 0xD0 && m <= 0xD7)) continue;
    if (m == 0xD9) return fail(Result::Corrupt, "end of image before a scan");
    if (i + 2 > n) return fail(Result::Corrupt, "truncated marker");
    size_t L = be16(d + i);
    if (L < 2 || i + L > n) return fail(Result::Corrupt, "truncated marker segment");
    const uint8_t* s = d + i + 2;
    size_t sl = L - 2;
    switch (m) {
      case 0xC0:
      case 0xC1: {
        if (sl < 6) return fail(Result::Corrupt, "bad SOF");
        if (s[0] != 8) return fail(Result::Unsupported, "not 8-bit");
        f.height = int(be16(s + 1));
        f.width = int(be16(s + 3));
        f.ncomp = s[5];
        if (f.ncomp != 1 && f.ncomp != 3) return fail(Result::Unsupported, "component count");
        if (f.width <= 0 || f.height <= 0) return fail(Result::Unsupported, "zero size");
        if (sl < size_t(6 + 3 * f.ncomp)) return fail(Result::Corrupt, "bad SOF");
        for (int c = 0; c < f.ncomp; ++c) {
          comp_id[c] = s[6 + 3 * c];
          comp_hv[c] = s[7 + 3 * c];
          comp_tq[c] = s[8 + 3 * c];
          if (comp_tq[c] > 3) return fail(Result::Corrupt, "bad SOF");
        }
        have_sof = true;
        break;
      }
      case 0xC4: {
        size_t o = 0;
        while (o < sl) {
          if (o + 17 > sl) return fail(Result::Corrupt, "bad DHT");
          int tc = s[o] >> 4, th = s[o] & 15;
          if (tc > 1 || th > 3) return fail(Result::Corrupt, "bad DHT");
          int total = 0;
          for (int k = 0; k < 16; ++k) total += s[o + 1 + k];
          if (total > 256 || o + 17 + size_t(total) > sl) return fail(Result::Corrupt, "bad DHT");
          if (!build_huff(tc ? ac[th] : dc[th], s + o + 1, s + o + 17, total)) return fail(Result::Corrupt, "bad DHT");
          o += 17 + size_t(total);
        }
        break;
      }
      case 0xDB: {
        size_t o = 0;
        while (o < sl) {
          int pq = s[o] >> 4, tq = s[o] & 15;
          if (pq > 1 || tq > 3) return fail(Result::Corrupt, "bad DQT");
          size_t need = pq ? 128 : 64;
          if (o + 1 + need > sl) return fail(Result::Corrupt, "bad DQT");
          for (int k = 0; k < 64; ++k)
            qt[tq][k] = pq ? uint16_t(be16(s + o + 1 + 2 * k)) : uint16_t(s[o + 1 + size_t(k)]);
          qt_present[tq] = true;
          o += 1 + need;
        }
        break;
      }
      case 0xDD:
        if (sl < 2) return fail(Result::Corrupt, "bad DRI");
        f.restart_interval = be16(s);
        break;
      case 0xDA: {
        if (!have_sof) return fail(Result::Corrupt, "scan before frame header");
        if (sl < 1 || s[0] != f.ncomp) return fail(Result::Unsupported, "not a single interleaved scan");
        if (sl < size_t(4 + 2 * f.ncomp)) return fail(Result::Corrupt, "bad SOS");
        for (int c = 0; c < f.ncomp; ++c) {
          if (s[1 + 2 * c] != comp_id[c]) return fail(Result::Unsupported, "scan component order");
          f.dc_tab[c] = s[2 + 2 * c] >> 4;
          f.ac_tab[c] = s[2 + 2 * c] & 15;
          if (f.dc_tab[c] > 3 || f.ac_tab[c] > 3) return fail(Result::Corrupt, "bad SOS");
        }
        const uint8_t* t = s + 1 + 2 * f.ncomp;
        if (t[0] != 0 || t[1] != 63 || t[2] != 0) return fail(Result::Unsupported, "not a baseline scan");
        // Geometry.
        if (f.ncomp == 1) {
          f.h0 = f.v0 = f.nluma = 1;
          f.nblk = 1;
          f.blk_comp[0] = 0;
        } else {
          f.h0 = comp_hv[0] >> 4;
          f.v0 = comp_hv[0] & 15;
          if (f.h0 < 1 || f.h0 > 2 || f.v0 < 1 || f.v0 > 2) return fail(Result::Unsupported, "luma sampling");
          f.nluma = f.h0 * f.v0;
          f.nblk = 0;
          for (int c = 0; c < 3; ++c) {
            int h = comp_hv[c] >> 4, v = comp_hv[c] & 15;
            if (h < 1 || v < 1 || h > f.h0 || v > f.v0) return fail(Result::Unsupported, "chroma sampling");
            if (f.nblk + h * v > 10) return fail(Result::Corrupt, "MCU too large");
            for (int k = 0; k < h * v; ++k) f.blk_comp[f.nblk++] = uint8_t(c);
          }
        }
        f.mcus_x = uint32_t((f.width + 8 * f.h0 - 1) / (8 * f.h0));
        f.mcus_y = uint32_t((f.height + 8 * f.v0 - 1) / (8 * f.v0));
        f.total_mcus = f.mcus_x * f.mcus_y;
        if (!qt_present[comp_tq[0]]) return fail(Result::Corrupt, "no quantisation table");
        for (int k = 0; k < 64; ++k) f.qn[kOrder.v[k]] = qt[comp_tq[0]][k];
        // Tables the stream did not define are the standard ones (Motion-JPEG).
        if (!dc[0].present) build_huff(dc[0], kStdDcLumBits, kStdDcVals, 12);
        if (!dc[1].present) build_huff(dc[1], kStdDcChrBits, kStdDcVals, 12);
        if (!ac[0].present) build_huff(ac[0], kStdAcLumBits, kStdAcLumVals, 162);
        if (!ac[1].present) build_huff(ac[1], kStdAcChrBits, kStdAcChrVals, 162);
        for (int c = 0; c < f.ncomp; ++c)
          if (!dc[f.dc_tab[c]].present || !ac[f.ac_tab[c]].present) return fail(Result::Corrupt, "no Huffman table");
        f.ent_begin = i + L;
        return Result::Ok;
      }
      default:
        if (m >= 0xC2 && m <= 0xCF) return fail(Result::Unsupported, "not baseline Huffman");
        break;   // APPn, COM, ...
    }
    i += L;
  }
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// Decoder
// ---------------------------------------------------------------------------------------------

struct LogEntry {      // one MCU parsed by the second thread
  uint32_t start;      // bit position of its first bit
  uint32_t end;        // bit position after its last bit
  uint32_t off;        // its coefficients in the sparse buffer
  uint32_t pred;       // luma DC predictor before it (relative to the thread's own zero)
  uint32_t nerr;       // invalid codes the thread had recovered from when it finished this MCU
};

struct Decoder::Impl {
  Options opt;
  Stats st;
  double split = 0.36;

  // Current frame.
  Frame f;
  Huff dc[4], ac[4];
  AcTab act[4];
  Empty empty[3];                   // per component
  std::vector<uint8_t> ent;         // unstuffed entropy data + PAD zero bytes
  bool rst_in_order = true;
  size_t ent_n = 0;
  uint64_t total_bits = 0;
  std::vector<uint32_t> seg;        // restart segments: start byte of each
  uint8_t* dst = nullptr;
  ptrdiff_t stride = 0;
  uint32_t win_y0 = 0, win_y1 = UINT32_MAX;   // rows wanted
  bool row_wanted(uint32_t by) const { return by * 8 + 8 > win_y0 && by * 8 < win_y1; }

  // Second thread's output.
  std::vector<LogEntry> log;
  std::vector<uint8_t> sparse;
  uint32_t split_byte = 0;
  uint64_t b_first_bit = 0;
  uint32_t cursor = 0;              // first thread's position in the log while looking for a match
  uint32_t sync_m = 0, dc_off = 0, needed = 0, sync_idx = 0;
  uint32_t rst_first_seg = 0;       // restart mode: the second thread's first segment
  int rst_result = 0;
  double b_parse_us = 0;

  alignas(64) std::atomic<uint32_t> b_pub{0};         // MCUs complete in the log
  alignas(64) std::atomic<int32_t> sync_j{-1};        // log index where the streams met
  alignas(64) std::atomic<uint64_t> claim{0};         // (front << 32) | back, in units of CH MCUs
  alignas(64) std::atomic<bool> abort_b{false};
  std::atomic<bool> b_parse_done{false};
  std::atomic<bool> b_done{true};

  // Worker.
  std::thread th;
  alignas(64) std::atomic<uint32_t> job_seq{0};
  std::atomic<bool> quit{false};
  int job_mode = 0;                 // 1 speculative, 2 restart segments

  explicit Impl(const Options& o) : opt(o), split(o.split) {
    if (opt.threads > 1) th = std::thread([this] { worker(); });
  }
  ~Impl() {
    if (th.joinable()) {
      quit.store(true);
      job_seq.fetch_add(1);
      job_seq.notify_one();
      th.join();
    }
  }

  void worker() {
    uint32_t seen = 0;
    for (;;) {
      uint32_t cur = job_seq.load(std::memory_order_acquire);
      if (cur == seen) {
        if (opt.spin_us > 0) {
          double t0 = now_us();
          while ((cur = job_seq.load(std::memory_order_acquire)) == seen && now_us() - t0 < opt.spin_us) cpu_relax();
        }
        while ((cur = job_seq.load(std::memory_order_acquire)) == seen) job_seq.wait(seen);
      }
      seen = cur;
      if (quit.load()) return;
      if (job_mode == 1) run_spec_b();
      else if (job_mode == 2) rst_result = run_segments(rst_first_seg, uint32_t(seg.size()));
      b_done.store(true, std::memory_order_release);
    }
  }
  void start_job(int mode) {
    job_mode = mode;
    b_done.store(false, std::memory_order_relaxed);
    job_seq.fetch_add(1, std::memory_order_release);
    job_seq.notify_one();
  }
  // Waiting for the other thread: spin briefly, then give the core away. The two threads may
  // share a core, or the other one may have been descheduled; a bare spin would then burn a whole
  // time slice (or, under SCHED_FIFO on one core, never end).
  static void wait_a_moment(int& spins) {
    if (++spins < 20000) cpu_relax();
    else std::this_thread::yield();
  }
  void wait_b() {
    int spins = 0;
    while (!b_done.load(std::memory_order_acquire)) wait_a_moment(spins);
  }

  // --- pixels ---------------------------------------------------------------------------------

  // orn: OR of the storage indices of the block's non-zero AC coefficients (0: DC only).
  SPECJPEG_HOT [[gnu::always_inline]] void emit(uint32_t bx, uint32_t by, int16_t* blk, int16_t dcq, int orn) {
    uint32_t x0 = bx * 8, y0 = by * 8;
    const uint32_t W = uint32_t(f.width), H = uint32_t(f.height);
    if (x0 + 8 <= W && y0 + 8 <= H) [[likely]] {
      uint8_t* d = dst + ptrdiff_t(y0) * stride + x0;
      if (orn) {
        blk[0] = dcq;
        idct_islow(blk, d, stride, orn);
      } else {
        fill_dc(dcq, d, stride);
      }
    } else if (x0 < W && y0 < H) {
      uint8_t tmp[64];
      if (orn) {
        blk[0] = dcq;
        idct_islow(blk, tmp, 8, orn);
      } else {
        fill_dc(dcq, tmp, 8);
      }
      uint32_t w = std::min<uint32_t>(8, W - x0), h = std::min<uint32_t>(8, H - y0);
      for (uint32_t r = 0; r < h; ++r) std::memcpy(dst + ptrdiff_t(y0 + r) * stride + x0, tmp + r * 8, w);
    }
  }

  // --- first thread: parse and write pixels, MCUs [m, m_end) ------------------------------------
  // Returns 0 when m_end was reached, 1 when the second thread's stream was met (`m` is then the
  // first MCU to take from it and sync_idx its log index), -1 on corrupt data.
  SPECJPEG_HOT int run_inline(BitReader& br, int32_t& pred, uint32_t& m, uint32_t m_end, uint64_t limit_bits, bool spec) {
    alignas(32) int16_t blk[64];
    uint32_t mx = m % f.mcus_x, my = m / f.mcus_x;
    const Huff& dcl = dc[f.dc_tab[0]];
    const Huff& acl = ac[f.ac_tab[0]];
    const AcTab& actl = act[f.ac_tab[0]];
    const Empty el = empty[0];
    for (; m < m_end; ++m) {
      if (spec) {
        uint64_t pos = br.pos();
        if (pos >= b_first_bit) {
          uint32_t pub = b_pub.load(std::memory_order_acquire);
          uint32_t c = cursor;
          while (c < pub && log[c].start < pos) ++c;
          cursor = c;
          if (c < pub && log[c].start == pos) {
            sync_idx = c;
            return 1;
          }
        }
      }
      for (int b = 0; b < f.nblk; ++b) {
        int c = f.blk_comp[b];
        int32_t diff;
        if (c == 0) {
          const uint32_t by = my * uint32_t(f.v0) + uint32_t(b / f.h0);
          if (row_wanted(by)) [[likely]] {
            std::memset(blk, 0, sizeof blk);
            DenseSink sink{blk, f.qn};
            if (!decode_block(br, dcl, acl, actl, el, diff, sink)) return -1;
            pred += diff;
            int16_t dcq = int16_t(uint16_t(pred) * f.qn[0]);
            emit(mx * uint32_t(f.h0) + uint32_t(b % f.h0), by, blk, dcq, sink.orn);
          } else {
            SkipSink sink;
            if (!decode_block(br, dcl, acl, actl, el, diff, sink)) return -1;
            pred += diff;
          }
        } else {
          SkipSink sink;
          if (!decode_block(br, dc[f.dc_tab[c]], ac[f.ac_tab[c]], act[f.ac_tab[c]], empty[c], diff, sink)) return -1;
        }
      }
      if (br.pos() > limit_bits) return -1;   // needed more data than there is
      if (++mx == f.mcus_x) {
        mx = 0;
        ++my;
      }
    }
    return 0;
  }

  // Restart segments [s0, s1): each starts byte-aligned with a zero predictor.
  int run_segments(uint32_t s0, uint32_t s1) {
    for (uint32_t s = s0; s < s1; ++s) {
      BitReader br;
      br.init(ent.data(), seg[s]);
      int32_t pred = 0;
      uint32_t m = s * f.restart_interval;
      uint32_t m_end = std::min(f.total_mcus, m + f.restart_interval);
      uint64_t lim = uint64_t(s + 1 < seg.size() ? seg[s + 1] : ent_n) * 8;
      if (run_inline(br, pred, m, m_end, lim, false) != 0) return -1;
    }
    return 0;
  }

  // --- second thread ------------------------------------------------------------------------------

  SPECJPEG_HOT void idct_chunk(uint32_t q) {
    alignas(32) int16_t blk[64];
    uint32_t i0 = sync_idx + q * CH, i1 = sync_idx + std::min(needed, (q + 1) * CH);
    uint32_t m = sync_m + q * CH;
    uint32_t mx = m % f.mcus_x, my = m / f.mcus_x;
    const uint16_t q0 = f.qn[0];
    for (uint32_t i = i0; i < i1; ++i) {
      const uint8_t* sp = sparse.data() + log[i].off;
      for (int b = 0; b < f.nluma; ++b) {
        uint32_t n = sp[0];
        uint32_t dcv;
        std::memcpy(&dcv, sp + 1, 4);
        sp += 5;
        int16_t dcq = int16_t(uint16_t(dcv + dc_off) * q0);
        uint32_t bx = mx * uint32_t(f.h0) + uint32_t(b % f.h0), by = my * uint32_t(f.v0) + uint32_t(b / f.h0);
        if (!row_wanted(by)) {
          sp += 3 * n;
        } else if (n == 0) {
          emit(bx, by, blk, dcq, 0);
        } else {
          std::memset(blk, 0, sizeof blk);
          uint32_t orn = 0;
          for (uint32_t t = 0; t < n; ++t, sp += 3) {
            uint32_t pos = sp[0] & 63;
            int16_t v;
            std::memcpy(&v, sp + 1, 2);
            blk[pos] = int16_t(uint16_t(v) * f.qn[pos]);
            orn |= pos;
          }
          emit(bx, by, blk, dcq, int(orn));
        }
      }
      if (++mx == f.mcus_x) {
        mx = 0;
        ++my;
      }
    }
  }

  void run_spec_b() {
    double t0 = now_us();
    BitReader br;
    br.init(ent.data(), split_byte);
    uint32_t pred = 0, nerr = 0, count = 0;
    uint8_t* sp = sparse.data();
    const size_t mcu_max = size_t(f.nluma) * (5 + 63 * 3);
    uint8_t* sp_end = sparse.data() + sparse.size() - mcu_max;
    const uint32_t cap = uint32_t(log.size()) - 1;
    int32_t j = -1;
    uint32_t limit = UINT32_MAX;
    const Huff& dcl = dc[f.dc_tab[0]];
    const Huff& acl = ac[f.ac_tab[0]];
    const AcTab& actl = act[f.ac_tab[0]];
    for (;;) {
      if (abort_b.load(std::memory_order_relaxed)) break;
      if (j < 0) {
        j = sync_j.load(std::memory_order_acquire);
        if (j >= 0) limit = uint32_t(j) + needed;
      }
      if (count >= limit) break;
      uint64_t pos = br.pos();
      if (pos >= total_bits || count >= cap || sp > sp_end) break;
      LogEntry& e = log[count];
      e.start = uint32_t(pos);
      e.off = uint32_t(sp - sparse.data());
      e.pred = pred;
      uint8_t* sp0 = sp;
      uint32_t pred0 = pred;
      bool ok = true;
      for (int b = 0; b < f.nblk; ++b) {
        int c = f.blk_comp[b];
        int32_t diff;
        if (c == 0) {
          uint8_t* hdr = sp;
          SparseSink sink{sp + 5};
          if (!decode_block(br, dcl, acl, actl, empty[0], diff, sink)) {
            ok = false;
            break;
          }
          pred += uint32_t(diff);
          hdr[0] = uint8_t((sink.sp - hdr - 5) / 3);
          std::memcpy(hdr + 1, &pred, 4);
          sp = sink.sp;
        } else {
          SkipSink sink;
          if (!decode_block(br, dc[f.dc_tab[c]], ac[f.ac_tab[c]], act[f.ac_tab[c]], empty[c], diff, sink)) {
            ok = false;
            break;
          }
        }
      }
      if (!ok) {
        // Not a valid MCU from here: this was not a real MCU boundary (or the data is corrupt).
        // Try again one bit later. Once the first thread has confirmed the stream this cannot
        // happen in valid data, so stop and let it take over.
        if (j >= 0 || ++nerr > 65536) break;
        sp = sp0;
        pred = pred0;
        br.seek_bits(pos + 1);
        continue;
      }
      e.end = uint32_t(br.pos());
      e.nerr = nerr;
      ++count;
      b_pub.store(count, std::memory_order_release);
    }
    b_parse_us = now_us() - t0;
    b_parse_done.store(true, std::memory_order_release);
    for (int spins = 0; j < 0;) {
      if (abort_b.load(std::memory_order_acquire)) return;
      j = sync_j.load(std::memory_order_acquire);
      if (j < 0) wait_a_moment(spins);
    }
    if (count < uint32_t(j) + needed) return;
    // Inverse DCT of the shared part, from the back, while the first thread works from the front.
    while (!abort_b.load(std::memory_order_relaxed)) {
      uint64_t s = claim.load(std::memory_order_acquire);
      uint32_t fr = uint32_t(s >> 32), bk = uint32_t(s);
      if (fr >= bk) break;
      if (claim.compare_exchange_weak(s, (uint64_t(fr) << 32) | (bk - 1), std::memory_order_acq_rel)) idct_chunk(bk - 1);
    }
  }

  // --- entropy data -------------------------------------------------------------------------------

  // Copies the entropy-coded segment without its byte stuffing, records restart markers, and
  // returns the marker that ended it (0 if the data just stopped).
  uint8_t unstuff(const uint8_t* s, const uint8_t* e) {
    size_t need = size_t(e - s) + PAD;
    if (ent.size() < need) ent.resize(need + need / 4);
    uint8_t* o = ent.data();
    seg.clear();
    seg.push_back(0);
    rst_in_order = true;
    uint8_t marker = 0;
    while (s < e) {
      const uint8_t* ff = static_cast<const uint8_t*>(std::memchr(s, 0xFF, size_t(e - s)));
      if (!ff) {
        std::memcpy(o, s, size_t(e - s));
        o += e - s;
        break;
      }
      std::memcpy(o, s, size_t(ff - s));
      o += ff - s;
      s = ff + 1;
      if (s >= e) break;
      uint8_t m = *s;
      if (m == 0) {
        *o++ = 0xFF;
        ++s;
      } else if (m == 0xFF) {
        // fill byte: the next search finds the second 0xFF
      } else if (m >= 0xD0 && m <= 0xD7) {
        // Restart markers count RST0..RST7 in turn; libjpeg-turbo warns on any other number.
        if (m != 0xD0 + ((seg.size() - 1) & 7)) rst_in_order = false;
        ++s;
        seg.push_back(uint32_t(o - ent.data()));
      } else {
        marker = m;
        break;
      }
    }
    ent_n = size_t(o - ent.data());
    std::memset(o, 0, PAD);
    total_bits = uint64_t(ent_n) * 8;
    return marker;
  }

  // --- one frame ------------------------------------------------------------------------------------

  Result decode(const uint8_t* jpeg, size_t size, uint8_t* out, ptrdiff_t out_stride, int width, int height,
                std::string* err) {
    double t0 = now_us();
    st = Stats{};
    Result r = parse_headers(jpeg, size, f, dc, ac, err);
    if (r != Result::Ok) return r;
    if (f.width != width || f.height != height) {
      if (err) *err = "jpeg size " + std::to_string(f.width) + "x" + std::to_string(f.height) + " does not match " +
                      std::to_string(width) + "x" + std::to_string(height);
      return Result::Corrupt;
    }
    if (size - f.ent_begin >= (1u << 28)) return Result::Unsupported;
    for (int c = 0; c < f.ncomp; ++c) {
      build_ac(ac[f.ac_tab[c]], act[f.ac_tab[c]]);
      empty[c] = make_empty(dc[f.dc_tab[c]], ac[f.ac_tab[c]]);
    }
    uint8_t marker = unstuff(jpeg + f.ent_begin, jpeg + size);
    if (marker != 0xD9) {
      // The data ran out, or something other than the end of the image follows the scan.
      if (err) *err = marker ? "unexpected marker in the scan" : "no end-of-image marker";
      return marker ? Result::Unsupported : Result::Corrupt;
    }
    // A restart marker where none belongs (a damaged byte before 0xD0..0xD7 is enough to make one)
    // would otherwise be skipped, and the Huffman stream would fall back into step and decode to
    // the end as if nothing had happened. libjpeg-turbo stops at it.
    if (!rst_in_order || (!f.restart_interval && seg.size() > 1)) {
      if (err) *err = "restart marker out of place";
      return Result::Corrupt;
    }
    dst = out;
    stride = out_stride;
    st.total_mcus = f.total_mcus;
    st.entropy_bytes = uint32_t(ent_n);
    st.us_prep = now_us() - t0;

    int rc;
    if (f.restart_interval) {
      uint32_t nseg = (f.total_mcus + f.restart_interval - 1) / f.restart_interval;
      if (seg.size() != nseg) {
        if (err) *err = "restart markers do not match the restart interval";
        return Result::Corrupt;
      }
      uint32_t h = nseg;
      if (opt.threads > 1 && nseg > 1 && ent_n >= opt.min_entropy_bytes) {
        h = uint32_t(std::lower_bound(seg.begin() + 1, seg.end(), uint32_t(ent_n / 2)) - seg.begin());
        if (h >= nseg) h = nseg - 1;
      }
      if (h < nseg) {
        rst_first_seg = h;
        start_job(2);
        rc = run_segments(0, h);
        wait_b();
        if (rst_result != 0) rc = -1;
        st.threads = 2;
        st.restart_split = true;
      } else {
        rc = run_segments(0, nseg);
      }
    } else if (opt.threads > 1 && ent_n >= opt.min_entropy_bytes && f.total_mcus >= 4 * CH) {
      rc = decode_speculative();
    } else {
      BitReader br;
      br.init(ent.data(), 0);
      int32_t pred = 0;
      uint32_t m = 0;
      rc = run_inline(br, pred, m, f.total_mcus, total_bits, false);
    }
    st.us_total = now_us() - t0;
    if (rc != 0) {
      if (err) *err = "corrupt or truncated entropy data";
      return Result::Corrupt;
    }
    return Result::Ok;
  }

  int decode_speculative() {
    double t0 = now_us();
    // Room for everything the second thread can produce from its part of the stream.
    split_byte = uint32_t(double(ent_n) * std::clamp(split, 0.05, 0.9));
    st.split_used = split;
    size_t rest = ent_n - split_byte;
    size_t want_sparse = rest * 14 + size_t(f.total_mcus) * size_t(f.nluma) * 5 + (1u << 16);
    if (sparse.size() < want_sparse) sparse.resize(want_sparse + want_sparse / 4);
    size_t want_log = size_t(f.total_mcus) + 1024;
    if (log.size() < want_log + 1) log.resize(want_log + 1);
    b_first_bit = uint64_t(split_byte) * 8;
    cursor = 0;
    b_pub.store(0, std::memory_order_relaxed);
    sync_j.store(-1, std::memory_order_relaxed);
    abort_b.store(false, std::memory_order_relaxed);
    b_parse_done.store(false, std::memory_order_relaxed);
    st.speculated = true;
    st.split_byte = split_byte;
    start_job(1);

    BitReader br;
    br.init(ent.data(), 0);
    int32_t pred = 0;
    uint32_t m = 0;
    int rc = run_inline(br, pred, m, f.total_mcus, total_bits, true);
    st.us_first = now_us() - t0;
    if (rc != 1) {   // finished alone (0) or corrupt (-1)
      abort_b.store(true, std::memory_order_release);
      wait_b();
      st.us_second_parse = b_parse_us;
      return rc;
    }
    // The second thread's log entry sync_idx starts at the bit where MCU m starts: from here its
    // blocks are the image's blocks. Hand over.
    const uint32_t sj = sync_idx;
    sync_m = m;
    needed = f.total_mcus - m;
    dc_off = uint32_t(pred) - log[sj].pred;
    const uint32_t nchunks = (needed + CH - 1) / CH;
    claim.store(uint64_t(nchunks), std::memory_order_relaxed);
    sync_j.store(int32_t(sj), std::memory_order_release);
    bool fail = false;
    for (int spins = 0;;) {
      uint64_t s = claim.load(std::memory_order_acquire);
      uint32_t fr = uint32_t(s >> 32), bk = uint32_t(s);
      if (fr >= bk) break;
      uint32_t need_pub = sj + std::min(needed, (fr + 1) * CH);
      bool done = b_parse_done.load(std::memory_order_acquire);
      if (b_pub.load(std::memory_order_acquire) < need_pub) {
        if (done) {   // the second thread stopped short
          fail = true;
          break;
        }
        wait_a_moment(spins);
        continue;
      }
      spins = 0;
      if (claim.compare_exchange_weak(s, (uint64_t(fr + 1) << 32) | bk, std::memory_order_acq_rel)) idct_chunk(fr);
    }
    if (fail) abort_b.store(true, std::memory_order_release);
    wait_b();
    st.us_second_parse = b_parse_us;
    if (!fail) {
      const LogEntry& last = log[sj + needed - 1];
      if (b_pub.load(std::memory_order_acquire) < sj + needed || last.nerr != log[sj].nerr || last.end > total_bits)
        fail = true;
    }
    st.sync_mcu = m;
    st.sync_byte = uint32_t(log[sj].start / 8);
    st.garbage_mcus = sj;
    st.resyncs = log[sj].nerr;
    if (fail) {
      // Decode the rest on this thread from where it stopped; that decides whether the data is bad.
      st.fell_back = true;
      return run_inline(br, pred, m, f.total_mcus, total_bits, false);
    }
    st.synced = true;
    st.threads = 2;
    if (opt.adaptive_split && st.us_first > 0 && b_parse_us > 0) {
      // Aim for the first thread to arrive when the second is about three quarters through its
      // parsing: neither then waits for the other (see README).
      double ra = (double(st.sync_byte) / double(ent_n)) / st.us_first;
      double rb = (double(rest) / double(ent_n)) / b_parse_us;
      double target = 0.75 * ra / (rb + 0.75 * ra);
      split = std::clamp(0.7 * split + 0.3 * target, 0.15, 0.6);
    }
    return 0;
  }
};

Decoder::Decoder(const Options& opt) : p_(std::make_unique<Impl>(opt)) {}
Decoder::~Decoder() = default;

Result Decoder::decode(const uint8_t* jpeg, size_t size, uint8_t* dst, ptrdiff_t stride, int width, int height,
                       std::string* err) {
  return p_->decode(jpeg, size, dst, stride, width, height, err);
}

bool Decoder::header(const uint8_t* jpeg, size_t size, int& width, int& height) {
  Frame f;
  auto dc = std::make_unique<Huff[]>(4);
  auto ac = std::make_unique<Huff[]>(4);
  if (parse_headers(jpeg, size, f, dc.get(), ac.get(), nullptr) != Result::Ok) return false;
  width = f.width;
  height = f.height;
  return true;
}

const Stats& Decoder::stats() const { return p_->st; }
const char* Decoder::simd() { return SPECJPEG_SIMD; }

bool Decoder::available() {
#if defined(__x86_64__)
  return __builtin_cpu_supports("avx2");
#else
  return true;
#endif
}

SPECJPEG_HOT bool Decoder::idct_self_test(int blocks) {
  uint64_t x = 0x243F6A8885A308D3ull;
  auto next = [&] {
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    return x;
  };
  alignas(32) int16_t blk[64];
  uint8_t a[64], b[64];
  for (int t = 0; t < blocks; ++t) {
    // Mix of realistic blocks (few small coefficients), dense ones and full-range garbage.
    int kind = t % 4;
    for (int i = 0; i < 64; ++i) {
      uint64_t r = next();
      if (kind == 0) blk[i] = (r & 7) == 0 ? int16_t(int(r >> 8) % 401 - 200) : int16_t(0);
      else if (kind == 1) blk[i] = int16_t(int(r >> 8) % 2049 - 1024);
      else if (kind == 2) blk[i] = int16_t(r >> 8);
      else blk[i] = (r & 1) ? int16_t(32767) : int16_t(-32768);
    }
    if (kind == 0) blk[0] = int16_t(int(next() >> 8) % 2041 - 1020);
    if (t % 3 == 0)   // columns 4-7 empty: the narrow variant, where there is one
      for (int i = 0; i < 64; ++i)
        if ((i & 7) >= 4) blk[i] = 0;
    alignas(32) int16_t st[64];
    int orn = 0;
    for (int i = 0; i < 64; ++i) {
      st[storage_index(i)] = blk[i];
      if (i && blk[i]) orn |= storage_index(i);
    }
    idct_islow(st, a, 8, orn ? orn : 1);
    idct_islow_scalar(blk, b, 8);
    if (std::memcmp(a, b, 64) != 0) return false;
  }
  return true;
}
void Decoder::set_split(double f) { p_->split = f; }
void Decoder::set_rows(int y0, int y1) {
  p_->win_y0 = uint32_t(std::max(0, y0));
  p_->win_y1 = uint32_t(std::max(0, y1));
}

}  // namespace specjpeg
