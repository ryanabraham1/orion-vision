// jpeg_bench: encode PGM frames as camera-style JPEGs, check the parallel decoder
// (decode/specjpeg.h, docs/PARALLEL_JPEG.md) against libjpeg-turbo
// pixel for pixel, and time both.
//
//   jpeg_bench --dir <pgm dir> [--count N] [--quality Q] [--subsamp gray|444|422|420]
//                  [--restart MCUS] [--keep-dht] [--chroma] [--passes P] [--cpus a,b]
//                  [--paced FPS] [--split F] [--no-adapt] [--spin US] [--fuzz N]
#include <sched.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <csetjmp>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

// clang-format off
#include <jpeglib.h>
#include <jerror.h>
// clang-format on

#include "decode/specjpeg.h"

namespace {

double now_us() {
  using namespace std::chrono;
  return duration<double, std::micro>(steady_clock::now().time_since_epoch()).count();
}

bool read_pgm(const std::string& path, std::vector<uint8_t>& px, int& w, int& h) {
  FILE* f = std::fopen(path.c_str(), "rb");
  if (!f) return false;
  char magic[3] = {};
  int maxv = 0;
  if (std::fscanf(f, "%2s", magic) != 1 || std::strcmp(magic, "P5") != 0) {
    std::fclose(f);
    return false;
  }
  auto next_int = [&](int& v) {
    int c;
    for (;;) {
      c = std::fgetc(f);
      if (c == '#') {
        while (c != '\n' && c != EOF) c = std::fgetc(f);
      } else if (c != ' ' && c != '\n' && c != '\r' && c != '\t') {
        break;
      }
    }
    std::ungetc(c, f);
    return std::fscanf(f, "%d", &v) == 1;
  };
  if (!next_int(w) || !next_int(h) || !next_int(maxv) || maxv != 255) {
    std::fclose(f);
    return false;
  }
  std::fgetc(f);
  px.resize(size_t(w) * size_t(h));
  bool ok = std::fread(px.data(), 1, px.size(), f) == px.size();
  std::fclose(f);
  return ok;
}

struct EncOpts {
  int quality = 90;
  int subsamp = 422;   // 0 = single-component gray
  int restart = 0;     // MCUs
  bool keep_dht = false;
  bool chroma = false;   // structured chroma instead of a flat 128 (a colour camera)
};

std::vector<uint8_t> encode(const uint8_t* gray, int w, int h, const EncOpts& o) {
  jpeg_compress_struct c;
  jpeg_error_mgr e;
  c.err = jpeg_std_error(&e);
  jpeg_create_compress(&c);
  unsigned char* buf = nullptr;
  unsigned long sz = 0;
  jpeg_mem_dest(&c, &buf, &sz);
  c.image_width = JDIMENSION(w);
  c.image_height = JDIMENSION(h);
  const bool mono = o.subsamp == 0;
  c.input_components = mono ? 1 : 3;
  c.in_color_space = mono ? JCS_GRAYSCALE : JCS_YCbCr;
  jpeg_set_defaults(&c);
  jpeg_set_quality(&c, o.quality, TRUE);
  if (!mono) {
    c.comp_info[0].h_samp_factor = o.subsamp == 444 ? 1 : 2;
    c.comp_info[0].v_samp_factor = o.subsamp == 420 ? 2 : 1;
    c.comp_info[1].h_samp_factor = c.comp_info[1].v_samp_factor = 1;
    c.comp_info[2].h_samp_factor = c.comp_info[2].v_samp_factor = 1;
  }
  c.restart_interval = unsigned(o.restart);
  c.dct_method = JDCT_ISLOW;
  jpeg_start_compress(&c, TRUE);
  std::vector<uint8_t> row(size_t(w) * 3);
  for (int y = 0; y < h; ++y) {
    const uint8_t* src = gray + size_t(y) * size_t(w);
    JSAMPROW rp;
    if (mono) {
      rp = const_cast<JSAMPROW>(src);
    } else {
      for (int x = 0; x < w; ++x) {
        int Y = src[x];
        int cb = 128, cr = 128;
        if (o.chroma) {
          cb = 128 + (Y - 128) / 6 + ((x * 7 + y * 3) & 31) - 16;
          cr = 128 - (Y - 128) / 5 + ((x * 5 + y * 11) & 63) / 2 - 16;
          cb = std::clamp(cb, 0, 255);
          cr = std::clamp(cr, 0, 255);
        }
        row[size_t(x) * 3] = uint8_t(Y);
        row[size_t(x) * 3 + 1] = uint8_t(cb);
        row[size_t(x) * 3 + 2] = uint8_t(cr);
      }
      rp = row.data();
    }
    jpeg_write_scanlines(&c, &rp, 1);
  }
  jpeg_finish_compress(&c);
  std::vector<uint8_t> out(buf, buf + sz);
  std::free(buf);
  jpeg_destroy_compress(&c);
  if (!o.keep_dht) {   // UVC cameras send no Huffman tables
    std::vector<uint8_t> s;
    size_t i = 2;
    s.push_back(0xFF);
    s.push_back(0xD8);
    while (i + 4 <= out.size() && out[i] == 0xFF && out[i + 1] != 0xDA) {
      size_t L = (size_t(out[i + 2]) << 8) | out[i + 3];
      if (out[i + 1] != 0xC4) s.insert(s.end(), out.begin() + long(i), out.begin() + long(i + 2 + L));
      i += 2 + L;
    }
    s.insert(s.end(), out.begin() + long(i), out.end());
    out.swap(s);
  }
  return out;
}

// libjpeg-turbo exactly as the daemon uses it (daemon/src/decode/jpeg.cpp).
struct ErrMgr {
  jpeg_error_mgr pub;
  jmp_buf jb;
  int warnings;
};
void on_error(j_common_ptr cinfo) { longjmp(reinterpret_cast<ErrMgr*>(cinfo->err)->jb, 1); }
void on_message(j_common_ptr cinfo, int level) {
  if (level < 0 && cinfo->err->msg_code != JWRN_EXTRANEOUS_DATA) reinterpret_cast<ErrMgr*>(cinfo->err)->warnings++;
}
struct Turbo {
  jpeg_decompress_struct c{};
  ErrMgr err{};
  std::vector<JSAMPROW> rows;
  Turbo() {
    c.err = jpeg_std_error(&err.pub);
    err.pub.error_exit = on_error;
    err.pub.emit_message = on_message;
    jpeg_create_decompress(&c);
  }
  ~Turbo() { jpeg_destroy_decompress(&c); }
  bool decode(const uint8_t* jpeg, size_t size, uint8_t* dst, int stride, int w, int h) {
    if (size < 4 || jpeg[0] != 0xFF || jpeg[1] != 0xD8) return false;
    if (rows.size() != size_t(h) || (h > 0 && rows[0] != dst)) {
      rows.resize(size_t(h));
      for (int y = 0; y < h; ++y) rows[size_t(y)] = dst + size_t(y) * size_t(stride);
    }
    err.warnings = 0;
    if (setjmp(err.jb)) {
      jpeg_abort_decompress(&c);
      return false;
    }
    jpeg_mem_src(&c, jpeg, static_cast<unsigned long>(size));
    jpeg_read_header(&c, TRUE);
    if (int(c.image_width) != w || int(c.image_height) != h) {
      jpeg_abort_decompress(&c);
      return false;
    }
    c.out_color_space = JCS_GRAYSCALE;
    c.dct_method = JDCT_ISLOW;
    c.do_fancy_upsampling = FALSE;
    jpeg_start_decompress(&c);
    while (c.output_scanline < c.output_height) {
      JDIMENSION n = jpeg_read_scanlines(&c, rows.data() + c.output_scanline, c.output_height - c.output_scanline);
      if (n == 0) break;
    }
    jpeg_finish_decompress(&c);
    return err.warnings == 0;
  }
};

struct Series {
  std::vector<double> v;
  void add(double x) { v.push_back(x); }
  double pct(double p) {
    if (v.empty()) return 0;
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, size_t(p * double(v.size())))];
  }
  double mean() const {
    double s = 0;
    for (double x : v) s += x;
    return v.empty() ? 0 : s / double(v.size());
  }
};

void pin(const std::vector<int>& cpus) {
  if (cpus.empty()) return;
  cpu_set_t set;
  CPU_ZERO(&set);
  for (int c : cpus) CPU_SET(c, &set);
  sched_setaffinity(0, sizeof set, &set);
}

void dump_case(const std::string& prefix, const char* what, int t, const std::vector<uint8_t>& j) {
  if (prefix.empty()) return;
  std::string name = prefix + "-" + what + "-" + std::to_string(t) + ".jpg";
  if (FILE* f = std::fopen(name.c_str(), "wb")) {
    std::fwrite(j.data(), 1, j.size(), f);
    std::fclose(f);
  }
}

uint64_t rng_state = 0x9E3779B97F4A7C15ull;
uint64_t rng() {
  rng_state ^= rng_state << 13;
  rng_state ^= rng_state >> 7;
  rng_state ^= rng_state << 17;
  return rng_state;
}

}  // namespace

int main(int argc, char** argv) {
  std::string dir;
  int count = 100, passes = 5, fuzz = 0;
  double paced_fps = 0, split = -1;
  bool adapt = true;
  int spin_us = 0;
  int rows0 = 0, rows1 = 1 << 30;
  bool check = true;
  std::string dump, fuzz_dump;
  int crop_w = 0, crop_h = 0;
  EncOpts eo;
  std::vector<int> cpus;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto val = [&]() -> const char* { return i + 1 < argc ? argv[++i] : ""; };
    if (a == "--dir") dir = val();
    else if (a == "--count") count = std::atoi(val());
    else if (a == "--passes") passes = std::atoi(val());
    else if (a == "--quality") eo.quality = std::atoi(val());
    else if (a == "--subsamp") {
      std::string s = val();
      eo.subsamp = s == "gray" ? 0 : std::atoi(s.c_str());
    } else if (a == "--restart") eo.restart = std::atoi(val());
    else if (a == "--keep-dht") eo.keep_dht = true;
    else if (a == "--chroma") eo.chroma = true;
    else if (a == "--paced") paced_fps = std::atof(val());
    else if (a == "--split") split = std::atof(val());
    else if (a == "--no-adapt") adapt = false;
    else if (a == "--spin") spin_us = std::atoi(val());
    else if (a == "--fuzz") fuzz = std::atoi(val());
    else if (a == "--dump") dump = val();   // write the encoded frames to this directory and exit
    else if (a == "--fuzz-dump") fuzz_dump = val();   // PREFIX: write the damaged streams the two decoders disagree on
    else if (a == "--crop") {               // use the top-left WxH of each frame (odd sizes)
      std::string s = val();
      crop_w = std::atoi(s.c_str());
      crop_h = std::atoi(s.c_str() + s.find('x') + 1);
    }
    else if (a == "--rows") {   // decode only rows y0:y1 (timing only)
      std::string s = val();
      rows0 = std::atoi(s.c_str());
      rows1 = std::atoi(s.c_str() + s.find(':') + 1);
      check = false;
    }
    else if (a == "--cpus") {
      std::string s = val();
      size_t p = 0;
      while (p < s.size()) {
        cpus.push_back(std::atoi(s.c_str() + p));
        p = s.find(',', p);
        if (p == std::string::npos) break;
        ++p;
      }
    } else {
      std::fprintf(stderr, "unknown option %s\n", a.c_str());
      return 2;
    }
  }
  if (dir.empty()) {
    std::fprintf(stderr, "usage: jpeg_bench --dir <pgm dir> [options]\n");
    return 2;
  }
  pin(cpus);   // before the decoders exist: their threads inherit the mask
  if (!specjpeg::Decoder::idct_self_test(200000)) {
    std::fprintf(stderr, "inverse DCT self-test FAILED (%s vs scalar)\n", specjpeg::Decoder::simd());
    return 1;
  }

  std::vector<std::vector<uint8_t>> jpegs;
  int w = 0, h = 0;
  size_t bytes = 0;
  for (int i = 0; i < count; ++i) {
    char name[64];
    std::snprintf(name, sizeof name, "/%05d.pgm", i);
    std::vector<uint8_t> px;
    int fw, fh;
    if (!read_pgm(dir + name, px, fw, fh)) break;
    if (crop_w > 0 && crop_h > 0 && crop_w <= fw && crop_h <= fh) {
      std::vector<uint8_t> c(size_t(crop_w) * size_t(crop_h));
      for (int y = 0; y < crop_h; ++y) std::memcpy(c.data() + size_t(y) * size_t(crop_w), px.data() + size_t(y) * size_t(fw), size_t(crop_w));
      px.swap(c);
      fw = crop_w;
      fh = crop_h;
    }
    if (i == 0) {
      w = fw;
      h = fh;
    } else if (fw != w || fh != h) {
      continue;
    }
    jpegs.push_back(encode(px.data(), w, h, eo));
    bytes += jpegs.back().size();
  }
  if (jpegs.empty()) {
    std::fprintf(stderr, "no frames in %s\n", dir.c_str());
    return 1;
  }
  const size_t n = jpegs.size();
  if (!dump.empty()) {
    for (size_t i = 0; i < n; ++i) {
      char name[64];
      std::snprintf(name, sizeof name, "/%05zu.jpg", i);
      FILE* fo = std::fopen((dump + name).c_str(), "wb");
      if (!fo) return 1;
      std::fwrite(jpegs[i].data(), 1, jpegs[i].size(), fo);
      std::fclose(fo);
    }
    return 0;
  }
  std::printf("%s: %zu frames %dx%d, q%d %s%s%s%s, mean %.1f KB\n", dir.c_str(), n, w, h, eo.quality,
              eo.subsamp ? std::to_string(eo.subsamp).c_str() : "gray", eo.restart ? " restart" : "",
              eo.keep_dht ? " dht" : "", eo.chroma ? " chroma" : "", double(bytes) / double(n) / 1024.0);

  const size_t npx = size_t(w) * size_t(h);
  std::vector<uint8_t> ref(npx), out(npx);
  Turbo turbo;
  specjpeg::Options o1;
  o1.threads = 1;
  specjpeg::Options o2;
  o2.threads = 2;
  o2.adaptive_split = adapt;
  o2.spin_us = spin_us;
  if (split > 0) o2.split = split;
  specjpeg::Decoder d1(o1), d2(o2);
  d1.set_rows(rows0, rows1);
  d2.set_rows(rows0, rows1);

  // --- correctness: every frame, both modes, against libjpeg-turbo ---------------------------------
  size_t bad1 = 0, bad2 = 0, rej = 0;
  for (size_t i = 0; check && i < n; ++i) {
    if (!turbo.decode(jpegs[i].data(), jpegs[i].size(), ref.data(), w, w, h)) {
      ++rej;
      continue;
    }
    std::string err;
    std::memset(out.data(), 0x55, npx);
    if (d1.decode(jpegs[i].data(), jpegs[i].size(), out.data(), w, w, h, &err) != specjpeg::Result::Ok ||
        std::memcmp(out.data(), ref.data(), npx) != 0) {
      if (bad1++ == 0) std::printf("  1T mismatch on frame %zu (%s)\n", i, err.c_str());
    }
    std::memset(out.data(), 0xAA, npx);
    if (d2.decode(jpegs[i].data(), jpegs[i].size(), out.data(), w, w, h, &err) != specjpeg::Result::Ok ||
        std::memcmp(out.data(), ref.data(), npx) != 0) {
      if (bad2++ == 0) std::printf("  2T mismatch on frame %zu (%s)\n", i, err.c_str());
    }
  }
  if (check) std::printf("  identical to libjpeg-turbo: 1 thread %zu/%zu, 2 threads %zu/%zu%s\n", n - bad1 - rej, n - rej,
              n - bad2 - rej, n - rej, rej ? " (some frames rejected by libjpeg-turbo)" : "");

  // --- damaged streams: never crash, never accept what libjpeg-turbo rejects with other pixels ------
  if (fuzz > 0) {
    size_t agree_ok = 0, both_rej = 0, sj_rej_only = 0, sj_acc_only = 0, differ = 0;
    std::vector<uint8_t> j;
    for (int t = 0; t < fuzz; ++t) {
      j = jpegs[size_t(rng() % n)];
      int kind = int(rng() % 4);
      size_t body = j.size() > 700 ? 700 : j.size() / 2;
      if (kind == 0) {
        j.resize(body + rng() % (j.size() - body));   // truncated
      } else if (kind == 1) {
        for (int k = 0; k < 1 + int(rng() % 4); ++k) j[body + rng() % (j.size() - body)] ^= uint8_t(1u << (rng() % 8));
      } else if (kind == 2) {
        size_t a = body + rng() % (j.size() - body), len = std::min<size_t>(j.size() - a, 1 + rng() % 4000);
        for (size_t k = 0; k < len; ++k) j[a + k] = uint8_t(rng());
      } else {
        size_t a = body + rng() % (j.size() - body), len = std::min<size_t>(j.size() - a - 2, 1 + rng() % 2000);
        j.erase(j.begin() + long(a), j.begin() + long(a + len));   // bytes lost in transit
      }
      bool tok = turbo.decode(j.data(), j.size(), ref.data(), w, w, h);
      specjpeg::Decoder& d = (t & 1) ? d2 : d1;
      bool sok = d.decode(j.data(), j.size(), out.data(), w, w, h) == specjpeg::Result::Ok;
      if (tok && sok) {
        if (std::memcmp(out.data(), ref.data(), npx) == 0) ++agree_ok;
        else {
          size_t nd = 0, first = npx, maxd = 0;
          for (size_t k = 0; k < npx; ++k)
            if (out[k] != ref[k]) {
              ++nd;
              if (first == npx) first = k;
              maxd = std::max<size_t>(maxd, size_t(std::abs(int(out[k]) - int(ref[k]))));
            }
          std::vector<uint8_t> o2nd(npx);
          specjpeg::Decoder& e = (t & 1) ? d1 : d2;
          bool eok = e.decode(j.data(), j.size(), o2nd.data(), w, w, h) == specjpeg::Result::Ok;
          std::printf("  differ: case %d kind %d (%s), %zu pixels, first at x=%zu y=%zu, max |d| %zu; other mode %s, %s\n", t, kind,
                      (t & 1) ? "2T" : "1T", nd, first % size_t(w), first / size_t(w), maxd, eok ? "accepts" : "rejects",
                      eok && std::memcmp(o2nd.data(), out.data(), npx) == 0 ? "same pixels as this mode" : "different");
          dump_case(fuzz_dump, "differ", t, j);
          ++differ;
        }
      } else if (!tok && !sok) ++both_rej;
      else if (tok) ++sj_rej_only;
      else {
        std::printf("  only specjpeg accepts: case %d kind %d (%s)\n", t, kind, (t & 1) ? "2T" : "1T");
        dump_case(fuzz_dump, "accept", t, j);
        ++sj_acc_only;
      }
    }
    std::printf("  damaged streams (%d): both accept, same pixels %zu; both reject %zu; only specjpeg rejects %zu; "
                "only specjpeg accepts %zu; both accept, pixels differ %zu\n",
                fuzz, agree_ok, both_rej, sj_rej_only, sj_acc_only, differ);
  }

  // --- timing ---------------------------------------------------------------------------------------
  struct Run {
    const char* name;
    int which;
    Series t;
  };
  Run runs[3] = {{"libjpeg-turbo, 1 thread", 0, {}}, {"specjpeg, 1 thread", 1, {}}, {"specjpeg, 2 threads", 2, {}}};
  Series garbage, overshoot, prep, first, second, splits;
  size_t synced = 0, fell = 0, total2 = 0;
  const double period_us = paced_fps > 0 ? 1e6 / paced_fps : 0;
  for (auto& r : runs) {
    for (int p = -1; p < passes; ++p) {   // pass -1 is the warm-up
      for (size_t i = 0; i < n; ++i) {
        if (period_us > 0) std::this_thread::sleep_for(std::chrono::microseconds(long(period_us)));
        const auto& j = jpegs[i];
        double t0 = now_us();
        if (r.which == 0) turbo.decode(j.data(), j.size(), out.data(), w, w, h);
        else if (r.which == 1) d1.decode(j.data(), j.size(), out.data(), w, w, h);
        else d2.decode(j.data(), j.size(), out.data(), w, w, h);
        double dt = now_us() - t0;
        if (p < 0) continue;
        r.t.add(dt / 1000.0);
        if (r.which == 2) {
          const auto& s = d2.stats();
          ++total2;
          if (s.synced) {
            ++synced;
            garbage.add(s.garbage_mcus);
            overshoot.add(double(s.sync_byte) - double(s.split_byte));
            first.add(s.us_first / 1000.0);
            second.add(s.us_second_parse / 1000.0);
            splits.add(s.split_used);
          }
          if (s.fell_back) ++fell;
          prep.add(s.us_prep / 1000.0);
        }
      }
    }
  }
  double base = runs[0].t.pct(0.5);
  for (auto& r : runs)
    std::printf("  %-32s p50 %6.3f ms  p95 %6.3f  mean %6.3f   %.2fx\n", r.name, r.t.pct(0.5), r.t.pct(0.95), r.t.mean(),
                base / r.t.pct(0.5));
  if (total2 && !eo.restart)
    std::printf("  2 threads: met the second stream on %zu/%zu frames (discarded %zu); it needed %.0f MCUs (median, "
                "max %.0f) = %.0f bytes to fall into step; split %.2f; prep %.3f ms, first thread to the meeting "
                "point %.3f ms, second thread parse %.3f ms\n",
                synced, total2, fell, garbage.pct(0.5), garbage.pct(1.0), overshoot.pct(0.5), splits.mean(), prep.pct(0.5),
                first.pct(0.5), second.pct(0.5));
  return (bad1 || bad2) ? 1 : 0;
}
