// Minimal MessagePack writer/reader for NT4 binary frames.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace hyperion::msgpack {

/// Appends to a caller-owned buffer (capacity reused; no allocation once warm).
class Writer {
 public:
  explicit Writer(std::vector<uint8_t>& out) : o_(out) {}
  void nil() { o_.push_back(0xc0); }
  void boolean(bool b) { o_.push_back(b ? 0xc3 : 0xc2); }
  void integer(int64_t v);
  void f32(float v);
  void f64(double v);
  void str(std::string_view s);
  void bin(const uint8_t* p, size_t n);
  void array(uint32_t n);
  void map(uint32_t n);

 private:
  void be16(uint16_t v);
  void be32(uint32_t v);
  void be64(uint64_t v);
  std::vector<uint8_t>& o_;
};

enum class Type { Nil, Bool, Int, UInt, F32, F64, Str, Bin, Array, Map, Ext, Invalid };

class Reader {
 public:
  Reader(const uint8_t* p, size_t n) : p_(p), end_(p + n) {}
  bool done() const { return p_ >= end_; }
  bool ok() const { return ok_; }
  Type peek() const;
  bool read_array(uint32_t& n);
  bool read_map(uint32_t& n);
  bool read_int(int64_t& v);          // accepts int/uint (uint64 > INT64_MAX fails)
  bool read_double(double& v);        // accepts float/int
  bool read_bool(bool& v);
  bool read_str(std::string_view& s);
  bool read_bin(std::string_view& s); // also accepts str
  bool skip();
  size_t offset(const uint8_t* base) const { return size_t(p_ - base); }

 private:
  bool need(size_t n) {
    if (size_t(end_ - p_) < n) {
      ok_ = false;
      return false;
    }
    return true;
  }
  uint64_t be(int n);
  const uint8_t* p_;
  const uint8_t* end_;
  bool ok_ = true;
};

}  // namespace hyperion::msgpack
