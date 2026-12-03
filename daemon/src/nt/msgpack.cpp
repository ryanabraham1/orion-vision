#include "nt/msgpack.h"

#include <cstring>

namespace hyperion::msgpack {

void Writer::be16(uint16_t v) {
  o_.push_back(uint8_t(v >> 8));
  o_.push_back(uint8_t(v));
}
void Writer::be32(uint32_t v) {
  for (int i = 3; i >= 0; --i) o_.push_back(uint8_t(v >> (8 * i)));
}
void Writer::be64(uint64_t v) {
  for (int i = 7; i >= 0; --i) o_.push_back(uint8_t(v >> (8 * i)));
}

void Writer::integer(int64_t v) {
  if (v >= 0) {
    if (v < 128) o_.push_back(uint8_t(v));
    else if (v <= 0xff) { o_.push_back(0xcc); o_.push_back(uint8_t(v)); }
    else if (v <= 0xffff) { o_.push_back(0xcd); be16(uint16_t(v)); }
    else if (v <= 0xffffffffLL) { o_.push_back(0xce); be32(uint32_t(v)); }
    else { o_.push_back(0xcf); be64(uint64_t(v)); }
  } else {
    if (v >= -32) o_.push_back(uint8_t(int8_t(v)));
    else if (v >= -128) { o_.push_back(0xd0); o_.push_back(uint8_t(int8_t(v))); }
    else if (v >= -32768) { o_.push_back(0xd1); be16(uint16_t(int16_t(v))); }
    else if (v >= INT32_MIN) { o_.push_back(0xd2); be32(uint32_t(int32_t(v))); }
    else { o_.push_back(0xd3); be64(uint64_t(v)); }
  }
}

void Writer::f32(float v) {
  uint32_t u;
  std::memcpy(&u, &v, 4);
  o_.push_back(0xca);
  be32(u);
}

void Writer::f64(double v) {
  uint64_t u;
  std::memcpy(&u, &v, 8);
  o_.push_back(0xcb);
  be64(u);
}

void Writer::str(std::string_view s) {
  size_t n = s.size();
  if (n < 32) o_.push_back(uint8_t(0xa0 | n));
  else if (n <= 0xff) { o_.push_back(0xd9); o_.push_back(uint8_t(n)); }
  else if (n <= 0xffff) { o_.push_back(0xda); be16(uint16_t(n)); }
  else { o_.push_back(0xdb); be32(uint32_t(n)); }
  o_.insert(o_.end(), s.begin(), s.end());
}

void Writer::bin(const uint8_t* p, size_t n) {
  if (n <= 0xff) { o_.push_back(0xc4); o_.push_back(uint8_t(n)); }
  else if (n <= 0xffff) { o_.push_back(0xc5); be16(uint16_t(n)); }
  else { o_.push_back(0xc6); be32(uint32_t(n)); }
  o_.insert(o_.end(), p, p + n);
}

void Writer::array(uint32_t n) {
  if (n < 16) o_.push_back(uint8_t(0x90 | n));
  else if (n <= 0xffff) { o_.push_back(0xdc); be16(uint16_t(n)); }
  else { o_.push_back(0xdd); be32(n); }
}

void Writer::map(uint32_t n) {
  if (n < 16) o_.push_back(uint8_t(0x80 | n));
  else if (n <= 0xffff) { o_.push_back(0xde); be16(uint16_t(n)); }
  else { o_.push_back(0xdf); be32(n); }
}

uint64_t Reader::be(int n) {
  uint64_t v = 0;
  for (int i = 0; i < n; ++i) v = (v << 8) | p_[i];
  p_ += n;
  return v;
}

Type Reader::peek() const {
  if (p_ >= end_ || !ok_) return Type::Invalid;
  uint8_t b = *p_;
  if (b <= 0x7f || b == 0xcc || b == 0xcd || b == 0xce || b == 0xcf) return Type::UInt;
  if (b >= 0xe0 || (b >= 0xd0 && b <= 0xd3)) return Type::Int;
  if ((b & 0xf0) == 0x80 || b == 0xde || b == 0xdf) return Type::Map;
  if ((b & 0xf0) == 0x90 || b == 0xdc || b == 0xdd) return Type::Array;
  if ((b & 0xe0) == 0xa0 || b == 0xd9 || b == 0xda || b == 0xdb) return Type::Str;
  if (b == 0xc0) return Type::Nil;
  if (b == 0xc2 || b == 0xc3) return Type::Bool;
  if (b == 0xca) return Type::F32;
  if (b == 0xcb) return Type::F64;
  if (b == 0xc4 || b == 0xc5 || b == 0xc6) return Type::Bin;
  if ((b >= 0xc7 && b <= 0xc9) || (b >= 0xd4 && b <= 0xd8)) return Type::Ext;
  return Type::Invalid;
}

bool Reader::read_array(uint32_t& n) {
  if (!need(1)) return false;
  uint8_t b = *p_;
  if ((b & 0xf0) == 0x90) { n = b & 0x0f; ++p_; return true; }
  if (b == 0xdc) { ++p_; if (!need(2)) return false; n = uint32_t(be(2)); return true; }
  if (b == 0xdd) { ++p_; if (!need(4)) return false; n = uint32_t(be(4)); return true; }
  ok_ = false;
  return false;
}

bool Reader::read_map(uint32_t& n) {
  if (!need(1)) return false;
  uint8_t b = *p_;
  if ((b & 0xf0) == 0x80) { n = b & 0x0f; ++p_; return true; }
  if (b == 0xde) { ++p_; if (!need(2)) return false; n = uint32_t(be(2)); return true; }
  if (b == 0xdf) { ++p_; if (!need(4)) return false; n = uint32_t(be(4)); return true; }
  ok_ = false;
  return false;
}

bool Reader::read_int(int64_t& v) {
  if (!need(1)) return false;
  uint8_t b = *p_;
  if (b <= 0x7f) { v = b; ++p_; return true; }
  if (b >= 0xe0) { v = int8_t(b); ++p_; return true; }
  ++p_;
  switch (b) {
    case 0xcc: if (!need(1)) return false; v = int64_t(be(1)); return true;
    case 0xcd: if (!need(2)) return false; v = int64_t(be(2)); return true;
    case 0xce: if (!need(4)) return false; v = int64_t(be(4)); return true;
    case 0xcf: {
      if (!need(8)) return false;
      uint64_t u = be(8);
      if (u > uint64_t(INT64_MAX)) { ok_ = false; return false; }
      v = int64_t(u);
      return true;
    }
    case 0xd0: if (!need(1)) return false; v = int8_t(be(1)); return true;
    case 0xd1: if (!need(2)) return false; v = int16_t(be(2)); return true;
    case 0xd2: if (!need(4)) return false; v = int32_t(be(4)); return true;
    case 0xd3: if (!need(8)) return false; v = int64_t(be(8)); return true;
    default: --p_; ok_ = false; return false;
  }
}

bool Reader::read_double(double& v) {
  if (!need(1)) return false;
  uint8_t b = *p_;
  if (b == 0xca) {
    ++p_;
    if (!need(4)) return false;
    uint32_t u = uint32_t(be(4));
    float f;
    std::memcpy(&f, &u, 4);
    v = f;
    return true;
  }
  if (b == 0xcb) {
    ++p_;
    if (!need(8)) return false;
    uint64_t u = be(8);
    std::memcpy(&v, &u, 8);
    return true;
  }
  int64_t i;
  if (!read_int(i)) return false;
  v = double(i);
  return true;
}

bool Reader::read_bool(bool& v) {
  if (!need(1)) return false;
  if (*p_ == 0xc2 || *p_ == 0xc3) {
    v = *p_ == 0xc3;
    ++p_;
    return true;
  }
  ok_ = false;
  return false;
}

bool Reader::read_str(std::string_view& s) {
  if (!need(1)) return false;
  uint8_t b = *p_++;
  size_t n;
  if ((b & 0xe0) == 0xa0) n = b & 0x1f;
  else if (b == 0xd9) { if (!need(1)) return false; n = size_t(be(1)); }
  else if (b == 0xda) { if (!need(2)) return false; n = size_t(be(2)); }
  else if (b == 0xdb) { if (!need(4)) return false; n = size_t(be(4)); }
  else { --p_; ok_ = false; return false; }
  if (!need(n)) return false;
  s = std::string_view(reinterpret_cast<const char*>(p_), n);
  p_ += n;
  return true;
}

bool Reader::read_bin(std::string_view& s) {
  if (!need(1)) return false;
  uint8_t b = *p_;
  if (b != 0xc4 && b != 0xc5 && b != 0xc6) return read_str(s);
  ++p_;
  int w = b == 0xc4 ? 1 : (b == 0xc5 ? 2 : 4);
  if (!need(size_t(w))) return false;
  size_t n = size_t(be(w));
  if (!need(n)) return false;
  s = std::string_view(reinterpret_cast<const char*>(p_), n);
  p_ += n;
  return true;
}

bool Reader::skip() {
  // Iterative skip with a counter of pending items (no recursion: malformed input can't blow
  // the stack).
  uint64_t pending = 1;
  while (pending > 0) {
    if (!need(1)) return false;
    --pending;
    uint8_t b = *p_;
    Type t = peek();
    switch (t) {
      case Type::Nil:
      case Type::Bool: ++p_; break;
      case Type::Int:
      case Type::UInt: { int64_t v; if (!read_int(v)) { if (b == 0xcf) { ok_ = true; ++p_; if (!need(8)) return false; p_ += 8; break; } return false; } break; }
      case Type::F32: ++p_; if (!need(4)) return false; p_ += 4; break;
      case Type::F64: ++p_; if (!need(8)) return false; p_ += 8; break;
      case Type::Str:
      case Type::Bin: { std::string_view s; if (!read_bin(s)) return false; break; }
      case Type::Array: { uint32_t n; if (!read_array(n)) return false; pending += n; break; }
      case Type::Map: { uint32_t n; if (!read_map(n)) return false; pending += uint64_t(n) * 2; break; }
      case Type::Ext: {
        ++p_;
        size_t len;
        if (b >= 0xd4 && b <= 0xd8) len = size_t(1) << (b - 0xd4);
        else { int w = b == 0xc7 ? 1 : (b == 0xc8 ? 2 : 4); if (!need(size_t(w))) return false; len = size_t(be(w)); }
        if (!need(len + 1)) return false;
        p_ += len + 1;
        break;
      }
      default: ok_ = false; return false;
    }
    if (pending > (uint64_t(1) << 32)) { ok_ = false; return false; }
  }
  return true;
}

}  // namespace hyperion::msgpack
