#include "http/assets.h"

#include <map>
#include <mutex>

namespace hyperion::assets {

static const std::map<std::string, std::string_view>& table() {
  static std::map<std::string, std::string_view> t = [] {
    std::map<std::string, std::string_view> m;
    size_t n = 0;
    const RawAsset* raw = raw_table(n);
    for (size_t i = 0; i < n; ++i)
      m[raw[i].path] = std::string_view(reinterpret_cast<const char*>(raw[i].begin), size_t(raw[i].end - raw[i].begin));
    return m;
  }();
  return t;
}

const std::string_view* find(const std::string& path) {
  auto& t = table();
  auto it = t.find(path);
  return it == t.end() ? nullptr : &it->second;
}

std::vector<std::string> list(const std::string& prefix) {
  std::vector<std::string> out;
  for (const auto& [k, v] : table())
    if (k.rfind(prefix, 0) == 0) out.push_back(k);
  return out;
}

const char* mime_type(const std::string& p) {
  auto ends = [&](const char* s) {
    std::string e(s);
    return p.size() >= e.size() && p.compare(p.size() - e.size(), e.size(), e) == 0;
  };
  if (ends(".html")) return "text/html; charset=utf-8";
  if (ends(".js") || ends(".mjs")) return "text/javascript; charset=utf-8";
  if (ends(".css")) return "text/css; charset=utf-8";
  if (ends(".json")) return "application/json";
  if (ends(".svg")) return "image/svg+xml";
  if (ends(".png")) return "image/png";
  if (ends(".jpg") || ends(".jpeg")) return "image/jpeg";
  if (ends(".ico")) return "image/x-icon";
  if (ends(".woff2")) return "font/woff2";
  if (ends(".woff")) return "font/woff";
  if (ends(".wasm")) return "application/wasm";
  if (ends(".txt")) return "text/plain; charset=utf-8";
  if (ends(".map")) return "application/json";
  return "application/octet-stream";
}

}  // namespace hyperion::assets
