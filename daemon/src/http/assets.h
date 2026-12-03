// Assets embedded at build time (dashboard under "web/", builtin field layouts under "fields/").
#pragma once

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

namespace hyperion::assets {

struct RawAsset {
  const char* path;
  const unsigned char* begin;
  const unsigned char* end;
};

extern const char* const kDashboardSource;   // "web/dist" or "placeholder"
const RawAsset* raw_table(size_t& n);

/// Contents of an embedded asset, or nullptr if absent.
const std::string_view* find(const std::string& path);
std::vector<std::string> list(const std::string& prefix);
const char* mime_type(const std::string& path);

}  // namespace hyperion::assets
