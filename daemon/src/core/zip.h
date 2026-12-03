// Minimal zip read/write (miniz) for config export/import and recording downloads.
#pragma once

#include <map>
#include <string>
#include <vector>

namespace hyperion::zip {

struct Entry {
  std::string name;
  std::string data;            // in-memory contents, or
  std::string source_path;     // a file streamed from disk (data ignored when set)
};

/// Builds a zip archive in memory. `level` 0 = store (used for already-compressed video).
bool write(const std::vector<Entry>& entries, std::string& out, int level = 6, std::string* err = nullptr);
/// Reads every entry of an archive (rejects archives above `max_total` uncompressed bytes).
bool read(const std::string& archive, std::map<std::string, std::string>& out, size_t max_total,
          std::string* err = nullptr);

}  // namespace hyperion::zip
