// Filesystem helpers: atomic writes, safe path joins, disk usage.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace hyperion::fs {

/// Write `data` to `path` atomically: temp file in the same dir + fsync + rename + dir fsync.
/// On any failure the previous file is untouched and `err` says why.
bool atomic_write(const std::string& path, const std::string& data, std::string* err = nullptr);
std::optional<std::string> read_file(const std::string& path, size_t max_bytes = 256u << 20);
bool mkdirs(const std::string& path);
bool exists(const std::string& path);
bool is_dir(const std::string& path);
std::vector<std::string> list_dir(const std::string& path);   // names only, sorted
bool remove_tree(const std::string& path);
int64_t file_size(const std::string& path);
int64_t tree_size(const std::string& path);

struct DiskSpace {
  int64_t free_bytes = 0;
  int64_t total_bytes = 0;
};
DiskSpace disk_space(const std::string& path);

/// True if `name` is a single safe path component: non-empty, no '/', no NUL, not "." / "..",
/// at most 200 bytes. Used for every user-supplied file/recording/layout name.
bool safe_component(const std::string& name);

/// Remove temp files (`*.tmp.*`) left behind by an interrupted atomic_write in `dir`.
void cleanup_temp_files(const std::string& dir);

}  // namespace hyperion::fs
