#include "core/fs.h"
#include "core/fault_hooks.h"

#include <dirent.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstring>
#include <filesystem>

namespace orion::fs {

static std::string dirname_of(const std::string& p) {
  auto pos = p.find_last_of('/');
  if (pos == std::string::npos) return ".";
  if (pos == 0) return "/";
  return p.substr(0, pos);
}

bool atomic_write(const std::string& path, const std::string& data, std::string* err) {
  static std::atomic<uint64_t> counter{0};
  std::string tmp = path + ".tmp." + std::to_string(getpid()) + "." + std::to_string(counter++);
  auto fail = [&](const char* what) {
    if (err) *err = std::string(what) + ": " + std::strerror(errno);
    ::unlink(tmp.c_str());
    return false;
  };
  int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
  if (fd < 0) {
    if (err) *err = std::string("open temp: ") + std::strerror(errno);
    return false;
  }
  size_t off = 0;
  if (fault_hooks::enospc.load(std::memory_order_relaxed)) {
    // Simulated full disk: write half the data, then fail like the kernel would.
    (void)!::write(fd, data.data(), data.size() / 2);
    ::close(fd);
    errno = ENOSPC;
    return fail("write");
  }
  while (off < data.size()) {
    ssize_t n = ::write(fd, data.data() + off, data.size() - off);
    if (n < 0) {
      if (errno == EINTR) continue;
      int e = errno;
      ::close(fd);
      errno = e;
      return fail("write");
    }
    off += size_t(n);
  }
  if (::fsync(fd) != 0) {
    int e = errno;
    ::close(fd);
    errno = e;
    return fail("fsync");
  }
  if (::close(fd) != 0) return fail("close");
  if (::rename(tmp.c_str(), path.c_str()) != 0) return fail("rename");
  int dfd = ::open(dirname_of(path).c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
  if (dfd >= 0) {
    ::fsync(dfd);
    ::close(dfd);
  }
  return true;
}

std::optional<std::string> read_file(const std::string& path, size_t max_bytes) {
  int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
  if (fd < 0) return std::nullopt;
  std::string out;
  char buf[65536];
  for (;;) {
    ssize_t n = ::read(fd, buf, sizeof buf);
    if (n < 0) {
      if (errno == EINTR) continue;
      ::close(fd);
      return std::nullopt;
    }
    if (n == 0) break;
    out.append(buf, size_t(n));
    if (out.size() > max_bytes) {
      ::close(fd);
      return std::nullopt;
    }
  }
  ::close(fd);
  return out;
}

bool mkdirs(const std::string& path) {
  std::error_code ec;
  std::filesystem::create_directories(path, ec);
  return is_dir(path);
}

bool exists(const std::string& path) {
  struct stat st;
  return ::stat(path.c_str(), &st) == 0;
}

bool is_dir(const std::string& path) {
  struct stat st;
  return ::stat(path.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

std::vector<std::string> list_dir(const std::string& path) {
  std::vector<std::string> out;
  DIR* d = ::opendir(path.c_str());
  if (!d) return out;
  while (dirent* e = ::readdir(d)) {
    std::string n = e->d_name;
    if (n == "." || n == "..") continue;
    out.push_back(n);
  }
  ::closedir(d);
  std::sort(out.begin(), out.end());
  return out;
}

bool remove_tree(const std::string& path) {
  std::error_code ec;
  std::filesystem::remove_all(path, ec);
  return !ec;
}

int64_t file_size(const std::string& path) {
  struct stat st;
  if (::stat(path.c_str(), &st) != 0) return -1;
  return int64_t(st.st_size);
}

int64_t tree_size(const std::string& path) {
  int64_t total = 0;
  std::error_code ec;
  for (auto it = std::filesystem::recursive_directory_iterator(path, ec);
       !ec && it != std::filesystem::recursive_directory_iterator(); it.increment(ec)) {
    std::error_code ec2;
    if (it->is_regular_file(ec2)) total += int64_t(it->file_size(ec2));
  }
  return total;
}

DiskSpace disk_space(const std::string& path) {
  DiskSpace d;
  struct statvfs sv;
  if (::statvfs(path.c_str(), &sv) == 0) {
    d.free_bytes = int64_t(sv.f_bavail) * int64_t(sv.f_frsize);
    d.total_bytes = int64_t(sv.f_blocks) * int64_t(sv.f_frsize);
  }
  int64_t ov = fault_hooks::disk_free_mb.load(std::memory_order_relaxed);
  if (ov >= 0) d.free_bytes = ov << 20;
  int64_t size = fault_hooks::disk_size_mb.load(std::memory_order_relaxed);
  if (size >= 0) d.free_bytes = (size << 20) - tree_size(path);
  return d;
}

bool safe_component(const std::string& name) {
  if (name.empty() || name.size() > 200) return false;
  if (name == "." || name == "..") return false;
  for (char c : name)
    if (c == '/' || c == '\\' || c == '\0' || static_cast<unsigned char>(c) < 0x20) return false;
  return true;
}

void cleanup_temp_files(const std::string& dir) {
  for (const auto& n : list_dir(dir))
    if (n.find(".tmp.") != std::string::npos) ::unlink((dir + "/" + n).c_str());
}

}  // namespace orion::fs
