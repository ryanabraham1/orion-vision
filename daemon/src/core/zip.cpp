#include "core/zip.h"

#include <cstring>

#include "miniz.h"

namespace hyperion::zip {

bool write(const std::vector<Entry>& entries, std::string& out, int level, std::string* err) {
  mz_zip_archive z;
  std::memset(&z, 0, sizeof z);
  if (!mz_zip_writer_init_heap(&z, 0, 1 << 16)) {
    if (err) *err = "zip init failed";
    return false;
  }
  bool ok = true;
  for (const auto& e : entries) {
    mz_bool r;
    if (!e.source_path.empty())
      r = mz_zip_writer_add_file(&z, e.name.c_str(), e.source_path.c_str(), nullptr, 0, mz_uint(level));
    else
      r = mz_zip_writer_add_mem(&z, e.name.c_str(), e.data.data(), e.data.size(), mz_uint(level));
    if (!r) {
      if (err) *err = "zip add failed: " + e.name;
      ok = false;
      break;
    }
  }
  void* buf = nullptr;
  size_t size = 0;
  if (ok && mz_zip_writer_finalize_heap_archive(&z, &buf, &size)) {
    out.assign(static_cast<const char*>(buf), size);
    mz_free(buf);   // finalize hands the heap buffer to the caller; mz_zip_writer_end does not free it
  } else if (ok) {
    if (err) *err = "zip finalize failed";
    ok = false;
  }
  mz_zip_writer_end(&z);
  return ok;
}

bool read(const std::string& archive, std::map<std::string, std::string>& out, size_t max_total,
          std::string* err) {
  mz_zip_archive z;
  std::memset(&z, 0, sizeof z);
  if (!mz_zip_reader_init_mem(&z, archive.data(), archive.size(), 0)) {
    if (err) *err = "not a zip archive";
    return false;
  }
  size_t total = 0;
  bool ok = true;
  mz_uint n = mz_zip_reader_get_num_files(&z);
  for (mz_uint i = 0; i < n && ok; ++i) {
    mz_zip_archive_file_stat st;
    if (!mz_zip_reader_file_stat(&z, i, &st)) {
      ok = false;
      if (err) *err = "bad zip entry";
      break;
    }
    if (st.m_is_directory) continue;
    total += size_t(st.m_uncomp_size);
    if (total > max_total) {
      ok = false;
      if (err) *err = "archive too large";
      break;
    }
    size_t sz = 0;
    void* p = mz_zip_reader_extract_to_heap(&z, i, &sz, 0);
    if (!p) {
      ok = false;
      if (err) *err = std::string("cannot extract ") + st.m_filename;
      break;
    }
    out[st.m_filename].assign(static_cast<const char*>(p), sz);
    mz_free(p);
  }
  mz_zip_reader_end(&z);
  return ok;
}

}  // namespace hyperion::zip
