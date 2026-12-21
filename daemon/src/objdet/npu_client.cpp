#include "objdet/npu_client.h"

#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <memory>

#include "core/fs.h"
#include "core/time.h"
#include "orion/npu_protocol.h"

extern char** environ;

namespace orion::objdet {

namespace {

std::string exe_dir() {
  char buf[4096];
  ssize_t n = ::readlink("/proc/self/exe", buf, sizeof buf - 1);
  if (n <= 0) return "";
  buf[n] = 0;
  std::string p(buf);
  size_t s = p.rfind('/');
  return s == std::string::npos ? "" : p.substr(0, s);
}

bool is_file(const std::string& p, bool executable) {
  struct stat st;
  if (::stat(p.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) return false;
  return !executable || ::access(p.c_str(), X_OK) == 0;
}

std::string env(const char* name) {
  const char* v = std::getenv(name);
  return v ? v : "";
}

std::string cstr(const char* p, size_t cap) { return std::string(p, strnlen(p, cap)); }

/// A copy of `fd` numbered >= 10 (close-on-exec), so the dup2()s into the child's fds 2, 3 and 4
/// can never overwrite one of their own sources.
int high_fd(int fd) {
  if (fd < 0) return -1;
  int h = ::fcntl(fd, F_DUPFD_CLOEXEC, 10);
  ::close(fd);
  return h;
}

std::mutex g_ver_mu;
std::string g_api_version, g_drv_version;

}  // namespace

NpuRuntime discover_runtime() {
  NpuRuntime rt;
  const std::string dir = exe_dir();
  std::string looked_worker, looked_lib;

  std::vector<std::string> workers;
  if (std::string e = env("ORION_NPU_WORKER"); !e.empty()) workers.push_back(e);
  else {
    if (!dir.empty()) {
      workers.push_back(dir + "/orion-npu");
      workers.push_back(dir + "/../npu/orion-npu");   // a build tree
    }
    workers.push_back("/opt/orion/bin/orion-npu");
  }
  for (const auto& w : workers) {
    if (is_file(w, true)) {
      rt.worker = w;
      break;
    }
    looked_worker += (looked_worker.empty() ? "" : ", ") + w;
  }

  std::vector<std::string> libs;
  if (std::string e = env("ORION_RKNN_LIB"); !e.empty()) libs.push_back(e);
  else {
    if (!dir.empty()) libs.push_back(dir + "/../lib/librknnrt.so");
    for (const char* d : {"/opt/orion/lib", "/usr/lib", "/usr/lib/aarch64-linux-gnu", "/usr/local/lib", "/lib"})
      libs.push_back(std::string(d) + "/librknnrt.so");
  }
  for (const auto& l : libs) {
    if (is_file(l, false)) {
      rt.library = l;
      break;
    }
    looked_lib += (looked_lib.empty() ? "" : ", ") + l;
  }
  rt.mock = rt.library.find("mockrknnrt") != std::string::npos;

  // The Rockchip NPU driver registers as the platform driver "RKNPU" (built in or as rknpu.ko).
  for (const char* p : {"/sys/bus/platform/drivers/RKNPU", "/sys/module/rknpu", "/sys/class/misc/rknpu",
                        "/sys/kernel/debug/rknpu", "/proc/rknpu"})
    if (fs::exists(p)) rt.device = true;
  if (rt.mock) rt.device = true;
  if (auto load = read_npu_load(); load && !load->empty()) rt.cores = int(load->size());

  if (rt.worker.empty())
    rt.reason = "the NPU worker program orion-npu was not found (looked for " + looked_worker + ")";
  else if (rt.library.empty())
    rt.reason = "Rockchip's runtime library librknnrt.so was not found (looked for " + looked_lib +
                "); see docs/OBJECT_DETECTION.md \"Installing the runtime\"";
  else if (!rt.device)
    rt.reason = "this machine has no Rockchip NPU driver (rknpu): object detection needs an RK3588 board running "
                "the vendor kernel";
  return rt;
}

std::optional<std::vector<int>> parse_npu_load(const std::string& text) {
  std::vector<int> out;
  size_t p = text.find("Core");
  if (p == std::string::npos) {
    // Single-core form: "NPU load:  12%"
    size_t pc = text.find('%');
    size_t c = text.find(':');
    if (pc == std::string::npos || c == std::string::npos || c > pc) return std::nullopt;
    out.push_back(std::clamp(std::atoi(text.c_str() + c + 1), 0, 100));
    return out;
  }
  while (p != std::string::npos && out.size() < 16) {
    size_t c = text.find(':', p);
    if (c == std::string::npos) break;
    out.push_back(std::clamp(std::atoi(text.c_str() + c + 1), 0, 100));
    p = text.find("Core", c);
  }
  if (out.empty()) return std::nullopt;
  return out;
}

std::optional<std::vector<int>> read_npu_load() {
  for (const char* p : {"/sys/kernel/debug/rknpu/load", "/proc/rknpu/load"})
    if (auto t = fs::read_file(p, 4096)) return parse_npu_load(*t);
  return std::nullopt;
}

void note_runtime_versions(const std::string& api, const std::string& drv) {
  std::lock_guard lk(g_ver_mu);
  g_api_version = api;
  g_drv_version = drv;
}

void runtime_versions(std::string& api, std::string& drv) {
  std::lock_guard lk(g_ver_mu);
  api = g_api_version;
  drv = g_drv_version;
}

NpuWorker::~NpuWorker() { stop(); }

bool NpuWorker::start(const NpuRuntime& rt, std::string& err, int timeout_ms) {
  stop();
  if (rt.worker.empty() || rt.library.empty()) {
    err = rt.reason.empty() ? "no NPU runtime" : rt.reason;
    return false;
  }
  int sv[2] = {-1, -1}, pe[2] = {-1, -1};
  int mfd = -1;
  auto fail = [&](const std::string& what) {
    err = what + ": " + std::strerror(errno);
    for (int fd : {sv[0], sv[1], pe[0], pe[1], mfd})
      if (fd >= 0) ::close(fd);
    return false;
  };
  if (::socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, sv) != 0) return fail("socketpair");
  sv[0] = high_fd(sv[0]);
  sv[1] = high_fd(sv[1]);
  if (::pipe2(pe, O_CLOEXEC) != 0) return fail("pipe");
  pe[0] = high_fd(pe[0]);
  pe[1] = high_fd(pe[1]);
  mfd = high_fd(::memfd_create("orion-npu", MFD_CLOEXEC));
  if (sv[0] < 0 || sv[1] < 0 || pe[0] < 0 || pe[1] < 0 || mfd < 0) return fail("file descriptors");
  if (::ftruncate(mfd, ORION_NPU_SHM_BYTES) != 0) return fail("ftruncate");
  void* m = ::mmap(nullptr, ORION_NPU_SHM_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, mfd, 0);
  if (m == MAP_FAILED) return fail("mmap");

  posix_spawn_file_actions_t fa;
  posix_spawn_file_actions_init(&fa);
  posix_spawn_file_actions_addopen(&fa, 0, "/dev/null", O_RDONLY, 0);
  posix_spawn_file_actions_adddup2(&fa, pe[1], 2);
  posix_spawn_file_actions_adddup2(&fa, pe[1], 1);
  posix_spawn_file_actions_adddup2(&fa, sv[1], ORION_NPU_SOCKET_FD);
  posix_spawn_file_actions_adddup2(&fa, mfd, ORION_NPU_SHM_FD);
  posix_spawnattr_t at;
  posix_spawnattr_init(&at);
  // The daemon blocks some signals in its threads and ignores SIGPIPE: give the child a clean slate.
  sigset_t none, defs;
  sigemptyset(&none);
  sigemptyset(&defs);
  for (int s : {SIGPIPE, SIGTERM, SIGINT, SIGHUP, SIGQUIT, SIGCHLD}) sigaddset(&defs, s);
  posix_spawnattr_setsigmask(&at, &none);
  posix_spawnattr_setsigdefault(&at, &defs);
  posix_spawnattr_setflags(&at, POSIX_SPAWN_SETSIGMASK | POSIX_SPAWN_SETSIGDEF);
  const char* argv[] = {rt.worker.c_str(), "--lib", rt.library.c_str(), nullptr};
  pid_t pid = -1;
  int rc = ::posix_spawn(&pid, rt.worker.c_str(), &fa, &at, const_cast<char* const*>(argv), environ);
  posix_spawn_file_actions_destroy(&fa);
  posix_spawnattr_destroy(&at);
  ::close(sv[1]);
  ::close(pe[1]);
  sv[1] = pe[1] = -1;
  if (rc != 0) {
    ::munmap(m, ORION_NPU_SHM_BYTES);
    errno = rc;
    return fail("cannot run " + rt.worker);
  }
  ::fcntl(pe[0], F_SETFL, ::fcntl(pe[0], F_GETFL) | O_NONBLOCK);
  pid_ = pid;
  sock_ = sv[0];
  err_fd_ = pe[0];
  shm_fd_ = mfd;
  shm_ = static_cast<uint8_t*>(m);
  seq_ = 0;
  input_bytes_ = 0;
  log_.clear();

  auto reply = std::make_unique<orion_npu_reply>();
  if (!recv_reply(reply.get(), timeout_ms, err)) {
    err = "orion-npu did not start: " + err;
    stop();
    return false;
  }
  library_ = cstr(reply->library, sizeof reply->library);
  if (reply->op != ORION_NPU_OP_HELLO || reply->status != ORION_NPU_OK) {
    err = cstr(reply->error, sizeof reply->error);
    if (err.empty()) err = "orion-npu could not load the runtime library";
    stop();
    return false;
  }
  return true;
}

void NpuWorker::drain_stderr() {
  if (err_fd_ < 0) return;
  char buf[2048];
  for (;;) {
    ssize_t n = ::read(err_fd_, buf, sizeof buf);
    if (n <= 0) break;
    log_.append(buf, size_t(n));
  }
  if (log_.size() > 4096) log_.erase(0, log_.size() - 4096);
}

std::string NpuWorker::take_log() {
  drain_stderr();
  std::string out;
  out.swap(log_);
  while (!out.empty() && (out.back() == '\n' || out.back() == '\r')) out.pop_back();
  return out;
}

bool NpuWorker::recv_reply(void* reply, int timeout_ms, std::string& err) {
  const int64_t deadline = mono_us() + int64_t(timeout_ms) * 1000;
  for (;;) {
    const int64_t left = deadline - mono_us();
    if (left <= 0) {
      err = "no answer within " + std::to_string(timeout_ms) + " ms";
      return false;
    }
    pollfd p[2] = {{sock_, POLLIN, 0}, {err_fd_, POLLIN, 0}};
    int rc = ::poll(p, 2, int(std::min<int64_t>(left / 1000 + 1, 250)));
    if (rc < 0 && errno != EINTR) {
      err = std::string("poll: ") + std::strerror(errno);
      return false;
    }
    if (rc <= 0) continue;
    if (p[1].revents & POLLIN) drain_stderr();
    if (p[0].revents & POLLIN) {
      ssize_t n = ::recv(sock_, reply, sizeof(orion_npu_reply), 0);
      if (n == ssize_t(sizeof(orion_npu_reply))) {
        const auto* r = static_cast<const orion_npu_reply*>(reply);
        if (r->magic != ORION_NPU_MAGIC || r->version != ORION_NPU_PROTOCOL_VERSION) {
          err = "orion-npu speaks another protocol version (is it from a different Orion release?)";
          return false;
        }
        return true;
      }
      if (n < 0 && errno == EINTR) continue;
      drain_stderr();
      err = n == 0 ? "the worker process ended" : n < 0 ? std::string("recv: ") + std::strerror(errno)
                                                         : "short message from the worker";
      return false;
    }
    if (p[0].revents & (POLLHUP | POLLERR)) {
      drain_stderr();
      err = "the worker process ended";
      return false;
    }
  }
}

bool NpuWorker::transact(const void* req, void* reply, int timeout_ms, std::string& err) {
  if (pid_ <= 0) {
    err = "the worker is not running";
    return false;
  }
  const auto* q = static_cast<const orion_npu_request*>(req);
  for (;;) {
    ssize_t n = ::send(sock_, q, sizeof *q, MSG_NOSIGNAL);
    if (n == ssize_t(sizeof *q)) break;
    if (n < 0 && errno == EINTR) continue;
    err = "the worker process ended";
    kill_worker();
    return false;
  }
  for (;;) {
    if (!recv_reply(reply, timeout_ms, err)) {
      // No answer, or a dead socket: the process is hung or gone. Never leave a hung runtime
      // behind; the caller starts a new worker.
      kill_worker();
      return false;
    }
    const auto* r = static_cast<const orion_npu_reply*>(reply);
    if (r->seq == q->seq && r->op == q->op) return true;
    // A reply to an older request (cannot happen with one request at a time): skip it.
  }
}

bool NpuWorker::load(const std::string& model_path, uint32_t core_mask, NpuModelInfo& info, std::string& err,
                     int timeout_ms) {
  auto q = std::make_unique<orion_npu_request>();
  auto r = std::make_unique<orion_npu_reply>();
  std::memset(q.get(), 0, sizeof *q);
  if (model_path.size() >= sizeof q->path) {
    err = "model path too long";
    return false;
  }
  q->magic = ORION_NPU_MAGIC;
  q->version = ORION_NPU_PROTOCOL_VERSION;
  q->op = ORION_NPU_OP_LOAD;
  q->seq = ++seq_;
  q->core_mask = core_mask;
  std::memcpy(q->path, model_path.c_str(), model_path.size());
  input_bytes_ = 0;
  if (!transact(q.get(), r.get(), timeout_ms, err)) return false;
  if (r->status != ORION_NPU_OK) {
    err = cstr(r->error, sizeof r->error);
    if (err.empty()) err = "the runtime rejected the model";
    return false;
  }
  info = NpuModelInfo{};
  const orion_npu_tensor& in = r->input;
  // The worker describes the input as uint8 NHWC: dims = [1, H, W, C].
  if (in.n_dims != 4 || in.size == 0 || in.size > ORION_NPU_INPUT_MAX) {
    err = "the worker reported an input it cannot serve";
    return false;
  }
  info.in_h = int(in.dims[1]);
  info.in_w = int(in.dims[2]);
  info.in_c = int(in.dims[3]);
  info.input_bytes = in.size;
  const auto dim_ok = [](uint32_t d) { return d >= 1 && d <= ORION_NPU_INPUT_MAX; };
  // Each factor is at most 2^23, so the two-factor product cannot overflow 64 bits.
  const uint64_t plane = uint64_t(in.dims[1]) * in.dims[2];
  if (!dim_ok(in.dims[1]) || !dim_ok(in.dims[2]) || !dim_ok(in.dims[3]) || plane > ORION_NPU_INPUT_MAX ||
      plane * in.dims[3] != info.input_bytes) {
    err = "the worker reported an inconsistent input size";
    return false;
  }
  if (r->n_outputs > ORION_NPU_MAX_OUTPUTS) {
    err = "the worker reported too many outputs";
    return false;
  }
  for (uint32_t i = 0; i < r->n_outputs; ++i) {
    const orion_npu_tensor& t = r->outputs[i];
    NpuTensor o;
    o.name = cstr(t.name, sizeof t.name);
    for (uint32_t d = 0; d < t.n_dims && d < ORION_NPU_MAX_DIMS; ++d) o.dims.push_back(int(t.dims[d]));
    o.fmt = t.fmt == ORION_NPU_FMT_NCHW ? TensorFormat::NCHW : t.fmt == ORION_NPU_FMT_NHWC ? TensorFormat::NHWC
                                                                                          : TensorFormat::Other;
    if (t.out_type != ORION_NPU_T_INT8 && t.out_type != ORION_NPU_T_UINT8 && t.out_type != ORION_NPU_T_FLOAT32) {
      err = "the worker delivers output " + std::to_string(i) + " in an unknown type";
      return false;
    }
    o.type = TensorType(t.out_type);
    o.quantized = t.out_type != ORION_NPU_T_FLOAT32;
    o.zp = t.zp;
    o.scale = t.scale;
    o.elems = t.n_elems;
    o.bytes = t.bytes;
    const size_t elem = o.type == TensorType::Float32 ? 4 : 1;
    if (uint64_t(t.offset) + t.bytes > ORION_NPU_SHM_BYTES || t.offset < ORION_NPU_OUTPUT_OFFSET ||
        o.elems * elem != o.bytes) {
      err = "the worker reported an output outside the shared memory";
      return false;
    }
    o.data = shm_ + t.offset;
    info.outputs.push_back(std::move(o));
  }
  info.api_version = cstr(r->api_version, sizeof r->api_version);
  info.drv_version = cstr(r->drv_version, sizeof r->drv_version);
  info.warning = cstr(r->error, sizeof r->error);   // status OK + text = a warning
  input_bytes_ = info.input_bytes;
  note_runtime_versions(info.api_version, info.drv_version);
  return true;
}

bool NpuWorker::run(uint32_t& infer_us, std::string& err, int timeout_ms) {
  if (input_bytes_ == 0) {
    err = "no model loaded";
    return false;
  }
  // Small on purpose: this runs per frame, the path field is not needed, but the message has a
  // fixed size.
  orion_npu_request q;
  std::memset(&q, 0, sizeof q);
  q.magic = ORION_NPU_MAGIC;
  q.version = ORION_NPU_PROTOCOL_VERSION;
  q.op = ORION_NPU_OP_RUN;
  q.seq = ++seq_;
  q.input_bytes = uint32_t(input_bytes_);
  static thread_local orion_npu_reply r;
  if (!transact(&q, &r, timeout_ms, err)) return false;
  if (r.status != ORION_NPU_OK) {
    err = cstr(r.error, sizeof r.error);
    if (err.empty()) err = "inference failed";
    return false;
  }
  infer_us = r.infer_us;
  return true;
}

void NpuWorker::kill_worker() {
  if (pid_ <= 0) return;
  ::kill(pid_, SIGKILL);
  int st = 0;
  while (::waitpid(pid_, &st, 0) < 0 && errno == EINTR) {
  }
  pid_ = -1;
  input_bytes_ = 0;
  drain_stderr();
}

void NpuWorker::stop() {
  if (pid_ > 0) {
    // Ask politely (the runtime releases the NPU context), then make sure.
    orion_npu_request q;
    std::memset(&q, 0, sizeof q);
    q.magic = ORION_NPU_MAGIC;
    q.version = ORION_NPU_PROTOCOL_VERSION;
    q.op = ORION_NPU_OP_QUIT;
    q.seq = ++seq_;
    (void)::send(sock_, &q, sizeof q, MSG_NOSIGNAL | MSG_DONTWAIT);
    const int64_t deadline = mono_us() + 500'000;
    int st = 0;
    bool gone = false;
    while (mono_us() < deadline) {
      pid_t w = ::waitpid(pid_, &st, WNOHANG);
      if (w == pid_ || (w < 0 && errno != EINTR)) {
        gone = true;
        break;
      }
      ::usleep(5000);
    }
    if (!gone) {
      ::kill(pid_, SIGKILL);
      while (::waitpid(pid_, &st, 0) < 0 && errno == EINTR) {
      }
    }
    pid_ = -1;
  }
  drain_stderr();
  if (shm_) ::munmap(shm_, ORION_NPU_SHM_BYTES);
  shm_ = nullptr;
  for (int* fd : {&sock_, &err_fd_, &shm_fd_}) {
    if (*fd >= 0) ::close(*fd);
    *fd = -1;
  }
  input_bytes_ = 0;
}

}  // namespace orion::objdet
