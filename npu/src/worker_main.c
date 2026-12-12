/* orion-npu: runs one RKNN model instance for oriond (see include/orion/npu_protocol.h).
 *
 *   orion-npu --lib /opt/orion/lib/librknnrt.so
 *
 * It exists as a separate program for two reasons: Rockchip's runtime is a closed-source glibc
 * shared library, which the statically linked oriond cannot load; and a crash or hang inside it
 * must not take the AprilTag pipeline down. Plain C on purpose: the runtime brings its own
 * libstdc++, and this program adds no second C++ runtime to the process. */
#define _GNU_SOURCE
#include <dirent.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "orion/npu_protocol.h"
#include "rknn_abi.h"

static struct {
  void* handle;
  orn_rknn_init_fn init;
  orn_rknn_destroy_fn destroy;
  orn_rknn_query_fn query;
  orn_rknn_inputs_set_fn inputs_set;
  orn_rknn_run_fn run;
  orn_rknn_outputs_get_fn outputs_get;
  orn_rknn_outputs_release_fn outputs_release;
  orn_rknn_set_core_mask_fn set_core_mask; /* optional */
} rt;

static struct {
  int loaded;
  orn_rknn_context ctx;
  void* model;
  uint32_t input_bytes;
  uint32_t n_outputs;
  orion_npu_tensor outputs[ORION_NPU_MAX_OUTPUTS];
  int prealloc; /* 1: the runtime writes outputs straight into the shared memory */
} st;

static uint8_t* shm;
static int sock_fd = ORION_NPU_SOCKET_FD;

static void logf_(const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  fputs("orion-npu: ", stderr);
  vfprintf(stderr, fmt, ap);
  fputc('\n', stderr);
  va_end(ap);
}

static void set_error(orion_npu_reply* r, int status, int code, const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(r->error, sizeof r->error, fmt, ap);
  va_end(ap);
  r->status = status;
  r->runtime_code = code;
}

static const char* rknn_error_name(int code) {
  switch (code) {
    case -1: return "failed";
    case -2: return "timeout";
    case -3: return "NPU device unavailable";
    case -4: return "out of memory";
    case -5: return "invalid parameter";
    case -6: return "invalid model";
    case -7: return "invalid context";
    case -8: return "invalid input";
    case -9: return "invalid output";
    case -10: return "runtime and NPU driver versions do not match";
    case -11: return "pre-compiled model not compatible with this driver";
    case -12: return "model optimization level not compatible with this driver";
    case -13: return "model was converted for a different chip";
    default: return "error";
  }
}

static int64_t now_us(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}

static int send_reply(const orion_npu_reply* r) {
  for (;;) {
    ssize_t n = send(sock_fd, r, sizeof *r, MSG_NOSIGNAL);
    if (n == (ssize_t)sizeof *r) return 0;
    if (n < 0 && errno == EINTR) continue;
    return -1;
  }
}

/* Close every descriptor oriond did not mean to give us (camera devices, sockets): a leaked
 * camera descriptor would keep the device open after oriond closed it. */
static void close_stray_fds(int keep_a, int keep_b) {
  DIR* d = opendir("/proc/self/fd");
  if (!d) {
    for (int fd = 3; fd < 1024; ++fd)
      if (fd != keep_a && fd != keep_b) close(fd);
    return;
  }
  int dfd = dirfd(d);
  int to_close[1024];
  int n = 0;
  struct dirent* e;
  while ((e = readdir(d)) != NULL) {
    if (e->d_name[0] < '0' || e->d_name[0] > '9') continue;
    int fd = atoi(e->d_name);
    if (fd > 2 && fd != keep_a && fd != keep_b && fd != dfd && n < 1024) to_close[n++] = fd;
  }
  closedir(d);
  for (int i = 0; i < n; ++i) close(to_close[i]);
}

static int load_library(const char* path, orion_npu_reply* r) {
  rt.handle = dlopen(path, RTLD_NOW | RTLD_LOCAL);
  if (!rt.handle) {
    const char* e = dlerror();
    set_error(r, ORION_NPU_ERR_LIBRARY, 0, "cannot load %s: %s", path, e ? e : "unknown error");
    return -1;
  }
#define SYM(field, name)                                                                           \
  do {                                                                                             \
    *(void**)(&rt.field) = dlsym(rt.handle, name);                                                 \
    if (!rt.field) {                                                                               \
      set_error(r, ORION_NPU_ERR_LIBRARY, 0, "%s has no symbol %s (not an RKNN runtime?)", path, name); \
      return -1;                                                                                   \
    }                                                                                              \
  } while (0)
  SYM(init, "rknn_init");
  SYM(destroy, "rknn_destroy");
  SYM(query, "rknn_query");
  SYM(inputs_set, "rknn_inputs_set");
  SYM(run, "rknn_run");
  SYM(outputs_get, "rknn_outputs_get");
  SYM(outputs_release, "rknn_outputs_release");
#undef SYM
  *(void**)(&rt.set_core_mask) = dlsym(rt.handle, "rknn_set_core_mask");
  return 0;
}

static void unload_model(void) {
  if (st.loaded) rt.destroy(st.ctx);
  free(st.model);
  memset(&st, 0, sizeof st);
}

static void* read_file(const char* path, uint32_t* size, orion_npu_reply* r) {
  int fd = open(path, O_RDONLY | O_CLOEXEC);
  if (fd < 0) {
    set_error(r, ORION_NPU_ERR_MODEL, 0, "cannot open model %s: %s", path, strerror(errno));
    return NULL;
  }
  struct stat sb;
  if (fstat(fd, &sb) != 0 || sb.st_size <= 0 || sb.st_size > (off_t)(512u << 20)) {
    set_error(r, ORION_NPU_ERR_MODEL, 0, "model %s is empty or too large", path);
    close(fd);
    return NULL;
  }
  uint8_t* buf = malloc((size_t)sb.st_size);
  if (!buf) {
    set_error(r, ORION_NPU_ERR_MODEL, 0, "out of memory reading the model");
    close(fd);
    return NULL;
  }
  size_t got = 0;
  while (got < (size_t)sb.st_size) {
    ssize_t n = read(fd, buf + got, (size_t)sb.st_size - got);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) break;
    got += (size_t)n;
  }
  close(fd);
  if (got != (size_t)sb.st_size) {
    set_error(r, ORION_NPU_ERR_MODEL, 0, "short read of model %s", path);
    free(buf);
    return NULL;
  }
  *size = (uint32_t)got;
  return buf;
}

static void copy_attr(orion_npu_tensor* t, const orn_rknn_tensor_attr* a) {
  memset(t, 0, sizeof *t);
  t->n_dims = a->n_dims;
  for (uint32_t i = 0; i < a->n_dims && i < ORION_NPU_MAX_DIMS; ++i) t->dims[i] = a->dims[i];
  t->n_elems = a->n_elems;
  t->size = a->size;
  t->fmt = a->fmt;
  t->type = a->type;
  t->qnt_type = a->qnt_type;
  t->zp = a->zp;
  t->scale = a->scale;
  snprintf(t->name, sizeof t->name, "%.*s", (int)sizeof t->name - 1, a->name);
}

static void handle_load(const orion_npu_request* q, orion_npu_reply* r) {
  unload_model();
  char path[sizeof q->path + 1];
  memcpy(path, q->path, sizeof q->path);
  path[sizeof q->path] = 0;

  uint32_t size = 0;
  st.model = read_file(path, &size, r);
  if (!st.model) return;

  int ret = rt.init(&st.ctx, st.model, size, 0, NULL);
  if (ret < 0) {
    set_error(r, ORION_NPU_ERR_MODEL, ret, "the runtime rejected the model: %s (rknn_init = %d)", rknn_error_name(ret), ret);
    free(st.model);
    st.model = NULL;
    return;
  }
  st.loaded = 1;

  char warning[160] = "";
  if (q->core_mask) {
    if (!rt.set_core_mask) {
      snprintf(warning, sizeof warning, "runtime has no rknn_set_core_mask; NPU core not pinned");
    } else if ((ret = rt.set_core_mask(st.ctx, (int)q->core_mask)) < 0) {
      snprintf(warning, sizeof warning, "could not pin NPU core mask %u (rknn_set_core_mask = %d)", q->core_mask, ret);
    }
  }

  orn_rknn_sdk_version ver;
  memset(&ver, 0, sizeof ver);
  if (rt.query(st.ctx, ORN_RKNN_QUERY_SDK_VERSION, &ver, sizeof ver) == 0) {
    snprintf(r->api_version, sizeof r->api_version, "%.*s", (int)sizeof r->api_version - 1, ver.api_version);
    snprintf(r->drv_version, sizeof r->drv_version, "%.*s", (int)sizeof r->drv_version - 1, ver.drv_version);
  }

  orn_rknn_input_output_num io;
  memset(&io, 0, sizeof io);
  ret = rt.query(st.ctx, ORN_RKNN_QUERY_IN_OUT_NUM, &io, sizeof io);
  if (ret < 0) {
    set_error(r, ORION_NPU_ERR_MODEL, ret, "cannot query the model's tensors (rknn_query = %d)", ret);
    unload_model();
    return;
  }
  if (io.n_input != 1 || io.n_output < 1 || io.n_output > ORION_NPU_MAX_OUTPUTS) {
    set_error(r, ORION_NPU_ERR_UNSUPPORTED, 0, "model has %u inputs and %u outputs; expected 1 input and 1..%d outputs",
              io.n_input, io.n_output, ORION_NPU_MAX_OUTPUTS);
    unload_model();
    return;
  }

  orn_rknn_tensor_attr a;
  memset(&a, 0, sizeof a);
  a.index = 0;
  ret = rt.query(st.ctx, ORN_RKNN_QUERY_INPUT_ATTR, &a, sizeof a);
  if (ret < 0 || a.n_dims != 4) {
    set_error(r, ORION_NPU_ERR_UNSUPPORTED, ret, "model input is not a 4-dimensional image tensor");
    unload_model();
    return;
  }
  uint32_t h, w, c;
  if (a.fmt == ORN_RKNN_TENSOR_NCHW) {
    c = a.dims[1], h = a.dims[2], w = a.dims[3];
  } else {
    h = a.dims[1], w = a.dims[2], c = a.dims[3];
  }
  uint64_t in_bytes = (uint64_t)h * w * c;
  if (h == 0 || w == 0 || (c != 1 && c != 3) || in_bytes > ORION_NPU_INPUT_MAX) {
    set_error(r, ORION_NPU_ERR_UNSUPPORTED, 0, "unsupported model input %ux%u with %u channels", w, h, c);
    unload_model();
    return;
  }
  /* The input is always fed as uint8 NHWC; describe it that way. */
  copy_attr(&r->input, &a);
  r->input.dims[0] = 1, r->input.dims[1] = h, r->input.dims[2] = w, r->input.dims[3] = c;
  r->input.fmt = ORION_NPU_FMT_NHWC;
  r->input.size = (uint32_t)in_bytes;
  st.input_bytes = (uint32_t)in_bytes;

  uint64_t off = ORION_NPU_OUTPUT_OFFSET;
  for (uint32_t i = 0; i < io.n_output; ++i) {
    memset(&a, 0, sizeof a);
    a.index = i;
    ret = rt.query(st.ctx, ORN_RKNN_QUERY_OUTPUT_ATTR, &a, sizeof a);
    if (ret < 0 || a.n_dims > ORION_NPU_MAX_DIMS || a.n_elems == 0) {
      set_error(r, ORION_NPU_ERR_UNSUPPORTED, ret, "cannot use output tensor %u of the model", i);
      unload_model();
      return;
    }
    orion_npu_tensor* t = &st.outputs[i];
    copy_attr(t, &a);
    const int raw = (a.type == ORN_RKNN_TENSOR_INT8 || a.type == ORN_RKNN_TENSOR_UINT8) &&
                    a.qnt_type == ORN_RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC;
    t->out_type = raw ? a.type : ORION_NPU_T_FLOAT32;
    uint64_t bytes = raw ? (uint64_t)a.n_elems : (uint64_t)a.n_elems * 4;
    off = (off + 63) & ~(uint64_t)63;
    if (off + bytes > (uint64_t)ORION_NPU_OUTPUT_OFFSET + ORION_NPU_OUTPUT_MAX) {
      set_error(r, ORION_NPU_ERR_UNSUPPORTED, 0, "model outputs are too large (%u tensors)", io.n_output);
      unload_model();
      return;
    }
    t->offset = (uint32_t)off;
    t->bytes = (uint32_t)bytes;
    off += bytes;
    r->outputs[i] = *t;
  }
  st.n_outputs = io.n_output;
  st.prealloc = 1;
  r->n_outputs = io.n_output;
  if (warning[0]) snprintf(r->error, sizeof r->error, "%s", warning); /* status stays OK */
}

static void handle_run(const orion_npu_request* q, orion_npu_reply* r) {
  if (!st.loaded) {
    set_error(r, ORION_NPU_ERR_PROTOCOL, 0, "RUN before a model was loaded");
    return;
  }
  if (q->input_bytes != st.input_bytes) {
    set_error(r, ORION_NPU_ERR_PROTOCOL, 0, "input is %u bytes, the model needs %u", q->input_bytes, st.input_bytes);
    return;
  }
  const int64_t t0 = now_us();
  orn_rknn_input in;
  memset(&in, 0, sizeof in);
  in.index = 0;
  in.buf = shm + ORION_NPU_INPUT_OFFSET;
  in.size = st.input_bytes;
  in.pass_through = 0;
  in.type = ORN_RKNN_TENSOR_UINT8;
  in.fmt = ORN_RKNN_TENSOR_NHWC;
  int ret = rt.inputs_set(st.ctx, 1, &in);
  if (ret < 0) {
    set_error(r, ORION_NPU_ERR_RUN, ret, "rknn_inputs_set = %d (%s)", ret, rknn_error_name(ret));
    return;
  }
  ret = rt.run(st.ctx, NULL);
  if (ret < 0) {
    set_error(r, ORION_NPU_ERR_RUN, ret, "rknn_run = %d (%s)", ret, rknn_error_name(ret));
    return;
  }
  orn_rknn_output out[ORION_NPU_MAX_OUTPUTS];
  for (int attempt = 0; attempt < 2; ++attempt) {
    memset(out, 0, sizeof out);
    for (uint32_t i = 0; i < st.n_outputs; ++i) {
      out[i].index = i;
      out[i].want_float = st.outputs[i].out_type == ORION_NPU_T_FLOAT32;
      if (st.prealloc) {
        out[i].is_prealloc = 1;
        out[i].buf = shm + st.outputs[i].offset;
        out[i].size = st.outputs[i].bytes;
      }
    }
    ret = rt.outputs_get(st.ctx, st.n_outputs, out, NULL);
    if (ret >= 0 || !st.prealloc) break;
    /* A runtime that refuses caller-provided buffers: let it allocate, and copy. */
    logf_("rknn_outputs_get with caller buffers failed (%d); copying outputs instead", ret);
    st.prealloc = 0;
  }
  if (ret < 0) {
    set_error(r, ORION_NPU_ERR_RUN, ret, "rknn_outputs_get = %d (%s)", ret, rknn_error_name(ret));
    return;
  }
  if (!st.prealloc) {
    for (uint32_t i = 0; i < st.n_outputs; ++i) {
      if (!out[i].buf || out[i].size < st.outputs[i].bytes) {
        set_error(r, ORION_NPU_ERR_RUN, 0, "output %u has %u bytes, expected %u", i, out[i].size, st.outputs[i].bytes);
        rt.outputs_release(st.ctx, st.n_outputs, out);
        return;
      }
      memcpy(shm + st.outputs[i].offset, out[i].buf, st.outputs[i].bytes);
    }
  }
  rt.outputs_release(st.ctx, st.n_outputs, out);
  r->infer_us = (uint32_t)(now_us() - t0);
}

int main(int argc, char** argv) {
  const char* lib = NULL;
  int shm_fd = ORION_NPU_SHM_FD;
  for (int i = 1; i < argc; ++i) {
    if (!strcmp(argv[i], "--lib") && i + 1 < argc) lib = argv[++i];
    else if (!strcmp(argv[i], "--socket-fd") && i + 1 < argc) sock_fd = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--shm-fd") && i + 1 < argc) shm_fd = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--version")) {
      printf("orion-npu protocol %u\n", ORION_NPU_PROTOCOL_VERSION);
      return 0;
    } else {
      fprintf(stderr, "usage: orion-npu --lib <librknnrt.so>   (started by oriond; not for interactive use)\n");
      return 2;
    }
  }
  if (!lib) {
    fprintf(stderr, "orion-npu: --lib is required\n");
    return 2;
  }
  signal(SIGPIPE, SIG_IGN);
  prctl(PR_SET_PDEATHSIG, SIGKILL); /* die with oriond; if it is already gone, recv() sees the closed socket */
  close_stray_fds(sock_fd, shm_fd);
  dup2(2, 1); /* whatever the runtime prints goes to oriond's log stream */

  struct stat sb;
  if (fstat(shm_fd, &sb) != 0 || sb.st_size < (off_t)ORION_NPU_SHM_BYTES) {
    logf_("shared memory descriptor %d is missing or too small", shm_fd);
    return 3;
  }
  shm = mmap(NULL, ORION_NPU_SHM_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
  if (shm == MAP_FAILED) {
    logf_("cannot map the shared memory: %s", strerror(errno));
    return 3;
  }

  static orion_npu_reply reply_buf; /* a few kB each: static rather than on the stack or the heap */
  static orion_npu_request request_buf;
  orion_npu_reply* r = &reply_buf;
  orion_npu_request* q = &request_buf;
  r->magic = ORION_NPU_MAGIC;
  r->version = ORION_NPU_PROTOCOL_VERSION;
  r->op = ORION_NPU_OP_HELLO;
  snprintf(r->library, sizeof r->library, "%s", lib);
  const int lib_ok = load_library(lib, r) == 0;
  if (send_reply(r) != 0) return 4;
  if (!lib_ok) {
    logf_("%s", r->error);
    return 5;
  }

  for (;;) {
    ssize_t n = recv(sock_fd, q, sizeof *q, 0);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) break; /* oriond closed the socket */
    memset(r, 0, sizeof *r);
    r->magic = ORION_NPU_MAGIC;
    r->version = ORION_NPU_PROTOCOL_VERSION;
    if (n != (ssize_t)sizeof *q || q->magic != ORION_NPU_MAGIC || q->version != ORION_NPU_PROTOCOL_VERSION) {
      set_error(r, ORION_NPU_ERR_PROTOCOL, 0, "malformed request (%zd bytes)", n);
      if (send_reply(r) != 0) break;
      continue;
    }
    r->op = q->op;
    r->seq = q->seq;
    if (q->op == ORION_NPU_OP_QUIT) break;
    if (q->op == ORION_NPU_OP_LOAD) handle_load(q, r);
    else if (q->op == ORION_NPU_OP_RUN) handle_run(q, r);
    else set_error(r, ORION_NPU_ERR_PROTOCOL, 0, "unknown request %u", q->op);
    if (send_reply(r) != 0) break;
  }
  unload_model();
  return 0;
}
