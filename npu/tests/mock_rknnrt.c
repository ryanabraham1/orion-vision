/* libmockrknnrt.so: a stand-in for Rockchip's librknnrt.so, for machines without an NPU (the
 * development machine, CI). It exports the same C functions with the same struct layouts
 * (src/rknn_abi.h) and produces output tensors in the layouts Rockchip's YOLO export produces, so
 * orion-npu and everything above it run unchanged.
 *
 * Its "model" is a text file:
 *
 *   MOCKRKNN 1
 *   layout yolov8            yolov8 (also YOLO11) or yolov5
 *   input 640 640 3          width height channels
 *   classes 2
 *   reg 16                   yolov8: DFL bins per box side
 *   score_sum 1              yolov8: 1 = three tensors per stride (9 outputs), 0 = two (6 outputs)
 *   quant 1                  1 = int8 affine tensors, 0 = float
 *   delay_ms 15              time rknn_run takes
 *   mode fixed               fixed: the `box` lines below. bright: one box of class 0 around all
 *                            input pixels >= 200 in channel 0 (proves the image got here)
 *   box 0 100 120 180 200 0.9      class x1 y1 x2 y2 score, model-input pixels
 *   fail_run_at 5            rknn_run fails on its 5th call (once)
 *   crash_at 7               the process aborts in its 7th rknn_run
 *   hang_at 9                rknn_run never returns on its 9th call
 *   reject_prealloc 1        rknn_outputs_get refuses caller-provided buffers
 *
 * ORION_MOCK_NPU_LOG=<file>: append one line per rknn_init / rknn_set_core_mask (tests read it). */
#define _GNU_SOURCE
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "rknn_abi.h"

#define MAX_BOXES 64
#define MAX_OUT 9

typedef struct {
  int cls;
  float x1, y1, x2, y2, score;
} mbox;

typedef struct {
  int v5;
  int w, h, c;
  int classes, reg, score_sum, quant;
  int delay_ms, bright;
  int fail_run_at, crash_at, hang_at, reject_prealloc;
  int n_boxes;
  mbox boxes[MAX_BOXES];
  int n_out;
  int out_ch[MAX_OUT], out_h[MAX_OUT], out_w[MAX_OUT];
  float out_scale[MAX_OUT];
  int out_zp[MAX_OUT];
  float* out[MAX_OUT]; /* real-valued tensors, NCHW */
  const uint8_t* input;
  int runs;
  int core_mask;
} mctx;

static const int kStrides[3] = {8, 16, 32};
static const float kAnchors[3][3][2] = {
    {{10, 13}, {16, 30}, {33, 23}}, {{30, 61}, {62, 45}, {59, 119}}, {{116, 90}, {156, 198}, {373, 326}}};

static void mock_log(const char* fmt, int a, int b) {
  const char* p = getenv("ORION_MOCK_NPU_LOG");
  if (!p || !*p) return;
  FILE* f = fopen(p, "a");
  if (!f) return;
  fprintf(f, fmt, a, b);
  fclose(f);
}

static int parse(mctx* m, const char* text, size_t size) {
  char* buf = malloc(size + 1);
  if (!buf) return -4;
  memcpy(buf, text, size);
  buf[size] = 0;
  if (strncmp(buf, "MOCKRKNN 1", 10) != 0) {
    free(buf);
    return -6;
  }
  m->w = m->h = 640, m->c = 3, m->classes = 1, m->reg = 16, m->score_sum = 1, m->quant = 1;
  char* save = NULL;
  for (char* line = strtok_r(buf, "\n", &save); line; line = strtok_r(NULL, "\n", &save)) {
    char key[32], sval[32];
    int a, b, c;
    mbox bx;
    if (sscanf(line, "layout %31s", sval) == 1) m->v5 = !strcmp(sval, "yolov5");
    else if (sscanf(line, "input %d %d %d", &a, &b, &c) == 3) m->w = a, m->h = b, m->c = c;
    else if (sscanf(line, "mode %31s", sval) == 1) m->bright = !strcmp(sval, "bright");
    else if (sscanf(line, "box %d %f %f %f %f %f", &bx.cls, &bx.x1, &bx.y1, &bx.x2, &bx.y2, &bx.score) == 6) {
      if (m->n_boxes < MAX_BOXES) m->boxes[m->n_boxes++] = bx;
    } else if (sscanf(line, "%31s %d", key, &a) == 2) {
      if (!strcmp(key, "classes")) m->classes = a;
      else if (!strcmp(key, "reg")) m->reg = a;
      else if (!strcmp(key, "score_sum")) m->score_sum = a;
      else if (!strcmp(key, "quant")) m->quant = a;
      else if (!strcmp(key, "delay_ms")) m->delay_ms = a;
      else if (!strcmp(key, "fail_run_at")) m->fail_run_at = a;
      else if (!strcmp(key, "crash_at")) m->crash_at = a;
      else if (!strcmp(key, "hang_at")) m->hang_at = a;
      else if (!strcmp(key, "reject_prealloc")) m->reject_prealloc = a;
    }
  }
  free(buf);
  if (m->w < 32 || m->h < 32 || m->w % 32 || m->h % 32 || (m->c != 1 && m->c != 3) || m->classes < 1 ||
      m->classes > 256 || m->reg < 2 || m->reg > 32)
    return -6;
  int n = 0;
  for (int s = 0; s < 3; ++s) {
    const int gh = m->h / kStrides[s], gw = m->w / kStrides[s];
    if (m->v5) {
      m->out_ch[n] = 3 * (5 + m->classes), m->out_h[n] = gh, m->out_w[n] = gw;
      m->out_scale[n] = 1.0f / 255.0f, m->out_zp[n] = -128;
      ++n;
    } else {
      m->out_ch[n] = 4 * m->reg, m->out_h[n] = gh, m->out_w[n] = gw;
      m->out_scale[n] = 0.1f, m->out_zp[n] = 0;
      ++n;
      m->out_ch[n] = m->classes, m->out_h[n] = gh, m->out_w[n] = gw;
      m->out_scale[n] = 1.0f / 255.0f, m->out_zp[n] = -128;
      ++n;
      if (m->score_sum) {
        m->out_ch[n] = 1, m->out_h[n] = gh, m->out_w[n] = gw;
        m->out_scale[n] = 1.0f / 255.0f, m->out_zp[n] = -128;
        ++n;
      }
    }
  }
  m->n_out = n;
  for (int i = 0; i < n; ++i) {
    m->out[i] = calloc((size_t)m->out_ch[i] * m->out_h[i] * m->out_w[i], sizeof(float));
    if (!m->out[i]) return -4;
  }
  return 0;
}

static float* at(mctx* m, int o, int ch, int i, int j) {
  return &m->out[o][((size_t)ch * m->out_h[o] + i) * m->out_w[o] + j];
}

static void put_v8(mctx* m, const mbox* b) {
  const float cx = 0.5f * (b->x1 + b->x2), cy = 0.5f * (b->y1 + b->y2);
  const int per = m->score_sum ? 3 : 2;
  for (int s = 0; s < 3; ++s) {
    const int st = kStrides[s], gh = m->h / st, gw = m->w / st;
    int j = (int)floorf(cx / st), i = (int)floorf(cy / st);
    if (j < 0) j = 0;
    if (i < 0) i = 0;
    if (j >= gw) j = gw - 1;
    if (i >= gh) i = gh - 1;
    const float d[4] = {(j + 0.5f) - b->x1 / st, (i + 0.5f) - b->y1 / st, b->x2 / st - (j + 0.5f), b->y2 / st - (i + 0.5f)};
    int fits = 1;
    for (int k = 0; k < 4; ++k)
      if (d[k] < 0 || d[k] > m->reg - 1) fits = 0;
    if (!fits && s < 2) continue; /* try a coarser stride */
    const int ob = s * per;
    for (int k = 0; k < 4; ++k) {
      float dk = d[k] < 0 ? 0 : (d[k] > m->reg - 1 ? (float)(m->reg - 1) : d[k]);
      int lo = (int)floorf(dk);
      if (lo > m->reg - 2) lo = m->reg - 2;
      const float frac = dk - lo;
      for (int bin = 0; bin < m->reg; ++bin) {
        float wgt = bin == lo ? 1.0f - frac : (bin == lo + 1 ? frac : 0.0f);
        float logit = wgt > 1e-5f ? logf(wgt) : -12.7f;
        if (logit < -12.7f) logit = -12.7f;
        *at(m, ob, k * m->reg + bin, i, j) = logit;
      }
    }
    if (b->cls >= 0 && b->cls < m->classes) *at(m, ob + 1, b->cls, i, j) = b->score;
    if (m->score_sum) *at(m, ob + 2, 0, i, j) = b->score;
    return;
  }
}

static void put_v5(mctx* m, const mbox* b) {
  const float cx = 0.5f * (b->x1 + b->x2), cy = 0.5f * (b->y1 + b->y2), w = b->x2 - b->x1, h = b->y2 - b->y1;
  int bs = 2, ba = 2;
  float best = 1e9f;
  for (int s = 0; s < 3; ++s)
    for (int a = 0; a < 3; ++a) {
      const float aw = kAnchors[s][a][0], ah = kAnchors[s][a][1];
      if (w > 4 * aw || h > 4 * ah) continue;
      const float cost = fabsf(logf(w / aw)) + fabsf(logf(h / ah));
      if (cost < best) best = cost, bs = s, ba = a;
    }
  const int st = kStrides[bs], gh = m->h / st, gw = m->w / st;
  int j = (int)floorf(cx / st), i = (int)floorf(cy / st);
  if (j < 0) j = 0;
  if (i < 0) i = 0;
  if (j >= gw) j = gw - 1;
  if (i >= gh) i = gh - 1;
  const int base = ba * (5 + m->classes);
  *at(m, bs, base + 0, i, j) = ((cx / st - j) + 0.5f) / 2;
  *at(m, bs, base + 1, i, j) = ((cy / st - i) + 0.5f) / 2;
  float vw = sqrtf(w / kAnchors[bs][ba][0]) / 2, vh = sqrtf(h / kAnchors[bs][ba][1]) / 2;
  *at(m, bs, base + 2, i, j) = vw > 1 ? 1 : vw;
  *at(m, bs, base + 3, i, j) = vh > 1 ? 1 : vh;
  *at(m, bs, base + 4, i, j) = 1.0f;
  if (b->cls >= 0 && b->cls < m->classes) *at(m, bs, base + 5 + b->cls, i, j) = b->score;
}

static void render(mctx* m) {
  for (int i = 0; i < m->n_out; ++i) memset(m->out[i], 0, sizeof(float) * (size_t)m->out_ch[i] * m->out_h[i] * m->out_w[i]);
  mbox bright;
  const mbox* boxes = m->boxes;
  int n = m->n_boxes;
  if (m->bright) {
    int x1 = m->w, y1 = m->h, x2 = -1, y2 = -1;
    for (int y = 0; y < m->h; ++y)
      for (int x = 0; x < m->w; ++x)
        if (m->input && m->input[((size_t)y * m->w + x) * m->c] >= 200) {
          if (x < x1) x1 = x;
          if (x > x2) x2 = x;
          if (y < y1) y1 = y;
          if (y > y2) y2 = y;
        }
    n = 0;
    if (x2 >= x1 && y2 >= y1) {
      bright.cls = 0, bright.x1 = (float)x1, bright.y1 = (float)y1, bright.x2 = (float)x2 + 1, bright.y2 = (float)y2 + 1;
      bright.score = 0.9f;
      boxes = &bright;
      n = 1;
    }
  }
  for (int k = 0; k < n; ++k) {
    if (m->v5) put_v5(m, &boxes[k]);
    else put_v8(m, &boxes[k]);
  }
}

/* ---- the RKNN API ---------------------------------------------------------------------------- */

__attribute__((visibility("default"))) int rknn_init(orn_rknn_context* ctx, void* model, uint32_t size, uint32_t flag,
                                                      void* extend) {
  (void)flag;
  (void)extend;
  if (!ctx || !model || size == 0) return -5;
  mctx* m = calloc(1, sizeof *m);
  if (!m) return -4;
  int rc = parse(m, model, size);
  if (rc != 0) {
    free(m);
    return rc;
  }
  *ctx = (orn_rknn_context)(uintptr_t)m;
  mock_log("init pid=%d outputs=%d\n", (int)getpid(), m->n_out);
  return 0;
}

__attribute__((visibility("default"))) int rknn_destroy(orn_rknn_context ctx) {
  mctx* m = (mctx*)(uintptr_t)ctx;
  if (!m) return -7;
  for (int i = 0; i < m->n_out; ++i) free(m->out[i]);
  free(m);
  return 0;
}

__attribute__((visibility("default"))) int rknn_set_core_mask(orn_rknn_context ctx, int core_mask) {
  mctx* m = (mctx*)(uintptr_t)ctx;
  if (!m) return -7;
  m->core_mask = core_mask;
  mock_log("core_mask pid=%d mask=%d\n", (int)getpid(), core_mask);
  return 0;
}

__attribute__((visibility("default"))) int rknn_query(orn_rknn_context ctx, int cmd, void* info, uint32_t size) {
  mctx* m = (mctx*)(uintptr_t)ctx;
  if (!m) return -7;
  if (cmd == ORN_RKNN_QUERY_IN_OUT_NUM) {
    if (size != sizeof(orn_rknn_input_output_num)) return -5;
    orn_rknn_input_output_num* io = info;
    io->n_input = 1;
    io->n_output = (uint32_t)m->n_out;
    return 0;
  }
  if (cmd == ORN_RKNN_QUERY_SDK_VERSION) {
    if (size != sizeof(orn_rknn_sdk_version)) return -5;
    orn_rknn_sdk_version* v = info;
    snprintf(v->api_version, sizeof v->api_version, "2.3.2 (mock)");
    snprintf(v->drv_version, sizeof v->drv_version, "0.9.8 (mock)");
    return 0;
  }
  if (cmd == ORN_RKNN_QUERY_INPUT_ATTR || cmd == ORN_RKNN_QUERY_OUTPUT_ATTR) {
    if (size != sizeof(orn_rknn_tensor_attr)) return -5;
    orn_rknn_tensor_attr* a = info;
    const uint32_t idx = a->index;
    memset(a, 0, sizeof *a);
    a->index = idx;
    a->n_dims = 4;
    if (cmd == ORN_RKNN_QUERY_INPUT_ATTR) {
      if (idx != 0) return -5;
      a->dims[0] = 1, a->dims[1] = (uint32_t)m->h, a->dims[2] = (uint32_t)m->w, a->dims[3] = (uint32_t)m->c;
      a->fmt = ORN_RKNN_TENSOR_NHWC;
      a->n_elems = (uint32_t)(m->h * m->w * m->c);
      a->scale = 1.0f / 255.0f, a->zp = -128;
      snprintf(a->name, sizeof a->name, "images");
    } else {
      if ((int)idx >= m->n_out) return -5;
      a->dims[0] = 1, a->dims[1] = (uint32_t)m->out_ch[idx], a->dims[2] = (uint32_t)m->out_h[idx];
      a->dims[3] = (uint32_t)m->out_w[idx];
      a->fmt = ORN_RKNN_TENSOR_NCHW;
      a->n_elems = (uint32_t)(m->out_ch[idx] * m->out_h[idx] * m->out_w[idx]);
      a->scale = m->out_scale[idx], a->zp = m->out_zp[idx];
      snprintf(a->name, sizeof a->name, "out%u", idx);
    }
    if (m->quant) {
      a->type = ORN_RKNN_TENSOR_INT8, a->qnt_type = ORN_RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC, a->size = a->n_elems;
    } else {
      a->type = ORN_RKNN_TENSOR_FLOAT16, a->qnt_type = ORN_RKNN_TENSOR_QNT_NONE, a->size = a->n_elems * 2;
      a->scale = 1, a->zp = 0;
    }
    return 0;
  }
  return -5;
}

__attribute__((visibility("default"))) int rknn_inputs_set(orn_rknn_context ctx, uint32_t n, orn_rknn_input inputs[]) {
  mctx* m = (mctx*)(uintptr_t)ctx;
  if (!m) return -7;
  if (n != 1 || !inputs || !inputs[0].buf || inputs[0].index != 0) return -8;
  if (inputs[0].type != ORN_RKNN_TENSOR_UINT8 || inputs[0].fmt != ORN_RKNN_TENSOR_NHWC || inputs[0].pass_through) return -8;
  if (inputs[0].size != (uint32_t)(m->w * m->h * m->c)) return -8;
  m->input = inputs[0].buf;
  return 0;
}

__attribute__((visibility("default"))) int rknn_run(orn_rknn_context ctx, void* extend) {
  (void)extend;
  mctx* m = (mctx*)(uintptr_t)ctx;
  if (!m) return -7;
  if (!m->input) return -8;
  ++m->runs;
  if (m->crash_at && m->runs == m->crash_at) abort();
  if (m->hang_at && m->runs == m->hang_at)
    for (;;) pause();
  if (m->delay_ms > 0) {
    struct timespec ts = {m->delay_ms / 1000, (long)(m->delay_ms % 1000) * 1000000L};
    nanosleep(&ts, NULL);
  }
  if (m->fail_run_at && m->runs == m->fail_run_at) return -1;
  render(m);
  return 0;
}

__attribute__((visibility("default"))) int rknn_outputs_get(orn_rknn_context ctx, uint32_t n, orn_rknn_output outputs[],
                                                             void* extend) {
  (void)extend;
  mctx* m = (mctx*)(uintptr_t)ctx;
  if (!m) return -7;
  if ((int)n != m->n_out || !outputs) return -9;
  for (uint32_t i = 0; i < n; ++i) {
    const uint32_t elems = (uint32_t)(m->out_ch[i] * m->out_h[i] * m->out_w[i]);
    const int as_float = outputs[i].want_float || !m->quant;
    const uint32_t need = as_float ? elems * 4 : elems;
    if (outputs[i].is_prealloc) {
      if (m->reject_prealloc) return -5;
      if (!outputs[i].buf || outputs[i].size < need) return -9;
    } else {
      outputs[i].buf = malloc(need);
      if (!outputs[i].buf) return -4;
    }
    outputs[i].size = need;
    outputs[i].index = i;
    if (as_float) {
      /* Quantized tensors handed out as float carry the quantization error, like the real runtime. */
      float* dst = outputs[i].buf;
      for (uint32_t k = 0; k < elems; ++k) {
        float v = m->out[i][k];
        if (m->quant) {
          long q = lroundf(v / m->out_scale[i]) + m->out_zp[i];
          q = q < -128 ? -128 : (q > 127 ? 127 : q);
          v = (float)(q - m->out_zp[i]) * m->out_scale[i];
        }
        dst[k] = v;
      }
    } else {
      int8_t* dst = outputs[i].buf;
      for (uint32_t k = 0; k < elems; ++k) {
        long q = lroundf(m->out[i][k] / m->out_scale[i]) + m->out_zp[i];
        dst[k] = (int8_t)(q < -128 ? -128 : (q > 127 ? 127 : q));
      }
    }
  }
  return 0;
}

__attribute__((visibility("default"))) int rknn_outputs_release(orn_rknn_context ctx, uint32_t n, orn_rknn_output outputs[]) {
  (void)ctx;
  for (uint32_t i = 0; i < n; ++i)
    if (outputs && !outputs[i].is_prealloc) {
      free(outputs[i].buf);
      outputs[i].buf = NULL;
    }
  return 0;
}
