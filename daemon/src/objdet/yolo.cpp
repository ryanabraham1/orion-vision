#include "objdet/yolo.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>

#if defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace orion::objdet {

namespace {

// The anchors of the standard YOLOv5 models (pixels at the model input), strides 8 / 16 / 32.
constexpr float kV5Anchors[3][3][2] = {
    {{10, 13}, {16, 30}, {33, 23}},
    {{30, 61}, {62, 45}, {59, 119}},
    {{116, 90}, {156, 198}, {373, 326}},
};
constexpr size_t kMaxCandidates = 1024;

/// Indexing of a [1, C, H, W] (or [1, H, W, C]) tensor by channel and cell (cell = row * W + col).
struct View {
  const NpuTensor* t = nullptr;
  size_t cs = 0, ps = 0;   // channel stride, cell stride (elements)
  View(const NpuTensor& tensor, int c, int cells) : t(&tensor) {
    if (tensor.fmt == TensorFormat::NHWC) {
      cs = 1;
      ps = size_t(c);
    } else {
      cs = size_t(cells);
      ps = 1;
    }
  }
  size_t idx(int c, size_t cell) const { return size_t(c) * cs + cell * ps; }
  int raw(size_t i) const {   // quantized value as 0..255 (table index)
    return t->type == TensorType::Int8 ? int(static_cast<int8_t>(t->data[i])) + 128 : int(t->data[i]);
  }
  float real(size_t i) const {
    switch (t->type) {
      case TensorType::Int8: return float(int(static_cast<int8_t>(t->data[i])) - t->zp) * t->scale;
      case TensorType::UInt8: return float(int(t->data[i]) - t->zp) * t->scale;
      default: {
        float v;
        std::memcpy(&v, t->data + i * 4, 4);
        return v;
      }
    }
  }
};

/// Smallest stored value whose real value reaches `real_min`.
struct Threshold {
  bool none = false;   // no value of this tensor can reach it
  int q = 0;           // quantized tensors
  float f = 0;         // float tensors
};

Threshold threshold(const NpuTensor& t, float real_min) {
  Threshold th;
  th.f = real_min;
  if (!t.quantized) return th;
  if (!(t.scale > 0)) {
    th.none = true;
    return th;
  }
  const int lo = t.type == TensorType::Int8 ? -128 : 0, hi = t.type == TensorType::Int8 ? 127 : 255;
  const double q = std::ceil(double(real_min) / double(t.scale) + double(t.zp) - 1e-6);
  if (q > hi) th.none = true;
  th.q = int(std::clamp(q, double(lo), double(hi)));
  return th;
}

/// Call hit(k, real value) for every k in [0, n) whose element (at first + k * step) reaches the
/// threshold. Almost every element fails, so the contiguous int8 case skips 16 at a time.
template <class F>
void scan(const NpuTensor& t, size_t first, size_t n, size_t step, const Threshold& th, F&& hit) {
  if (th.none) return;
  if (t.type == TensorType::Int8) {
    const int8_t* p = reinterpret_cast<const int8_t*>(t.data) + first;
    const int8_t q = int8_t(th.q);
    size_t k = 0;
#if defined(__aarch64__)
    if (step == 1) {
      const int8x16_t vq = vdupq_n_s8(q);
      for (; k + 16 <= n; k += 16) {
        if (vmaxvq_u8(vcgeq_s8(vld1q_s8(p + k), vq)) == 0) continue;
        for (size_t i = k; i < k + 16; ++i)
          if (p[i] >= q) hit(i, float(int(p[i]) - t.zp) * t.scale);
      }
    }
#endif
    for (; k < n; ++k) {
      const int8_t v = p[k * step];
      if (v >= q) hit(k, float(int(v) - t.zp) * t.scale);
    }
  } else if (t.type == TensorType::UInt8) {
    const uint8_t* p = t.data + first;
    const uint8_t q = uint8_t(th.q);
    for (size_t k = 0; k < n; ++k) {
      const uint8_t v = p[k * step];
      if (v >= q) hit(k, float(int(v) - t.zp) * t.scale);
    }
  } else {
    const uint8_t* p = t.data + first * 4;
    for (size_t k = 0; k < n; ++k) {
      float v;
      std::memcpy(&v, p + k * step * 4, 4);
      if (v >= th.f) hit(k, v);
    }
  }
}

std::string shape_text(const std::vector<TensorShape>& outs) {
  std::string s;
  for (const auto& o : outs) {
    if (!s.empty()) s += ", ";
    s += o.valid ? "[1," + std::to_string(o.c) + "," + std::to_string(o.h) + "," + std::to_string(o.w) + "]"
                 : std::string("[not 4-D]");
  }
  return s;
}

}  // namespace

TensorShape tensor_shape(const std::vector<int>& dims, TensorFormat fmt) {
  TensorShape s;
  if (dims.size() != 4 || dims[0] != 1) return s;
  if (fmt == TensorFormat::NHWC) {
    s.h = dims[1];
    s.w = dims[2];
    s.c = dims[3];
  } else {
    s.c = dims[1];
    s.h = dims[2];
    s.w = dims[3];
  }
  s.valid = s.c > 0 && s.h > 0 && s.w > 0;
  return s;
}

bool detect_layout(const std::vector<TensorShape>& outs, int in_w, int in_h, YoloLayout& out, std::string& err) {
  out = YoloLayout{};
  const std::string expected =
      "Orion needs the layout Rockchip's YOLO export produces (the same as PhotonVision): YOLOv5 with 3 outputs "
      "[1, 3*(5+classes), H, W], or YOLOv8 / YOLO11 with a box [1, 4*reg, H, W] and a class [1, classes, H, W] "
      "output per stride (6 or 9 outputs)";
  if (outs.empty()) {
    err = "the model has no outputs";
    return false;
  }
  for (const auto& o : outs) {
    if (!o.valid) {
      err = outs.size() == 1
                ? "the model has a single flat output: this is a plain ONNX-style export, which is not supported. " +
                      expected
                : "the model's outputs are not 4-dimensional feature maps. " + expected;
      return false;
    }
  }
  // Group by feature-map size, keeping the model's output order inside a group.
  std::vector<std::pair<std::pair<int, int>, std::vector<int>>> groups;
  for (size_t i = 0; i < outs.size(); ++i) {
    const std::pair<int, int> key{outs[i].h, outs[i].w};
    auto it = std::find_if(groups.begin(), groups.end(), [&](const auto& g) { return g.first == key; });
    if (it == groups.end()) groups.push_back({key, {int(i)}});
    else it->second.push_back(int(i));
  }
  std::stable_sort(groups.begin(), groups.end(), [](const auto& a, const auto& b) {
    return a.first.first * a.first.second > b.first.first * b.first.second;
  });
  const size_t per = groups[0].second.size();
  for (const auto& g : groups) {
    if (g.second.size() != per) {
      err = "the model's outputs (" + shape_text(outs) + ") do not form equal groups per stride. " + expected;
      return false;
    }
  }
  auto fill_geometry = [&](YoloLayout::Branch& b, const TensorShape& s) {
    b.h = s.h;
    b.w = s.w;
    b.stride_x = float(in_w) / float(s.w);
    b.stride_y = float(in_h) / float(s.h);
  };
  if (per == 1) {
    const int c = outs[size_t(groups[0].second[0])].c;
    if (groups.size() != 3 || c % 3 != 0 || c / 3 < 6) {
      err = "the model's outputs (" + shape_text(outs) + ") are not a known YOLO layout. " + expected;
      return false;
    }
    out.kind = YoloLayout::Kind::V5;
    out.num_classes = c / 3 - 5;
    for (const auto& g : groups) {
      const TensorShape& s = outs[size_t(g.second[0])];
      if (s.c != c) {
        err = "the YOLOv5 outputs have different channel counts (" + shape_text(outs) + ")";
        return false;
      }
      YoloLayout::Branch b;
      b.box = g.second[0];
      fill_geometry(b, s);
      out.branches.push_back(b);
    }
    return true;
  }
  if (per == 2 || per == 3) {
    out.kind = YoloLayout::Kind::V8;
    for (const auto& g : groups) {
      YoloLayout::Branch b;
      int i_box = g.second[0], i_cls = g.second[1];
      if (per == 3) {
        b.sum = g.second[2];
        if (outs[size_t(b.sum)].c != 1) {
          // The score-sum tensor is the one with a single channel, wherever it is in the group.
          for (int k = 0; k < 3; ++k)
            if (outs[size_t(g.second[size_t(k)])].c == 1) b.sum = g.second[size_t(k)];
          if (outs[size_t(b.sum)].c != 1) {
            err = "the model's outputs (" + shape_text(outs) + ") are not a known YOLO layout. " + expected;
            return false;
          }
          std::vector<int> rest;
          for (int idx : g.second)
            if (idx != b.sum) rest.push_back(idx);
          i_box = rest[0];
          i_cls = rest[1];
        }
      }
      const int cb = outs[size_t(i_box)].c, cc = outs[size_t(i_cls)].c;
      if (cb % 4 != 0) {
        err = "the box output of the model ([1," + std::to_string(cb) + ",H,W]) is not 4*reg channels. " + expected;
        return false;
      }
      if (out.branches.empty()) {
        out.reg = cb / 4;
        out.num_classes = cc;
      } else if (out.reg != cb / 4 || out.num_classes != cc) {
        err = "the model's strides have different box or class channel counts (" + shape_text(outs) + ")";
        return false;
      }
      b.box = i_box;
      b.cls = i_cls;
      fill_geometry(b, outs[size_t(i_box)]);
      out.branches.push_back(b);
    }
    if (out.reg < 1 || out.reg > 64 || out.num_classes < 1) {
      err = "the model's outputs (" + shape_text(outs) + ") are not a known YOLO layout. " + expected;
      return false;
    }
    return true;
  }
  err = "the model has " + std::to_string(outs.size()) + " outputs (" + shape_text(outs) + "). " + expected;
  return false;
}

float box_iou(const Detection& a, const Detection& b) {
  const float ix = std::min(a.x2, b.x2) - std::max(a.x1, b.x1);
  const float iy = std::min(a.y2, b.y2) - std::max(a.y1, b.y1);
  if (ix <= 0 || iy <= 0) return 0;
  const float inter = ix * iy;
  const float uni = (a.x2 - a.x1) * (a.y2 - a.y1) + (b.x2 - b.x1) * (b.y2 - b.y1) - inter;
  return uni > 0 ? inter / uni : 0;
}

void nms(std::vector<Detection>& dets, float iou_threshold, int max_det) {
  std::sort(dets.begin(), dets.end(), [](const Detection& a, const Detection& b) {
    if (a.score != b.score) return a.score > b.score;
    if (a.cls != b.cls) return a.cls < b.cls;
    if (a.x1 != b.x1) return a.x1 < b.x1;
    if (a.y1 != b.y1) return a.y1 < b.y1;
    if (a.x2 != b.x2) return a.x2 < b.x2;
    return a.y2 < b.y2;
  });
  if (dets.size() > kMaxCandidates) dets.resize(kMaxCandidates);
  size_t kept = 0;
  for (size_t i = 0; i < dets.size() && int(kept) < max_det; ++i) {
    bool keep = true;
    for (size_t k = 0; k < kept; ++k) {
      if (dets[k].cls == dets[i].cls && box_iou(dets[k], dets[i]) > iou_threshold) {
        keep = false;
        break;
      }
    }
    if (keep) dets[kept++] = dets[i];
  }
  dets.resize(kept);
}

bool YoloDecoder::configure(const NpuModelInfo& info, std::string& err) {
  std::vector<TensorShape> shapes;
  for (const auto& t : info.outputs) shapes.push_back(tensor_shape(t.dims, t.fmt));
  if (!detect_layout(shapes, info.in_w, info.in_h, layout_, err)) return false;
  for (size_t i = 0; i < info.outputs.size(); ++i) {
    const auto& t = info.outputs[i];
    if (size_t(shapes[i].c) * size_t(shapes[i].h) * size_t(shapes[i].w) != t.elems) {
      err = "output " + std::to_string(i) + " has " + std::to_string(t.elems) + " elements, its shape says otherwise";
      return false;
    }
  }
  if (layout_.kind == YoloLayout::Kind::V5 && layout_.branches.size() != 3) {
    err = "YOLOv5 models with " + std::to_string(layout_.branches.size()) + " strides are not supported";
    return false;
  }
  quantized_ = !info.outputs.empty() && info.outputs[0].quantized;
  exp_.assign(info.outputs.size(), {});
  exp_scale_.assign(info.outputs.size(), 0.0f);
  exp_zp_.assign(info.outputs.size(), 0);
  allowed_.clear();
  allowed_key_.assign(1, -1);   // never equals a real class list: forces a rebuild
  return true;
}

const float* YoloDecoder::exp_table(const NpuTensor& t, int ti) {
  auto& tab = exp_[size_t(ti)];
  if (tab.size() == 256 && exp_scale_[size_t(ti)] == t.scale && exp_zp_[size_t(ti)] == t.zp) return tab.data();
  tab.resize(256);
  for (int r = 0; r < 256; ++r) {
    const int q = t.type == TensorType::Int8 ? r - 128 : r;
    tab[size_t(r)] = std::exp(float(q - t.zp) * t.scale);
  }
  exp_scale_[size_t(ti)] = t.scale;
  exp_zp_[size_t(ti)] = t.zp;
  return tab.data();
}

void YoloDecoder::decode(const NpuModelInfo& info, const DecodeParams& p, std::vector<Detection>& out) {
  out.clear();
  const int nc = layout_.num_classes;
  if (allowed_.size() != size_t(nc) || allowed_key_ != p.classes) {
    allowed_.assign(size_t(nc), p.classes.empty() ? 1 : 0);
    for (int c : p.classes)
      if (c >= 0 && c < nc) allowed_[size_t(c)] = 1;
    allowed_key_ = p.classes;
  }
  for (size_t i = 0; i < layout_.branches.size(); ++i) {
    if (layout_.kind == YoloLayout::Kind::V5) decode_v5(info, layout_.branches[i], int(i), p, out);
    else decode_v8(info, layout_.branches[i], p, out);
  }
  nms(out, p.nms, p.max_detections);
}

void YoloDecoder::decode_v8(const NpuModelInfo& info, const YoloLayout::Branch& b, const DecodeParams& p,
                            std::vector<Detection>& out) {
  const NpuTensor& tb = info.outputs[size_t(b.box)];
  const NpuTensor& tc = info.outputs[size_t(b.cls)];
  const int nc = layout_.num_classes, reg = layout_.reg;
  const int cells = b.h * b.w;
  const View vb(tb, 4 * reg, cells), vc(tc, nc, cells);
  const Threshold th = threshold(tc, p.confidence);
  if (th.none) return;
  cands_.clear();

  auto best_of_cell = [&](size_t cell) {
    float best = -1;
    int bc = -1;
    for (int c = 0; c < nc; ++c) {
      if (!allowed_[size_t(c)]) continue;
      const float v = vc.real(vc.idx(c, cell));
      if (v > best) {
        best = v;
        bc = c;
      }
    }
    if (bc >= 0 && best >= p.confidence) cands_.push_back({int(cell), bc, best});
  };

  if (b.sum >= 0) {
    // The sum of a cell's class scores bounds every one of them: one pass over a single plane
    // rejects nearly all cells.
    const NpuTensor& ts = info.outputs[size_t(b.sum)];
    scan(ts, 0, size_t(cells), 1, threshold(ts, p.confidence), [&](size_t cell, float) { best_of_cell(cell); });
  } else if (vc.ps == 1) {
    best_.assign(size_t(cells), -1.0f);
    best_cls_.resize(size_t(cells));
    touched_.clear();
    for (int c = 0; c < nc; ++c) {
      if (!allowed_[size_t(c)]) continue;
      scan(tc, size_t(c) * size_t(cells), size_t(cells), 1, th, [&](size_t cell, float v) {
        if (best_[cell] < 0) touched_.push_back(int(cell));
        if (v > best_[cell]) {
          best_[cell] = v;
          best_cls_[cell] = c;
        }
      });
    }
    for (int cell : touched_) cands_.push_back({cell, best_cls_[size_t(cell)], best_[size_t(cell)]});
  } else {
    for (int cell = 0; cell < cells; ++cell) best_of_cell(size_t(cell));
  }
  if (cands_.empty()) return;

  const float* lut = (reg > 1 && tb.quantized) ? exp_table(tb, b.box) : nullptr;
  for (const Cand& c : cands_) {
    float d[4];
    for (int s = 0; s < 4; ++s) {
      if (reg == 1) {
        d[s] = vb.real(vb.idx(s, size_t(c.cell)));
        continue;
      }
      // Distribution focal loss head: the distance is the expectation of a softmax over `reg` bins.
      float sum = 0, acc = 0;
      if (lut) {
        for (int k = 0; k < reg; ++k) {
          const float e = lut[vb.raw(vb.idx(s * reg + k, size_t(c.cell)))];
          sum += e;
          acc += e * float(k);
        }
      } else {
        float m = -std::numeric_limits<float>::infinity();
        for (int k = 0; k < reg; ++k) m = std::max(m, vb.real(vb.idx(s * reg + k, size_t(c.cell))));
        for (int k = 0; k < reg; ++k) {
          const float e = std::exp(vb.real(vb.idx(s * reg + k, size_t(c.cell))) - m);
          sum += e;
          acc += e * float(k);
        }
      }
      d[s] = sum > 0 ? acc / sum : 0;
    }
    const float cx = float(c.cell % b.w) + 0.5f, cy = float(c.cell / b.w) + 0.5f;
    Detection det;
    det.cls = c.cls;
    det.score = c.score;
    det.x1 = (cx - d[0]) * b.stride_x;
    det.y1 = (cy - d[1]) * b.stride_y;
    det.x2 = (cx + d[2]) * b.stride_x;
    det.y2 = (cy + d[3]) * b.stride_y;
    if (det.x2 > det.x1 && det.y2 > det.y1) out.push_back(det);
  }
}

void YoloDecoder::decode_v5(const NpuModelInfo& info, const YoloLayout::Branch& b, int branch_index,
                            const DecodeParams& p, std::vector<Detection>& out) {
  const NpuTensor& t = info.outputs[size_t(b.box)];
  const int nc = layout_.num_classes, per = 5 + nc;
  const int cells = b.h * b.w;
  const View v(t, 3 * per, cells);
  const Threshold th = threshold(t, p.confidence);
  if (th.none) return;
  for (int a = 0; a < 3; ++a) {
    const int base = a * per;
    // Objectness first (one plane), then the best class of the few cells that pass. The gating
    // follows Rockchip's reference post-processing, as PhotonVision does: objectness >= threshold,
    // best class > threshold, score = their product.
    scan(t, v.idx(base + 4, 0), size_t(cells), v.ps, th, [&](size_t cell, float obj) {
      float best = -1;
      int bc = -1;
      for (int c = 0; c < nc; ++c) {
        if (!allowed_[size_t(c)]) continue;
        const float s = v.real(v.idx(base + 5 + c, cell));
        if (s > best) {
          best = s;
          bc = c;
        }
      }
      if (bc < 0 || !(best > p.confidence)) return;
      const float tx = v.real(v.idx(base + 0, cell)), ty = v.real(v.idx(base + 1, cell));
      const float tw = v.real(v.idx(base + 2, cell)), thh = v.real(v.idx(base + 3, cell));
      const float bx = (tx * 2.0f - 0.5f + float(int(cell) % b.w)) * b.stride_x;
      const float by = (ty * 2.0f - 0.5f + float(int(cell) / b.w)) * b.stride_y;
      const float bw = (tw * 2.0f) * (tw * 2.0f) * kV5Anchors[branch_index][a][0];
      const float bh = (thh * 2.0f) * (thh * 2.0f) * kV5Anchors[branch_index][a][1];
      Detection det;
      det.cls = bc;
      det.score = obj * best;
      det.x1 = bx - bw / 2;
      det.y1 = by - bh / 2;
      det.x2 = bx + bw / 2;
      det.y2 = by + bh / 2;
      if (det.x2 > det.x1 && det.y2 > det.y1) out.push_back(det);
    });
  }
}

}  // namespace orion::objdet
