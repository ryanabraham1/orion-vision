// Post-processing for the YOLO output layouts Rockchip's export produces (the ones PhotonVision
// supports): layout detection from the tensor shapes, box decoding straight from the quantized
// tensors, class-aware non-maximum suppression. Written from the published layouts
// (docs/OBJECT_DETECTION.md "What the model must look like"); no third-party code.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "objdet/npu_client.h"

namespace orion::objdet {

struct Detection {
  int cls = 0;
  float score = 0;
  float x1 = 0, y1 = 0, x2 = 0, y2 = 0;   // continuous pixels (a pixel spans [i, i+1))
};

struct TensorShape {
  int c = 0, h = 0, w = 0;
  bool valid = false;   // a 4-D [1, C, H, W] / [1, H, W, C] tensor
};
TensorShape tensor_shape(const std::vector<int>& dims, TensorFormat fmt);

struct YoloLayout {
  enum class Kind { V5, V8 };
  Kind kind = Kind::V8;
  int num_classes = 0;
  int reg = 0;   // V8: DFL bins per box side (1 = plain distances)
  struct Branch {
    int box = -1;   // V8: box tensor index; V5: the branch's only tensor
    int cls = -1;   // V8: class scores
    int sum = -1;   // V8: optional score-sum tensor
    int h = 0, w = 0;
    float stride_x = 0, stride_y = 0;
  };
  std::vector<Branch> branches;   // smallest stride first
  const char* name() const { return kind == Kind::V5 ? "yolov5" : "yolov8"; }
};

/// Recognise the layout from the output shapes. On failure `err` explains what the model has and
/// what is expected.
bool detect_layout(const std::vector<TensorShape>& outputs, int in_w, int in_h, YoloLayout& out, std::string& err);

struct DecodeParams {
  float confidence = 0.5f;
  float nms = 0.45f;
  int max_detections = 20;
  std::vector<int> classes;   // class ids to keep; empty = all
};

/// IoU of two boxes.
float box_iou(const Detection& a, const Detection& b);
/// Class-aware greedy NMS. Leaves at most `max_det` boxes, sorted by score (highest first; ties by
/// position so the result does not depend on the input order).
void nms(std::vector<Detection>& dets, float iou_threshold, int max_det);

class YoloDecoder {
 public:
  /// Work out the layout of a loaded model and prepare the lookup tables.
  bool configure(const NpuModelInfo& info, std::string& err);
  const YoloLayout& layout() const { return layout_; }
  bool quantized() const { return quantized_; }
  /// Decode the tensors of the last run into boxes in model-input pixels (NMS applied).
  void decode(const NpuModelInfo& info, const DecodeParams& p, std::vector<Detection>& out);

 private:
  struct Cand {
    int cell;
    int cls;
    float score;
  };
  void decode_v8(const NpuModelInfo& info, const YoloLayout::Branch& b, const DecodeParams& p,
                 std::vector<Detection>& out);
  void decode_v5(const NpuModelInfo& info, const YoloLayout::Branch& b, int branch_index, const DecodeParams& p,
                 std::vector<Detection>& out);
  const float* exp_table(const NpuTensor& t, int tensor_index);

  YoloLayout layout_;
  bool quantized_ = false;
  std::vector<uint8_t> allowed_;          // per class: 1 = keep
  std::vector<int> allowed_key_;
  std::vector<Cand> cands_;
  std::vector<float> best_;               // per cell, class-plane scan
  std::vector<int> best_cls_;
  std::vector<int> touched_;
  std::vector<std::vector<float>> exp_;   // per tensor: exp(real(q)) for every q
  std::vector<float> exp_scale_;
  std::vector<int> exp_zp_;
};

}  // namespace orion::objdet
