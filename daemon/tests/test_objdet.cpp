// Object detection: 3D solve and packet against the golden vectors, YOLO decoding, input
// preparation, track ids, the model store, and (on machines with the mock runtime built) the NPU
// worker and the whole per-camera pipeline.
#include "doctest.h"

#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <optional>
#include <thread>

#include <turbojpeg.h>

#include "core/fs.h"
#include "core/time.h"
#include "json.hpp"
#include "objdet/locate.h"
#include "objdet/model_store.h"
#include "objdet/npu_client.h"
#include "objdet/object_pipeline.h"
#include "objdet/preprocess.h"
#include "objdet/tracker.h"
#include "objdet/yolo.h"

using namespace orion;
using namespace orion::objdet;
using nlohmann::json;

namespace {

std::string temp_dir(const char* tag) {
  std::string t = std::string("/tmp/orion-objdet-") + tag + "-XXXXXX";
  REQUIRE(mkdtemp(t.data()) != nullptr);
  return t;
}

std::vector<uint8_t> unhex(const std::string& h) {
  std::vector<uint8_t> out;
  for (size_t i = 0; i + 1 < h.size(); i += 2) out.push_back(uint8_t(std::stoi(h.substr(i, 2), nullptr, 16)));
  return out;
}

std::optional<double> opt(const json& j, const char* k) {
  return j.at(k).is_null() ? std::nullopt : std::optional<double>(j.at(k).get<double>());
}

/// A tensor with its own storage, as the worker would deliver it.
struct OwnedTensor {
  std::vector<uint8_t> bytes;
  NpuTensor t;
  OwnedTensor(int c, int h, int w, TensorType type, float scale, int zp, TensorFormat fmt = TensorFormat::NCHW) {
    t.dims = fmt == TensorFormat::NHWC ? std::vector<int>{1, h, w, c} : std::vector<int>{1, c, h, w};
    t.fmt = fmt;
    t.type = type;
    t.quantized = type != TensorType::Float32;
    t.scale = scale;
    t.zp = zp;
    t.elems = size_t(c) * size_t(h) * size_t(w);
    bytes.assign(t.elems * (type == TensorType::Float32 ? 4 : 1), 0);
    C = c, H = h, W = w;
    fill(0.0f);
  }
  int C, H, W;
  size_t index(int c, int i, int j) const {
    return t.fmt == TensorFormat::NHWC ? (size_t(i) * W + j) * C + c : (size_t(c) * H + i) * W + j;
  }
  void set(int c, int i, int j, float real) {
    const size_t k = index(c, i, j);
    if (t.type == TensorType::Float32) {
      std::memcpy(bytes.data() + k * 4, &real, 4);
    } else {
      const int q = int(std::lround(real / t.scale)) + t.zp;
      if (t.type == TensorType::Int8) bytes[k] = uint8_t(int8_t(std::clamp(q, -128, 127)));
      else bytes[k] = uint8_t(std::clamp(q, 0, 255));
    }
  }
  void fill(float real) {
    for (int c = 0; c < C; ++c)
      for (int i = 0; i < H; ++i)
        for (int j = 0; j < W; ++j) set(c, i, j, real);
  }
};

/// A YOLOv8-layout model with one stride (8) of `g` x `g` cells: box (4*reg), class, optional sum.
struct V8Model {
  OwnedTensor box, cls;
  std::unique_ptr<OwnedTensor> sum;
  int reg, nc, g;
  V8Model(int g_, int nc_, int reg_, bool with_sum, TensorType type, TensorFormat fmt = TensorFormat::NCHW)
      : box(4 * reg_, g_, g_, type, 0.1f, type == TensorType::UInt8 ? 128 : 0, fmt),
        cls(nc_, g_, g_, type, 1.0f / 255.0f, type == TensorType::Int8 ? -128 : 0, fmt),
        reg(reg_), nc(nc_), g(g_) {
    if (with_sum) sum = std::make_unique<OwnedTensor>(1, g_, g_, type, 1.0f / 255.0f, type == TensorType::Int8 ? -128 : 0, fmt);
    box.fill(-10.0f);   // softmax mass nowhere in particular; overwritten for the cells in use
  }
  /// Put an object in cell (i, j) with distances (in cells) left/top/right/bottom from the cell centre.
  void put(int i, int j, int c, float score, float l, float t, float r, float b) {
    const float d[4] = {l, t, r, b};
    for (int s = 0; s < 4; ++s) {
      // Two neighbouring bins share the mass so the expectation is the fractional distance.
      const int lo = int(std::floor(d[s]));
      const float frac = d[s] - float(lo);
      for (int k = 0; k < reg; ++k) box.set(s * reg + k, i, j, -10.0f);
      if (frac < 1e-3f) {
        box.set(s * reg + lo, i, j, 10.0f);
      } else {
        box.set(s * reg + lo, i, j, 5.0f + std::log(1.0f - frac));
        box.set(s * reg + lo + 1, i, j, 5.0f + std::log(frac));
      }
    }
    cls.set(c, i, j, score);
    if (sum) sum->set(0, i, j, score);
  }
  NpuModelInfo info() {
    NpuModelInfo m;
    m.in_w = m.in_h = g * 8;
    m.in_c = 3;
    m.input_bytes = size_t(m.in_w) * m.in_h * 3;
    auto add = [&](OwnedTensor& o) {
      o.t.data = o.bytes.data();
      o.t.bytes = o.bytes.size();
      m.outputs.push_back(o.t);
    };
    add(box);
    add(cls);
    if (sum) add(*sum);
    return m;
  }
};

std::string make_rknn(const json& desc, size_t blob = 256) {
  std::string b(64, '\0');
  std::memcpy(b.data(), "RKNN", 4);
  uint64_t v = 6, len = blob;
  std::memcpy(b.data() + 8, &v, 8);
  std::memcpy(b.data() + 16, &len, 8);
  b.append(blob, '\x5a');
  const std::string js = desc.dump();
  uint64_t jl = js.size();
  b.append(reinterpret_cast<const char*>(&jl), 8);
  b += js;
  return b;
}

json rknn_desc(const std::vector<std::vector<int>>& outs, const char* platform = "rk3588") {
  json norm = json::array(), graph = json::array();
  norm.push_back({{"tensor_id", 0}, {"size", {1, 3, 640, 640}}});
  graph.push_back({{"left", "input"}, {"left_tensor_id", 0}, {"right", "norm_tensor"}, {"right_tensor_id", 0}});
  for (size_t i = 0; i < outs.size(); ++i) {
    norm.push_back({{"tensor_id", int(i) + 1}, {"size", outs[i]}});
    graph.push_back({{"left", "output"}, {"left_tensor_id", int(i)}, {"right", "norm_tensor"}, {"right_tensor_id", int(i) + 1}});
  }
  return {{"target_platform", {platform}}, {"version", "2.3.2"}, {"norm_tensor", norm}, {"graph", graph}};
}

const std::vector<std::vector<int>> kV8Outs = {{1, 64, 80, 80}, {1, 2, 80, 80}, {1, 1, 80, 80}, {1, 64, 40, 40}, {1, 2, 40, 40},
                                               {1, 1, 40, 40},  {1, 64, 20, 20}, {1, 2, 20, 20}, {1, 1, 20, 20}};

}  // namespace

// ---- 3D solve + packet ---------------------------------------------------------------------------

TEST_CASE("objects: the solve and the packet reproduce docs/testdata/objects_v1_golden.json") {
  std::ifstream in(std::string(ORION_TESTDATA_DIR) + "/objects_v1_golden.json");
  REQUIRE(in.good());
  const json golden = json::parse(in);
  int objects = 0;
  for (const auto& c : golden.at("cases")) {
    CAPTURE(c.at("name").get<std::string>());
    const std::vector<uint8_t> pkt = unhex(c.at("packetHex").get<std::string>());
    ObjsHeader h;
    std::vector<ObjsObject> objs;
    REQUIRE(parse_objects_packet(pkt.data(), pkt.size(), h, objs));
    const json& jh = c.at("header");
    CHECK(h.flags == jh.at("flags").get<int>());
    CHECK(h.frame_seq == jh.at("frameSeq").get<uint32_t>());
    CHECK(h.capture_time_us == jh.at("captureTimeUs").get<int64_t>());
    CHECK(h.latency_us == jh.at("latencyUs").get<uint32_t>());
    CHECK(h.inference_us == jh.at("inferenceUs").get<uint32_t>());
    CHECK(h.width == jh.at("imageWidth").get<int>());
    CHECK(h.height == jh.at("imageHeight").get<int>());
    CHECK(h.model_hash == jh.at("modelHash").get<uint32_t>());
    CHECK(h.model_hash == fnv1a32("fuelV1-yolo11n"));
    REQUIRE(objs.size() == c.at("objects").size());

    // Our encoder writes the same bytes.
    std::vector<uint8_t> again;
    build_objects_packet(h, objs.data(), int(objs.size()), again);
    CHECK(again == pkt);

    Pose3 r2c;
    r2c.t = {h.r2c[0], h.r2c[1], h.r2c[2]};
    r2c.R = rot_from_quat(Quat{h.r2c[3], h.r2c[4], h.r2c[5], h.r2c[6]});
    const SolveMode mode = parse_solve_mode(c.at("solve").get<std::string>());
    for (size_t i = 0; i < objs.size(); ++i) {
      ++objects;
      const ObjsObject& o = objs[i];
      const json& e = c.at("objects")[i];
      ClassGeometry g;
      g.width_m = opt(e.at("geometry"), "widthM");
      g.height_m = opt(e.at("geometry"), "heightM");
      g.center_height_m = opt(e.at("geometry"), "centerHeightM");
      const double box[4] = {o.x1, o.y1, o.x2, o.y2};
      const BoxNorm n{o.ncx, o.ncy, o.nx1, o.ny1, o.nx2, o.ny2};
      const LocateResult r = locate(box, n, g, mode, h.focal_px, r2c, h.width, h.height);
      CHECK(int(r.flags) == e.at("flags").get<int>());
      CHECK(int(o.flags) == e.at("flags").get<int>());
      CHECK(o.track_id == e.at("trackId").get<uint32_t>());
      CHECK(o.age_frames == e.at("ageFrames").get<int>());
      if (r.flags & kObjBearingValid) {
        CHECK(std::fabs(r.yaw - e.at("yawRad").get<double>()) < 1e-9);
        CHECK(std::fabs(r.elevation - e.at("elevationRad").get<double>()) < 1e-9);
      } else {
        CHECK(e.at("yawRad").is_null());
        CHECK(std::isnan(o.ncx));
      }
      if (r.flags & kObjPositionValid) {
        const auto& er = e.at("robot");
        CHECK(std::fabs(r.robot.x - er[0].get<double>()) < 1e-9);
        CHECK(std::fabs(r.robot.y - er[1].get<double>()) < 1e-9);
        CHECK(std::fabs(r.robot.z - er[2].get<double>()) < 1e-9);
        CHECK(std::fabs(r.range_std - e.at("rangeStdM").get<double>()) < 1e-9);
        // What oriond published (solved before the float32 rounding) agrees to well under a millimetre.
        CHECK(std::fabs(o.rx - er[0].get<double>()) < 1e-4);
        CHECK(std::fabs(o.ry - er[1].get<double>()) < 1e-4);
        CHECK(std::fabs(o.rz - er[2].get<double>()) < 1e-4);
        CHECK(std::fabs(o.range_std - e.at("rangeStdM").get<double>()) < 1e-4);
      } else {
        CHECK(e.at("robot").is_null());
        CHECK(std::isnan(o.rx));
        CHECK(std::isnan(o.range_std));
      }
    }
  }
  CHECK(objects == 12);
}

TEST_CASE("objects: packet parser rejects wrong lengths and versions") {
  ObjsHeader h;
  std::vector<ObjsObject> objs(2);
  objs[0].flags = kObjBearingValid;
  std::vector<uint8_t> pkt;
  build_objects_packet(h, objs.data(), 2, pkt);
  CHECK(pkt.size() == 72 + 2 * 72);
  std::vector<ObjsObject> out;
  CHECK(parse_objects_packet(pkt.data(), pkt.size(), h, out));
  CHECK(out.size() == 2);
  CHECK(!std::isnan(out[0].ncx));
  CHECK(std::isnan(out[1].ncx));
  CHECK(std::isnan(out[0].rx));
  CHECK_FALSE(parse_objects_packet(pkt.data(), pkt.size() - 1, h, out));
  CHECK_FALSE(parse_objects_packet(pkt.data(), 72, h, out));
  pkt[0] = 2;
  CHECK_FALSE(parse_objects_packet(pkt.data(), pkt.size(), h, out));
}

TEST_CASE("objects: locate - a ball on the floor seen from a tilted camera") {
  // Camera 0.5 m up, pitched 20 deg down. A 0.15 m ball centred at (2.0, 0.3, 0.075).
  Pose3 r2c;
  r2c.t = {0.3, 0.1, 0.5};
  r2c.R = rot_rpy(0, deg2rad(20), deg2rad(10));
  const Vec3 centre{2.0, 0.3, 0.075};
  const Vec3 pc = r2c.inverse() * centre;
  auto norm = [&](double dy, double dz, double& nx, double& ny) {
    nx = -(pc.y + dy) / pc.x;
    ny = -(pc.z + dz) / pc.x;
  };
  BoxNorm n;
  double t;
  norm(0, 0, n.ncx, n.ncy);
  norm(0.075, 0, n.nx1, t);
  norm(-0.075, 0, n.nx2, t);
  norm(0, 0.075, t, n.ny1);
  norm(0, -0.075, t, n.ny2);
  const double f = 1150, box[4] = {700, 500, 800, 600};
  ClassGeometry ball;
  ball.width_m = ball.height_m = 0.15;
  const LocateResult fused = locate(box, n, ball, SolveMode::Auto, f, r2c, 1600, 1304);
  CHECK(int(fused.flags) == (kObjBearingValid | kObjPositionValid | kObjGround | kObjSize));
  CHECK((fused.robot - centre).norm() < 0.02);
  const LocateResult ground = locate(box, n, ball, SolveMode::Ground, f, r2c, 1600, 1304);
  CHECK(int(ground.flags) == (kObjBearingValid | kObjPositionValid | kObjGround));
  CHECK((ground.robot - centre).norm() < 1e-9);
  CHECK(ground.robot.z == doctest::Approx(0.075));
  const LocateResult size = locate(box, n, ball, SolveMode::Size, f, r2c, 1600, 1304);
  CHECK(int(size.flags) == (kObjBearingValid | kObjPositionValid | kObjSize));
  CHECK((size.robot - centre).norm() < 0.02);
  // Fusing never makes the estimate less certain than its better input.
  CHECK(fused.range_std <= std::min(ground.range_std, size.range_std) + 1e-12);
  // No geometry: floor contact, flagged, on the floor.
  const LocateResult floor = locate(box, n, ClassGeometry{}, SolveMode::Auto, f, r2c, 1600, 1304);
  CHECK(int(floor.flags) == (kObjBearingValid | kObjPositionValid | kObjGround | kObjFloorContact));
  CHECK(std::fabs(floor.robot.z) < 1e-9);
  // Off and uncalibrated.
  CHECK(int(locate(box, n, ball, SolveMode::Off, f, r2c, 1600, 1304).flags) == kObjBearingValid);
  CHECK(int(locate(box, n, ball, SolveMode::Auto, 0, r2c, 1600, 1304).flags) == 0);
  // A box on the left border: clipped, width not used for the size solve.
  const double clipped[4] = {0, 500, 100, 600};
  const LocateResult c = locate(clipped, n, ball, SolveMode::Size, f, r2c, 1600, 1304);
  CHECK((c.flags & kObjClipped) != 0);
  CHECK((c.flags & kObjPositionValid) != 0);   // height still usable
  // A level camera at the object's height: no ground solution, size only.
  Pose3 level;
  level.t = {0, 0, 0.075};
  BoxNorm ln{0, 0, -0.03, -0.03, 0.03, 0.03};
  const LocateResult lv = locate(box, ln, ball, SolveMode::Auto, f, level, 1600, 1304);
  CHECK(int(lv.flags) == (kObjBearingValid | kObjPositionValid | kObjSize));
  CHECK(lv.robot.x == doctest::Approx(0.15 / (2 * std::tan(std::atan(0.03)))).epsilon(1e-6));
}

// ---- YOLO ----------------------------------------------------------------------------------------

TEST_CASE("yolo: layout detection") {
  auto shapes = [](const std::vector<std::vector<int>>& d) {
    std::vector<TensorShape> s;
    for (const auto& x : d) s.push_back(tensor_shape(x, TensorFormat::NCHW));
    return s;
  };
  YoloLayout l;
  std::string err;
  REQUIRE(detect_layout(shapes(kV8Outs), 640, 640, l, err));
  CHECK(l.kind == YoloLayout::Kind::V8);
  CHECK(l.num_classes == 2);
  CHECK(l.reg == 16);
  REQUIRE(l.branches.size() == 3);
  CHECK(l.branches[0].stride_x == 8);
  CHECK(l.branches[2].stride_y == 32);
  CHECK(l.branches[1].box == 3);
  CHECK(l.branches[1].cls == 4);
  CHECK(l.branches[1].sum == 5);
  // Without score-sum tensors, largest stride first in the file.
  REQUIRE(detect_layout(shapes({{1, 64, 20, 20}, {1, 80, 20, 20}, {1, 64, 40, 40}, {1, 80, 40, 40}, {1, 64, 80, 80}, {1, 80, 80, 80}}),
                        640, 640, l, err));
  CHECK(l.num_classes == 80);
  CHECK(l.branches[0].h == 80);
  CHECK(l.branches[0].box == 4);
  CHECK(l.branches[0].sum == -1);
  // One class, with score sum: class and sum tensors have the same shape.
  REQUIRE(detect_layout(shapes({{1, 64, 80, 80}, {1, 1, 80, 80}, {1, 1, 80, 80}, {1, 64, 40, 40}, {1, 1, 40, 40}, {1, 1, 40, 40},
                                {1, 64, 20, 20}, {1, 1, 20, 20}, {1, 1, 20, 20}}),
                        640, 640, l, err));
  CHECK(l.num_classes == 1);
  CHECK(l.branches[0].cls == 1);
  CHECK(l.branches[0].sum == 2);
  // Non-square input.
  REQUIRE(detect_layout(shapes({{1, 64, 60, 80}, {1, 3, 60, 80}, {1, 64, 30, 40}, {1, 3, 30, 40}, {1, 64, 15, 20}, {1, 3, 15, 20}}), 640,
                        480, l, err));
  CHECK(l.branches[0].stride_x == 8);
  CHECK(l.branches[0].stride_y == 8);
  // YOLOv5.
  REQUIRE(detect_layout(shapes({{1, 21, 80, 80}, {1, 21, 40, 40}, {1, 21, 20, 20}}), 640, 640, l, err));
  CHECK(l.kind == YoloLayout::Kind::V5);
  CHECK(l.num_classes == 2);
  // The plain ONNX-style export is refused with an explanation.
  CHECK_FALSE(detect_layout({tensor_shape({1, 84, 8400}, TensorFormat::NCHW)}, 640, 640, l, err));
  CHECK(err.find("plain ONNX-style export") != std::string::npos);
  CHECK_FALSE(detect_layout(shapes({{1, 64, 80, 80}, {1, 2, 80, 80}, {1, 64, 40, 40}}), 640, 640, l, err));
  CHECK_FALSE(detect_layout(shapes({{1, 63, 80, 80}, {1, 2, 80, 80}, {1, 63, 40, 40}, {1, 2, 40, 40}}), 640, 640, l, err));
  CHECK_FALSE(detect_layout({}, 640, 640, l, err));
}

TEST_CASE("yolo: v8 decode from quantized, float and NHWC tensors") {
  struct Variant {
    TensorType type;
    TensorFormat fmt;
    bool sum;
  };
  for (const Variant v : {Variant{TensorType::Int8, TensorFormat::NCHW, true}, Variant{TensorType::Int8, TensorFormat::NCHW, false},
                          Variant{TensorType::UInt8, TensorFormat::NCHW, true}, Variant{TensorType::Float32, TensorFormat::NCHW, false},
                          Variant{TensorType::Float32, TensorFormat::NCHW, true}, Variant{TensorType::Int8, TensorFormat::NHWC, false},
                          Variant{TensorType::Int8, TensorFormat::NHWC, true}}) {
    CAPTURE(int(v.type));
    CAPTURE(int(v.fmt));
    CAPTURE(v.sum);
    V8Model m(40, 3, 16, v.sum, v.type, v.fmt);   // 320x320 input, stride 8
    // Object A: class 1 in cell row 10, col 20. Object B: class 2, weaker, elsewhere.
    m.put(10, 20, 1, 0.9f, 2.5f, 1.0f, 3.0f, 4.25f);
    m.put(30, 5, 2, 0.6f, 1.0f, 1.0f, 1.0f, 1.0f);
    // The same object A seen by the neighbouring cell with a lower score: NMS removes it.
    m.put(10, 21, 1, 0.7f, 3.5f, 1.0f, 2.0f, 4.25f);
    // Below the threshold.
    m.put(35, 35, 0, 0.3f, 1.0f, 1.0f, 1.0f, 1.0f);
    NpuModelInfo info = m.info();
    YoloDecoder dec;
    std::string err;
    REQUIRE_MESSAGE(dec.configure(info, err), err);
    CHECK(dec.layout().num_classes == 3);
    CHECK(dec.quantized() == (v.type != TensorType::Float32));
    DecodeParams p;
    std::vector<objdet::Detection> dets;
    dec.decode(info, p, dets);
    REQUIRE(dets.size() == 2);
    CHECK(dets[0].cls == 1);
    CHECK(dets[0].score == doctest::Approx(0.9).epsilon(0.01));
    // cell centre (20.5, 10.5) * 8; distances * 8
    const float tol = v.type == TensorType::Float32 ? 0.01f : 0.6f;   // box tensor quantized at 0.1
    CHECK(std::fabs(dets[0].x1 - (20.5f - 2.5f) * 8) < tol);
    CHECK(std::fabs(dets[0].y1 - (10.5f - 1.0f) * 8) < tol);
    CHECK(std::fabs(dets[0].x2 - (20.5f + 3.0f) * 8) < tol);
    CHECK(std::fabs(dets[0].y2 - (10.5f + 4.25f) * 8) < tol);
    CHECK(dets[1].cls == 2);
    CHECK(dets[1].score == doctest::Approx(0.6).epsilon(0.01));
    // Class filter, confidence, max detections.
    p.classes = {2};
    dec.decode(info, p, dets);
    REQUIRE(dets.size() == 1);
    CHECK(dets[0].cls == 2);
    p.classes = {};
    p.confidence = 0.25f;
    dec.decode(info, p, dets);
    CHECK(dets.size() == 3);
    p.max_detections = 1;
    dec.decode(info, p, dets);
    REQUIRE(dets.size() == 1);
    CHECK(dets[0].cls == 1);
    p.max_detections = 20;
    p.confidence = 0.95f;
    dec.decode(info, p, dets);
    CHECK(dets.empty());
    // NMS off (threshold 1): the duplicate of A comes back.
    p.confidence = 0.5f;
    p.nms = 1.0f;
    dec.decode(info, p, dets);
    CHECK(dets.size() == 3);
  }
}

TEST_CASE("yolo: v5 decode") {
  for (const TensorType type : {TensorType::Int8, TensorType::Float32}) {
    for (const TensorFormat fmt : {TensorFormat::NCHW, TensorFormat::NHWC}) {
      const int nc = 2, per = 5 + nc;
      const int zp = type == TensorType::Int8 ? -128 : 0;
      OwnedTensor a(3 * per, 40, 40, type, 1.0f / 255.0f, zp, fmt), b(3 * per, 20, 20, type, 1.0f / 255.0f, zp, fmt),
          c(3 * per, 10, 10, type, 1.0f / 255.0f, zp, fmt);
      // Stride 16 (branch 1), anchor 2 (59 x 119), cell row 7 col 9, class 1.
      const int an = 2, i = 7, j = 9;
      b.set(an * per + 0, i, j, 0.5f);    // x: centre of the cell
      b.set(an * per + 1, i, j, 0.75f);   // y: 2*0.75-0.5 = +1.0 cell
      b.set(an * per + 2, i, j, 0.5f);    // w = anchor
      b.set(an * per + 3, i, j, 0.25f);   // h = anchor / 4
      b.set(an * per + 4, i, j, 0.9f);
      b.set(an * per + 5 + 1, i, j, 0.8f);
      // Objectness high but class too low: rejected.
      a.set(0 * per + 4, 3, 3, 0.9f);
      a.set(0 * per + 5, 3, 3, 0.3f);
      NpuModelInfo info;
      info.in_w = info.in_h = 320;
      info.in_c = 3;
      for (OwnedTensor* t : {&a, &b, &c}) {
        t->t.data = t->bytes.data();
        t->t.bytes = t->bytes.size();
        info.outputs.push_back(t->t);
      }
      YoloDecoder dec;
      std::string err;
      REQUIRE_MESSAGE(dec.configure(info, err), err);
      CHECK(dec.layout().kind == YoloLayout::Kind::V5);
      std::vector<objdet::Detection> dets;
      dec.decode(info, DecodeParams{}, dets);
      REQUIRE(dets.size() == 1);
      CHECK(dets[0].cls == 1);
      CHECK(dets[0].score == doctest::Approx(0.72).epsilon(0.02));
      const float cx = (0.5f + j) * 16, cy = (1.0f + i) * 16;
      CHECK(std::fabs(dets[0].x1 - (cx - 29.5f)) < 1.0f);
      CHECK(std::fabs(dets[0].x2 - (cx + 29.5f)) < 1.0f);
      CHECK(std::fabs(dets[0].y1 - (cy - 119.0f / 8)) < 1.0f);
      CHECK(std::fabs(dets[0].y2 - (cy + 119.0f / 8)) < 1.0f);
    }
  }
}

TEST_CASE("yolo: NMS is per class and order independent") {
  std::vector<objdet::Detection> d = {{0, 0.9f, 10, 10, 50, 50}, {0, 0.8f, 12, 12, 52, 52}, {1, 0.7f, 11, 11, 51, 51},
                              {0, 0.6f, 200, 200, 240, 240}, {0, 0.5f, 10, 10, 50, 50}};
  auto a = d;
  nms(a, 0.45f, 20);
  REQUIRE(a.size() == 3);
  CHECK(a[0].score == 0.9f);
  CHECK(a[1].cls == 1);
  CHECK(a[2].score == 0.6f);
  auto b = d;
  std::reverse(b.begin(), b.end());
  nms(b, 0.45f, 20);
  REQUIRE(b.size() == 3);
  for (size_t i = 0; i < 3; ++i) CHECK(b[i].score == a[i].score);
  CHECK(box_iou(d[0], d[4]) == doctest::Approx(1.0));
  CHECK(box_iou(d[0], d[3]) == 0);
}

// ---- preprocessing -------------------------------------------------------------------------------

TEST_CASE("preprocess: letterbox geometry and coordinate mapping") {
  const Letterbox lb = Letterbox::make(1600, 1200, 640, 640, 3);
  CHECK(lb.new_w == 640);
  CHECK(lb.new_h == 480);
  CHECK(lb.pad_x == 0);
  CHECK(lb.pad_y == 80);
  float x, y;
  lb.to_image(320, 320, x, y);
  CHECK(x == doctest::Approx(800));
  CHECK(y == doctest::Approx(600));
  lb.to_image(0, 80, x, y);
  CHECK(x == doctest::Approx(0));
  CHECK(y == doctest::Approx(0));
  const Letterbox tall = Letterbox::make(480, 640, 640, 640, 1);
  CHECK(tall.new_w == 480);
  CHECK(tall.pad_x == 80);
  CHECK(tall.pad_y == 0);
  const Letterbox odd = Letterbox::make(1600, 1304, 640, 640, 3);
  CHECK(odd.new_h == 522);
  CHECK(odd.pad_y == 59);
}

TEST_CASE("preprocess: gray frame to 3-channel and 1-channel inputs") {
  const int w = 320, h = 240;
  std::vector<uint8_t> src(size_t(w + 16) * h);   // stride wider than the image
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) src[size_t(y) * (w + 16) + x] = uint8_t(x < w / 2 ? 40 : 200);
  Preprocessor pre;
  for (int c : {3, 1}) {
    const Letterbox lb = Letterbox::make(w, h, 160, 160, c);
    std::vector<uint8_t> dst(size_t(160) * 160 * c, 7);
    pre.gray(src.data(), w + 16, lb, dst.data());
    auto px = [&](int x, int y, int k) { return dst[(size_t(y) * 160 + x) * c + k]; };
    CHECK(lb.pad_y == 20);
    for (int k = 0; k < c; ++k) {
      CHECK(px(5, 0, k) == kPadValue);
      CHECK(px(80, 19, k) == kPadValue);
      CHECK(px(80, 140, k) == kPadValue);
      CHECK(px(159, 159, k) == kPadValue);
      CHECK(px(20, 20, k) == 40);
      CHECK(px(20, 139, k) == 40);
      CHECK(px(140, 80, k) == 200);
    }
  }
  // Same size: an exact copy, no padding.
  const Letterbox same = Letterbox::make(w, h, w, h, 1);
  std::vector<uint8_t> dst(size_t(w) * h);
  pre.gray(src.data(), w + 16, same, dst.data());
  CHECK(dst[0] == 40);
  CHECK(dst[size_t(h - 1) * w + w - 1] == 200);
  // Upscaling works too (a small camera mode into a larger model input).
  const Letterbox up = Letterbox::make(w, h, 640, 480, 1);
  std::vector<uint8_t> big(size_t(640) * 480);
  pre.gray(src.data(), w + 16, up, big.data());
  CHECK(big[size_t(240) * 640 + 100] == 40);
  CHECK(big[size_t(240) * 640 + 540] == 200);
}

TEST_CASE("preprocess: colour JPEG is decoded reduced and letterboxed in RGB order") {
  const int w = 1280, h = 720;
  std::vector<uint8_t> rgb(size_t(w) * h * 3);
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      uint8_t* p = &rgb[(size_t(y) * w + x) * 3];
      const bool left = x < w / 2, top = y < h / 2;
      p[0] = left ? 220 : 30;                // red on the left
      p[1] = top ? 200 : 40;                 // green on top
      p[2] = (left != top) ? 210 : 20;       // blue on the anti-diagonal
    }
  tjhandle tj = tjInitCompress();
  unsigned char* buf = nullptr;
  unsigned long size = 0;
  REQUIRE(tjCompress2(tj, rgb.data(), w, 0, h, TJPF_RGB, &buf, &size, TJSAMP_420, 92, 0) == 0);
  Preprocessor pre;
  const Letterbox lb = Letterbox::make(w, h, 640, 640, 3);
  CHECK(lb.new_h == 360);
  std::vector<uint8_t> dst(size_t(640) * 640 * 3, 0);
  std::string err;
  REQUIRE_MESSAGE(pre.jpeg(buf, size, lb, dst.data(), &err), err);
  auto px = [&](int x, int y) { return &dst[(size_t(y) * 640 + x) * 3]; };
  CHECK(px(10, 10)[0] == kPadValue);
  CHECK(px(600, 630)[2] == kPadValue);
  auto near = [](int a, int b) { return std::abs(a - b) <= 12; };
  const uint8_t* tl = px(100, lb.pad_y + 60);
  CHECK(near(tl[0], 220));
  CHECK(near(tl[1], 200));
  CHECK(near(tl[2], 20));
  const uint8_t* br = px(540, lb.pad_y + 300);
  CHECK(near(br[0], 30));
  CHECK(near(br[1], 40));
  CHECK(near(br[2], 20));
  const uint8_t* tr = px(540, lb.pad_y + 60);
  CHECK(near(tr[0], 30));
  CHECK(near(tr[2], 210));
  // A 1-channel model gets luma.
  const Letterbox lg = Letterbox::make(w, h, 640, 640, 1);
  std::vector<uint8_t> g(size_t(640) * 640);
  REQUIRE(pre.jpeg(buf, size, lg, g.data(), &err));
  CHECK(g[0] == kPadValue);
  CHECK(g[size_t(lg.pad_y + 60) * 640 + 100] > 150);
  // Wrong size and garbage are refused, not crashed on.
  const Letterbox wrong = Letterbox::make(640, 480, 640, 640, 3);
  CHECK_FALSE(pre.jpeg(buf, size, wrong, dst.data(), &err));
  CHECK_FALSE(pre.jpeg(buf, 100, lb, dst.data(), &err));
  const uint8_t junk[16] = {1, 2, 3};
  CHECK_FALSE(pre.jpeg(junk, sizeof junk, lb, dst.data(), &err));
  REQUIRE(pre.jpeg(buf, size, lb, dst.data(), &err));   // still usable after the failures
  tjFree(buf);
  tjDestroy(tj);
}

TEST_CASE("preprocess: YUYV, UYVY and NV12 to RGB") {
  const int w = 64, h = 48;
  // Limited-range BT.601 red (R=255): Y=81 U=90 V=240; and white: Y=235 U=V=128.
  auto check = [&](PixelFormat fmt, const std::vector<uint8_t>& src, int stride) {
    Preprocessor pre;
    const Letterbox lb = Letterbox::make(w, h, 64, 64, 3);
    std::vector<uint8_t> dst(size_t(64) * 64 * 3);
    REQUIRE(pre.yuv(src.data(), src.size(), fmt, stride, lb, dst.data()));
    const uint8_t* red = &dst[(size_t(lb.pad_y + 10) * 64 + 10) * 3];
    CHECK(red[0] >= 250);
    CHECK(red[1] <= 6);
    CHECK(red[2] <= 6);
    const uint8_t* white = &dst[(size_t(lb.pad_y + 10) * 64 + 50) * 3];
    CHECK(white[0] >= 250);
    CHECK(white[1] >= 250);
    CHECK(white[2] >= 250);
    CHECK(dst[0] == kPadValue);
    CHECK_FALSE(pre.yuv(src.data(), src.size() / 2, fmt, stride, lb, dst.data()));
  };
  std::vector<uint8_t> yuyv(size_t(w) * 2 * h), uyvy(size_t(w) * 2 * h), nv12(size_t(w) * h * 3 / 2);
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      const bool red = x < w / 2;
      const uint8_t Y = red ? 81 : 235, U = red ? 90 : 128, V = red ? 240 : 128;
      yuyv[size_t(y) * w * 2 + x * 2] = Y;
      yuyv[size_t(y) * w * 2 + (x / 2) * 4 + 1] = U;
      yuyv[size_t(y) * w * 2 + (x / 2) * 4 + 3] = V;
      uyvy[size_t(y) * w * 2 + x * 2 + 1] = Y;
      uyvy[size_t(y) * w * 2 + (x / 2) * 4] = U;
      uyvy[size_t(y) * w * 2 + (x / 2) * 4 + 2] = V;
      nv12[size_t(y) * w + x] = Y;
      nv12[size_t(w) * h + size_t(y / 2) * w + (x / 2) * 2] = U;
      nv12[size_t(w) * h + size_t(y / 2) * w + (x / 2) * 2 + 1] = V;
    }
  check(PixelFormat::YUYV, yuyv, w * 2);
  check(PixelFormat::UYVY, uyvy, w * 2);
  check(PixelFormat::NV12, nv12, w);
}

// ---- track ids -----------------------------------------------------------------------------------

TEST_CASE("tracker: ids follow moving boxes, per class, and survive a short gap") {
  BoxTracker trk;
  std::vector<TrackAssignment> a;
  int64_t t = 1'000'000;
  auto box = [](int cls, float x, float y, float s = 40) { return objdet::Detection{cls, 0.9f, x, y, x + s, y + s}; };
  trk.update({box(0, 100, 100), box(0, 400, 100), box(1, 100, 100)}, t, a);
  REQUIRE(a.size() == 3);
  const uint32_t id_a = a[0].track_id, id_b = a[1].track_id, id_c = a[2].track_id;
  CHECK(id_a != 0);
  CHECK(id_a != id_b);
  CHECK(id_c != id_a);   // same place, other class: its own track
  CHECK(a[0].age_frames == 1);
  // Both class-0 boxes move right 15 px per frame; the order of the detections changes.
  for (int k = 1; k <= 10; ++k) {
    t += 16'667;
    trk.update({box(0, 400 + 15.f * k, 100), box(1, 100, 100), box(0, 100 + 15.f * k, 100)}, t, a);
    CHECK(a[0].track_id == id_b);
    CHECK(a[1].track_id == id_c);
    CHECK(a[2].track_id == id_a);
    CHECK(a[2].age_frames == k + 1);
  }
  // A fast small object with no overlap between frames keeps its id thanks to the prediction.
  BoxTracker fast;
  t = 5'000'000;
  fast.update({box(0, 100, 100, 20)}, t, a);
  const uint32_t fid = a[0].track_id;
  for (int k = 1; k <= 8; ++k) {
    t += 33'333;
    fast.update({box(0, 100 + 35.f * k, 100, 20)}, t, a);
    CHECK(a[0].track_id == fid);
  }
  // Missing for three results, then back: same id. Missing for a second: a new id.
  t += 33'333;
  fast.update({}, t, a);
  t += 33'333;
  fast.update({}, t, a);
  t += 33'333;
  fast.update({box(0, 100 + 35.f * 11, 100, 20)}, t, a);
  CHECK(a[0].track_id == fid);
  t += 1'000'000;
  fast.update({box(0, 100 + 35.f * 11, 100, 20)}, t, a);
  CHECK(a[0].track_id != fid);
  CHECK(a[0].age_frames == 1);
  CHECK(fast.size() == 1);
  // A new object next to a tracked one gets a new id, the tracked one keeps its own.
  BoxTracker two;
  two.update({box(0, 100, 100)}, 0, a);
  const uint32_t first = a[0].track_id;
  two.update({box(0, 300, 300), box(0, 102, 101)}, 16'667, a);
  CHECK(a[1].track_id == first);
  CHECK(a[0].track_id != first);
}

// ---- model files ---------------------------------------------------------------------------------

TEST_CASE("models: PhotonVision file names") {
  ModelFileName f = parse_model_filename("algaeV1-640-640-yolov8n.rknn");
  CHECK(f.matched);
  CHECK(f.base == "algaeV1");
  CHECK(f.version == "yolov8");
  CHECK(f.width == 640);
  CHECK(f.height == 640);
  f = parse_model_filename("chunkyfuel-640-640-yolov11.rknn");
  CHECK(f.matched);
  CHECK(f.version == "yolo11");
  f = parse_model_filename("my-cool.model-320-256-yolov5s.rknn");
  CHECK(f.matched);
  CHECK(f.base == "my-cool.model");
  CHECK(f.version == "yolov5");
  CHECK(f.width == 320);
  CHECK(f.height == 256);
  // PhotonVision's export, with the random number Files.createTempFile appends.
  f = parse_model_filename("FuelDetector-RKNN-YOLOV11-640x640-fuel_note4821903377194562048.rknn");
  CHECK(f.matched);
  CHECK(f.base == "FuelDetector");
  CHECK(f.version == "yolo11");
  CHECK(f.width == 640);
  REQUIRE(f.labels.size() == 2);
  CHECK(f.labels[0] == "fuel");
  CHECK(f.labels[1] == "note");
  f = parse_model_filename("a-RKNN-YOLOV8-640x480-coral.rknn");
  CHECK(f.matched);
  CHECK(f.height == 480);
  REQUIRE(f.labels.size() == 1);
  CHECK(f.labels[0] == "coral");
  // Anything else: no match, the stem is the base.
  f = parse_model_filename("best.rknn");
  CHECK_FALSE(f.matched);
  CHECK(f.base == "best");
  CHECK(f.version.empty());
  f = parse_model_filename("x-640-640-resnet.rknn");
  CHECK_FALSE(f.matched);
  CHECK(f.version.empty());
  // No convention, but the name carries the version.
  f = parse_model_filename("fuelV1-yolo11n.rknn");
  CHECK_FALSE(f.matched);
  CHECK(f.base == "fuelV1-yolo11n");
  CHECK(f.version == "yolo11");
  CHECK(parse_model_filename("my_yolov5s_final.rknn").version == "yolov5");
  CHECK(parse_model_filename("yolov8.rknn").version == "yolov8");
  CHECK(normalize_yolo_version("YOLOv8s") == "yolov8");
  CHECK(normalize_yolo_version("yolo11") == "yolo11");
  CHECK(normalize_yolo_version("yolov11x") == "yolo11");
  CHECK(normalize_yolo_version("yolov7").empty());
  CHECK(normalize_yolo_version("v8").empty());
  CHECK(sanitize_model_id("my model (v2)") == "my_model__v2_");
  CHECK(sanitize_model_id("..hidden") == "hidden");
  CHECK(valid_model_id("fuel-v2.1_a"));
  CHECK_FALSE(valid_model_id("a/b"));
  CHECK_FALSE(valid_model_id(""));
  CHECK(parse_labels_text("fuel\r\n note \n\n") == std::vector<std::string>{"fuel", "note"});
}

TEST_CASE("models: reading the .rknn container") {
  RknnFileInfo i = inspect_rknn(make_rknn(rknn_desc(kV8Outs)));
  CHECK(i.is_rknn);
  CHECK(i.described);
  CHECK(i.target_platform == "rk3588");
  CHECK(i.toolkit_version == "2.3.2");
  CHECK(i.in_w == 640);
  CHECK(i.in_h == 640);
  CHECK(i.in_c == 3);
  REQUIRE(i.outputs.size() == 9);
  CHECK(i.outputs[1].c == 2);
  // Not RKNN, truncated, and a container with no readable description.
  CHECK_FALSE(inspect_rknn("PK\x03\x04 this is a zip").is_rknn);
  CHECK_FALSE(inspect_rknn("").is_rknn);
  std::string cut = make_rknn(rknn_desc(kV8Outs));
  cut.resize(cut.size() - 40);
  CHECK(inspect_rknn(cut).is_rknn);
  CHECK_FALSE(inspect_rknn(cut).described);
  std::string huge = make_rknn(rknn_desc(kV8Outs));
  uint64_t lie = ~0ull;
  std::memcpy(huge.data() + 16, &lie, 8);
  CHECK(inspect_rknn(huge).is_rknn);
  CHECK_FALSE(inspect_rknn(huge).described);
}

TEST_CASE("models: store - upload, edit, replace, delete") {
  const std::string dir = temp_dir("models");
  ModelStore store(dir);
  CHECK(store.list().empty());
  const std::string v8 = make_rknn(rknn_desc(kV8Outs));
  auto code = [&](auto&& fn) {
    try {
      fn();
    } catch (const ModelError& e) {
      return std::make_pair(e.http, e.code);
    }
    return std::make_pair(0, std::string());
  };

  ModelStore::Upload up;
  up.filename = "fuel-640-640-yolov11n.rknn";
  up.has_labels = true;
  up.labels_csv = "fuel, note";
  ModelMeta m = store.add(up, v8);
  CHECK(m.id == "fuel");
  CHECK(m.name == "fuel");
  CHECK(m.version == "yolo11");
  CHECK(m.width == 640);
  CHECK(m.labels == std::vector<std::string>{"fuel", "note"});
  CHECK(m.classes.size() == 2);
  CHECK(m.size_bytes == int64_t(v8.size()));
  CHECK(fs::exists(dir + "/fuel.rknn"));
  CHECK(fs::exists(dir + "/fuel.json"));
  CHECK(code([&] { store.add(up, v8); }) == std::make_pair(409, std::string("conflict")));

  // Version from the tensors when the name says nothing; labels optional.
  ModelStore::Upload plain;
  plain.filename = "best.rknn";
  m = store.add(plain, v8);
  CHECK(m.id == "best");
  CHECK(m.version == "yolov8");
  CHECK(m.width == 640);
  CHECK(m.labels.empty());
  plain.filename = "five.rknn";
  m = store.add(plain, make_rknn(rknn_desc({{1, 21, 80, 80}, {1, 21, 40, 40}, {1, 21, 20, 20}})));
  CHECK(m.version == "yolov5");

  // Refusals.
  plain.filename = "bad.rknn";
  CHECK(code([&] { store.add(plain, "not a model at all, just text that is long enough to have a header size.........."); }).first == 400);
  CHECK(code([&] { store.add(plain, "MOCKRKNN 1\n"); }).first == 400);   // test models only with the test runtime
  CHECK(code([&] { store.add(plain, make_rknn(rknn_desc(kV8Outs, "rk3566"))); }).first == 400);
  CHECK(code([&] { store.add(plain, make_rknn(rknn_desc({{1, 84, 8400}}))); }).first == 400);
  plain.filename = "../evil.rknn";
  CHECK(code([&] { store.add(plain, v8); }).first == 400);
  plain.filename = "model.onnx";
  CHECK(code([&] { store.add(plain, v8); }).first == 400);
  plain.filename = "ok.rknn";
  plain.version = "yolov7";
  CHECK(code([&] { store.add(plain, v8); }).first == 400);
  CHECK_FALSE(fs::exists(dir + "/ok.rknn"));
  CHECK_FALSE(fs::exists(dir + "/bad.rknn"));
  CHECK(store.list().size() == 3);

  // Edit: sizes, then relabel (sizes follow their label).
  const uint64_t gen = store.generation();
  m = store.update("fuel", json::parse(R"({"name":"Fuel v1","classes":[{"widthM":0.15,"heightM":0.15,"centerHeightM":null},{"widthM":0.36,"heightM":0.05,"centerHeightM":0.03}]})"));
  CHECK(store.generation() != gen);
  CHECK(m.name == "Fuel v1");
  CHECK(*m.classes[0].width_m == 0.15);
  CHECK_FALSE(m.classes[0].center_height_m.has_value());
  CHECK(*m.classes[1].center_height_m == 0.03);
  m = store.update("fuel", json::parse(R"({"labels":["note","fuel","robot"]})"));
  REQUIRE(m.classes.size() == 3);
  CHECK(*m.classes[0].width_m == 0.36);
  CHECK(*m.classes[1].width_m == 0.15);
  CHECK_FALSE(m.classes[2].width_m.has_value());
  CHECK(code([&] { store.update("fuel", json::parse(R"({"classes":[{}]})")); }).first == 400);
  CHECK(code([&] { store.update("fuel", json::parse(R"({"classes":[{"widthM":-1},{},{}]})")); }).first == 400);
  CHECK(code([&] { store.update("fuel", json::parse(R"({"classes":[{"radius":1},{},{}]})")); }).first == 400);
  CHECK(code([&] { store.update("fuel", json::parse(R"({"id":"other"})")); }).first == 400);
  CHECK(code([&] { store.update("fuel", json::parse(R"({"version":"yolov9"})")); }).first == 400);
  CHECK(code([&] { store.update("nope", json::parse(R"({"name":"x"})")); }) == std::make_pair(404, std::string("not_found")));
  // The store is re-read from disk: a second instance sees the same thing.
  ModelStore again(dir);
  auto g = again.get("fuel");
  REQUIRE(g);
  CHECK(g->name == "Fuel v1");
  CHECK(g->labels.size() == 3);
  CHECK(*g->classes[1].height_m == 0.15);
  const json api = ModelStore::to_json(*g, {"cam0"});
  CHECK(api.at("family") == "rknn");
  CHECK(api.at("usedBy") == json::array({"cam0"}));
  CHECK(api.at("classes")[2].at("widthM").is_null());

  // Replace keeps sizes of labels that stay, and the file identity changes.
  const int64_t stamp = g->file_stamp;
  up.replace = true;
  up.labels_csv = "fuel,other";
  std::string v8b = v8;
  v8b[100] ^= 1;
  v8b += std::string(8, '\0');
  m = store.add(up, v8b);
  CHECK(*m.classes[0].width_m == 0.15);
  CHECK_FALSE(m.classes[1].width_m.has_value());
  CHECK(store.get("fuel")->file_stamp != stamp);

  // A model file dropped in by hand, PhotonVision style, with its labels file.
  REQUIRE(fs::atomic_write(dir + "/coral-640-640-yolov8n.rknn", v8));
  REQUIRE(fs::atomic_write(dir + "/coral-640-640-yolov8n-labels.txt", "coral\nalgae\n"));
  auto pv = store.get("coral-640-640-yolov8n");
  REQUIRE(pv);
  CHECK(pv->version == "yolov8");
  CHECK(pv->labels == std::vector<std::string>{"coral", "algae"});

  store.remove("best");
  CHECK_FALSE(store.get("best"));
  CHECK(code([&] { store.remove("best"); }).first == 404);
  CHECK_FALSE(store.get("../fuel"));
  fs::remove_tree(dir);
}

TEST_CASE("npu: kernel load string") {
  auto l = parse_npu_load("NPU load:  Core0: 12%, Core1:  0%, Core2: 97%,\n");
  REQUIRE(l);
  CHECK(*l == std::vector<int>{12, 0, 97});
  l = parse_npu_load("NPU load:  34%\n");
  REQUIRE(l);
  CHECK(*l == std::vector<int>{34});
  CHECK_FALSE(parse_npu_load("nonsense"));
  CHECK_FALSE(parse_npu_load(""));
}

// ---- the worker process and the pipeline, with the mock runtime ---------------------------------

#ifdef ORION_TEST_NPU_WORKER

namespace {

NpuRuntime mock_runtime() {
  NpuRuntime rt;
  rt.worker = ORION_TEST_NPU_WORKER;
  rt.library = ORION_TEST_MOCK_RKNN;
  rt.device = true;
  rt.mock = true;
  return rt;
}

std::string write_model(const std::string& dir, const std::string& name, const std::string& text) {
  const std::string path = dir + "/" + name;
  REQUIRE(fs::atomic_write(path, "MOCKRKNN 1\n" + text));
  return path;
}

}  // namespace

TEST_CASE("npu worker: load, run and decode through the real protocol") {
  const std::string dir = temp_dir("worker");
  const NpuRuntime rt = mock_runtime();
  for (const char* layout : {"yolov8", "yolov5"}) {
    for (int quant : {1, 0}) {
      CAPTURE(layout);
      CAPTURE(quant);
      const std::string model = write_model(
          dir, "m.rknn",
          std::string("layout ") + layout + "\ninput 640 480 3\nclasses 3\nquant " + std::to_string(quant) +
              "\nbox 1 100 120 220 260 0.9\nbox 2 400 300 464 364 0.7\n");
      NpuWorker w;
      std::string err;
      REQUIRE_MESSAGE(w.start(rt, err), err);
      CHECK(w.library() == rt.library);
      NpuModelInfo info;
      REQUIRE_MESSAGE(w.load(model, 1u << 1, info, err), err);
      CHECK(info.in_w == 640);
      CHECK(info.in_h == 480);
      CHECK(info.in_c == 3);
      CHECK(info.api_version.find("mock") != std::string::npos);
      YoloDecoder dec;
      REQUIRE_MESSAGE(dec.configure(info, err), err);
      CHECK(std::string(dec.layout().name()) == layout);
      CHECK(dec.layout().num_classes == 3);
      CHECK(dec.quantized() == (quant == 1));
      std::memset(w.input(), 0, info.input_bytes);
      uint32_t us = 0;
      std::vector<objdet::Detection> dets;
      for (int k = 0; k < 3; ++k) {
        REQUIRE_MESSAGE(w.run(us, err), err);
        dec.decode(info, DecodeParams{}, dets);
        REQUIRE(dets.size() == 2);
        CHECK(dets[0].cls == 1);
        CHECK(dets[0].score == doctest::Approx(0.9).epsilon(0.02));
        CHECK(std::fabs(dets[0].x1 - 100) < 2.5f);
        CHECK(std::fabs(dets[0].y1 - 120) < 2.5f);
        CHECK(std::fabs(dets[0].x2 - 220) < 2.5f);
        CHECK(std::fabs(dets[0].y2 - 260) < 2.5f);
        CHECK(dets[1].cls == 2);
        CHECK(std::fabs(dets[1].x1 - 400) < 2.5f);
        CHECK(std::fabs(dets[1].y2 - 364) < 2.5f);
      }
      w.stop();
      CHECK_FALSE(w.running());
    }
  }
  fs::remove_tree(dir);
}

TEST_CASE("npu worker: failures are reported, a hang is killed, the next worker works") {
  const std::string dir = temp_dir("workerfail");
  const NpuRuntime rt = mock_runtime();
  std::string err;
  NpuModelInfo info;
  uint32_t us = 0;
  {
    NpuRuntime bad = rt;
    bad.library = dir + "/missing.so";
    NpuWorker w;
    CHECK_FALSE(w.start(bad, err));
    CHECK(err.find("missing.so") != std::string::npos);
    bad = rt;
    bad.worker = dir + "/no-such-worker";
    CHECK_FALSE(w.start(bad, err));
    CHECK_FALSE(w.running());
  }
  {
    NpuWorker w;
    REQUIRE(w.start(rt, err));
    CHECK_FALSE(w.run(us, err));   // nothing loaded
    CHECK_FALSE(w.load(dir + "/nope.rknn", 0, info, err));
    CHECK(w.running());            // a bad model does not end the worker
    CHECK_FALSE(w.load(write_model(dir, "junk.rknn", "input 7 7 3\n"), 0, info, err));
    REQUIRE_MESSAGE(w.load(write_model(dir, "fail.rknn", "fail_run_at 2\nbox 0 10 10 90 90 0.9\n"), 0, info, err), err);
    CHECK(w.run(us, err));
    CHECK_FALSE(w.run(us, err));   // the runtime reports a failed inference...
    CHECK(w.running());            // ...and the worker stays
    CHECK(w.run(us, err));
  }
  {
    NpuWorker w;
    REQUIRE(w.start(rt, err));
    REQUIRE(w.load(write_model(dir, "crash.rknn", "crash_at 2\n"), 0, info, err));
    CHECK(w.run(us, err));
    CHECK_FALSE(w.run(us, err));
    CHECK_FALSE(w.running());
    REQUIRE(w.start(rt, err));     // the same object starts a fresh process
    REQUIRE(w.load(write_model(dir, "ok.rknn", "box 0 10 10 90 90 0.9\n"), 0, info, err));
    CHECK(w.run(us, err));
  }
  {
    NpuWorker w;
    REQUIRE(w.start(rt, err));
    REQUIRE(w.load(write_model(dir, "hang.rknn", "hang_at 1\n"), 0, info, err));
    const int64_t t0 = mono_us();
    CHECK_FALSE(w.run(us, err, 300));
    CHECK(mono_us() - t0 < 2'000'000);
    CHECK(err.find("no answer") != std::string::npos);
    CHECK_FALSE(w.running());
  }
  fs::remove_tree(dir);
}

TEST_CASE("object pipeline: frames in, tracked and located objects out") {
  const std::string dir = temp_dir("pipeline");
  const NpuRuntime rt = mock_runtime();
  ModelStore store(dir);
  store.set_allow_mock(true);
  ModelStore::Upload up;
  up.filename = "ball-640-640-yolov8n.rknn";
  up.has_labels = true;
  up.labels_csv = "ball";
  // `bright` mode: one box around the bright pixels of the input, so the result proves that the
  // frame went through letterboxing, the shared memory and the coordinate mapping back.
  store.add(up, "MOCKRKNN 1\nlayout yolov8\ninput 640 640 3\nclasses 1\nmode bright\ndelay_ms 4\n");
  store.update("ball", json::parse(R"({"classes":[{"widthM":0.2,"heightM":0.2,"centerHeightM":null}]})"));

  std::atomic<int> woke{0};
  ObjectPipeline::Deps deps;
  deps.models = &store;
  deps.runtime = &rt;
  deps.on_result = [&] { woke.fetch_add(1); };
  ObjectPipeline pipe("cam0", deps);
  CHECK(pipe.status().state == "off");
  CHECK(pipe.wants(0) == ObjectPipeline::Want::None);

  // 1280x960 gray camera, calibrated, 0.6 m up looking 25 deg down.
  ObjectContext ctx;
  ctx.cfg.enabled = true;
  ctx.cfg.model = "ball";
  ctx.nickname = "cam0";
  ctx.width = 1280;
  ctx.height = 960;
  ctx.format = "GREY";
  ctx.r2c.t = {0.2, 0.0, 0.6};
  ctx.r2c.R = rot_rpy(0, deg2rad(25), 0);
  ctx.model = CameraModel::from({900, 0, 640, 0, 900, 480, 0, 0, 1}, {0, 0, 0, 0, 0}, 1280, 960);
  pipe.configure(ctx);
  CHECK(pipe.status().state == "starting");   // no NPU cores assigned yet
  pipe.set_resources({0, 1}, {});

  FramePool pool;
  pool.init(8, size_t(1280) * 960);
  // The ball: 0.2 m, centre at (2.0, 0.3, 0.1) in the robot frame -> its box in the image.
  const Vec3 centre{2.0, 0.3, 0.1};
  const Vec3 pc = ctx.r2c.inverse() * centre;
  const double u = 640 + 900 * (-pc.y / pc.x), v = 480 + 900 * (-pc.z / pc.x), half = 900 * 0.1 / pc.x;
  auto frame = [&](uint32_t seq, double dx) {
    FrameRef g = pool.acquire();
    REQUIRE(g);
    std::memset(g->data, 30, size_t(1280) * 960);
    for (int y = int(v - half); y < int(v + half); ++y)
      std::memset(g->data + size_t(y) * 1280 + int(u + dx - half), 255, size_t(2 * half));
    g->meta.width = 1280;
    g->meta.height = 960;
    g->meta.stride = 1280;
    ObjectFrame f;
    f.gray = std::move(g);
    f.width = 1280;
    f.height = 960;
    f.seq = seq;
    f.t_cap = mono_us();
    return f;
  };

  ObjectsResultData r;
  uint64_t last = 0;
  uint32_t track = 0;
  int got = 0;
  const int64_t deadline = mono_us() + 20'000'000;
  for (uint32_t seq = 1; got < 12 && mono_us() < deadline; ++seq) {
    // What the capture thread does: offer a frame only when a worker wants one.
    if (pipe.wants(mono_us()) == ObjectPipeline::Want::None) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      --seq;
      continue;
    }
    pipe.offer(frame(seq, 0));
    for (int k = 0; k < 400; ++k) {
      const uint64_t s = pipe.latest(r);
      if (s != last && r.valid && r.seq == seq) {
        last = s;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    REQUIRE(r.seq == seq);
    ++got;
    REQUIRE(r.objects.size() == 1);
    const ObjectOut& o = r.objects[0];
    CHECK(o.label == "ball");
    CHECK(o.class_id == 0);
    CHECK(r.width == 1280);
    CHECK(r.calibrated);
    // The box, back in camera pixels (the mock's box tensor is quantized: a few pixels).
    CHECK(std::fabs(o.box[0] - (u - half)) < 6);
    CHECK(std::fabs(o.box[1] - (v - half)) < 6);
    CHECK(std::fabs(o.box[2] - (u + half)) < 6);
    CHECK(std::fabs(o.box[3] - (v + half)) < 6);
    // Located: fused ground-plane + size solve, within a few centimetres of the truth.
    CHECK(int(o.flags) == (kObjBearingValid | kObjPositionValid | kObjGround | kObjSize));
    CHECK((o.robot - centre).norm() < 0.08);
    CHECK(o.range_std > 0);
    CHECK(o.range_std < 0.2);
    CHECK(o.distance == doctest::Approx((centre - ctx.r2c.t).norm()).epsilon(0.05));
    CHECK_FALSE(o.has_field);   // no robot pose without NT
    if (!track) track = o.track_id;
    CHECK(o.track_id == track);
    CHECK(o.age_frames == got);
  }
  CHECK(got == 12);
  CHECK(woke.load() >= 12);
  ObjectStatusData st = pipe.status();
  CHECK(st.state == "running");
  CHECK(st.model == "ball");
  CHECK(st.layout == "yolov8");
  CHECK(st.in_w == 640);
  CHECK(st.num_classes == 1);
  CHECK(st.quantized.value_or(false));
  CHECK(st.input == "gray");
  CHECK(st.workers == 2);
  CHECK(st.cores == std::vector<int>{0, 1});
  CHECK(st.results >= 12);
  CHECK(st.errors == 0);
  CHECK(st.infer_ms >= 3.0);
  CHECK(st.warnings.empty());

  // Live changes that need no restart: confidence above the mock's score -> no objects.
  ctx.cfg.confidence = 0.99;
  pipe.configure(ctx);
  for (int k = 0; k < 500 && pipe.wants(mono_us()) == ObjectPipeline::Want::None; ++k)
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  pipe.offer(frame(1000, 0));
  for (int k = 0; k < 500; ++k) {
    pipe.latest(r);
    if (r.seq == 1000) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  REQUIRE(r.seq == 1000);
  CHECK(r.objects.empty());
  CHECK(pipe.status().restarts == 0);
  CHECK(pipe.status().workers == 2);

  // maxFps: a frame right after an accepted one is not wanted.
  ctx.cfg.confidence = 0.5;
  ctx.cfg.max_fps = 2;
  pipe.configure(ctx);
  for (int k = 0; k < 500 && pipe.wants(mono_us() + 10'000'000) == ObjectPipeline::Want::None; ++k)
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  ObjectFrame f = frame(2000, 0);
  const int64_t t_offer = f.t_cap;
  pipe.offer(std::move(f));
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  CHECK(pipe.wants(t_offer + 100'000) == ObjectPipeline::Want::None);
  CHECK(pipe.wants(t_offer + 600'000) == ObjectPipeline::Want::Gray);

  // Unknown model, then disabled.
  ctx.cfg.model = "gone";
  pipe.configure(ctx);
  st = pipe.status();
  CHECK(st.state == "unavailable");
  CHECK(st.error.find("gone") != std::string::npos);
  CHECK(pipe.wants(mono_us()) == ObjectPipeline::Want::None);
  ctx.cfg.enabled = false;
  pipe.configure(ctx);
  CHECK(pipe.status().state == "off");

  // No runtime: says why.
  NpuRuntime none;
  none.reason = "librknnrt.so not found";
  ObjectPipeline::Deps d2 = deps;
  d2.runtime = &none;
  ObjectPipeline p2("cam1", d2);
  ctx.cfg.enabled = true;
  ctx.cfg.model = "ball";
  p2.configure(ctx);
  p2.set_resources({0}, {});
  CHECK(p2.status().state == "unavailable");
  CHECK(p2.status().error == "librknnrt.so not found");

  pipe.stop();
  fs::remove_tree(dir);
}

TEST_CASE("object pipeline: a crashing runtime is restarted, a model that cannot load is an error") {
  const std::string dir = temp_dir("pipefail");
  const NpuRuntime rt = mock_runtime();
  ModelStore store(dir);
  store.set_allow_mock(true);
  ModelStore::Upload up;
  up.filename = "crashy.rknn";
  up.version = "yolov8";
  store.add(up, "MOCKRKNN 1\ninput 320 320 3\ncrash_at 3\nbox 0 10 10 90 90 0.9\n");
  up.filename = "broken.rknn";
  store.add(up, "MOCKRKNN 1\ninput 7 7 3\n");   // the runtime refuses it

  ObjectPipeline::Deps deps;
  deps.models = &store;
  deps.runtime = &rt;
  ObjectPipeline pipe("cam0", deps);
  ObjectContext ctx;
  ctx.cfg.enabled = true;
  ctx.cfg.model = "crashy";
  ctx.width = 320;
  ctx.height = 320;
  ctx.format = "GREY";
  pipe.configure(ctx);
  pipe.set_resources({0}, {});
  FramePool pool;
  pool.init(8, size_t(320) * 320);
  ObjectsResultData r;
  uint32_t seq = 0;
  const int64_t deadline = mono_us() + 20'000'000;
  // Every third inference kills the process; results keep coming from its successors.
  while (pipe.status().restarts < 2 && mono_us() < deadline) {
    if (pipe.wants(mono_us()) != ObjectPipeline::Want::None) {
      FrameRef g = pool.acquire();
      REQUIRE(g);
      g->meta.width = g->meta.height = g->meta.stride = 320;
      ObjectFrame f;
      f.gray = std::move(g);
      f.width = f.height = 320;
      f.seq = ++seq;
      f.t_cap = mono_us();
      pipe.offer(std::move(f));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(3));
  }
  ObjectStatusData st = pipe.status();
  CHECK(st.restarts >= 2);
  CHECK(st.results >= 4);
  CHECK(st.errors >= 2);
  pipe.latest(r);
  CHECK(r.valid);
  CHECK(r.objects.size() == 1);
  CHECK_FALSE(r.calibrated);
  CHECK(int(r.objects[0].flags) == 0);   // no calibration: a box, no bearing

  ctx.cfg.model = "broken";
  pipe.configure(ctx);
  for (int k = 0; k < 1000 && pipe.status().state != "error"; ++k) std::this_thread::sleep_for(std::chrono::milliseconds(5));
  st = pipe.status();
  CHECK(st.state == "error");
  CHECK(st.error.find("could not be loaded") != std::string::npos);
  CHECK(st.workers == 0);
  pipe.stop();
  fs::remove_tree(dir);
}

#endif   // ORION_TEST_NPU_WORKER
