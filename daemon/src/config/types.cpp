#include "config/types.h"

#include "nt/discovery.h"

#include <cmath>
#include <format>

namespace orion {

namespace {

[[noreturn]] void bad(const std::string& field, const std::string& why) {
  throw ConfigError(field + ": " + why);
}

const json* get(const json& j, const char* key) {
  auto it = j.find(key);
  if (it == j.end()) return nullptr;
  return &*it;
}

double num(const json& j, const char* key, double def, double lo, double hi, const std::string& ctx) {
  const json* v = get(j, key);
  if (!v) return def;
  if (!v->is_number()) bad(ctx + key, "must be a number");
  double d = v->get<double>();
  if (!std::isfinite(d) || d < lo || d > hi) bad(ctx + key, std::format("must be in [{}, {}]", lo, hi));
  return d;
}

int integer(const json& j, const char* key, int def, int lo, int hi, const std::string& ctx) {
  const json* v = get(j, key);
  if (!v) return def;
  if (!v->is_number_integer() && !(v->is_number_float() && std::floor(v->get<double>()) == v->get<double>()))
    bad(ctx + key, std::format("must be an integer in [{}, {}]", lo, hi));
  double d = v->get<double>();
  if (d < lo || d > hi) bad(ctx + key, std::format("must be an integer in [{}, {}]", lo, hi));
  return int(d);
}

bool boolean(const json& j, const char* key, bool def, const std::string& ctx) {
  const json* v = get(j, key);
  if (!v) return def;
  if (!v->is_boolean()) bad(ctx + key, "must be a boolean");
  return v->get<bool>();
}

std::string str(const json& j, const char* key, const std::string& def, size_t max_len, const std::string& ctx) {
  const json* v = get(j, key);
  if (!v) return def;
  if (!v->is_string()) bad(ctx + key, "must be a string");
  std::string s = v->get<std::string>();
  if (s.size() > max_len) bad(ctx + key, std::format("longer than {} characters", max_len));
  return s;
}

std::vector<int> int_list(const json& j, const char* key, int lo, int hi, size_t max_n, const std::string& ctx) {
  const json* v = get(j, key);
  if (!v) return {};
  if (!v->is_array()) bad(ctx + key, "must be an array of integers");
  if (v->size() > max_n) bad(ctx + key, "too many entries");
  std::vector<int> out;
  for (const auto& e : *v) {
    if (!e.is_number_integer()) bad(ctx + key, "must be an array of integers");
    long long x = e.get<long long>();
    if (x < lo || x > hi) bad(ctx + key, std::format("entries must be in [{}, {}]", lo, hi));
    out.push_back(int(x));
  }
  return out;
}

void require_object(const json& j, const std::string& ctx) {
  if (!j.is_object()) bad(ctx.empty() ? "body" : ctx.substr(0, ctx.size() - 1), "must be an object");
}

}  // namespace

bool valid_nickname(const std::string& s) {
  if (s.empty() || s.size() > 32) return false;
  for (char c : s)
    if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-')) return false;
  return true;
}

bool valid_camera_id(const std::string& s) {
  if (s.empty() || s.size() > 128) return false;
  for (char c : s)
    if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-' || c == '.' || c == ':'))
      return false;
  return s != "." && s != "..";
}

json to_json(const Transform3dCfg& t) {
  return {{"x", t.x}, {"y", t.y}, {"z", t.z}, {"rollDeg", t.roll_deg}, {"pitchDeg", t.pitch_deg}, {"yawDeg", t.yaw_deg}};
}

json to_json(const VideoMode& m) {
  return {{"width", m.width}, {"height", m.height}, {"fps", m.fps}, {"format", m.format}};
}

Transform3dCfg transform_from_json(const json& j) {
  require_object(j, "transform.");
  Transform3dCfg t;
  const std::string c = "transform.";
  t.x = num(j, "x", 0, -100, 100, c);
  t.y = num(j, "y", 0, -100, 100, c);
  t.z = num(j, "z", 0, -100, 100, c);
  t.roll_deg = num(j, "rollDeg", 0, -360, 360, c);
  t.pitch_deg = num(j, "pitchDeg", 0, -360, 360, c);
  t.yaw_deg = num(j, "yawDeg", 0, -360, 360, c);
  return t;
}

VideoMode mode_from_json(const json& j) {
  require_object(j, "mode.");
  VideoMode m;
  const std::string c = "mode.";
  m.width = integer(j, "width", m.width, 16, 8192, c);
  m.height = integer(j, "height", m.height, 16, 8192, c);
  m.fps = num(j, "fps", m.fps, 1, 1000, c);
  m.format = str(j, "format", m.format, 8, c);
  if (m.format.empty()) bad("mode.format", "must not be empty");
  return m;
}

TrackingConfig TrackingCfg::to_library() const {
  TrackingConfig t;
  t.enabled = enabled;
  t.full_scan_interval = full_scan_interval;
  t.scan_bands = scan_bands;
  t.band_overlap_px = band_overlap_px;
  t.roi_margin = float(roi_margin);
  t.velocity_margin = float(velocity_margin);
  t.min_roi_px = float(min_roi_px);
  t.max_rois = max_rois;
  t.max_roi_area_fraction = float(max_roi_area_fraction);
  t.max_frame_work = float(max_frame_work);
  t.strict_rerun = strict_rerun;
  t.lost_search_px = float(lost_search_px);
  t.max_frame_gap_us = max_frame_gap_us;
  t.max_missed_frames = max_missed_frames;
  t.use_hints = map_guided;
  t.hint_motion_margin = float(hint_motion_margin);
  t.max_hint_work = float(max_hint_work);
  t.hinted_scan_bands = hinted_scan_bands;
  t.hint_suspend_frames = hint_suspend_frames;
  t.trust_hints = map_guided && map_trusted;
  t.trusted_full_scan_interval = trusted_full_scan_interval;
  return t;
}

bool stream_preset_values(const std::string& preset, double& max_fps, int& scale, int& quality) {
  if (preset == "low") max_fps = 10, scale = 4, quality = 50;
  else if (preset == "medium") max_fps = 15, scale = 2, quality = 60;
  else if (preset == "high") max_fps = 30, scale = 2, quality = 70;
  else if (preset == "full") max_fps = 30, scale = 1, quality = 85;
  else return false;
  return true;
}

std::string stream_preset_of(double max_fps, int scale, int quality) {
  for (const char* p : {"low", "medium", "high", "full"}) {
    double f;
    int sc, q;
    stream_preset_values(p, f, sc, q);
    if (f == max_fps && sc == scale && q == quality) return p;
  }
  return "custom";
}

json to_json(const TrackingCfg& t) {
  return {{"enabled", t.enabled},
          {"fullScanInterval", t.full_scan_interval},
          {"scanBands", t.scan_bands},
          {"bandOverlapPx", t.band_overlap_px},
          {"roiMargin", t.roi_margin},
          {"velocityMargin", t.velocity_margin},
          {"minRoiPx", t.min_roi_px},
          {"maxRois", t.max_rois},
          {"maxRoiAreaFraction", t.max_roi_area_fraction},
          {"maxFrameWork", t.max_frame_work},
          {"strictRerun", t.strict_rerun},
          {"lostSearchPx", t.lost_search_px},
          {"maxFrameGapUs", t.max_frame_gap_us},
          {"maxMissedFrames", t.max_missed_frames},
          {"mapGuided", t.map_guided},
          {"hintMotionMargin", t.hint_motion_margin},
          {"maxHintWork", t.max_hint_work},
          {"hintedScanBands", t.hinted_scan_bands},
          {"hintSuspendFrames", t.hint_suspend_frames},
          {"mapPosSigmaM", t.map_pos_sigma_m},
          {"mapYawSigmaDeg", t.map_yaw_sigma_deg},
          {"mapTrusted", t.map_trusted},
          {"trustedFullScanInterval", t.trusted_full_scan_interval}};
}

json to_json(const ObjectDetectionCfg& o) {
  return {{"enabled", o.enabled},
          {"model", o.model},
          {"confidence", o.confidence},
          {"nms", o.nms},
          {"maxDetections", o.max_detections},
          {"maxFps", o.max_fps},
          {"parallelism", o.parallelism},
          {"color", o.color},
          {"classes", o.classes},
          {"solve", o.solve}};
}

json to_json(const CameraConfig& c) {
  json controls = json::object();
  for (const auto& [k, v] : c.controls) controls[k] = v;
  const auto& d = c.detector;
  const auto& p = c.pose;
  return {
      {"nickname", c.nickname},
      {"enabled", c.enabled},
      {"source", c.source},
      {"mode", to_json(c.mode)},
      {"controls", controls},
      {"robotToCamera", to_json(c.robot_to_camera)},
      {"sensorLatencyMs", c.sensor_latency_ms},
      {"transferTimeMs", c.transfer_time_ms},
      {"lastDevice", {{"name", c.last_device_name}, {"usbPath", c.last_usb_path}}},
      {"cpuAffinity", c.cpu_affinity},
      {"jpegDecoder", c.jpeg_decoder},
      {"detector",
       {{"family", d.family}, {"threads", d.threads}, {"quadDecimate", d.quad_decimate},
        {"quadSigma", d.quad_sigma}, {"refineEdges", d.refine_edges}, {"subpixelRefine", d.subpixel_refine},
        {"fastQuads", d.fast_quads}, {"patternFit", d.pattern_fit},
        {"decodeSharpening", d.decode_sharpening}, {"maxHamming", d.max_hamming},
        {"minDecisionMargin", d.min_decision_margin}, {"minTagSidePx", d.min_tag_side_px},
        {"minWhiteBlackDiff", d.min_white_black_diff}, {"allowedIds", d.allowed_ids}}},
      {"pose",
       {{"tagSizeM", p.tag_size_m}, {"multiTag", p.multi_tag}, {"headingConstrained", p.heading_constrained},
        {"maxAmbiguity", p.max_ambiguity}, {"maxTagDistanceM", p.max_tag_distance_m},
        {"modelSigmaPx", p.model_sigma_px}, {"headingSigmaDeg", p.heading_sigma_deg},
        {"weightedSolve", p.weighted_solve}}},
      {"stream",
       {{"maxFps", c.stream.max_fps}, {"scale", c.stream.scale}, {"quality", c.stream.quality},
        {"overlay", c.stream.overlay}, {"preset", c.stream.preset}}},
      {"tracking", to_json(c.tracking)},
      {"objectDetection", to_json(c.object_detection)},
  };
}

CameraConfig camera_config_from_json(const json& j) {
  require_object(j, "");
  CameraConfig c;
  c.nickname = str(j, "nickname", c.nickname, 32, "");
  if (!valid_nickname(c.nickname)) bad("nickname", "must match [a-zA-Z0-9_-]{1,32}");
  c.enabled = boolean(j, "enabled", c.enabled, "");
  c.source = str(j, "source", c.source, 1024, "");
  if (const json* m = get(j, "mode")) c.mode = mode_from_json(*m);
  if (const json* ctl = get(j, "controls")) {
    if (!ctl->is_object()) bad("controls", "must be an object");
    for (auto it = ctl->begin(); it != ctl->end(); ++it) {
      if (!it.value().is_number()) bad("controls." + it.key(), "must be a number");
      if (it.key().empty() || it.key().size() > 64) bad("controls", "bad control id");
      c.controls[it.key()] = it.value().get<double>();
    }
  }
  if (const json* t = get(j, "robotToCamera")) c.robot_to_camera = transform_from_json(*t);
  c.sensor_latency_ms = num(j, "sensorLatencyMs", c.sensor_latency_ms, 0, 100, "");
  c.transfer_time_ms = num(j, "transferTimeMs", c.transfer_time_ms, 0, 200, "");
  if (const json* ld = get(j, "lastDevice")) {
    require_object(*ld, "lastDevice.");
    c.last_device_name = str(*ld, "name", "", 256, "lastDevice.");
    c.last_usb_path = str(*ld, "usbPath", "", 512, "lastDevice.");
  }
  c.cpu_affinity = int_list(j, "cpuAffinity", 0, 1023, 64, "");
  c.jpeg_decoder = str(j, "jpegDecoder", c.jpeg_decoder, 16, "");
  if (c.jpeg_decoder != "turbo" && c.jpeg_decoder != "parallel") bad("jpegDecoder", "must be turbo or parallel");
  if (const json* d = get(j, "detector")) {
    require_object(*d, "detector.");
    const std::string ctx = "detector.";
    auto& o = c.detector;
    o.family = str(*d, "family", o.family, 16, ctx);
    if (o.family != "tag36h11" && o.family != "tag16h5" && o.family != "tag25h9")
      bad("detector.family", "must be tag36h11, tag16h5 or tag25h9");
    o.threads = integer(*d, "threads", o.threads, 1, 8, ctx);
    o.quad_decimate = num(*d, "quadDecimate", o.quad_decimate, 1, 8, ctx);
    o.quad_sigma = num(*d, "quadSigma", o.quad_sigma, -5, 5, ctx);
    o.refine_edges = boolean(*d, "refineEdges", o.refine_edges, ctx);
    o.fast_quads = boolean(*d, "fastQuads", o.fast_quads, ctx);
    o.pattern_fit = boolean(*d, "patternFit", o.pattern_fit, ctx);
    o.subpixel_refine = boolean(*d, "subpixelRefine", o.subpixel_refine, ctx);
    o.decode_sharpening = num(*d, "decodeSharpening", o.decode_sharpening, 0, 5, ctx);
    o.max_hamming = integer(*d, "maxHamming", o.max_hamming, 0, 3, ctx);
    o.min_decision_margin = num(*d, "minDecisionMargin", o.min_decision_margin, 0, 1000, ctx);
    o.min_tag_side_px = num(*d, "minTagSidePx", o.min_tag_side_px, 1, 2000, ctx);
    o.min_white_black_diff = integer(*d, "minWhiteBlackDiff", o.min_white_black_diff, 0, 255, ctx);
    o.allowed_ids = int_list(*d, "allowedIds", 0, 4095, 1024, ctx);
  }
  if (const json* p = get(j, "pose")) {
    require_object(*p, "pose.");
    const std::string ctx = "pose.";
    auto& o = c.pose;
    o.tag_size_m = num(*p, "tagSizeM", o.tag_size_m, 0.01, 2.0, ctx);
    o.multi_tag = boolean(*p, "multiTag", o.multi_tag, ctx);
    o.heading_constrained = str(*p, "headingConstrained", o.heading_constrained, 8, ctx);
    if (o.heading_constrained != "off" && o.heading_constrained != "auto" && o.heading_constrained != "always")
      bad("pose.headingConstrained", "must be off, auto or always");
    o.max_ambiguity = num(*p, "maxAmbiguity", o.max_ambiguity, 0, 1, ctx);
    o.max_tag_distance_m = num(*p, "maxTagDistanceM", o.max_tag_distance_m, 0.1, 100, ctx);
    o.model_sigma_px = num(*p, "modelSigmaPx", o.model_sigma_px, 0, 10, ctx);
    o.heading_sigma_deg = num(*p, "headingSigmaDeg", o.heading_sigma_deg, 0, 45, ctx);
    o.weighted_solve = boolean(*p, "weightedSolve", o.weighted_solve, ctx);
  }
  if (const json* s = get(j, "stream")) {
    require_object(*s, "stream.");
    const std::string ctx = "stream.";
    c.stream.max_fps = num(*s, "maxFps", c.stream.max_fps, 1, 120, ctx);
    c.stream.scale = integer(*s, "scale", c.stream.scale, 1, 8, ctx);
    c.stream.quality = integer(*s, "quality", c.stream.quality, 10, 100, ctx);
    c.stream.overlay = boolean(*s, "overlay", c.stream.overlay, ctx);
    // A named preset sets the three limits; otherwise the preset follows the values. (The PUT
    // handler turns a patch that edits maxFps / scale / quality into "custom".)
    c.stream.preset = str(*s, "preset", stream_preset_of(c.stream.max_fps, c.stream.scale, c.stream.quality), 16, ctx);
    if (c.stream.preset != "custom" &&
        !stream_preset_values(c.stream.preset, c.stream.max_fps, c.stream.scale, c.stream.quality))
      bad("stream.preset", "must be low, medium, high, full or custom");
  }
  // Configs saved before tracking existed have no "tracking": the library defaults apply.
  if (const json* t = get(j, "tracking")) {
    require_object(*t, "tracking.");
    const std::string ctx = "tracking.";
    auto& o = c.tracking;
    o.enabled = boolean(*t, "enabled", o.enabled, ctx);
    o.full_scan_interval = integer(*t, "fullScanInterval", o.full_scan_interval, 0, 10000, ctx);
    o.scan_bands = integer(*t, "scanBands", o.scan_bands, 0, 64, ctx);
    o.band_overlap_px = integer(*t, "bandOverlapPx", o.band_overlap_px, 0, 4096, ctx);
    o.roi_margin = num(*t, "roiMargin", o.roi_margin, 0, 10, ctx);
    o.velocity_margin = num(*t, "velocityMargin", o.velocity_margin, 0, 10, ctx);
    o.min_roi_px = num(*t, "minRoiPx", o.min_roi_px, 8, 4096, ctx);
    o.max_rois = integer(*t, "maxRois", o.max_rois, 1, 256, ctx);
    o.max_roi_area_fraction = num(*t, "maxRoiAreaFraction", o.max_roi_area_fraction, 0.01, 1, ctx);
    o.max_frame_work = num(*t, "maxFrameWork", o.max_frame_work, 0.05, 1, ctx);
    o.strict_rerun = boolean(*t, "strictRerun", o.strict_rerun, ctx);
    o.lost_search_px = num(*t, "lostSearchPx", o.lost_search_px, 0, 4096, ctx);
    o.max_frame_gap_us = integer(*t, "maxFrameGapUs", int(o.max_frame_gap_us), 1000, 10'000'000, ctx);
    o.max_missed_frames = integer(*t, "maxMissedFrames", o.max_missed_frames, 0, 1000, ctx);
    o.map_guided = boolean(*t, "mapGuided", o.map_guided, ctx);
    o.hint_motion_margin = num(*t, "hintMotionMargin", o.hint_motion_margin, 0, 10, ctx);
    o.max_hint_work = num(*t, "maxHintWork", o.max_hint_work, 0, 1, ctx);
    o.hinted_scan_bands = integer(*t, "hintedScanBands", o.hinted_scan_bands, 0, 64, ctx);
    o.hint_suspend_frames = integer(*t, "hintSuspendFrames", o.hint_suspend_frames, 0, 10000, ctx);
    o.map_pos_sigma_m = num(*t, "mapPosSigmaM", o.map_pos_sigma_m, 0, 5, ctx);
    o.map_yaw_sigma_deg = num(*t, "mapYawSigmaDeg", o.map_yaw_sigma_deg, 0, 45, ctx);
    o.map_trusted = boolean(*t, "mapTrusted", o.map_trusted, ctx);
    o.trusted_full_scan_interval =
        integer(*t, "trustedFullScanInterval", o.trusted_full_scan_interval, 1, 10000, ctx);
  }
  // Configs saved before object detection existed have no "objectDetection": it is off.
  if (const json* od = get(j, "objectDetection")) {
    require_object(*od, "objectDetection.");
    const std::string ctx = "objectDetection.";
    auto& o = c.object_detection;
    o.enabled = boolean(*od, "enabled", o.enabled, ctx);
    o.model = str(*od, "model", o.model, 64, ctx);
    for (unsigned char ch : o.model)
      if (!(std::isalnum(ch) || ch == '.' || ch == '_' || ch == '-')) bad("objectDetection.model", "is not a model id");
    o.confidence = num(*od, "confidence", o.confidence, 0.01, 1, ctx);
    o.nms = num(*od, "nms", o.nms, 0, 1, ctx);
    o.max_detections = integer(*od, "maxDetections", o.max_detections, 1, 64, ctx);
    o.max_fps = num(*od, "maxFps", o.max_fps, 0, 1000, ctx);
    o.parallelism = integer(*od, "parallelism", o.parallelism, 0, 3, ctx);
    o.color = str(*od, "color", o.color, 8, ctx);
    if (o.color != "auto" && o.color != "color" && o.color != "gray")
      bad("objectDetection.color", "must be auto, color or gray");
    if (get(*od, "classes")) o.classes = int_list(*od, "classes", 0, 65535, 1024, ctx);
    o.solve = str(*od, "solve", o.solve, 8, ctx);
    if (o.solve != "auto" && o.solve != "ground" && o.solve != "size" && o.solve != "off")
      bad("objectDetection.solve", "must be auto, ground, size or off");
  }
  return c;
}

json to_json(const Settings& s) {
  const auto& r = s.recording;
  return {
      {"teamNumber", s.team_number ? json(*s.team_number) : json(nullptr)},
      {"ntServer", s.nt_server ? json(*s.nt_server) : json(nullptr)},
      {"hostname", s.hostname},
      {"fieldLayout", s.field_layout},
      {"recording",
       {{"autoRecordOnEnable", r.auto_record_on_enable}, {"maxDiskUseMb", r.max_disk_use_mb},
        {"reserveFreeMb", r.reserve_free_mb}, {"rawJpegQuality", r.raw_jpeg_quality}, {"maxFps", r.max_fps},
        {"cameras", r.cameras}}},
      {"network",
       {{"fieldMode", s.network.field_mode},
        {"competitionBudgetMbps", s.network.competition_budget_mbps},
        {"homeBudgetMbps", s.network.home_budget_mbps ? json(*s.network.home_budget_mbps) : json(nullptr)},
        {"sseFrameHz", s.network.sse_frame_hz},
        {"ntConvenienceHz", s.network.nt_convenience_hz ? json(*s.network.nt_convenience_hz) : json(nullptr)}}},
  };
}

Settings settings_from_json(const json& j) {
  require_object(j, "");
  Settings s;
  if (const json* t = get(j, "teamNumber"); t && !t->is_null()) {
    if (!t->is_number_integer()) bad("teamNumber", "must be an integer or null");
    long long v = t->get<long long>();
    if (v < 1 || v > 25599) bad("teamNumber", "must be in [1, 25599]");
    s.team_number = int(v);
  }
  if (const json* n = get(j, "ntServer"); n && !n->is_null()) {
    if (!n->is_string()) bad("ntServer", "must be a string or null");
    std::string v = n->get<std::string>();
    if (v.size() > 300) bad("ntServer", "too long");
    // "" = use the team number. Otherwise host name, IPv4 (leading zeros read as decimal and
    // normalised: "10.02.54.2" -> "10.2.54.2"), "[IPv6]", each with an optional ":port".
    bool blank = v.find_first_not_of(" \t") == std::string::npos;
    if (blank) {
      s.nt_server.reset();
    } else {
      std::string err;
      auto t = discovery::parse_server(v, err);
      if (!t) bad("ntServer", err);
      s.nt_server = discovery::format_server(*t);
    }
  }
  s.hostname = str(j, "hostname", s.hostname, 63, "");
  if (s.hostname.empty()) bad("hostname", "must not be empty");
  for (char ch : s.hostname)
    if (!(std::isalnum(static_cast<unsigned char>(ch)) || ch == '-')) bad("hostname", "must match [a-zA-Z0-9-]+");
  s.field_layout = str(j, "fieldLayout", s.field_layout, 200, "");
  if (const json* r = get(j, "recording")) {
    require_object(*r, "recording.");
    const std::string ctx = "recording.";
    auto& o = s.recording;
    o.auto_record_on_enable = boolean(*r, "autoRecordOnEnable", o.auto_record_on_enable, ctx);
    o.max_disk_use_mb = num(*r, "maxDiskUseMb", o.max_disk_use_mb, 10, 1e8, ctx);
    o.reserve_free_mb = num(*r, "reserveFreeMb", o.reserve_free_mb, 0, 1e8, ctx);
    o.raw_jpeg_quality = integer(*r, "rawJpegQuality", o.raw_jpeg_quality, 10, 100, ctx);
    o.max_fps = num(*r, "maxFps", o.max_fps, 0, 240, ctx);
    if (const json* cams = get(*r, "cameras")) {
      if (!cams->is_array() || cams->size() > 64) bad("recording.cameras", "must be an array of camera ids");
      for (const auto& c : *cams) {
        if (!c.is_string() || !valid_camera_id(c.get<std::string>())) bad("recording.cameras", "bad camera id");
        o.cameras.push_back(c.get<std::string>());
      }
    }
  }
  if (const json* n = get(j, "network")) {
    require_object(*n, "network.");
    const std::string ctx = "network.";
    auto& o = s.network;
    o.field_mode = str(*n, "fieldMode", o.field_mode, 8, ctx);
    if (o.field_mode != "auto" && o.field_mode != "on" && o.field_mode != "off")
      bad("network.fieldMode", "must be auto, on or off");
    o.competition_budget_mbps = num(*n, "competitionBudgetMbps", o.competition_budget_mbps, 0.5, 100, ctx);
    if (const json* h = get(*n, "homeBudgetMbps")) {
      if (h->is_null()) o.home_budget_mbps.reset();
      else o.home_budget_mbps = num(*n, "homeBudgetMbps", 0, 0.5, 1000, ctx);
    }
    o.sse_frame_hz = num(*n, "sseFrameHz", o.sse_frame_hz, 1, 30, ctx);
    if (const json* h = get(*n, "ntConvenienceHz")) {
      if (h->is_null()) o.nt_convenience_hz.reset();
      else o.nt_convenience_hz = num(*n, "ntConvenienceHz", 0, 0, 120, ctx);
    }
  }
  return s;
}

void deep_merge(json& target, const json& patch) {
  if (!patch.is_object() || !target.is_object()) {
    target = patch;
    return;
  }
  for (auto it = patch.begin(); it != patch.end(); ++it) {
    auto t = target.find(it.key());
    if (t != target.end() && t->is_object() && it.value().is_object()) deep_merge(*t, it.value());
    else target[it.key()] = it.value();
  }
}

}  // namespace orion
