#include "app/json_api.h"

#include <cmath>

namespace orion::api {

json error_body(const std::string& code, const std::string& message) {
  return {{"error", {{"code", code}, {"message", message}}}};
}

json video_mode(const VideoMode& m) { return to_json(m); }

json control(const ControlInfo& c) {
  json j = {{"id", c.id},     {"name", c.name},          {"type", c.type},   {"min", c.min},
            {"max", c.max},   {"step", c.step},          {"default", c.def}, {"value", c.value},
            {"inactive", c.inactive}, {"unit", c.unit}};
  if (!c.menu.empty()) {
    json m = json::array();
    for (const auto& it : c.menu) m.push_back({{"value", it.value}, {"label", it.label}});
    j["menu"] = m;
  }
  return j;
}

static double r3(double v) { return std::round(v * 1000.0) / 1000.0; }

json camera_status(const CameraStatusData& s) {
  json j = {{"id", s.id},
            {"nickname", s.nickname},
            {"connected", s.connected},
            {"streaming", s.streaming},
            {"error", s.error.empty() ? json(nullptr) : json(s.error)},
            {"mode", s.mode ? video_mode(*s.mode) : json(nullptr)},
            {"fps", r3(s.fps)},
            {"captureFps", r3(s.capture_fps)},
            {"droppedFrames", s.dropped},
            {"tagsSeen", s.tags_seen},
            {"poseValid", s.pose_valid},
            {"calibrated", s.calibrated},
            {"timestampSource", s.ts_source},
            {"timestampDetail", s.ts_detail},
            {"latencyMs",
             {{"exposure", r3(s.lat_exposure)},
              {"transfer", r3(s.lat_transfer)},
              {"decode", r3(s.lat_decode)},
              {"detect", r3(s.lat_detect)},
              {"pose", r3(s.lat_pose)},
              {"publish", r3(s.lat_publish)},
              {"total", r3(s.lat_total)}}},
            {"latencyP99Ms", r3(s.lat_p99)},
            {"warnings", s.warnings},
            {"pausedByRobot", s.paused},
            {"fpsLimit", s.fps_limit > 0 ? json(r3(s.fps_limit)) : json(nullptr)},
            {"counters",
             {{"framesCaptured", s.frames_captured},
              {"framesProcessed", s.frames_processed},
              {"corruptFrames", s.corrupt_frames},
              {"badTimestamps", s.bad_timestamps},
              {"reconnects", s.reconnects},
              {"stalls", s.stalls},
              {"published", s.published}}},
            {"decoder", s.decoder}};
  if (s.pose_model) {
    const PoseModelData& m = *s.pose_model;
    j["poseModel"] = {{"width", m.width},   {"height", m.height}, {"fx", m.fx},
                      {"fy", m.fy},         {"cx", m.cx},         {"cy", m.cy},
                      {"distCoeffs", m.dist}, {"tagSizeM", m.tag_size_m}, {"maxAmbiguity", m.max_ambiguity}};
  } else {
    j["poseModel"] = nullptr;
  }
  j["objectDetection"] = object_status(s.objects);
  const auto& t = s.tracking;
  auto opt = [](const std::optional<double>& v) { return v ? json(r3(*v)) : json(nullptr); };
  auto pct = [](const TrackingStatusData::Pct& p) {
    return p.has ? json{{"p50", p.p50}, {"p99", p.p99}, {"n", p.n}} : json(nullptr);
  };
  j["tracking"] = {{"available", t.available},
                   {"enabled", t.enabled},
                   {"mode", t.mode.empty() ? json(nullptr) : json(t.mode)},
                   {"lastFallbackReason", t.last_reason.empty() ? json(nullptr) : json(t.last_reason)},
                   {"trackedFraction", opt(t.tracked_fraction)},
                   {"meanPixelFraction", opt(t.mean_pixel_fraction)},
                   {"numTracks", t.num_tracks},
                   {"fullScansPerS", opt(t.full_scans_per_s)},
                   {"newTags", t.new_tags},
                   {"lostTags", t.lost_tags},
                   {"researchRois", t.research_rois},
                   {"resets", t.resets},
                   {"lastResetReason", t.last_reset_reason.empty() ? json(nullptr) : json(t.last_reset_reason)},
                   {"detectUs", {{"full", pct(t.full)}, {"tracked", pct(t.tracked)}, {"fallbackFull", pct(t.fallback)}}},
                   {"mapGuided",
                    {{"enabled", t.map.enabled},
                     {"source", t.map.source},
                     {"hints", t.map.hints},
                     {"hintsAccepted", t.map.hints_accepted},
                     {"hintedTracks", t.map.hinted_tracks},
                     {"hintRois", t.map.hint_rois},
                     {"hintNewTags", t.map.hint_new_tags},
                     {"residualPx", opt(t.map.residual_px)},
                     {"confirmed", t.map.confirmed},
                     {"suspended", t.map.suspended},
                     {"hintedFraction", opt(t.map.hinted_fraction)},
                     {"trusted", t.map.trusted},
                     {"lastFrameTrusted", t.map.last_frame_trusted},
                     {"trustedFraction", opt(t.map.trusted_fraction)},
                     {"lastBreakReason", t.map.last_break_reason},
                     {"trustBreaks", t.map.trust_breaks}}}};
  return j;
}

json transform(const Pose3& p) {
  double r, pi, y;
  rpy_from_rot(p.R, r, pi, y);
  return {{"x", p.t.x}, {"y", p.t.y}, {"z", p.t.z}, {"rollDeg", rad2deg(r)}, {"pitchDeg", rad2deg(pi)}, {"yawDeg", rad2deg(y)}};
}

json object_status(const objdet::ObjectStatusData& s) {
  auto str = [](const std::string& v) { return v.empty() ? json(nullptr) : json(v); };
  auto dim = [](int v) { return v > 0 ? json(v) : json(nullptr); };
  return {{"state", s.state},
          {"error", str(s.error)},
          {"model", str(s.model)},
          {"layout", str(s.layout)},
          {"inputWidth", dim(s.in_w)},
          {"inputHeight", dim(s.in_h)},
          {"quantized", s.quantized ? json(*s.quantized) : json(nullptr)},
          {"numClasses", dim(s.num_classes)},
          {"input", str(s.input)},
          {"workers", s.workers},
          {"cores", s.cores},
          {"fps", r3(s.fps)},
          {"objects", s.objects},
          {"preprocessMs", r3(s.pre_ms)},
          {"inferenceMs", r3(s.infer_ms)},
          {"postprocessMs", r3(s.post_ms)},
          {"latencyMs", r3(s.lat_ms)},
          {"latencyP99Ms", r3(s.lat_p99)},
          {"counters", {{"results", s.results}, {"stale", s.stale}, {"errors", s.errors}, {"restarts", s.restarts}}},
          {"warnings", s.warnings}};
}

json objects_result(const objdet::ObjectsResultData& r) {
  auto r1 = [](double v) { return std::round(v * 10.0) / 10.0; };
  auto r4 = [](double v) { return std::round(v * 10000.0) / 10000.0; };
  json objs = json::array();
  for (const auto& o : r.objects) {
    const bool bearing = o.flags & objdet::kObjBearingValid, pos = o.flags & objdet::kObjPositionValid;
    const char* method = nullptr;
    if (pos) {
      if (o.flags & objdet::kObjFloorContact) method = "floor";
      else if ((o.flags & objdet::kObjGround) && (o.flags & objdet::kObjSize)) method = "fused";
      else if (o.flags & objdet::kObjGround) method = "ground";
      else method = "size";
    }
    objs.push_back({{"classId", o.class_id},
                    {"label", o.label},
                    {"confidence", r4(o.confidence)},
                    {"trackId", o.track_id},
                    {"ageFrames", o.age_frames},
                    {"box", {r1(o.box[0]), r1(o.box[1]), r1(o.box[2]), r1(o.box[3])}},
                    {"clipped", bool(o.flags & objdet::kObjClipped)},
                    {"yawDeg", bearing ? json(r3(rad2deg(o.yaw))) : json(nullptr)},
                    {"elevationDeg", bearing ? json(r3(rad2deg(o.elevation))) : json(nullptr)},
                    {"robot", pos ? json{r4(o.robot.x), r4(o.robot.y), r4(o.robot.z)} : json(nullptr)},
                    {"distanceM", pos ? json(r4(o.distance)) : json(nullptr)},
                    {"rangeStdM", pos ? json(r4(o.range_std)) : json(nullptr)},
                    {"method", method ? json(method) : json(nullptr)},
                    {"field", o.has_field ? json{r4(o.field.x), r4(o.field.y), r4(o.field.z)} : json(nullptr)}});
  }
  return {{"camera", r.camera},
          {"seq", r.seq},
          {"captureUs", r.capture_us},
          {"captureServerUs", r.capture_server_us},
          {"timeSynced", r.time_synced},
          {"width", r.width},
          {"height", r.height},
          {"inferenceMs", r3(r.inference_ms)},
          {"latencyMs", r3(r.latency_ms)},
          {"calibrated", r.calibrated},
          {"objects", objs}};
}

json frame_result(const FrameResultData& r) {
  json tags = json::array();
  for (size_t i = 0; i < r.tags.size(); ++i) {
    const TagIn& t = r.tags[i];
    const TagOut* o = i < r.outs.size() ? &r.outs[i] : nullptr;
    json corners = json::array();
    double cx = 0, cy = 0;
    for (const auto& c : t.corners) {
      corners.push_back({c[0], c[1]});
      cx += c[0] / 4;
      cy += c[1] / 4;
    }
    const bool solved = o && o->solved;
    json corner_sd = json::array();
    for (const auto& cc : t.corner_cov) {
      double sc[3];
      sanitize_corner_cov(cc, sc);
      corner_sd.push_back(corner_sd_px(sc));
    }
    tags.push_back({{"id", t.id},
                    {"hamming", t.hamming},
                    {"decisionMargin", t.decision_margin},
                    {"corners", corners},
                    {"center", {cx, cy}},
                    {"distanceM", solved ? json(o->distance_m) : json(nullptr)},
                    {"ambiguity", solved ? json(o->ambiguity) : json(nullptr)},
                    {"cameraToTag", solved ? transform(o->best) : json(nullptr)},
                    {"usedInPose", o ? o->used : false},
                    {"inLayout", o ? o->in_layout : false},
                    {"cornerSd", corner_sd}});
  }
  json pose = nullptr;
  if (r.robot.valid) {
    pose = transform(r.robot.field_robot);
    pose["reprojErrorPx"] = r.robot.reproj_px;
    pose["tagsUsed"] = r.robot.tags_used;
    pose["multiTag"] = r.robot.multi_tag;
    pose["headingConstrained"] = r.robot.heading_constrained;
    pose["ambiguity"] = r.robot.ambiguity;
    pose["stdDevs"] = {r.robot.std_x, r.robot.std_y, r.robot.std_theta};
    // Covariance as published on NT (std devs + correlations): what the robot reconstructs.
    const double sd[3] = {r.robot.std_x, r.robot.std_y, r.robot.std_theta};
    const double corr[3][3] = {{1, r.robot.corr_xy, r.robot.corr_xt},
                               {r.robot.corr_xy, 1, r.robot.corr_yt},
                               {r.robot.corr_xt, r.robot.corr_yt, 1}};
    json cov = json::array();
    for (int i = 0; i < 3; ++i) {
      json row = json::array();
      for (int k = 0; k < 3; ++k) row.push_back(corr[i][k] * (sd[i] * sd[k]));   // exactly symmetric
      cov.push_back(row);
    }
    pose["covariance"] = cov;
    pose["covarianceValid"] = r.robot.covariance_valid;
  }
  auto rect = [](const Roi& q) { return json::array({q.x0, q.y0, q.x1 - q.x0, q.y1 - q.y0}); };
  json rois = json::array();
  for (const auto& q : r.rois) rois.push_back(rect(q));
  json hints = json::array();
  for (const auto& h : r.hints) {
    json c = json::array();
    for (const auto& p : h.corners) c.push_back({std::round(p[0] * 10) / 10, std::round(p[1] * 10) / 10});
    hints.push_back({{"id", h.id}, {"corners", c}, {"uncertaintyPx", std::round(double(h.uncertainty_px) * 10) / 10}});
  }
  json j = {{"camera", r.camera},
            {"frameSeq", r.seq},
            {"captureTimeUs", r.capture_us},
            {"captureServerTimeUs", r.capture_server_us},
            {"timeSynced", r.time_synced},
            {"width", r.width},
            {"height", r.height},
            {"tags", tags},
            {"robotPose", pose},
            {"timingsUs", {{"decode", r.decode_us}, {"detect", r.detect_us}, {"pose", r.pose_us}, {"total", r.total_us}}},
            {"trackingMode", tracking_mode_name(r.tracking_mode)},
            {"pixelFraction", r.pixel_fraction},
            {"trackingRois", rois},
            {"trackingBand", r.has_band ? rect(r.band) : json(nullptr)},
            {"trackingNumRois", r.tracking_rois},
            {"trackingBandIndex", r.tracking_band >= 0 ? json(r.tracking_band) : json(nullptr)},
            {"trackingTracks", r.tracking_tracks},
            {"trackingLostTags", r.lost_tags},
            {"trackingResearchRois", r.research_rois},
            {"mapGuided",
             {{"source", r.map_source},
              {"hints", hints},
              {"hintUs", r.hint_us},
              {"hintsAccepted", r.tinfo.num_hints},
              {"hintedTracks", r.tinfo.hinted_tracks},
              {"hintRois", r.tinfo.hint_rois},
              {"hintNewTags", r.tinfo.hint_new_tags},
              {"residualPx", r.tinfo.hinted_tracks > 0 ? json(r.tinfo.hint_residual_px) : json(nullptr)},
              {"confirmed", r.tinfo.hints_confirmed},
              {"suspended", r.tinfo.hints_suspended},
              {"trusted", r.tinfo.hints_trusted},
              {"breakReason", trust_break_name(r.tinfo.trust_break_reason)}}}};
  sanitize_numbers(j);
  return j;
}

json recording_state(const RecordingState& s) {
  json files = json::array();
  for (const auto& f : s.files)
    files.push_back({{"camera", f.camera}, {"file", f.file}, {"frames", f.frames}, {"droppedFrames", f.dropped}, {"bytes", f.bytes},
                     {"skippedFrames", f.skipped}});
  return {{"active", s.active},
          {"label", s.label.empty() ? json(nullptr) : json(s.label)},
          {"startedAtUs", s.started_at_us ? json(*s.started_at_us) : json(nullptr)},
          {"durationS", s.duration_s},
          {"trigger", s.trigger.empty() ? json(nullptr) : json(s.trigger)},
          {"files", files},
          {"error", s.error.empty() ? json(nullptr) : json(s.error)},
          {"id", s.id.empty() ? json(nullptr) : json(s.id)}};
}

json log_line(const LogLine& l) {
  return {{"tsMs", l.ts_ms}, {"level", log_level_name(l.level)}, {"msg", l.msg}, {"seq", l.seq}};
}

void sanitize_numbers(json& j) {
  if (j.is_number_float()) {
    if (!std::isfinite(j.get<double>())) j = nullptr;
  } else if (j.is_array() || j.is_object()) {
    for (auto& e : j) sanitize_numbers(e);
  }
}

}  // namespace orion::api
