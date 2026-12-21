#include "doctest.h"

#include <unistd.h>

#include <filesystem>
#include <thread>

#include "config/config_store.h"
#include "core/fault_hooks.h"
#include "core/fs.h"
#include "pipeline/calibration_service.h"

using namespace orion;

namespace {
std::string tmpdir(const char* tag) {
  std::string d = std::filesystem::temp_directory_path().string() + "/orion-test-" + tag + "-" + std::to_string(getpid());
  fs::remove_tree(d);
  fs::mkdirs(d);
  return d;
}
}  // namespace

TEST_CASE("config: defaults, round trip, persistence") {
  std::string d = tmpdir("cfg");
  {
    ConfigStore s(d + "/config.json");
    s.load();
    CHECK(s.settings().field_layout == "2026-rebuilt-welded");
    CHECK(s.cameras().empty());
    CameraConfig c;
    CHECK_FALSE(c.detector.fast_quads);
    c.detector.fast_quads = true;
    CHECK_FALSE(c.detector.pattern_fit);
    c.detector.pattern_fit = true;
    c.nickname = "front";
    c.source = "synthetic:field";
    c.controls["exposure_time_absolute"] = 1500;
    c.robot_to_camera.pitch_deg = -15;
    CHECK(s.set_camera("cam0", c));
    Settings st;
    st.team_number = 9999;
    CHECK(s.set_settings(st));
  }
  ConfigStore s2(d + "/config.json");
  s2.load();
  CHECK(s2.load_warning().empty());
  auto c = s2.camera("cam0");
  REQUIRE(c);
  CHECK(c->detector.fast_quads);
  CHECK(c->detector.pattern_fit);
  CHECK(c->detector.pattern_fit_runs());
  c->detector.quad_decimate = 1.5;
  CHECK_FALSE(c->detector.pattern_fit_runs());
  c->detector.quad_decimate = 1;
  c->detector.family = "tag16h5";
  CHECK_FALSE(c->detector.pattern_fit_runs());
  CHECK(c->nickname == "front");
  CHECK(c->controls["exposure_time_absolute"] == 1500);
  CHECK(c->robot_to_camera.pitch_deg == -15);
  CHECK(s2.settings().team_number == 9999);
  CameraConfig rt = camera_config_from_json(to_json(*c));
  CHECK(to_json(rt) == to_json(*c));
  fs::remove_tree(d);
}

TEST_CASE("config: corrupt file is backed up and defaults are used") {
  std::string d = tmpdir("corrupt");
  fs::atomic_write(d + "/config.json", "{\"schemaVersion\": 1, \"settings\": {\"teamNumber\": \"x\"");
  ConfigStore s(d + "/config.json");
  s.load();
  CHECK_FALSE(s.load_warning().empty());
  CHECK(s.cameras().empty());
  bool backup = false;
  for (auto& n : fs::list_dir(d)) backup |= n.rfind("config.json.corrupt", 0) == 0;
  CHECK(backup);
  fs::remove_tree(d);
}

TEST_CASE("config: a bad value costs only itself") {
  std::string d = tmpdir("lenient");
  json cam = to_json(CameraConfig{});
  cam["nickname"] = "front";
  cam["robotToCamera"]["x"] = 0.3;
  json bad = cam;
  bad["nickname"] = "rear";
  bad["detector"]["threads"] = 99;        // out of range
  bad["pose"]["tagSizeM"] = "big";        // wrong type
  json j = {{"schemaVersion", 1},
            {"settings", {{"teamNumber", 254}, {"hostname", "bad host"}, {"recording", {{"maxFps", -1}, {"reserveFreeMb", 77}}}}},
            {"cameras", {{"cam0", cam}, {"cam1", bad}, {"../x", cam}, {"cam2", 5}}}};
  fs::atomic_write(d + "/config.json", j.dump());
  ConfigStore s(d + "/config.json");
  s.load();
  CHECK(s.settings().team_number == std::optional<int>(254));
  CHECK(s.settings().hostname == "orion");
  CHECK(s.settings().recording.max_fps == RecordingSettings{}.max_fps);
  CHECK(s.settings().recording.reserve_free_mb == 77);
  REQUIRE(s.camera("cam0"));
  CHECK(s.camera("cam0")->nickname == "front");
  CHECK(s.camera("cam0")->robot_to_camera.x == 0.3);
  REQUIRE(s.camera("cam1"));
  CHECK(s.camera("cam1")->nickname == "rear");
  CHECK(s.camera("cam1")->robot_to_camera.x == 0.3);
  CHECK(s.camera("cam1")->detector.threads == DetectorCfg{}.threads);
  CHECK_FALSE(s.camera("../x"));
  for (const char* what : {"hostname", "recording.maxFps", "detector.threads", "pose.tagSizeM", "../x"})
    CHECK_MESSAGE(s.load_warning().find(what) != std::string::npos, what);
  CHECK(fs::read_file(d + "/config.json.corrupt-1") == std::optional<std::string>(j.dump()));
  // What was kept is saved, so the next start is clean.
  ConfigStore again(d + "/config.json");
  again.load();
  CHECK(again.load_warning().empty());
  CHECK(again.cameras().size() == s.cameras().size());
  fs::remove_tree(d);
}

TEST_CASE("config: an unreadable file is replaced by the newest good backup") {
  std::string d = tmpdir("backup");
  const std::string path = d + "/config.json";
  for (int i = 0; i < 6; ++i) {   // each start with a changed, good file rotates the backups
    ConfigStore s(path);
    s.load();
    CHECK(s.load_warning().empty());
    Settings st = s.settings();
    st.team_number = 100 + i;
    REQUIRE(s.set_settings(st));
  }
  { ConfigStore same(path); same.load(); same.load(); }   // unchanged: no extra backup
  CHECK(fs::exists(path + ".bak-3"));
  CHECK_FALSE(fs::exists(path + ".bak-4"));
  fs::atomic_write(path + ".bak-1", "garbage");
  fs::atomic_write(path, "{\"schemaVersion\": 1, \"settings\"");
  ConfigStore s(path);
  s.load();
  CHECK(s.settings().team_number == std::optional<int>(104));   // bak-1 is broken too: bak-2
  CHECK(s.load_warning().find("bak-2") != std::string::npos);
  CHECK(fs::exists(path + ".corrupt-1"));
  fs::remove_tree(d);
}

TEST_CASE("config: other schema versions are read, not thrown away") {
  std::string d = tmpdir("schema");
  const std::string path = d + "/config.json";
  json j = {{"schemaVersion", 7}, {"settings", {{"teamNumber", 254}, {"fromTheFuture", 1}}}};
  fs::atomic_write(path, j.dump());
  ConfigStore s(path);
  s.load();
  CHECK(s.settings().team_number == std::optional<int>(254));
  CHECK(s.load_warning().find("newer") != std::string::npos);
  CHECK(fs::read_file(path + ".v7") == std::optional<std::string>(j.dump()));
  j.erase("schemaVersion");
  fs::atomic_write(path, j.dump());
  ConfigStore old(path);
  old.load();
  CHECK(old.settings().team_number == std::optional<int>(254));
  CHECK(old.load_warning().empty());
  CHECK(json::parse(*fs::read_file(path))["schemaVersion"] == ConfigStore::kSchemaVersion);
  fs::remove_tree(d);
}

TEST_CASE("config: strict validation names the field") {
  json j = to_json(CameraConfig{});
  j["mode"]["width"] = -5;
  CHECK_THROWS_WITH_AS(camera_config_from_json(j), doctest::Contains("width"), ConfigError);
  j = to_json(CameraConfig{});
  j["pose"]["tagSizeM"] = "big";
  CHECK_THROWS_AS(camera_config_from_json(j), ConfigError);
  j = to_json(CameraConfig{});
  j["nickname"] = "../../etc";
  CHECK_THROWS_AS(camera_config_from_json(j), ConfigError);
  j = to_json(Settings{});
  j["teamNumber"] = 99999;
  CHECK_THROWS_AS(settings_from_json(j), ConfigError);
  j = to_json(Settings{});
  j["ntServer"] = "robot.local; rm -rf /";
  CHECK_THROWS_AS(settings_from_json(j), ConfigError);
  j["ntServer"] = "10.02.054.2";   // decimal, not octal; stored normalised
  CHECK(settings_from_json(j).nt_server == std::optional<std::string>("10.2.54.2"));
  j["ntServer"] = " roboRIO-254-FRC.local:5810 ";
  CHECK(settings_from_json(j).nt_server == std::optional<std::string>("roboRIO-254-FRC.local"));
  j["ntServer"] = "[::1]:5811";
  CHECK(settings_from_json(j).nt_server == std::optional<std::string>("[::1]:5811"));
  j["ntServer"] = "";
  CHECK_FALSE(settings_from_json(j).nt_server);
  j["ntServer"] = "10.2.54.256";
  CHECK_THROWS_WITH_AS(settings_from_json(j), doctest::Contains("ntServer"), ConfigError);
  j["ntServer"] = "fe80::1";
  CHECK_THROWS_WITH_AS(settings_from_json(j), doctest::Contains("brackets"), ConfigError);
  j = to_json(Settings{});
  j["teamNumber"] = 0;
  CHECK_THROWS_AS(settings_from_json(j), ConfigError);
  j["teamNumber"] = 25599;
  CHECK(settings_from_json(j).team_number == std::optional<int>(25599));
  CHECK(valid_camera_id("usb-0-1-1.0"));
  CHECK_FALSE(valid_camera_id("../x"));
  CHECK_FALSE(valid_camera_id(""));
}

TEST_CASE("config: tracking defaults come from the detector library; parse, validate, migrate") {
  const TrackingConfig lib{};
  CameraConfig def;
  CHECK(def.tracking.enabled == lib.enabled);
  CHECK(def.tracking.full_scan_interval == lib.full_scan_interval);
  CHECK(def.tracking.scan_bands == lib.scan_bands);
  CHECK(def.tracking.band_overlap_px == lib.band_overlap_px);
  CHECK(def.tracking.roi_margin == doctest::Approx(lib.roi_margin));
  CHECK(def.tracking.velocity_margin == doctest::Approx(lib.velocity_margin));
  CHECK(def.tracking.min_roi_px == doctest::Approx(lib.min_roi_px));
  CHECK(def.tracking.max_rois == lib.max_rois);
  CHECK(def.tracking.max_roi_area_fraction == doctest::Approx(lib.max_roi_area_fraction));
  CHECK(def.tracking.max_frame_gap_us == lib.max_frame_gap_us);
  CHECK(def.tracking.max_missed_frames == lib.max_missed_frames);
  CHECK(def.tracking.max_frame_work == doctest::Approx(lib.max_frame_work));
  CHECK(def.tracking.strict_rerun == lib.strict_rerun);
  CHECK(def.tracking.lost_search_px == doctest::Approx(lib.lost_search_px));
  CHECK(def.tracking.map_guided == lib.use_hints);
  CHECK(def.tracking.hint_motion_margin == doctest::Approx(lib.hint_motion_margin));
  CHECK(def.tracking.max_hint_work == doctest::Approx(lib.max_hint_work));
  CHECK(def.tracking.hinted_scan_bands == lib.hinted_scan_bands);
  CHECK(def.tracking.hint_suspend_frames == lib.hint_suspend_frames);
  CHECK(def.tracking.map_trusted == lib.trust_hints);
  CHECK(def.tracking.trusted_full_scan_interval == lib.trusted_full_scan_interval);
  CHECK(to_json(def.tracking)["maxFrameWork"].dump().size() <= 6);   // no float noise in the API

  // A config saved before tracking existed (no "tracking" key) loads with the defaults.
  json old = to_json(CameraConfig{});
  old.erase("tracking");
  CHECK(camera_config_from_json(old).tracking == TrackingCfg{});

  // Round trip of every field, and conversion to the library struct.
  json j = to_json(CameraConfig{});
  j["tracking"] = {{"enabled", false}, {"fullScanInterval", 30}, {"scanBands", 6}, {"bandOverlapPx", 100},
                   {"roiMargin", 0.75}, {"velocityMargin", 2.0}, {"minRoiPx", 48}, {"maxRois", 12},
                   {"maxRoiAreaFraction", 0.4}, {"maxFrameWork", 0.7}, {"strictRerun", true},
                   {"lostSearchPx", 128.0}, {"maxFrameGapUs", 50000}, {"maxMissedFrames", 5},
                   {"mapGuided", false}, {"hintMotionMargin", 0.2}, {"maxHintWork", 0.25}, {"hintedScanBands", 8},
                   {"hintSuspendFrames", 10}, {"mapPosSigmaM", 0.2}, {"mapYawSigmaDeg", 3.0}, {"mapTrusted", true},
                   {"trustedFullScanInterval", 12}};
  CameraConfig c = camera_config_from_json(j);
  CHECK_FALSE(c.tracking.enabled);
  CHECK(c.tracking.full_scan_interval == 30);
  CHECK(c.tracking.max_frame_gap_us == 50000);
  CHECK(to_json(c)["tracking"] == j["tracking"]);
  TrackingConfig t = c.tracking.to_library();
  CHECK_FALSE(t.enabled);
  CHECK(t.scan_bands == 6);
  CHECK(t.max_roi_area_fraction == doctest::Approx(0.4f));
  CHECK(t.max_missed_frames == 5);
  CHECK(t.max_frame_work == doctest::Approx(0.7f));
  CHECK(t.strict_rerun);
  CHECK(t.lost_search_px == doctest::Approx(128.0f));

  // Partial object: only the switch.
  j = to_json(CameraConfig{});
  j["tracking"] = {{"enabled", false}};
  c = camera_config_from_json(j);
  CHECK_FALSE(c.tracking.enabled);
  CHECK(c.tracking.scan_bands == lib.scan_bands);

  // Validation names the field.
  auto rejects = [](const char* key, json v) {
    json b = to_json(CameraConfig{});
    b["tracking"][key] = v;
    const std::string want = std::string("tracking.") + key;
    CHECK_THROWS_WITH_AS(camera_config_from_json(b), doctest::Contains(want.c_str()), ConfigError);
  };
  rejects("enabled", "yes");
  rejects("fullScanInterval", -1);
  rejects("fullScanInterval", 1.5);
  rejects("scanBands", 65);
  rejects("bandOverlapPx", -3);
  rejects("roiMargin", 11);
  rejects("velocityMargin", -0.1);
  rejects("minRoiPx", 4);
  rejects("maxRois", 0);
  rejects("maxRoiAreaFraction", 0.0);
  rejects("maxRoiAreaFraction", 1.5);
  rejects("maxFrameGapUs", 999);
  rejects("maxFrameWork", 0.01);
  rejects("maxFrameWork", 1.2);
  rejects("strictRerun", 1);
  rejects("lostSearchPx", -1);
  rejects("lostSearchPx", 5000);
  rejects("maxFrameGapUs", 20000000);
  rejects("maxMissedFrames", 1001);
  json b = to_json(CameraConfig{});
  b["tracking"] = true;
  CHECK_THROWS_WITH_AS(camera_config_from_json(b), doctest::Contains("tracking"), ConfigError);
}

TEST_CASE("config: a failed save (disk full) keeps the previous file valid") {
  std::string d = tmpdir("enospc");
  ConfigStore s(d + "/config.json");
  s.load();
  CameraConfig c;
  c.nickname = "a";
  REQUIRE(s.set_camera("cam0", c));
  auto before = fs::read_file(d + "/config.json");
  fault_hooks::enospc = true;
  c.nickname = "b";
  std::string err;
  CHECK_FALSE(s.set_camera("cam0", c, &err));
  fault_hooks::enospc = false;
  CHECK(err.find("No space") != std::string::npos);
  CHECK(fs::read_file(d + "/config.json") == before);
  // no temp files left behind
  for (auto& n : fs::list_dir(d)) CHECK(n.find(".tmp.") == std::string::npos);
  ConfigStore s2(d + "/config.json");
  s2.load();
  CHECK(s2.camera("cam0")->nickname == "a");
  fs::remove_tree(d);
}

TEST_CASE("fs: safe path components") {
  CHECK(fs::safe_component("20260101-120000_qm42"));
  CHECK_FALSE(fs::safe_component(".."));
  CHECK_FALSE(fs::safe_component("a/b"));
  CHECK_FALSE(fs::safe_component(""));
  CHECK_FALSE(fs::safe_component(std::string("a\0b", 3)));
  CHECK_FALSE(fs::safe_component(std::string(300, 'a')));
}

TEST_CASE("calibration import: native, PhotonVision and calibdb formats; invalid rejected") {
  json native = {{"width", 1600}, {"height", 1200}, {"cameraMatrix", {1150, 0, 800, 0, 1150, 600, 0, 0, 1}},
                 {"distCoeffs", {-0.1, 0.05, 0, 0, 0}}, {"rmsErrorPx", 0.2}};
  Calibration c = parse_calibration_upload(native, "cam0");
  CHECK(c.width == 1600);
  CHECK(c.K[0] == 1150);
  CHECK(c.source == "orion");
  json j = calibration_to_json(c);
  CHECK(j["fovDeg"]["horizontal"].get<double>() == doctest::Approx(2 * std::atan(800.0 / 1150) * 180 / M_PI));

  json pv = {{"resolution", {{"width", 1280.0}, {"height", 800.0}}},
             {"cameraIntrinsics", {{"rows", 3}, {"cols", 3}, {"type", 6}, {"data", {900, 0, 640, 0, 900, 400, 0, 0, 1}}}},
             {"distCoeffs", {{"rows", 1}, {"cols", 8}, {"type", 6}, {"data", {0.1, -0.2, 0, 0, 0.05, 0, 0, 0}}}},
             {"observations", json::array({{{"reprojectionErrors", json::array({{{"x", 0.3}, {"y", 0.4}}})}}})},
             {"calobjectSpacing", 0.0254}};
  c = parse_calibration_upload(pv, "cam0");
  CHECK(c.width == 1280);
  CHECK(c.dist.size() == 8);
  CHECK(c.rms == doctest::Approx(0.5));
  CHECK(c.source == "import");

  json old_pv = pv;
  old_pv.erase("distCoeffs");
  old_pv["cameraExtrinsics"] = {{"rows", 1}, {"cols", 5}, {"type", 6}, {"data", {0.1, -0.2, 0, 0, 0.05}}};
  CHECK(parse_calibration_upload(old_pv, "cam0").dist.size() == 5);

  json cdb = {{"camera", "x"}, {"img_size", {640, 480}}, {"camera_matrix", {{"rows", 3}, {"cols", 3}, {"dt", "d"}, {"data", {500, 0, 320, 0, 500, 240, 0, 0, 1}}}},
              {"distortion_coefficients", {{"rows", 1}, {"cols", 5}, {"dt", "d"}, {"data", {0, 0, 0, 0, 0}}}},
              {"avg_reprojection_error", 0.3}};
  c = parse_calibration_upload(cdb, "cam0");
  CHECK(c.height == 480);
  CHECK(c.rms == 0.3);

  json bad = native;
  bad["cameraMatrix"][2] = 5000;   // principal point outside image
  CHECK_THROWS_AS(parse_calibration_upload(bad, "cam0"), ConfigError);
  bad = native;
  bad["distCoeffs"] = {1, 2, 3};
  CHECK_THROWS_AS(parse_calibration_upload(bad, "cam0"), ConfigError);
  bad = native;
  bad["cameraMatrix"][0] = nullptr;
  CHECK_THROWS_AS(parse_calibration_upload(bad, "cam0"), ConfigError);
  CHECK_THROWS_AS(parse_calibration_upload(json::array(), "cam0"), ConfigError);
  CHECK_THROWS_AS(parse_calibration_upload(json{{"foo", 1}}, "cam0"), ConfigError);
}

TEST_CASE("calibration store: per resolution, corrupt files ignored") {
  std::string d = tmpdir("cal");
  CalibrationStore st(d);
  Calibration c;
  c.camera = "cam0";
  c.width = 1600;
  c.height = 1200;
  c.K = {1000, 0, 800, 0, 1000, 600, 0, 0, 1};
  c.dist = {0, 0, 0, 0, 0};
  std::string err;
  REQUIRE(st.put(c, err));
  c.width = 1280;
  c.height = 720;
  c.K = {800, 0, 640, 0, 800, 360, 0, 0, 1};
  REQUIRE(st.put(c, err));
  CHECK(st.list("cam0").size() == 2);
  CHECK(st.get("cam0", 1280, 720));
  CHECK_FALSE(st.get("cam0", 640, 480));
  fs::atomic_write(d + "/cam0/640x480.json", "{garbage");
  CHECK(st.list("cam0").size() == 2);
  CHECK(st.remove("cam0", 1280, 720));
  CHECK(st.list("cam0").size() == 1);
  CHECK(st.list("../etc").empty());
  fs::remove_tree(d);
}

TEST_CASE("config: pose uncertainty + map-guided tracking keys (defaults, old configs, validation)") {
  // A config saved before these keys existed loads with the defaults.
  json j = to_json(CameraConfig{});
  for (const char* k : {"modelSigmaPx", "headingSigmaDeg", "weightedSolve"}) j["pose"].erase(k);
  for (const char* k : {"mapGuided", "hintMotionMargin", "maxHintWork", "hintedScanBands", "hintSuspendFrames",
                        "mapPosSigmaM", "mapYawSigmaDeg", "mapTrusted", "trustedFullScanInterval"})
    j["tracking"].erase(k);
  CameraConfig c = camera_config_from_json(j);
  CHECK(c.pose.model_sigma_px == 0.25);
  CHECK(c.pose.heading_sigma_deg == 0.5);
  CHECK(c.pose.weighted_solve);
  CHECK(c.tracking.map_guided);
  CHECK(c.tracking.map_pos_sigma_m == 0.10);
  CHECK(c.tracking.map_yaw_sigma_deg == 1.5);
  CHECK(c.tracking.to_library().use_hints);
  CHECK(c.tracking.hinted_scan_bands == TrackingConfig{}.hinted_scan_bands);
  // Map-trusted mode: off by default (missing key and CameraConfig{}), interval 30.
  CHECK_FALSE(c.tracking.map_trusted);
  CHECK_FALSE(CameraConfig{}.tracking.map_trusted);
  CHECK(c.tracking.trusted_full_scan_interval == 30);
  CHECK_FALSE(c.tracking.to_library().trust_hints);
  CHECK(to_json(CameraConfig{})["tracking"]["mapTrusted"] == false);
  // Round trip and plumbing to the library.
  j = to_json(CameraConfig{});
  j["pose"]["weightedSolve"] = false;
  j["pose"]["modelSigmaPx"] = 0.5;
  j["tracking"]["mapGuided"] = false;
  j["tracking"]["hintSuspendFrames"] = 7;
  j["tracking"]["maxHintWork"] = 0.3;
  c = camera_config_from_json(j);
  CHECK_FALSE(c.pose.weighted_solve);
  CHECK(c.pose.model_sigma_px == 0.5);
  CHECK_FALSE(c.tracking.to_library().use_hints);
  CHECK(c.tracking.to_library().hint_suspend_frames == 7);
  CHECK(c.tracking.to_library().max_hint_work == doctest::Approx(0.3));
  CHECK(to_json(camera_config_from_json(to_json(c))) == to_json(c));
  // mapTrusted only reaches the library together with mapGuided.
  j = to_json(CameraConfig{});
  j["tracking"]["mapTrusted"] = true;
  j["tracking"]["trustedFullScanInterval"] = 45;
  c = camera_config_from_json(j);
  CHECK(c.tracking.map_trusted);
  CHECK(c.tracking.to_library().trust_hints);
  CHECK(c.tracking.to_library().trusted_full_scan_interval == 45);
  CHECK(to_json(c)["tracking"]["mapTrusted"] == true);
  CHECK(to_json(c)["tracking"]["trustedFullScanInterval"] == 45);
  CHECK(to_json(camera_config_from_json(to_json(c))) == to_json(c));
  j["tracking"]["mapGuided"] = false;
  c = camera_config_from_json(j);
  CHECK(c.tracking.map_trusted);
  CHECK_FALSE(c.tracking.to_library().trust_hints);
  // Validation names the field.
  auto bad = [](const char* obj, const char* key, json v, const char* msg) {
    json b = to_json(CameraConfig{});
    b[obj][key] = v;
    CHECK_THROWS_WITH_AS(camera_config_from_json(b), doctest::Contains(msg), ConfigError);
  };
  bad("pose", "weightedSolve", "yes", "pose.weightedSolve");
  bad("pose", "modelSigmaPx", -1, "pose.modelSigmaPx");
  bad("pose", "headingSigmaDeg", 90, "pose.headingSigmaDeg");
  bad("tracking", "mapGuided", 1, "tracking.mapGuided");
  bad("tracking", "mapPosSigmaM", 6, "tracking.mapPosSigmaM");
  bad("tracking", "hintedScanBands", 65, "tracking.hintedScanBands");
  bad("tracking", "mapTrusted", "on", "tracking.mapTrusted");
  bad("tracking", "trustedFullScanInterval", 0, "tracking.trustedFullScanInterval");
  bad("tracking", "trustedFullScanInterval", 10001, "tracking.trustedFullScanInterval");
}

TEST_CASE("config: detector minWhiteBlackDiff defaults to 25, round trips, old configs get the default") {
  CameraConfig c;
  CHECK(c.detector.min_white_black_diff == 25);
  json j = to_json(c);
  CHECK(j["detector"]["minWhiteBlackDiff"] == 25);
  j["detector"]["minWhiteBlackDiff"] = 40;
  CHECK(camera_config_from_json(j).detector.min_white_black_diff == 40);
  j["detector"].erase("minWhiteBlackDiff");   // config saved by an older daemon
  CHECK(camera_config_from_json(j).detector.min_white_black_diff == 25);
  j["detector"]["minWhiteBlackDiff"] = 300;
  CHECK_THROWS_WITH_AS(camera_config_from_json(j), doctest::Contains("minWhiteBlackDiff"), ConfigError);
}

TEST_CASE("config: jpegDecoder defaults to parallel, round trips, old configs get the default") {
  CameraConfig c;
  CHECK(c.jpeg_decoder == "parallel");
  json j = to_json(c);
  CHECK(j["jpegDecoder"] == "parallel");
  j["jpegDecoder"] = "turbo";
  CHECK(camera_config_from_json(j).jpeg_decoder == "turbo");
  j.erase("jpegDecoder");   // config saved by an older daemon
  CHECK(camera_config_from_json(j).jpeg_decoder == "parallel");
  j["jpegDecoder"] = "fastest";
  CHECK_THROWS_WITH_AS(camera_config_from_json(j), doctest::Contains("jpegDecoder"), ConfigError);
}

TEST_CASE("config: detector quadDecimate defaults to 1.0 (tag tracking needs full resolution)") {
  CameraConfig c;
  CHECK(c.detector.quad_decimate == 1.0);
  json j = to_json(c);
  j["detector"].erase("quadDecimate");   // older config without the key
  CHECK(camera_config_from_json(j).detector.quad_decimate == 1.0);
}

TEST_CASE("config: update_camera is atomic and never brings back a removed camera") {
  // The pipeline persists the device identity it learns on open (capture thread) while the HTTP
  // thread may PUT or DELETE the same camera. A camera()+set_camera() pair there lost the PUT
  // (stale copy written back) or re-created a camera that had just been deleted.
  std::string d = tmpdir("cfgupd");
  ConfigStore s(d + "/config.json");
  s.load();
  CameraConfig c;
  c.nickname = "n0";
  c.source = "synthetic:field";
  REQUIRE(s.set_camera("cam0", c));
  int calls = 0;
  CHECK(s.update_camera("gone", [&](CameraConfig&) { ++calls; return true; }));
  CHECK(calls == 0);
  CHECK_FALSE(s.camera("gone"));

  std::atomic<bool> done{false};
  std::thread identity([&] {
    for (int i = 0; !done; ++i)
      s.update_camera("cam0", [&](CameraConfig& x) {
        x.last_device_name = "dev" + std::to_string(i % 7);
        return true;
      });
  });
  for (int k = 1; k <= 200; ++k) {   // the HTTP side: whole-camera writes
    auto cur = s.camera("cam0");
    REQUIRE(cur);
    cur->nickname = "n" + std::to_string(k);
    s.set_camera("cam0", *cur);
  }
  CHECK(s.camera("cam0")->nickname == "n200");   // no PUT was undone by an identity write
  s.remove_camera("cam0");
  done = true;
  identity.join();
  CHECK_FALSE(s.camera("cam0"));                 // and the delete stuck
  ConfigStore s2(d + "/config.json");
  s2.load();
  CHECK_FALSE(s2.camera("cam0"));

  // Unchanged identity: no write (the file on disk stays byte-identical).
  REQUIRE(s.set_camera("cam1", c));
  auto before = fs::read_file(d + "/config.json");
  CHECK(s.update_camera("cam1", [](CameraConfig&) { return false; }));
  CHECK(fs::read_file(d + "/config.json") == before);
  fs::remove_tree(d);
}
