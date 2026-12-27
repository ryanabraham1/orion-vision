#include "http/http_server.h"

#include <fcntl.h>
#include <sys/reboot.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <map>
#include <regex>
#include <set>
#include <thread>

#include "app/app.h"
#include "app/json_api.h"
#include "camera/fault.h"
#include "core/fault_hooks.h"
#include "net/traffic.h"
#include "nt/discovery.h"
#include "core/fs.h"
#include "core/log.h"
#include "core/subprocess.h"
#include "core/threads.h"
#include "core/time.h"
#include "core/zip.h"
#include "decode/jpeg.h"
#include "http/assets.h"
#include "httplib.h"
#include "miniz.h"
#include "pipeline/preview.h"
#include "pipeline/sharpness.h"

namespace orion {

using httplib::DataSink;
using httplib::Request;
using httplib::Response;

namespace {

constexpr int kMaxStreams = 32;            // concurrent SSE + MJPEG clients
constexpr size_t kMaxJsonBody = 1u << 20;  // 1 MB for JSON requests
constexpr size_t kMaxUpload = 64u << 20;   // one model file / field layouts
constexpr size_t kMaxImport = 256u << 20;  // zip import: an export carries the models (stored, not deflated)

void send_json(Response& res, const json& j, int status = 200) {
  res.status = status;
  res.set_content(dump_json(j), "application/json; charset=utf-8");
}

void send_error(Response& res, int status, const std::string& code, const std::string& msg) {
  send_json(res, api::error_body(code, msg), status);
}

// Parses a JSON request body. On failure writes a 4xx and returns false.
bool parse_body(const Request& req, Response& res, json& out, size_t max = kMaxJsonBody) {
  if (req.body.size() > max) {
    send_error(res, 413, "too_large", "request body too large");
    return false;
  }
  out = json::parse(req.body, nullptr, false);
  if (out.is_discarded()) {
    send_error(res, 400, "bad_json", "request body is not valid JSON");
    return false;
  }
  return true;
}

bool parse_object_body(const Request& req, Response& res, json& out, size_t max = kMaxJsonBody) {
  if (!parse_body(req, res, out, max)) return false;
  if (!out.is_object()) {
    send_error(res, 400, "bad_request", "request body must be a JSON object");
    return false;
  }
  return true;
}

int int_param(const Request& req, const char* name, int def, int lo, int hi) {
  if (!req.has_param(name)) return def;
  const std::string v = req.get_param_value(name);
  char* end = nullptr;
  long x = std::strtol(v.c_str(), &end, 10);
  if (v.empty() || *end) return def;
  return int(std::clamp<long>(x, lo, hi));
}

std::string file_mime(const std::string& n) {
  if (n.ends_with(".mkv")) return "video/x-matroska";
  if (n.ends_with(".mp4")) return "video/mp4";
  if (n.ends_with(".csv")) return "text/csv; charset=utf-8";
  if (n.ends_with(".json")) return "application/json";
  return "application/octet-stream";
}

// Installing software and moving the device to another address must come from the dashboard, not from
// any web page open on the driver station: a browser only sends a custom header across origins after
// a CORS preflight, which oriond never grants.
bool from_dashboard(const Request& req, Response& res) {
  if (req.has_header("X-Orion-Request")) return true;
  send_error(res, 403, "forbidden", "the X-Orion-Request header is required");
  return false;
}

bool valid_layout_name(const std::string& n) {
  if (n.empty() || n.size() > 64 || !fs::safe_component(n)) return false;
  for (char c : n)
    if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_' || c == '.')) return false;
  return n[0] != '.';
}

// ---- streaming zip (store method, data descriptors) for recording downloads -------------------
struct ZipStream {
  struct Item {
    std::string name, path;
    uint64_t size = 0;
    uint32_t crc = 0;
    uint64_t offset = 0;
  };
  std::vector<Item> items;
  size_t cur = 0;
  uint64_t file_off = 0;
  uint64_t out_off = 0;
  int fd = -1;
  int phase = 0;   // 0 header, 1 data, 2 descriptor, 3 central, 4 done
  std::vector<uint8_t> buf;
  ~ZipStream() {
    if (fd >= 0) ::close(fd);
  }
  static void le16(std::string& s, uint16_t v) {
    s.push_back(char(v & 0xff));
    s.push_back(char(v >> 8));
  }
  static void le32(std::string& s, uint32_t v) {
    for (int i = 0; i < 4; ++i) s.push_back(char((v >> (8 * i)) & 0xff));
  }
  // Produce the next chunk; false when finished or on I/O error (err set).
  bool next(std::string& out, std::string& err) {
    out.clear();
    if (phase == 4) return false;
    if (cur >= items.size() && phase == 0) phase = 3;
    if (phase == 0) {
      Item& it = items[cur];
      it.offset = out_off;
      le32(out, 0x04034b50);
      le16(out, 20);
      le16(out, 0x0008);   // sizes in data descriptor
      le16(out, 0);        // store
      le16(out, 0);
      le16(out, 0x21);     // 1980-01-01
      le32(out, 0);
      le32(out, 0);
      le32(out, 0);
      le16(out, uint16_t(it.name.size()));
      le16(out, 0);
      out += it.name;
      fd = ::open(it.path.c_str(), O_RDONLY | O_CLOEXEC);
      if (fd < 0) {
        err = "cannot open " + it.name;
        return false;
      }
      file_off = 0;
      phase = 1;
    } else if (phase == 1) {
      Item& it = items[cur];
      buf.resize(256 * 1024);
      ssize_t n = ::pread(fd, buf.data(), buf.size(), off_t(file_off));
      if (n < 0) {
        err = "read error";
        return false;
      }
      if (n == 0 || file_off >= it.size) {
        ::close(fd);
        fd = -1;
        phase = 2;
        return next(out, err);
      }
      size_t take = size_t(std::min<uint64_t>(uint64_t(n), it.size - file_off));
      it.crc = uint32_t(mz_crc32(it.crc, buf.data(), take));
      file_off += take;
      out.assign(reinterpret_cast<char*>(buf.data()), take);
    } else if (phase == 2) {
      Item& it = items[cur];
      it.size = file_off;   // actual bytes streamed
      le32(out, 0x08074b50);
      le32(out, it.crc);
      le32(out, uint32_t(it.size));
      le32(out, uint32_t(it.size));
      ++cur;
      phase = 0;
    } else if (phase == 3) {
      uint64_t cd_start = out_off;
      for (const auto& it : items) {
        le32(out, 0x02014b50);
        le16(out, 20);
        le16(out, 20);
        le16(out, 0x0008);
        le16(out, 0);
        le16(out, 0);
        le16(out, 0x21);
        le32(out, it.crc);
        le32(out, uint32_t(it.size));
        le32(out, uint32_t(it.size));
        le16(out, uint16_t(it.name.size()));
        le16(out, 0);
        le16(out, 0);
        le16(out, 0);
        le16(out, 0);
        le32(out, 0);
        le32(out, uint32_t(it.offset));
        out += it.name;
      }
      uint64_t cd_size = out_off + out.size() - cd_start;
      le32(out, 0x06054b50);
      le16(out, 0);
      le16(out, 0);
      le16(out, uint16_t(items.size()));
      le16(out, uint16_t(items.size()));
      le32(out, uint32_t(cd_size));
      le32(out, uint32_t(cd_start));
      le16(out, 0);
      phase = 4;
    }
    out_off += out.size();
    return true;
  }
};

}  // namespace

HttpServer::HttpServer(App& app) : app_(app) {}

HttpServer::~HttpServer() { stop(); }

bool HttpServer::start(const std::string& bind, int port, std::string& err) {
  svr_ = std::make_unique<httplib::Server>();
  svr_->new_task_queue = [] { return new httplib::ThreadPool(64); };
  svr_->set_payload_max_length(kMaxImport);
  svr_->set_read_timeout(5, 0);
  svr_->set_write_timeout(5, 0);
  svr_->set_keep_alive_max_count(1000);
  svr_->set_tcp_nodelay(true);
  // httplib's default sets SO_REUSEPORT, which lets a second oriond silently share the port
  // (and the kernel load-balances requests between them). Only SO_REUSEADDR + close-on-exec.
  svr_->set_socket_options([](socket_t sock) {
    int one = 1;
    ::setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    ::fcntl(sock, F_SETFD, FD_CLOEXEC);
  });
  // Plain responses (JSON, dashboard files, snapshots): body + headers, counted once written.
  // Streaming providers (previews, SSE, downloads) count their own writes.
  svr_->set_logger([](const Request& req, const Response& res) {
    size_t n = res.body.size() + 17 + res.reason.size();
    for (const auto& [k, v] : res.headers) n += k.size() + v.size() + 4;
    net::Traffic::instance().add(net::cat_for(req.remote_addr, net::Cat::Api), n);
  });
  svr_->set_exception_handler([](const Request&, Response& res, std::exception_ptr ep) {
    std::string msg = "internal error";
    try {
      std::rethrow_exception(ep);
    } catch (const ConfigError& e) {
      send_error(res, 400, "invalid", e.what());
      return;
    } catch (const std::exception& e) {
      msg = e.what();
    } catch (...) {
    }
    log::error("HTTP handler exception: {}", msg);
    send_error(res, 500, "internal", msg);
  });
  routes();
  if (!svr_->bind_to_port(bind, port)) {
    err = "cannot listen on " + bind + ":" + std::to_string(port) + " (port in use or not permitted)";
    return false;
  }
  port_ = port;
  th_ = std::thread([this] {
    set_thread_name("http");
    pin_current_thread(background_cpus(available_cpus()));
    svr_->listen_after_bind();
  });
  svr_->wait_until_ready();   // httplib ignores a stop() before this, and the join in ours would never end
  log::info("HTTP API listening on {}:{}", bind, port);
  return true;
}

void HttpServer::stop() {
  stopping_ = true;
  if (svr_) svr_->stop();
  if (th_.joinable()) th_.join();
}

void HttpServer::routes() {
  auto& s = *svr_;
  App& app = app_;

  // ---- status / settings / logs / system -------------------------------------------------------
  s.Get("/api/v1/status", [&](const Request&, Response& res) { send_json(res, app.status_json()); });

  s.Get("/api/v1/settings", [&](const Request&, Response& res) { send_json(res, app.settings_json()); });

  s.Put("/api/v1/settings", [&, this](const Request& req, Response& res) {
    json patch;
    if (!parse_object_body(req, res, patch)) return;
    std::lock_guard lk(rmw_);
    json cur = app.settings_json();
    deep_merge(cur, patch);
    Settings ns;
    try {
      ns = settings_from_json(cur);
    } catch (const ConfigError& e) {
      return send_error(res, 400, "invalid", e.what());
    }
    if (!app.layouts().get(ns.field_layout)) return send_error(res, 400, "invalid", "unknown field layout " + ns.field_layout);
    std::string err;
    bool saved = app.config().set_settings(ns, &err);
    app.apply_settings();
    if (!saved) return send_error(res, 507, "storage", "settings applied but NOT saved: " + err);
    send_json(res, app.settings_json());
  });

  s.Get("/api/v1/logs", [&](const Request& req, Response& res) {
    int limit = int_param(req, "limit", 500, 1, 2000);
    json lines = json::array();
    for (const auto& l : log::recent(size_t(limit))) lines.push_back(api::log_line(l));
    send_json(res, {{"lines", lines}});
  });

  // Everything needed to look into a problem after the match: log files of earlier runs, the
  // system's own logs, the current state and the configuration.
  s.Get("/api/v1/system/logs.zip", [&](const Request&, Response& res) {
    std::vector<zip::Entry> entries;
    for (const auto& f : log::files())
      if (auto b = fs::read_file(f, 16u << 20)) entries.push_back({"logs/" + f.substr(f.rfind('/') + 1), *b, ""});
    std::string recent;
    for (const auto& l : log::recent(2000)) recent += std::to_string(l.ts_ms) + " " + log_level_name(l.level) + " " + l.msg + "\n";
    entries.push_back({"logs/recent.log", recent, ""});
    entries.push_back({"status.json", dump_json(app.status_json(), 2), ""});
    entries.push_back({"config.json", app.config().to_json_locked_copy().dump(2), ""});
    auto command = [&](const std::string& name, const std::vector<std::string>& argv) {
      auto r = run_command(argv, 10'000, 8u << 20);
      if (!r.error.empty()) r.output += "\n(" + r.error + ")\n";
      entries.push_back({name, r.output, ""});
    };
    command("system/journal-orion.txt", {"journalctl", "--no-pager", "-o", "short-precise", "-n", "20000", "-u", "orion",
                                         "-u", "orion-update"});
    command("system/journal-kernel.txt", {"journalctl", "--no-pager", "-k", "-n", "20000"});
    command("system/usb.txt", {"lsusb", "-t"});
    command("system/address.txt", {"ip", "address"});
    std::string out, err;
    if (!zip::write(entries, out, 6, &err)) return send_error(res, 500, "internal", "zip: " + err);
    res.set_header("Content-Disposition", "attachment; filename=\"orion-logs.zip\"");
    res.set_content(out, "application/zip");
  });

  s.Get("/api/v1/system/update", [&](const Request&, Response& res) { send_json(res, app.updater().status()); });

  s.Post("/api/v1/system/update", [&](const Request& req, Response& res) {
    if (!from_dashboard(req, res)) return;
    if (app.field_mode().fms.value_or(false))
      return send_error(res, 409, "conflict", "the robot is connected to a field: update after the match");
    if (app.robot_enabled()) return send_error(res, 409, "conflict", "the robot is enabled: disable it first");
    if (app.recorder().active()) return send_error(res, 409, "conflict", "a recording is running: stop it first");
    std::string err;
    int code = 500;
    if (!app.updater().start(req.body, err, code))
      return send_error(res, code, code == 409 ? "conflict" : code == 501 ? "unsupported" : code == 507 ? "storage" : "invalid", err);
    send_json(res, app.updater().status(), 202);
  });

  s.Delete("/api/v1/system/update", [&](const Request&, Response& res) {
    app.updater().dismiss();
    send_json(res, app.updater().status());
  });

  s.Get("/api/v1/system/address", [&](const Request&, Response& res) { send_json(res, app.updater().address()); });

  s.Put("/api/v1/system/address", [&](const Request& req, Response& res) {
    if (!from_dashboard(req, res)) return;
    json body;
    if (!parse_object_body(req, res, body)) return;
    if (!body.contains("mode") || !body["mode"].is_string()) return send_error(res, 400, "invalid", "mode must be dhcp or static");
    if (body.contains("host") && !body["host"].is_number_integer()) return send_error(res, 400, "invalid", "host must be an integer");
    const int host = body.contains("host") ? int(std::clamp<int64_t>(body["host"].get<int64_t>(), -1, 1000)) : 11;
    std::string err;
    int code = 500;
    if (!app.updater().set_address(body["mode"], app.config().settings().team_number, host, err, code))
      return send_error(res, code, code == 501 ? "unsupported" : "invalid", err);
    const int team = app.config().settings().team_number.value_or(0);
    send_json(res, {{"address", body["mode"] == "static" ? json("10." + std::to_string(team / 100) + "." + std::to_string(team % 100) +
                                                                "." + std::to_string(host))
                                                         : json(nullptr)}}, 202);
  });

  s.Post("/api/v1/system/restart", [&](const Request&, Response& res) {
    log::info("restart requested via API");
    send_json(res, {{"restarting", true}}, 202);
    app.request_restart();
  });

  s.Post("/api/v1/system/reboot", [&](const Request&, Response& res) {
    if (::geteuid() != 0)
      return send_error(res, 403, "forbidden", "reboot not permitted: oriond is not running as root");
    log::warn("reboot requested via API");
    send_json(res, {{"rebooting", true}}, 202);
    std::thread([] {
      usleep(500'000);
      ::sync();
      ::reboot(RB_AUTOBOOT);
    }).detach();
  });

  s.Get("/api/v1/system/export", [&](const Request&, Response& res) {
    std::vector<zip::Entry> entries;
    entries.push_back({"config.json", app.config().to_json_locked_copy().dump(2), ""});
    const std::string cdir = app.calibrations().dir();
    for (const auto& cam : fs::list_dir(cdir))
      for (const auto& f : fs::list_dir(cdir + "/" + cam))
        if (f.ends_with(".json"))
          if (auto b = fs::read_file(cdir + "/" + cam + "/" + f, 4u << 20)) entries.push_back({"calibrations/" + cam + "/" + f, *b, ""});
    for (const auto& name : app.layouts().names())
      if (!app.layouts().is_builtin(name))
        if (auto l = app.layouts().get(name)) entries.push_back({"fields/" + name + ".json", field_layout_to_wpilib_json(*l).dump(2), ""});
    // Object-detection models with their metadata (already compressed data: the zip stores them
    // nearly as they are).
    for (const auto& m : app.models().list()) {
      const std::string base = app.models().dir() + "/" + m.id;
      auto bin = fs::read_file(base + ".rknn", kMaxUpload);
      if (!bin) continue;
      entries.push_back({"models/" + m.id + ".rknn", std::move(*bin), ""});
      if (auto meta = fs::read_file(base + ".json", 1u << 20)) entries.push_back({"models/" + m.id + ".json", *meta, ""});
    }
    std::string out, err;
    if (!zip::write(entries, out, 6, &err)) return send_error(res, 500, "internal", "zip: " + err);
    res.set_header("Content-Disposition", "attachment; filename=\"orion-config.zip\"");
    res.set_content(out, "application/zip");
  });

  s.Post("/api/v1/system/import", [&, this](const Request& req, Response& res) {
    std::map<std::string, std::string> files;
    std::string err;
    if (!zip::read(req.body, files, kMaxImport, &err)) return send_error(res, 400, "bad_zip", "not a valid zip: " + err);
    auto it = files.find("config.json");
    if (it == files.end()) return send_error(res, 400, "invalid", "zip has no config.json");
    json cfg = json::parse(it->second, nullptr, false);
    if (cfg.is_discarded()) return send_error(res, 400, "invalid", "config.json is not valid JSON");
    // Validate everything before writing anything.
    std::vector<Calibration> cals;
    std::vector<std::pair<std::string, std::string>> layouts;
    std::vector<std::pair<std::string, const std::string*>> model_files;   // file name, content
    try {
      ConfigStore::check(cfg);
      for (const auto& [name, body] : files) {
        if (name == "config.json") continue;
        if (name.find("..") != std::string::npos || name.find('\\') != std::string::npos || name[0] == '/')
          return send_error(res, 400, "invalid", "unsafe path in zip: " + name);
        if (name.rfind("calibrations/", 0) == 0) {
          auto rest = name.substr(13);
          auto slash = rest.find('/');
          if (slash == std::string::npos) continue;
          std::string cam = rest.substr(0, slash), file = rest.substr(slash + 1);
          if (!valid_camera_id(cam) || !fs::safe_component(file)) return send_error(res, 400, "invalid", "bad entry " + name);
          json cj = json::parse(body, nullptr, false);
          if (cj.is_discarded()) return send_error(res, 400, "invalid", name + " is not valid JSON");
          Calibration c = calibration_from_native(cj, cam);
          if (file != std::to_string(c.width) + "x" + std::to_string(c.height) + ".json")
            return send_error(res, 400, "invalid", name + ": file name does not match its resolution");
          cals.push_back(std::move(c));
        } else if (name.rfind("fields/", 0) == 0 && name.ends_with(".json")) {
          std::string ln = name.substr(7, name.size() - 12);
          if (!valid_layout_name(ln)) return send_error(res, 400, "invalid", "bad layout name " + ln);
          if (app.layouts().is_builtin(ln)) continue;
          json lj = json::parse(body, nullptr, false);
          if (lj.is_discarded()) return send_error(res, 400, "invalid", name + " is not valid JSON");
          parse_field_layout(lj, ln);
          layouts.emplace_back(ln, body);
        } else if (name.rfind("models/", 0) == 0) {
          const std::string file = name.substr(7);
          const bool is_model = file.ends_with(".rknn"), is_meta = file.ends_with(".json");
          if (!is_model && !is_meta) continue;
          if (!fs::safe_component(file) || !objdet::valid_model_id(file.substr(0, file.size() - 5)))
            return send_error(res, 400, "invalid", "bad model entry " + name);
          if (is_meta && json::parse(body, nullptr, false).is_discarded())
            return send_error(res, 400, "invalid", name + " is not valid JSON");
          if (is_model && !objdet::inspect_rknn(body).is_rknn && body.rfind("MOCKRKNN", 0) != 0)
            return send_error(res, 400, "invalid", name + " is not an RKNN model");
          model_files.emplace_back(file, &body);
        }
      }
      std::lock_guard lk(rmw_);
      for (auto& [ln, body] : layouts) app.layouts().put(ln, body);
      for (auto& [file, body] : model_files)
        if (!fs::atomic_write(app.models().dir() + "/" + file, *body, &err))
          return send_error(res, 507, "storage", "cannot save model " + file + ": " + err);
      for (auto& c : cals)
        if (!app.calibrations().put(c, err)) return send_error(res, 507, "storage", "cannot save calibration: " + err);
      bool saved = app.config().replace_all(cfg, &err);
      app.reload_all();
      if (!model_files.empty()) app.models_changed();
      if (!saved) return send_error(res, 507, "storage", "configuration imported but NOT saved: " + err);
    } catch (const ConfigError& e) {
      return send_error(res, 400, "invalid", e.what());
    }
    log::info("configuration imported ({} calibrations, {} layouts)", cals.size(), layouts.size());
    send_json(res, {{"imported", true}, {"calibrations", cals.size()}, {"fields", layouts.size()}});
  });

  // ---- cameras --------------------------------------------------------------------------------
  s.Get("/api/v1/cameras", [&](const Request&, Response& res) {
    json out = json::array();
    for (const auto& id : app.camera_ids()) {
      json c = app.camera_json(id);
      if (!c.is_null()) out.push_back(c);
    }
    send_json(res, out);
  });

  s.Get(R"(/api/v1/cameras/([^/]+))", [&](const Request& req, Response& res) {
    json c = app.camera_json(req.matches[1]);
    if (c.is_null()) return send_error(res, 404, "not_found", "unknown camera");
    send_json(res, c);
  });

  s.Put(R"(/api/v1/cameras/([^/]+)/config)", [&, this](const Request& req, Response& res) {
    const std::string id = req.matches[1];
    if (!valid_camera_id(id)) return send_error(res, 400, "invalid", "invalid camera id");
    json patch;
    if (!parse_object_body(req, res, patch)) return;
    std::lock_guard lk(rmw_);
    json cur;
    if (auto c = app.config().camera(id)) {
      cur = to_json(*c);
    } else {
      json det = app.camera_json(id);
      if (!det.is_null()) {
        cur = det["config"];
        cur["enabled"] = true;   // configuring a detected camera enables it unless the patch says otherwise
      } else {
        CameraConfig d;
        d.nickname = id.size() <= 40 ? id : "cam";
        cur = to_json(d);
      }
    }
    deep_merge(cur, patch);
    // Editing maxFps / scale / quality without naming a preset: the preset follows the values
    // ("custom" unless they equal a named one). Naming a preset sets the values.
    if (const auto ps = patch.find("stream"); ps != patch.end() && ps->is_object() && !ps->contains("preset") &&
        (ps->contains("maxFps") || ps->contains("scale") || ps->contains("quality")) && cur["stream"].is_object())
      cur["stream"].erase("preset");
    CameraConfig nc;
    try {
      nc = camera_config_from_json(cur);
    } catch (const ConfigError& e) {
      return send_error(res, 400, "invalid", e.what());
    }
    if (patch.contains("nickname") && reserved_nickname(nc.nickname))
      return send_error(res, 400, "invalid", "nickname: '" + nc.nickname + "' is used by Orion itself on NetworkTables");
    for (const auto& [oid, oc] : app.config().cameras())
      if (oid != id && oc.nickname == nc.nickname)
        return send_error(res, 409, "conflict", "nickname '" + nc.nickname + "' is already used by camera " + oid);
    if (nc.enabled && nc.source.empty()) return send_error(res, 400, "invalid", "source is required to enable a camera");
    if (const auto po = patch.find("objectDetection");
        po != patch.end() && po->is_object() && po->contains("model") && !nc.object_detection.model.empty() &&
        !app.models().get(nc.object_detection.model))
      return send_error(res, 400, "invalid", "objectDetection.model: unknown model '" + nc.object_detection.model + "'");
    if (nc.enabled) {
      // Reject unknown source kinds / unsafe v4l2 paths up front (the pipeline would only log it).
      auto colon = nc.source.find(':');
      std::string kind = nc.source.substr(0, colon);
      if (kind != "v4l2" && kind != "synthetic" && kind != "file")
        return send_error(res, 400, "invalid", "source must start with v4l2:, synthetic: or file:");
      if (nc.source.find("..") != std::string::npos && kind == "v4l2")
        return send_error(res, 400, "invalid", "invalid device path");
    }
    std::string err;
    bool saved = app.config().set_camera(id, nc, &err);
    app.apply_camera(id);
    if (!saved) return send_error(res, 507, "storage", "camera configuration applied but NOT saved: " + err);
    send_json(res, app.camera_json(id));
  });

  s.Put(R"(/api/v1/cameras/([^/]+)/controls)", [&, this](const Request& req, Response& res) {
    const std::string id = req.matches[1];
    json body;
    if (!parse_object_body(req, res, body)) return;
    std::lock_guard lk(rmw_);
    auto cfg = app.config().camera(id);
    if (!cfg) return send_error(res, 404, "not_found", "unknown or unconfigured camera");
    auto p = app.pipeline(id);
    std::map<std::string, double> values;
    std::vector<ControlInfo> known = p ? p->controls() : std::vector<ControlInfo>{};
    for (auto it = body.begin(); it != body.end(); ++it) {
      if (!it.value().is_number()) return send_error(res, 400, "invalid", "control " + it.key() + " must be a number");
      double v = it.value().get<double>();
      if (!std::isfinite(v)) return send_error(res, 400, "invalid", "control " + it.key() + " must be finite");
      if (!known.empty()) {
        auto k = std::find_if(known.begin(), known.end(), [&](const ControlInfo& c) { return c.id == it.key(); });
        if (k == known.end()) return send_error(res, 400, "invalid", "unknown control " + it.key());
        if (v < k->min || v > k->max)
          return send_error(res, 400, "out_of_range",
                            "control " + it.key() + " must be in [" + std::to_string(k->min) + ", " + std::to_string(k->max) + "]");
      } else if (it.key().size() > 64) {
        return send_error(res, 400, "invalid", "bad control id");
      }
      values[it.key()] = v;
    }
    std::vector<std::string> errs = p ? p->set_controls(values) : std::vector<std::string>{};
    for (const auto& [k, v] : values) {
      bool failed = std::any_of(errs.begin(), errs.end(), [&](const std::string& e) { return e.rfind(k + ":", 0) == 0; });
      if (!failed) cfg->controls[k] = v;
    }
    std::string err;
    bool saved = app.config().set_camera(id, *cfg, &err);
    if (p) p->configure(*cfg, app.active_layout());
    if (!errs.empty()) {
      std::string m;
      for (auto& e : errs) m += (m.empty() ? "" : "; ") + e;
      return send_error(res, 502, "control_write_failed", m);
    }
    if (!saved) return send_error(res, 507, "storage", "controls applied but NOT saved: " + err);
    json out = json::array();
    if (p)
      for (const auto& c : p->controls()) out.push_back(api::control(c));
    send_json(res, out);
  });

  // Focus helper: sharpness of the newest frame. Computed here, on the HTTP thread; the camera
  // pipeline only hands over a frame while someone asks.
  s.Get(R"(/api/v1/cameras/([^/]+)/focus)", [&](const Request& req, Response& res) {
    auto p = app.pipeline(req.matches[1]);
    if (!p) return send_error(res, 404, "not_found", "unknown or unconfigured camera");
    p->add_watcher();
    FrameRef f;
    // The slot may still hold the last frame of an earlier watcher: take the one after it.
    uint64_t seen = p->wait_gray(f, 0, std::chrono::milliseconds(0));
    f.reset();
    for (const int64_t deadline = mono_us() + 1'500'000; !f && mono_us() < deadline;)
      seen = p->wait_gray(f, seen, std::chrono::milliseconds(200));
    p->remove_watcher();
    if (!f) return send_error(res, 503, "no_frame", "camera is not delivering frames");
    send_json(res, {{"seq", f->meta.seq},
                    {"sharpness", std::round(image_sharpness(f->pixels(), f->meta.width, f->meta.height, f->meta.stride) * 100) / 100}});
  });

  s.Delete(R"(/api/v1/cameras/([^/]+))", [&, this](const Request& req, Response& res) {
    const std::string id = req.matches[1];
    std::lock_guard lk(rmw_);
    if (!app.config().camera(id)) return send_error(res, 404, "not_found", "unknown camera");
    std::string err;
    bool saved = app.config().remove_camera(id, &err);
    app.forget_camera(id);
    if (!saved) return send_error(res, 507, "storage", "camera removed but NOT saved: " + err);
    res.status = 204;
  });

  s.Get(R"(/api/v1/cameras/([^/]+)/stream\.mjpg)", [&, this](const Request& req, Response& res) {
    auto p = app.pipeline(req.matches[1]);
    if (!p) return send_error(res, 404, "not_found", "unknown camera");
    if (streams_.load() >= kMaxStreams) return send_error(res, 503, "busy", "too many streaming clients");
    CameraConfig cfg = p->config();
    const bool radio = net::is_radio_client(req.remote_addr);
    struct St {
      std::shared_ptr<CameraPipeline> p;
      std::shared_ptr<net::PreviewGovernor::Stream> gs;
      net::Cat cat = net::Cat::Preview;
      PreviewOptions opt;
      double fps;
      uint64_t seq = 0;
      int64_t last = 0;
      JpegEncoder enc;
      std::vector<uint8_t> scratch, jpg;
      FrameResultData result;
    };
    auto st = std::make_shared<St>();
    st->p = p;
    st->opt.overlay = int_param(req, "overlay", cfg.stream.overlay ? 1 : 0, 0, 1) == 1;
    // Requested level. While a budget is in force, the camera's stream settings are upper bounds
    // for radio clients; with no budget, a request may go up to full resolution / camera fps.
    const auto fm = app.field_mode();
    const auto ps = p->status();
    const int fw = ps.mode ? ps.mode->width : cfg.mode.width, fh = ps.mode ? ps.mode->height : cfg.mode.height;
    const double cam_fps = ps.mode ? ps.mode->fps : cfg.mode.fps;
    net::Level want{double(int_param(req, "fps", int(cfg.stream.max_fps), 1, 120)),
                    int_param(req, "scale", cfg.stream.scale, 1, 8), int_param(req, "quality", cfg.stream.quality, 10, 100)};
    if (fm.budget_bps && radio) {
      want.fps = std::min(want.fps, std::max(1.0, cfg.stream.max_fps));
      want.scale = std::max(want.scale, cfg.stream.scale);
      want.quality = std::min(want.quality, cfg.stream.quality);
    }
    want.fps = std::clamp(want.fps, 1.0, std::max(1.0, cam_fps));
    std::string why;
    st->gs = app.governor().open(cfg.nickname, req.remote_addr, radio, want, fw, fh, &why);
    if (!st->gs) return send_error(res, 503, "bandwidth", why);
    st->cat = radio ? net::Cat::Preview : net::Cat::Loopback;
    st->fps = st->gs->fps.load();
    st->opt.scale = st->gs->scale.load();
    st->opt.quality = st->gs->quality.load();
    p->add_watcher();
    streams_.fetch_add(1);
    res.set_header("Cache-Control", "no-cache, no-store");
    res.set_chunked_content_provider(
        "multipart/x-mixed-replace; boundary=orionframe",
        [this, st](size_t, DataSink& sink) {
          if (stopping_) return false;
          // The governor may change fps / scale / quality at any time.
          st->fps = std::max(0.5, st->gs->fps.load());
          st->opt.scale = st->gs->scale.load();
          st->opt.quality = st->gs->quality.load();
          const int64_t period = int64_t(1e6 / st->fps);
          const int64_t now = mono_us();
          if (now - st->last < period) {
            // Sleep in slices of <= 200 ms (so shutdown and governor changes are seen) and only
            // send once the period is really over: rates below 5 fps (the 2 fps floor) included.
            usleep(useconds_t(std::min<int64_t>(period - (now - st->last), 200'000)));
            if (mono_us() - st->last < period) return sink.is_writable();
          }
          FrameRef g;
          uint64_t sq = st->p->wait_gray(g, st->seq, std::chrono::milliseconds(500));
          if (sq == st->seq || !g) return sink.is_writable();
          st->seq = sq;
          st->last = mono_us();
          const FrameResultData* ov = nullptr;
          if (st->opt.overlay) {
            st->p->latest_result(st->result);
            ov = &st->result;
          }
          if (!encode_preview(g, ov, st->opt, st->enc, st->scratch, st->jpg)) return true;
          g.reset();
          std::string head = "--orionframe\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                             std::to_string(st->jpg.size()) + "\r\n\r\n";
          if (!sink.write(head.data(), head.size())) return false;
          if (!sink.write(reinterpret_cast<const char*>(st->jpg.data()), st->jpg.size())) return false;
          if (!sink.write("\r\n", 2)) return false;
          const size_t n = head.size() + st->jpg.size() + 2;
          const int64_t t = mono_us();
          net::Traffic::instance().add(st->cat, n, t);
          app_.governor().on_frame(*st->gs, n, st->opt.scale, st->opt.quality, t);
          return true;
        },
        [this, st](bool) {
          st->p->remove_watcher();
          app_.governor().close(st->gs);
          streams_.fetch_sub(1);
        });
  });

  s.Get(R"(/api/v1/cameras/([^/]+)/snapshot\.jpg)", [&](const Request& req, Response& res) {
    auto p = app.pipeline(req.matches[1]);
    if (!p) return send_error(res, 404, "not_found", "unknown camera");
    const bool full = int_param(req, "full", 0, 0, 1) == 1;
    p->add_watcher();
    FrameRef g;
    uint64_t seq = 0;
    const int64_t deadline = mono_us() + 1'500'000;
    while (mono_us() < deadline) {
      seq = p->wait_gray(g, seq, std::chrono::milliseconds(200));
      if (g) break;
    }
    p->remove_watcher();
    if (!g) return send_error(res, 503, "unavailable", "camera is not streaming");
    CameraConfig cfg = p->config();
    PreviewOptions opt;
    opt.scale = full ? 1 : std::clamp(cfg.stream.scale, 1, 8);
    opt.quality = full ? 92 : cfg.stream.quality;
    opt.overlay = int_param(req, "overlay", 0, 0, 1) == 1;
    FrameResultData r;
    p->latest_result(r);
    JpegEncoder enc;
    std::vector<uint8_t> scratch, jpg;
    if (!encode_preview(g, &r, opt, enc, scratch, jpg)) return send_error(res, 500, "internal", "encode failed");
    res.set_header("Cache-Control", "no-cache, no-store");
    res.set_content(std::string(reinterpret_cast<const char*>(jpg.data()), jpg.size()), "image/jpeg");
  });

  // ---- calibration ----------------------------------------------------------------------------
  auto session_pipe = [&](const Request& req, Response& res) -> std::shared_ptr<CameraPipeline> {
    auto p = app.pipeline(req.matches[1]);
    if (!p) send_error(res, 404, "not_found", "unknown camera");
    return p;
  };
  auto session_json = [&](CameraPipeline& p) {
    json j = p.calibration().to_json();
    api::sanitize_numbers(j);
    return j;
  };

  s.Post(R"(/api/v1/cameras/([^/]+)/calibration/session)", [&, session_pipe, session_json](const Request& req, Response& res) {
    auto p = session_pipe(req, res);
    if (!p) return;
    json body;
    if (!parse_object_body(req, res, body)) return;
    if (!body.contains("board")) return send_error(res, 400, "invalid", "board is required");
    calib::Board b;
    try {
      b = board_from_json(body["board"]);
    } catch (const ConfigError& e) {
      return send_error(res, 400, "invalid", e.what());
    }
    bool autoc = true;
    if (body.contains("autoCapture")) {
      if (!body["autoCapture"].is_boolean()) return send_error(res, 400, "invalid", "autoCapture must be a boolean");
      autoc = body["autoCapture"];
    }
    CameraStatusData st = p->status();
    if (!st.streaming || !st.mode) return send_error(res, 409, "not_streaming", "camera is not streaming");
    p->calibration().start(b, autoc, *st.mode);
    send_json(res, session_json(*p));
  });

  s.Get(R"(/api/v1/cameras/([^/]+)/calibration/session)", [&, session_pipe, session_json](const Request& req, Response& res) {
    auto p = session_pipe(req, res);
    if (!p) return;
    if (!p->calibration().active()) return send_error(res, 404, "not_found", "no calibration session");
    send_json(res, session_json(*p));
  });

  // Change session options mid-session (currently autoCapture).
  s.Put(R"(/api/v1/cameras/([^/]+)/calibration/session)", [&, session_pipe, session_json](const Request& req, Response& res) {
    auto p = session_pipe(req, res);
    if (!p) return;
    json body;
    if (!parse_object_body(req, res, body)) return;
    if (!p->calibration().active()) return send_error(res, 404, "not_found", "no calibration session");
    if (!body.contains("autoCapture") || !body["autoCapture"].is_boolean())
      return send_error(res, 400, "invalid", "autoCapture (boolean) is required");
    if (!p->calibration().set_auto_capture(body["autoCapture"].get<bool>()))
      return send_error(res, 409, "not_collecting", "the session is no longer collecting captures");
    send_json(res, session_json(*p));
  });

  s.Post(R"(/api/v1/cameras/([^/]+)/calibration/session/capture)", [&, session_pipe, session_json](const Request& req, Response& res) {
    auto p = session_pipe(req, res);
    if (!p) return;
    if (!p->calibration().active()) return send_error(res, 404, "not_found", "no calibration session");
    if (!p->calibration().capture()) return send_error(res, 409, "board_not_visible", "the board is not visible");
    send_json(res, session_json(*p));
  });

  s.Delete(R"(/api/v1/cameras/([^/]+)/calibration/session/captures/(\d{1,9}))",
           [&, session_pipe, session_json](const Request& req, Response& res) {
             auto p = session_pipe(req, res);
             if (!p) return;
             if (!p->calibration().active()) return send_error(res, 404, "not_found", "no calibration session");
             if (!p->calibration().remove_capture(std::stoi(req.matches[2])))
               return send_error(res, 404, "not_found", "unknown capture");
             send_json(res, session_json(*p));
           });

  s.Post(R"(/api/v1/cameras/([^/]+)/calibration/session/solve)", [&, session_pipe](const Request& req, Response& res) {
    auto p = session_pipe(req, res);
    if (!p) return;
    if (!p->calibration().active()) return send_error(res, 404, "not_found", "no calibration session");
    std::string err;
    if (!p->calibration().solve(err)) return send_error(res, 409, "cannot_solve", err);
    send_json(res, {{"solving", true}}, 202);
  });

  s.Post(R"(/api/v1/cameras/([^/]+)/calibration/session/accept)", [&, session_pipe](const Request& req, Response& res) {
    auto p = session_pipe(req, res);
    if (!p) return;
    if (!p->calibration().active()) return send_error(res, 404, "not_found", "no calibration session");
    std::string err;
    auto c = p->calibration().accept(err);
    if (!c) return send_error(res, err.find("no solved") != std::string::npos ? 409 : 507, "cannot_accept", err);
    json j = calibration_to_json(*c);
    api::sanitize_numbers(j);
    send_json(res, j);
  });

  s.Delete(R"(/api/v1/cameras/([^/]+)/calibration/session)", [&, session_pipe](const Request& req, Response& res) {
    auto p = session_pipe(req, res);
    if (!p) return;
    if (!p->calibration().active()) return send_error(res, 404, "not_found", "no calibration session");
    p->calibration().cancel();
    res.status = 204;
  });

  s.Get(R"(/api/v1/cameras/([^/]+)/calibrations)", [&](const Request& req, Response& res) {
    const std::string id = req.matches[1];
    if (!app.camera_known(id)) return send_error(res, 404, "not_found", "unknown camera");
    json out = json::array();
    for (const auto& c : app.calibrations().list(id)) out.push_back(calibration_to_json(c));
    api::sanitize_numbers(out);
    send_json(res, out);
  });

  s.Put(R"(/api/v1/cameras/([^/]+)/calibrations)", [&](const Request& req, Response& res) {
    const std::string id = req.matches[1];
    if (!app.config().camera(id)) return send_error(res, 404, "not_found", "unknown or unconfigured camera");
    json body;
    if (!parse_object_body(req, res, body, 8u << 20)) return;
    Calibration c;
    try {
      c = parse_calibration_upload(body, id);
    } catch (const ConfigError& e) {
      return send_error(res, 400, "invalid", e.what());
    }
    std::string err;
    if (!app.calibrations().put(c, err)) return send_error(res, 507, "storage", "cannot save calibration: " + err);
    log::info("calibration {}x{} stored for {} ({})", c.width, c.height, id, c.source);
    json j = calibration_to_json(c);
    api::sanitize_numbers(j);
    send_json(res, j);
  });

  s.Delete(R"(/api/v1/cameras/([^/]+)/calibrations/(\d{1,5})x(\d{1,5}))", [&](const Request& req, Response& res) {
    const std::string id = req.matches[1];
    if (!app.camera_known(id)) return send_error(res, 404, "not_found", "unknown camera");
    if (!app.calibrations().remove(id, std::stoi(req.matches[2]), std::stoi(req.matches[3])))
      return send_error(res, 404, "not_found", "no calibration for that resolution");
    res.status = 204;
  });

  s.Get("/api/v1/calibration/board.svg", [&](const Request& req, Response& res) {
    json b = json::object();
    for (const auto& [k, v] : req.params) {
      if (k == "type" || k == "dictionary") b[k] = v;
      else if (k == "legacyPattern") b[k] = (v == "1" || v == "true");
      else {
        char* end = nullptr;
        double d = std::strtod(v.c_str(), &end);
        if (v.empty() || *end) return send_error(res, 400, "invalid", "parameter " + k + " must be a number");
        if (k == "squareLengthMm" || k == "markerLengthMm") b[k] = d;
        else if (d == std::floor(d) && std::fabs(d) < 1e6) b[k] = int64_t(d);
        else return send_error(res, 400, "invalid", "parameter " + k + " must be an integer");
      }
    }
    calib::Board board;
    try {
      board = board_from_json(b);
    } catch (const ConfigError& e) {
      return send_error(res, 400, "invalid", e.what());
    }
    res.set_content(calib::board_svg(board), "image/svg+xml");
  });

  // ---- field layouts --------------------------------------------------------------------------
  s.Get("/api/v1/fields", [&](const Request& req, Response& res) {
    const bool full = int_param(req, "full", 0, 0, 1) == 1;
    json out = json::array();
    for (const auto& n : app.layouts().names())
      if (auto l = app.layouts().get(n)) out.push_back(field_layout_to_api_json(*l, full));
    send_json(res, out);
  });

  s.Get(R"(/api/v1/fields/([^/]+))", [&](const Request& req, Response& res) {
    auto l = app.layouts().get(req.matches[1]);
    if (!l) return send_error(res, 404, "not_found", "unknown field layout");
    send_json(res, field_layout_to_api_json(*l, true));
  });

  s.Put(R"(/api/v1/fields/([^/]+))", [&, this](const Request& req, Response& res) {
    const std::string name = req.matches[1];
    if (!valid_layout_name(name)) return send_error(res, 400, "invalid", "layout name must match [A-Za-z0-9_.-]{1,64}");
    if (app.layouts().is_builtin(name)) return send_error(res, 403, "forbidden", "cannot overwrite a builtin layout");
    if (req.body.size() > (4u << 20)) return send_error(res, 413, "too_large", "layout too large");
    std::lock_guard lk(rmw_);
    try {
      FieldLayout l = app.layouts().put(name, req.body);
      if (app.settings_json().value("fieldLayout", "") == name) app.apply_settings(true);
      send_json(res, field_layout_to_api_json(l, true));
    } catch (const ConfigError& e) {
      std::string m = e.what();
      return send_error(res, m.find("cannot write") != std::string::npos ? 507 : 400, "invalid", m);
    }
  });

  s.Delete(R"(/api/v1/fields/([^/]+))", [&, this](const Request& req, Response& res) {
    const std::string name = req.matches[1];
    std::lock_guard lk(rmw_);
    if (app.layouts().is_builtin(name)) return send_error(res, 403, "forbidden", "builtin layouts cannot be deleted");
    if (app.settings_json().value("fieldLayout", "") == name)
      return send_error(res, 409, "in_use", "layout is the active field layout");
    std::string err;
    if (!app.layouts().remove(name, err)) return send_error(res, 404, "not_found", "unknown field layout");
    res.status = 204;
  });

  // ---- object-detection models ----------------------------------------------------------------
  s.Get("/api/v1/models", [&](const Request&, Response& res) { send_json(res, app.models_json()); });

  s.Post("/api/v1/models", [&, this](const Request& req, Response& res) {
    if (!req.has_param("filename")) return send_error(res, 400, "invalid", "the filename parameter is required");
    if (req.body.empty()) return send_error(res, 400, "invalid", "the request body must be the .rknn file");
    if (req.body.size() > kMaxUpload) return send_error(res, 413, "too_large", "the model is larger than 64 MB");
    objdet::ModelStore::Upload up;
    up.filename = req.get_param_value("filename");
    up.name = req.get_param_value("name");
    up.version = req.get_param_value("version");
    up.has_labels = req.has_param("labels");
    up.labels_csv = req.get_param_value("labels");
    for (const char* k : {"width", "height", "replace"}) {
      if (!req.has_param(k)) continue;
      const std::string v = req.get_param_value(k);
      if (v.empty() || v.size() > 5 || v.find_first_not_of("0123456789") != std::string::npos)
        return send_error(res, 400, "invalid", std::string(k) + ": must be a number");
    }
    up.width = int_param(req, "width", 0, 0, 4096);
    up.height = int_param(req, "height", 0, 0, 4096);
    up.replace = int_param(req, "replace", 0, 0, 1) == 1;
    std::lock_guard lk(rmw_);
    try {
      const objdet::ModelMeta m = app.models().add(up, req.body);
      app.models_changed();
      log::info("model '{}' stored ({} bytes, {}, {} labels)", m.id, m.size_bytes, m.version, m.labels.size());
      send_json(res, app.model_json(m.id), 201);
    } catch (const objdet::ModelError& e) {
      send_error(res, e.http, e.code, e.what());
    }
  });

  s.Put(R"(/api/v1/models/([^/]+))", [&, this](const Request& req, Response& res) {
    const std::string id = req.matches[1];
    json patch;
    if (!parse_object_body(req, res, patch)) return;
    std::lock_guard lk(rmw_);
    try {
      app.models().update(id, patch);
      app.models_changed();
      send_json(res, app.model_json(id));
    } catch (const objdet::ModelError& e) {
      send_error(res, e.http, e.code, e.what());
    }
  });

  s.Delete(R"(/api/v1/models/([^/]+))", [&, this](const Request& req, Response& res) {
    const std::string id = req.matches[1];
    std::lock_guard lk(rmw_);
    if (!app.models().get(id)) return send_error(res, 404, "not_found", "unknown model");
    if (const auto users = app.model_users(id); !users.empty())
      return send_error(res, 409, "in_use", "the model is selected on camera " + users[0]);
    try {
      app.models().remove(id);
      app.models_changed();
      res.status = 204;
    } catch (const objdet::ModelError& e) {
      send_error(res, e.http, e.code, e.what());
    }
  });

  s.Get(R"(/api/v1/models/([^/]+)/file)", [&](const Request& req, Response& res) {
    const std::string id = req.matches[1];
    if (!app.models().get(id)) return send_error(res, 404, "not_found", "unknown model");
    auto data = fs::read_file(app.models().file_path(id), kMaxUpload);
    if (!data) return send_error(res, 404, "not_found", "unknown model");
    res.set_header("Content-Disposition", "attachment; filename=\"" + id + ".rknn\"");
    res.set_content(std::move(*data), "application/octet-stream");
  });

  // ---- recording ------------------------------------------------------------------------------
  s.Get("/api/v1/recording", [&](const Request&, Response& res) { send_json(res, api::recording_state(app.recorder().state())); });

  s.Post("/api/v1/recording/start", [&](const Request& req, Response& res) {
    json body = json::object();
    if (!req.body.empty() && !parse_object_body(req, res, body)) return;
    std::string label;
    std::vector<std::string> cams;
    if (body.contains("label") && !body["label"].is_null()) {
      if (!body["label"].is_string()) return send_error(res, 400, "invalid", "label must be a string");
      label = body["label"];
      if (label.size() > 64) return send_error(res, 400, "invalid", "label too long (max 64)");
    }
    if (body.contains("cameras") && !body["cameras"].is_null()) {
      if (!body["cameras"].is_array()) return send_error(res, 400, "invalid", "cameras must be an array of ids");
      for (const auto& c : body["cameras"]) {
        if (!c.is_string()) return send_error(res, 400, "invalid", "cameras must be an array of ids");
        cams.push_back(c);
      }
    }
    if (app.recorder().active()) return send_error(res, 409, "already_recording", "a recording is already running");
    std::string err;
    if (!app.start_recording(label, cams, "manual", err)) {
      int code = err.find("unknown camera") != std::string::npos ? 404
                 : err.find("disk") != std::string::npos   ? 507
                                                           : 409;
      return send_error(res, code, "cannot_record", err);
    }
    send_json(res, api::recording_state(app.recorder().state()));
  });

  s.Post("/api/v1/recording/stop", [&](const Request&, Response& res) {
    app.stop_recording("manual");
    send_json(res, api::recording_state(app.recorder().state()));
  });

  s.Get("/api/v1/recordings", [&](const Request&, Response& res) { send_json(res, app.recordings_json()); });

  s.Get(R"(/api/v1/recordings/([^/]+))", [&](const Request& req, Response& res) {
    json r = app.recording_json(req.matches[1]);
    if (r.is_null()) return send_error(res, 404, "not_found", "unknown recording");
    send_json(res, r);
  });

  s.Get(R"(/api/v1/recordings/([^/]+)/files/([^/]+))", [&](const Request& req, Response& res) {
    const std::string id = req.matches[1], file = req.matches[2];
    if (!fs::safe_component(id) || !fs::safe_component(file)) return send_error(res, 400, "invalid", "bad path");
    const std::string path = app.recorder().dir() + "/" + id + "/" + file;
    struct stat st;
    if (::stat(path.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) return send_error(res, 404, "not_found", "no such file");
    int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) return send_error(res, 404, "not_found", "no such file");
    auto fdp = std::shared_ptr<int>(new int(fd), [](int* p) {
      ::close(*p);
      delete p;
    });
    res.set_header("Accept-Ranges", "bytes");
    const net::Cat dl_cat = net::cat_for(req.remote_addr, net::Cat::Api);
    res.set_content_provider(
        size_t(st.st_size), file_mime(file),
        [fdp, dl_cat](size_t offset, size_t length, DataSink& sink) {
          std::vector<char> buf(std::min<size_t>(length, 256 * 1024));
          ssize_t n = ::pread(*fdp, buf.data(), buf.size(), off_t(offset));
          if (n <= 0) return false;
          if (!sink.write(buf.data(), size_t(n))) return false;
          net::Traffic::instance().add(dl_cat, size_t(n));
          return true;
        },
        [fdp](bool) {});
  });

  s.Get(R"(/api/v1/recordings/([^/]+)/download)", [&](const Request& req, Response& res) {
    const std::string id = req.matches[1];
    if (!fs::safe_component(id)) return send_error(res, 400, "invalid", "bad id");
    const std::string d = app.recorder().dir() + "/" + id;
    if (!fs::is_dir(d)) return send_error(res, 404, "not_found", "unknown recording");
    auto z = std::make_shared<ZipStream>();
    uint64_t total = 0;
    for (const auto& n : fs::list_dir(d)) {
      std::string p = d + "/" + n;
      struct stat st;
      if (::stat(p.c_str(), &st) != 0 || !S_ISREG(st.st_mode) || n.find(".tmp.") != std::string::npos) continue;
      z->items.push_back({id + "/" + n, p, uint64_t(st.st_size), 0, 0});
      total += uint64_t(st.st_size);
    }
    if (total > 0xF0000000ull)
      return send_error(res, 413, "too_large", "recording exceeds 4 GB; download the files individually");
    res.set_header("Content-Disposition", "attachment; filename=\"" + id + ".zip\"");
    const net::Cat zip_cat = net::cat_for(req.remote_addr, net::Cat::Api);
    res.set_chunked_content_provider("application/zip", [z, zip_cat](size_t, DataSink& sink) {
      std::string chunk, err;
      if (!z->next(chunk, err)) {
        if (!err.empty()) return false;
        sink.done();
        return true;
      }
      if (!sink.write(chunk.data(), chunk.size())) return false;
      net::Traffic::instance().add(zip_cat, chunk.size());
      return true;
    });
  });

  s.Delete(R"(/api/v1/recordings/([^/]+))", [&](const Request& req, Response& res) {
    const std::string id = req.matches[1];
    if (!fs::safe_component(id)) return send_error(res, 400, "invalid", "bad id");
    const std::string d = app.recorder().dir() + "/" + id;
    if (!fs::is_dir(d)) return send_error(res, 404, "not_found", "unknown recording");
    RecordingState st = app.recorder().state();
    if (st.active && st.id == id) return send_error(res, 409, "in_use", "recording is in progress");
    app.exporter().cancel(id);
    if (!fs::remove_tree(d)) return send_error(res, 500, "internal", "could not delete recording");
    log::info("recording {} deleted", id);
    res.status = 204;
  });

  // ---- MP4 export ------------------------------------------------------------------------------
  s.Get("/api/v1/export", [&](const Request&, Response& res) {
    send_json(res, export_state_json(app.exporter().state(), app.exporter().support()));
  });

  s.Post(R"(/api/v1/recordings/([^/]+)/export)", [&](const Request& req, Response& res) {
    const std::string id = req.matches[1];
    if (!fs::safe_component(id)) return send_error(res, 400, "invalid", "bad id");
    json body = json::object();
    if (!req.body.empty() && !parse_object_body(req, res, body)) return;
    std::string camera;
    if (body.contains("camera") && !body["camera"].is_null()) {
      if (!body["camera"].is_string()) return send_error(res, 400, "invalid", "camera must be a string");
      camera = body["camera"];
    }
    std::string err;
    int code = 500;
    if (!app.start_export(id, camera, err, code)) {
      const char* kind = code == 404 ? "not_found" : code == 409 ? "busy" : code == 503 ? "unavailable"
                         : code == 507 ? "disk_full" : code == 400 ? "invalid" : "internal";
      return send_error(res, code, kind, err);
    }
    send_json(res, export_state_json(app.exporter().state(), app.exporter().support()));
  });

  s.Post("/api/v1/export/cancel", [&](const Request&, Response& res) {
    app.exporter().cancel();
    send_json(res, export_state_json(app.exporter().state(), app.exporter().support()));
  });

  // ---- server-sent events ---------------------------------------------------------------------
  s.Get("/api/v1/events", [&, this](const Request& req, Response& res) {
    if (streams_.load() >= kMaxStreams) return send_error(res, 503, "busy", "too many streaming clients");
    struct St {
      uint64_t seq = 0;
      int64_t log_seq = 0;
      std::set<std::string> filter;
      std::map<std::string, std::pair<uint64_t, int64_t>> frames;   // id -> (result seq, last sent)
      std::map<std::string, std::pair<uint64_t, int64_t>> objects;  // same, object-detection results
      objdet::ObjectsResultData objs;
      int64_t last_write = 0;
      bool first = true;
      FrameResultData r;
      net::Cat cat = net::Cat::Sse;
    };
    auto st = std::make_shared<St>();
    st->cat = net::cat_for(req.remote_addr, net::Cat::Sse);
    st->seq = app.events().last_seq();
    st->log_seq = log::last_seq();
    if (req.has_param("cameras")) {
      std::string v = req.get_param_value("cameras");
      size_t p = 0;
      while (p <= v.size()) {
        size_t e = v.find(',', p);
        if (e == std::string::npos) e = v.size();
        if (e > p) st->filter.insert(v.substr(p, e - p));
        p = e + 1;
      }
    }
    streams_.fetch_add(1);
    res.set_header("Cache-Control", "no-cache");
    res.set_header("X-Accel-Buffering", "no");
    res.set_chunked_content_provider(
        "text/event-stream",
        [this, st](size_t, DataSink& sink) {
          if (stopping_ || app_.shutdown_requested()) return false;
          std::string out;
          const int64_t now0 = mono_us();
          if (st->first) {
            st->first = false;
            out += "retry: 1000\n\nevent: status\ndata: " + dump_json(app_.status_json()) + "\n\n";
          }
          for (const auto& e : app_.events().since(st->seq, std::chrono::milliseconds(100))) {
            st->seq = e.seq;
            if (e.name == "calibration" && !st->filter.empty()) {
              json j = json::parse(e.data, nullptr, false);
              if (!j.is_discarded() && j.is_object() && !st->filter.count(j.value("camera", ""))) continue;
            }
            out += "event: " + e.name + "\ndata: " + e.data + "\n\n";
          }
          for (const auto& l : log::since(st->log_seq, 200)) {
            st->log_seq = l.seq;
            out += "event: log\ndata: " + dump_json(api::log_line(l)) + "\n\n";
          }
          const int64_t now = mono_us();
          for (const auto& id : app_.camera_ids()) {
            if (!st->filter.empty() && !st->filter.count(id)) continue;
            auto p = app_.pipeline(id);
            if (!p) continue;
            auto& os_ = st->objects[id];
            if (now - os_.second >= app_.sse_frame_period_us()) {
              const uint64_t osq = p->latest_objects(st->objs);
              if (osq != os_.first && st->objs.valid) {
                os_ = {osq, now};
                json oj = api::objects_result(st->objs);
                api::sanitize_numbers(oj);
                out += "event: objects\ndata: " + dump_json(oj) + "\n\n";
              }
            }
            auto& fs_ = st->frames[id];
            if (now - fs_.second < app_.sse_frame_period_us()) continue;   // latest wins
            uint64_t sq = p->latest_result(st->r);
            if (sq == fs_.first || !st->r.valid) continue;
            fs_ = {sq, now};
            out += "event: frame\ndata: " + api::frame_result(st->r).dump() + "\n\n";
          }
          if (out.empty() && now - st->last_write >= 10'000'000) out = ": ping\n\n";
          if (!out.empty()) {
            if (!sink.write(out.data(), out.size())) return false;
            net::Traffic::instance().add(st->cat, out.size(), now);
            st->last_write = now;
          }
          (void)now0;
          return true;
        },
        [this](bool) { streams_.fetch_sub(1); });
  });

  // ---- test-only fault injection ----------------------------------------------------------------
  if (app.options().fault_injection) {
    s.Get("/api/v1/debug/fault", [&](const Request&, Response& res) {
      json cams = json::object();
      for (const auto& id : app.camera_ids()) cams[id] = FaultRegistry::instance().describe(id);
      send_json(res, {{"cameras", cams},
                      {"storage",
                       {{"enospc", fault_hooks::enospc.load()},
                        {"diskFreeMb", fault_hooks::disk_free_mb.load() < 0 ? json(nullptr) : json(fault_hooks::disk_free_mb.load())}}}});
    });
    s.Post("/api/v1/debug/fault", [&](const Request& req, Response& res) {
      json body;
      if (!parse_object_body(req, res, body)) return;
      try {
        if (body.value("clearAll", false)) {
          FaultRegistry::instance().clear_all();
          fault_hooks::enospc = false;
          fault_hooks::disk_free_mb = -1;
        }
        if (body.contains("storage")) {
          const json& st = body["storage"];
          if (!st.is_object()) throw ConfigError("storage must be an object");
          if (st.contains("enospc")) {
            if (!st["enospc"].is_boolean()) throw ConfigError("storage.enospc must be a boolean");
            fault_hooks::enospc = st["enospc"].get<bool>();
          }
          if (st.contains("diskFreeMb")) {
            if (st["diskFreeMb"].is_null()) fault_hooks::disk_free_mb = -1;
            else if (st["diskFreeMb"].is_number_integer() && st["diskFreeMb"].get<int64_t>() >= 0)
              fault_hooks::disk_free_mb = st["diskFreeMb"].get<int64_t>();
            else throw ConfigError("storage.diskFreeMb must be a non-negative integer or null");
          }
        }
        if (body.contains("nt")) {
          // {"nt": {"candidates": ["127.0.0.2:5810", ...] | null}}: replaces the team-number
          // candidate list (keeping team mode semantics) so discovery can be tested on loopback.
          const json& nt = body["nt"];
          if (!nt.is_object()) throw ConfigError("nt must be an object");
          if (nt.contains("candidates")) {
            if (nt["candidates"].is_null()) {
              app.set_test_candidates(std::nullopt);
            } else {
              if (!nt["candidates"].is_array() || nt["candidates"].empty())
                throw ConfigError("nt.candidates must be a non-empty array of host[:port] strings, or null");
              std::vector<discovery::Target> c;
              for (const auto& v : nt["candidates"]) {
                std::string err;
                auto t = v.is_string() ? discovery::parse_server(v.get<std::string>(), err) : std::nullopt;
                if (!t) throw ConfigError("nt.candidates: " + (v.is_string() ? err : std::string("not a string")));
                c.push_back(*t);
              }
              app.set_test_candidates(std::move(c));
            }
          }
          log::warn("FAULT INJECTION nt: {}", nt.dump());
        }
        if (body.contains("resolver")) {
          // {"resolver": {"hang": [names], "fail": [names], "map": {name: [addrs]}} | null}:
          // names in "hang" never resolve (the lookup blocks until the override is replaced),
          // "fail" fail at once, "map" resolve to the given addresses; others use the system.
          const json& r = body["resolver"];
          static std::atomic<int> gen{0};
          const int my = ++gen;
          if (r.is_null()) {
            discovery::Resolver::instance().set_override(nullptr);
          } else {
            if (!r.is_object()) throw ConfigError("resolver must be an object or null");
            std::set<std::string> hang, fail;
            std::map<std::string, std::vector<std::string>> map;
            auto names = [&](const char* k, std::set<std::string>& out) {
              if (!r.contains(k)) return;
              if (!r[k].is_array()) throw ConfigError(std::string("resolver.") + k + " must be an array");
              for (const auto& v : r[k]) {
                if (!v.is_string()) throw ConfigError(std::string("resolver.") + k + " entries must be strings");
                out.insert(v.get<std::string>());
              }
            };
            names("hang", hang);
            names("fail", fail);
            if (r.contains("map")) {
              if (!r["map"].is_object()) throw ConfigError("resolver.map must be an object");
              for (const auto& [k, v] : r["map"].items()) {
                if (!v.is_array()) throw ConfigError("resolver.map values must be arrays of addresses");
                for (const auto& a : v) {
                  if (!a.is_string() || !discovery::is_ip_literal(a.get<std::string>()))
                    throw ConfigError("resolver.map values must be IP address strings");
                  map[k].push_back(a.get<std::string>());
                }
              }
            }
            discovery::Resolver::instance().set_override(
                [hang, fail, map, my](const std::string& h) -> std::optional<discovery::Resolver::Result> {
                  discovery::Resolver::Result res;
                  if (hang.count(h)) {
                    // Blocks like a stuck mDNS query, until the override is replaced (or 10 min).
                    for (int i = 0; i < 6000 && gen.load() == my; ++i)
                      std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    res.state = discovery::Resolver::Result::Failed;
                    res.error = "resolve: hung lookup (fault injection)";
                    return res;
                  }
                  if (fail.count(h)) {
                    res.state = discovery::Resolver::Result::Failed;
                    res.error = "resolve: Name or service not known (fault injection)";
                    return res;
                  }
                  if (auto it = map.find(h); it != map.end()) {
                    res.state = discovery::Resolver::Result::Ok;
                    res.addrs = it->second;
                    return res;
                  }
                  return std::nullopt;
                });
          }
          log::warn("FAULT INJECTION resolver: {}", r.dump());
        }
        if (body.contains("network")) {
          // {"network": {"fmsAttached": true|false|null, "treatLoopbackAsRadio": bool}}
          const json& n = body["network"];
          if (!n.is_object()) throw ConfigError("network must be an object");
          if (n.contains("fmsAttached")) {
            if (n["fmsAttached"].is_null()) app.set_fms_override(std::nullopt);
            else if (n["fmsAttached"].is_boolean()) app.set_fms_override(n["fmsAttached"].get<bool>());
            else throw ConfigError("network.fmsAttached must be a boolean or null");
          }
          if (n.contains("treatLoopbackAsRadio")) {
            if (!n["treatLoopbackAsRadio"].is_boolean()) throw ConfigError("network.treatLoopbackAsRadio must be a boolean");
            net::loopback_is_radio = n["treatLoopbackAsRadio"].get<bool>();
          }
          log::warn("FAULT INJECTION network: {}", n.dump());
        }
        if (body.contains("camera")) {
          if (!body["camera"].is_string()) throw ConfigError("camera must be a string");
          std::string id = body["camera"];
          json knobs = body;
          knobs.erase("camera");
          knobs.erase("storage");
          knobs.erase("clearAll");
          knobs.erase("nt");
          knobs.erase("resolver");
          knobs.erase("network");
          FaultRegistry::instance().apply(id, knobs);
          log::warn("FAULT INJECTION on {}: {}", id, knobs.dump());
          send_json(res, FaultRegistry::instance().describe(id));
          return;
        }
      } catch (const ConfigError& e) {
        return send_error(res, 400, "invalid", e.what());
      }
      if (body.contains("storage")) log::warn("FAULT INJECTION storage: {}", body["storage"].dump());
      send_json(res, {{"ok", true}});
    });
  }

  // ---- unknown API paths, then the dashboard ----------------------------------------------------
  auto api_404 = [](const Request&, Response& res) { send_error(res, 404, "not_found", "no such API endpoint"); };
  s.Get(R"(/api/.*)", api_404);
  s.Post(R"(/api/.*)", api_404);
  s.Put(R"(/api/.*)", api_404);
  s.Delete(R"(/api/.*)", api_404);
  s.Patch(R"(/api/.*)", api_404);

  s.Get(R"(/.*)", [](const Request& req, Response& res) {
    std::string path = req.path;
    if (path.empty() || path == "/") path = "/index.html";
    if (path.find("..") != std::string::npos) return send_error(res, 400, "invalid", "bad path");
    const std::string_view* a = assets::find("web" + path);
    std::string served = "web" + path;
    if (!a) {
      // SPA fallback (client-side routes): only for paths without a file extension.
      auto slash = path.rfind('/');
      if (path.find('.', slash) != std::string::npos) return send_error(res, 404, "not_found", "no such file");
      a = assets::find("web/index.html");
      served = "web/index.html";
    }
    if (!a) return send_error(res, 404, "not_found", "dashboard not embedded");
    if (served.find("/assets/") != std::string::npos) res.set_header("Cache-Control", "public, max-age=31536000, immutable");
    else res.set_header("Cache-Control", "no-cache");
    res.set_content(std::string(*a), assets::mime_type(served));
  });
}

}  // namespace orion
