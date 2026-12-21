#include "app/updater.h"

#include <limits.h>
#include <stdlib.h>
#include <unistd.h>

#include <algorithm>
#include <cstring>
#include <fstream>
#include <regex>
#include <thread>

#include "core/fs.h"
#include "core/log.h"
#include "core/subprocess.h"
#include "core/time.h"
#include "orion_version.h"

namespace orion {

namespace {

constexpr const char* kUnit = "orion-update";
constexpr int64_t kNeedFreeBytes = 300ll << 20;   // archive, unpacked release and the previous version

std::string env_or(const char* name, const std::string& def) {
  const char* e = std::getenv(name);
  return e && *e ? e : def;
}

// Tests replace the systemd-run step with a program that gets the same arguments.
std::string test_runner() { return env_or("ORION_UPDATE_RUNNER", ""); }

std::string address_tool() { return env_or("ORION_SET_IP", "/usr/local/sbin/orion-set-ip"); }

std::string exe_dir() {
  char buf[PATH_MAX];
  const ssize_t n = ::readlink("/proc/self/exe", buf, sizeof buf);
  std::string p(buf, n > 0 ? size_t(n) : 0);
  return p.substr(0, p.rfind('/'));
}

std::string trim(std::string s) {
  while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) s.pop_back();
  while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) s.erase(0, 1);
  return s;
}

}  // namespace

int elf_machine(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  unsigned char h[20] = {};
  f.read(reinterpret_cast<char*>(h), sizeof h);
  if (f.gcount() != sizeof h || std::memcmp(h, "\x7f" "ELF\x02\x01", 6) != 0) return 0;   // 64-bit little-endian
  return h[18] | (h[19] << 8);
}

Updater::Updater(std::string data_dir) : dir_(std::move(data_dir) + "/updates") {}

std::string Updater::unsupported() const {
  if (!test_runner().empty()) return "";
  if (::geteuid() != 0) return "oriond is not running as root";
  if (!fs::is_dir("/run/systemd/system")) return "this system does not use systemd";
  if (exe_dir() != "/opt/orion/bin") return "Orion is not installed in /opt/orion";
  if (!fs::exists("/opt/orion/share/orion-update")) return "/opt/orion/share/orion-update is missing";
  return "";
}

bool Updater::start(const std::string& archive, std::string& err, int& http_status) {
  std::lock_guard lk(mu_);
  auto refuse = [&](int code, const std::string& why) {
    err = why;
    http_status = code;
    fs::remove_tree(dir_ + "/new");
    ::unlink((dir_ + "/release.tar.gz").c_str());
    return false;
  };
  if (auto why = unsupported(); !why.empty()) {
    err = "updates are not available: " + why;
    http_status = 501;
    return false;
  }
  if (test_runner().empty() && run_command({"systemctl", "is-active", "--quiet", kUnit}, 5000).ok()) {
    err = "an update is already being installed";
    http_status = 409;
    return false;
  }
  if (archive.size() < 2 || archive.compare(0, 2, "\x1f\x8b") != 0)
    return refuse(400, "not a release archive (expected orion-vision-<version>-linux-arm64.tar.gz)");
  fs::remove_tree(dir_ + "/new");
  if (!fs::mkdirs(dir_ + "/new")) return refuse(507, "cannot create " + dir_);
  if (fs::disk_space(dir_).free_bytes < kNeedFreeBytes)
    return refuse(507, "not enough free disk space (300 MB needed): delete some recordings");
  std::string e;
  if (!fs::atomic_write(dir_ + "/release.tar.gz", archive, &e)) return refuse(507, "cannot store the upload: " + e);
  // tar refuses absolute paths and "..", and as root would otherwise restore the owner in the archive.
  auto r = run_command({"tar", "-xzf", dir_ + "/release.tar.gz", "-C", dir_ + "/new", "--no-same-owner"}, 60'000);
  if (!r.ok()) return refuse(400, "cannot unpack the archive: " + (r.error.empty() ? trim(r.output.substr(0, 200)) : r.error));
  std::string rel;
  for (const auto& n : fs::list_dir(dir_ + "/new"))
    if (fs::exists(dir_ + "/new/" + n + "/install.sh")) rel = dir_ + "/new/" + n;
  auto version = rel.empty() ? std::nullopt : fs::read_file(rel + "/VERSION", 256);
  if (rel.empty() || !version || !fs::exists(rel + "/bin/oriond"))
    return refuse(400, "not an Orion Vision release (install.sh, VERSION or bin/oriond is missing)");
  const std::string to = trim(*version);
  if (!std::regex_match(to, std::regex("[A-Za-z0-9._+-]{1,64}"))) return refuse(400, "the release has a malformed VERSION");
  if (elf_machine(rel + "/bin/oriond") != elf_machine("/proc/self/exe"))
    return refuse(400, "this release is for another processor type; get the linux-arm64 one");
  r = run_command({rel + "/bin/oriond", "--version"}, 10'000);
  if (!r.ok()) return refuse(400, "the new version does not run on this system: " + (r.error.empty() ? trim(r.output.substr(0, 200)) : r.error));
  ::unlink((dir_ + "/release.tar.gz").c_str());

  const json state = {{"state", "installing"}, {"from", ORION_VERSION}, {"to", to}, {"message", ""}, {"finishedAt", nullptr}};
  if (!fs::atomic_write(dir_ + "/state.json", state.dump(), &e)) return refuse(507, "cannot write the update state: " + e);
  ::sync();   // the new files must be complete before the old ones go
  const std::string state_file = dir_ + "/state.json";
  if (const std::string t = test_runner(); !t.empty()) {
    r = run_command({t, rel, state_file}, 30'000);
  } else {
    // A copy: the installation replaces the script while bash reads it.
    const std::string script = dir_ + "/orion-update";
    auto body = fs::read_file("/opt/orion/share/orion-update", 1u << 20);
    if (!body || !fs::atomic_write(script, *body, &e)) return refuse(500, "cannot copy the update script: " + e);
    r = run_command({"systemd-run", "--collect", std::string("--unit=") + kUnit, "--description=Orion Vision update",
                     "/bin/bash", script, "install", rel, state_file}, 15'000);
  }
  if (!r.ok()) {
    ::unlink(state_file.c_str());
    return refuse(500, "cannot start the update: " + (r.error.empty() ? trim(r.output.substr(0, 200)) : r.error));
  }
  log::warn("update from {} to {} started", ORION_VERSION, to);
  return true;
}

json Updater::status() {
  const std::string why = unsupported();
  json out = {{"supported", why.empty()}, {"reason", why.empty() ? json(nullptr) : json(why)}, {"version", ORION_VERSION},
              {"state", "idle"}, {"from", nullptr}, {"to", nullptr}, {"message", ""}, {"finishedAt", nullptr}};
  auto text = fs::read_file(dir_ + "/state.json", 1u << 16);
  json st = text ? json::parse(*text, nullptr, false) : json();
  if (!st.is_object() || !st.contains("state") || !st["state"].is_string()) return out;
  for (const char* k : {"state", "from", "to", "message", "finishedAt"})
    if (st.contains(k)) out[k] = st[k];
  if (out["state"] == "installing" && test_runner().empty() &&
      !run_command({"systemctl", "is-active", "--quiet", kUnit}, 5000).ok()) {
    out["state"] = "failed";
    out["message"] = "the update was interrupted (power lost?). Install it again";
  }
  return out;
}

void Updater::dismiss() {
  std::lock_guard lk(mu_);
  if (status()["state"] != "installing") ::unlink((dir_ + "/state.json").c_str());
}

std::string Updater::warning() {
  auto text = fs::read_file(dir_ + "/state.json", 1u << 16);
  json st = text ? json::parse(*text, nullptr, false) : json();
  if (!st.is_object()) return "";
  const std::string state = st.value("state", ""), to = st.contains("to") && st["to"].is_string() ? st["to"].get<std::string>() : "";
  const std::string msg = st.contains("message") && st["message"].is_string() ? st["message"].get<std::string>() : "";
  if (state == "rolled_back") return "The update to " + to + " did not work and was undone: " + msg;
  if (state == "failed") return "The update to " + to + " failed: " + msg;
  return "";
}

json Updater::address() {
  const std::string tool = address_tool();
  json out = {{"supported", false}, {"reason", nullptr}, {"mode", nullptr}, {"team", nullptr}, {"host", nullptr}};
  if (!fs::exists(tool)) {
    out["reason"] = "only the Orion Vision SD-card image can change the address here (no orion-set-ip)";
    return out;
  }
  if (::geteuid() != 0 && std::getenv("ORION_SET_IP") == nullptr) {
    out["reason"] = "oriond is not running as root";
    return out;
  }
  // "dhcp", "1234 11" or "custom"
  auto r = run_command({tool, "current"}, 5000);
  std::smatch m;
  const std::string text = trim(r.output);
  if (!r.ok()) {
    out["reason"] = "orion-set-ip is too old: install the current release";
    return out;
  }
  out["supported"] = true;
  if (std::regex_match(text, m, std::regex("(\\d{1,5}) (\\d{1,3})"))) {
    out["mode"] = "static";
    out["team"] = std::stoi(m[1]);
    out["host"] = std::stoi(m[2]);
  } else {
    out["mode"] = text == "dhcp" ? "dhcp" : "custom";
  }
  return out;
}

bool Updater::set_address(const std::string& mode, std::optional<int> team, int host, std::string& err, int& http_status) {
  std::lock_guard lk(mu_);
  json now = address();
  if (!now["supported"]) {
    err = now["reason"];
    http_status = 501;
    return false;
  }
  std::vector<std::string> cmd = {address_tool()};
  if (mode == "dhcp") {
    cmd.push_back("dhcp");
  } else if (mode == "static") {
    if (!team) {
      err = "set the team number first";
      http_status = 400;
      return false;
    }
    cmd.insert(cmd.end(), {std::to_string(*team), "--host", std::to_string(host)});
  } else {
    err = "mode must be dhcp or static";
    http_status = 400;
    return false;
  }
  auto dry = cmd;
  dry.push_back("--dry-run");
  auto r = run_command(dry, 5000);
  if (!r.ok()) {
    err = r.error.empty() ? trim(r.output.substr(0, 200)) : r.error;
    http_status = 400;
    return false;
  }
  log::warn("network address: {} requested via API", mode == "dhcp" ? "DHCP" : "static address, team " + std::to_string(*team) + ", host " + std::to_string(host));
  // The connection this request came over is about to go away: answer first.
  std::thread([cmd] {
    ::usleep(1'000'000);
    auto a = run_command(cmd, 30'000);
    if (!a.ok()) log::error("orion-set-ip failed: {}", a.error.empty() ? trim(a.output.substr(0, 300)) : a.error);
  }).detach();
  return true;
}

}  // namespace orion
