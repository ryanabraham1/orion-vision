#include "net/governor.h"

#include <algorithm>
#include <cmath>
#include <unistd.h>

#include "core/log.h"
#include "core/threads.h"
#include "core/time.h"
#include "net/traffic.h"

namespace orion::net {

namespace {
constexpr double kHeadroom = 0.92;   // plan to 92 % of the budget (headers, burstiness)
constexpr double kUpFraction = 0.85; // move up only if the new level fits in 85 % of the share
constexpr int kMinW = 160, kMinH = 120;
}  // namespace

double quality_factor(int q) {
  // Rough size of a gray JPEG relative to quality 70 (measured on noisy synthetic frames).
  static const int qs[] = {10, 20, 30, 40, 50, 60, 70, 80, 85, 90, 95, 100};
  static const double fs[] = {0.25, 0.38, 0.47, 0.56, 0.65, 0.78, 1.0, 1.3, 1.55, 1.95, 2.7, 4.5};
  q = std::clamp(q, 10, 100);
  for (int i = 1; i < 12; ++i)
    if (q <= qs[i]) {
      const double t = double(q - qs[i - 1]) / double(qs[i] - qs[i - 1]);
      return fs[i - 1] + t * (fs[i] - fs[i - 1]);
    }
  return fs[11];
}

std::vector<Level> ladder(const Level& req, int w, int h) {
  std::vector<Level> out{req};
  Level cur = req;
  for (double f : {20.0, 15.0, 10.0, 7.5, 5.0})
    if (f < cur.fps - 1e-9) {
      cur.fps = f;
      out.push_back(cur);
    }
  int max_scale = cur.scale;
  for (int s = cur.scale + 1; s <= 8; ++s)
    if (w / s >= kMinW && h / s >= kMinH) max_scale = s;
  for (int s = cur.scale + 1; s <= max_scale; ++s) {
    cur.scale = s;
    out.push_back(cur);
  }
  for (int q : {55, 40, 30})
    if (q < cur.quality) {
      cur.quality = q;
      out.push_back(cur);
    }
  for (double f : {3.0, 2.0})
    if (f < cur.fps - 1e-9) {
      cur.fps = f;
      out.push_back(cur);
    }
  return out;
}

double predict_bps(const PlanStream& s, const Level& l) {
  const double px = double(std::max(1, s.width / l.scale)) * double(std::max(1, s.height / l.scale));
  return s.coeff * px * quality_factor(l.quality) * l.fps * 8.0;
}

PlanResult plan(const std::vector<PlanStream>& streams, std::optional<double> budget_bps, double other_bps,
                int64_t now_us, int64_t settle_us) {
  PlanResult r;
  r.level.assign(streams.size(), 0);
  if (!budget_bps) return r;
  std::vector<std::vector<Level>> lad(streams.size());
  std::vector<size_t> radio;
  for (size_t i = 0; i < streams.size(); ++i) {
    lad[i] = ladder(streams[i].requested, streams[i].width, streams[i].height);
    if (streams[i].radio) radio.push_back(i);
  }
  double remaining = std::max(0.0, *budget_bps * kHeadroom - other_bps);
  // Water-filling: streams that need less than an equal share get what they need.
  std::vector<double> share(streams.size(), 0.0);
  std::vector<size_t> active = radio;
  bool changed = true;
  while (changed && !active.empty()) {
    changed = false;
    const double eq = remaining / double(active.size());
    for (size_t k = 0; k < active.size(); ++k) {
      const size_t i = active[k];
      const double need = predict_bps(streams[i], lad[i][0]);
      if (need <= eq) {
        share[i] = need / kUpFraction > eq ? eq : need / kUpFraction;   // room to come back up
        remaining -= need;
        active.erase(active.begin() + long(k));
        changed = true;
        break;
      }
    }
  }
  for (size_t i : active) share[i] = remaining / double(active.size());
  for (size_t i : radio) {
    const auto& s = streams[i];
    const auto& L = lad[i];
    const int cur = std::clamp(s.current, 0, int(L.size()) - 1);
    int fit = int(L.size()) - 1;   // best level that fits the share
    for (int k = 0; k < int(L.size()); ++k)
      if (predict_bps(s, L[size_t(k)]) <= share[i]) {
        fit = k;
        break;
      }
    int chosen = cur;
    if (predict_bps(s, L[size_t(cur)]) > share[i]) {
      chosen = fit > cur ? fit : std::min(cur + 1, int(L.size()) - 1);   // over: step down now
    } else if (fit < cur && now_us - s.last_change_us >= settle_us) {
      // Headroom: move up to the best level that fits comfortably.
      for (int k = 0; k < cur; ++k)
        if (predict_bps(s, L[size_t(k)]) <= kUpFraction * share[i]) {
          chosen = k;
          break;
        }
    }
    r.level[i] = chosen;
    if (chosen > 0) r.limited = true;
    if (chosen == int(L.size()) - 1) {
      r.at_floor = true;
      if (predict_bps(s, L[size_t(chosen)]) > share[i]) r.over_at_floor = true;
    }
  }
  return r;
}

// ---- runtime ------------------------------------------------------------------------------------

PreviewGovernor::PreviewGovernor(BudgetFn budget) : budget_(std::move(budget)) {}
PreviewGovernor::~PreviewGovernor() { stop(); }

void PreviewGovernor::start() {
  stop_ = false;
  th_ = std::thread([this] {
    set_thread_name("bw-governor");
    while (!stop_) {
      tick(mono_us());
      for (int i = 0; i < 4 && !stop_; ++i) usleep(50'000);
    }
  });
}

void PreviewGovernor::stop() {
  stop_ = true;
  if (th_.joinable()) th_.join();
}

std::shared_ptr<PreviewGovernor::Stream> PreviewGovernor::open(const std::string& camera, const std::string& client,
                                                               bool radio, const Level& req, int w, int h,
                                                               std::string* why) {
  auto s = std::make_shared<Stream>();
  s->camera = camera;
  s->client = client;
  s->radio = radio;
  s->requested = req;
  s->width = w;
  s->height = h;
  std::lock_guard lk(mu_);
  const auto budget = budget_ ? budget_() : std::nullopt;
  if (radio && budget) {
    // Admission: the floors of every radio stream, this one included, must fit.
    double floors = 0;
    auto floor_of = [](const PlanStream& p) {
      auto L = ladder(p.requested, p.width, p.height);
      return predict_bps(p, L.back());
    };
    for (const auto& o : streams_) {
      if (!o->radio) continue;
      PlanStream p;
      p.requested = o->requested;
      p.width = o->width;
      p.height = o->height;
      {
        std::lock_guard l2(o->mu);
        p.coeff = o->coeff;
      }
      floors += floor_of(p);
    }
    PlanStream me;
    me.requested = req;
    me.width = w;
    me.height = h;
    floors += floor_of(me);
    const double avail = std::max(0.0, *budget * kHeadroom - Traffic::instance().other_radio_bps(mono_us()));
    if (floors > avail) {
      const int64_t now = mono_us();
      refused_.push_back(now);
      while (!refused_.empty() && now - refused_.front() > 10'000'000) refused_.erase(refused_.begin());
      if (why)
        *why = "bandwidth budget " + mbit_str(*budget) +
               " Mbit/s is used up: the open previews are already at the floor (160x120 @ 2 fps); close a "
               "preview or raise the budget";
      return nullptr;
    }
  }
  s->id = next_id_++;
  // Start at the floor when a budget is in force; the governor raises it within a second.
  auto L = ladder(req, w, h);
  const Level start = (radio && budget) ? L.back() : L.front();
  s->level = (radio && budget) ? int(L.size()) - 1 : 0;
  s->fps = start.fps;
  s->scale = start.scale;
  s->quality = start.quality;
  s->last_change_us = 0;
  streams_.push_back(s);
  return s;
}

void PreviewGovernor::close(const std::shared_ptr<Stream>& s) {
  std::lock_guard lk(mu_);
  streams_.erase(std::remove(streams_.begin(), streams_.end(), s), streams_.end());
}

void PreviewGovernor::on_frame(Stream& s, size_t bytes, int scale, int quality, int64_t now_us) {
  std::lock_guard lk(s.mu);
  const double px = double(std::max(1, s.width / scale)) * double(std::max(1, s.height / scale));
  const double c = double(bytes) / (px * quality_factor(quality));
  s.coeff = s.recent.empty() ? c : 0.8 * s.coeff + 0.2 * c;
  s.recent.emplace_back(now_us, bytes);
  while (!s.recent.empty() && now_us - s.recent.front().first > 2'000'000) s.recent.erase(s.recent.begin());
}

void PreviewGovernor::tick(int64_t now_us) {
  std::lock_guard lk(mu_);
  const auto budget = budget_ ? budget_() : std::nullopt;
  std::vector<PlanStream> ps(streams_.size());
  for (size_t i = 0; i < streams_.size(); ++i) {
    auto& s = *streams_[i];
    std::lock_guard l2(s.mu);
    ps[i].requested = s.requested;
    ps[i].width = s.width;
    ps[i].height = s.height;
    ps[i].radio = s.radio;
    ps[i].current = s.level;
    ps[i].coeff = s.coeff;
    ps[i].last_change_us = s.last_change_us;
  }
  PlanResult r = plan(ps, budget, budget ? Traffic::instance().other_radio_bps(mono_us()) : 0.0, now_us);
  for (size_t i = 0; i < streams_.size(); ++i) {
    auto& s = *streams_[i];
    auto L = ladder(s.requested, s.width, s.height);
    const int lv = std::clamp(r.level[i], 0, int(L.size()) - 1);
    std::lock_guard l2(s.mu);
    if (lv != s.level) {
      s.level = lv;
      s.last_change_us = now_us;
    }
    s.fps = L[size_t(lv)].fps;
    s.scale = L[size_t(lv)].scale;
    s.quality = L[size_t(lv)].quality;
  }
  if (r.limited != limited_) log::info("bandwidth governor: previews {}", r.limited ? "limited" : "no longer limited");
  limited_ = r.limited;
  at_floor_ = r.at_floor;
  over_at_floor_ = r.over_at_floor;
}

PreviewGovernor::Info PreviewGovernor::info() const {
  Info in;
  const int64_t now = mono_us();
  std::lock_guard lk(mu_);
  in.limited = limited_;
  in.at_floor = at_floor_;
  in.over_at_floor = over_at_floor_;
  for (int64_t t : refused_)
    if (now - t <= 10'000'000) ++in.refused_recently;
  in.budget_bps = budget_ ? budget_() : std::nullopt;
  for (const auto& sp : streams_) {
    auto& s = *sp;
    StreamInfo si;
    si.camera = s.camera;
    si.client = s.client;
    si.radio = s.radio;
    si.requested = s.requested;
    si.effective = {s.fps.load(), s.scale.load(), s.quality.load()};
    std::lock_guard l2(s.mu);
    size_t bytes = 0;
    for (const auto& [t, b] : s.recent)
      if (now - t <= 2'000'000) bytes += b;
    si.bps = bytes * 8.0 / 2.0;
    in.streams.push_back(si);
  }
  return in;
}

}  // namespace orion::net
