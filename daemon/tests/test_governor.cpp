// Preview bandwidth governor: ladder shape, convergence, fairness, floor, recovery, no oscillation;
// stream presets and network settings parsing.
#include "doctest.h"

#include <cmath>
#include <random>

#include "config/types.h"
#include "net/governor.h"
#include "net/traffic.h"

using namespace orion;
using namespace orion::net;

namespace {

constexpr int64_t kTick = 200'000;   // governor tick (µs)

// Closed-loop simulation: each stream's real bytes/frame = true_coeff * px * qf (± noise); the
// governor's coefficient is learned from those "measurements" exactly as on_frame() does.
struct Sim {
  std::vector<PlanStream> s;
  std::vector<double> true_coeff;
  std::vector<int> changes;
  std::mt19937 rng{7};
  double noise = 0.0;
  int64_t now = 10'000'000;

  void add(Level req, int w, int h, double tc, bool radio = true, int start = -1) {
    PlanStream p;
    p.requested = req;
    p.width = w;
    p.height = h;
    p.radio = radio;
    p.current = start < 0 ? 0 : start;
    s.push_back(p);
    true_coeff.push_back(tc);
    changes.push_back(0);
  }
  double actual_bps(size_t i) const {
    auto L = ladder(s[i].requested, s[i].width, s[i].height);
    PlanStream t = s[i];
    t.coeff = true_coeff[i];
    return predict_bps(t, L[size_t(s[i].current)]);
  }
  double total_radio_bps() const {
    double t = 0;
    for (size_t i = 0; i < s.size(); ++i)
      if (s[i].radio) t += actual_bps(i);
    return t;
  }
  PlanResult step(std::optional<double> budget, double other = 0) {
    std::normal_distribution<double> nd(0.0, noise);
    for (size_t i = 0; i < s.size(); ++i) {
      const double meas = true_coeff[i] * (1.0 + (noise > 0 ? nd(rng) : 0.0));
      s[i].coeff = 0.8 * s[i].coeff + 0.2 * meas;
    }
    PlanResult r = plan(s, budget, other, now);
    for (size_t i = 0; i < s.size(); ++i)
      if (r.level[i] != s[i].current) {
        s[i].current = r.level[i];
        s[i].last_change_us = now;
        ++changes[i];
      }
    now += kTick;
    return r;
  }
  PlanResult run(std::optional<double> budget, int ticks, double other = 0) {
    PlanResult r;
    for (int k = 0; k < ticks; ++k) r = step(budget, other);
    return r;
  }
  Level level(size_t i) const { return ladder(s[i].requested, s[i].width, s[i].height)[size_t(s[i].current)]; }
};

const Level kHigh{30, 2, 70};
constexpr double kCoeff = 0.12;   // bytes per pixel at q70 (noisy-ish gray frames)

}  // namespace

TEST_CASE("governor: ladder degrades fps, then scale, then quality, to a ~160x120 @ 2 fps floor") {
  auto L = ladder(kHigh, 1600, 1200);
  REQUIRE(L.size() > 5);
  CHECK(L.front() == kHigh);
  // Monotone non-increasing in every dimension; phases in order.
  int phase = 0;   // 0 fps, 1 scale, 2 quality, 3 final fps
  for (size_t i = 1; i < L.size(); ++i) {
    const auto &a = L[i - 1], &b = L[i];
    CHECK(b.fps <= a.fps);
    CHECK(b.scale >= a.scale);
    CHECK(b.quality <= a.quality);
    const int ph = b.scale != a.scale ? 1 : b.quality != a.quality ? 2 : (phase >= 2 ? 3 : 0);
    CHECK(ph >= phase);
    phase = ph;
  }
  const Level f = L.back();
  CHECK(f.fps == 2);
  CHECK(f.quality == 30);
  CHECK(1600 / f.scale >= 160);
  CHECK(1200 / f.scale >= 120);
  CHECK(1600 / (f.scale + 1) < 200);   // as small as allowed (scale capped at 8 -> 200x150)
  // 720p: 120 rows is the limit.
  auto L2 = ladder(kHigh, 1280, 720);
  CHECK(720 / L2.back().scale >= 120);
  CHECK(L2.back().scale == 6);
  // Already below a step: no duplicate levels.
  auto L3 = ladder({5, 4, 30}, 640, 480);
  for (size_t i = 1; i < L3.size(); ++i) CHECK_FALSE(L3[i] == L3[i - 1]);
}

TEST_CASE("governor: unlimited budget leaves every stream at its requested level") {
  Sim sim;
  sim.add(kHigh, 1600, 1200, kCoeff);
  sim.add({30, 1, 85}, 1600, 1200, kCoeff);
  auto r = sim.run(std::nullopt, 20);
  CHECK(sim.s[0].current == 0);
  CHECK(sim.s[1].current == 0);
  CHECK_FALSE(r.limited);
}

TEST_CASE("governor: converges under the budget from the requested level and from the floor") {
  const double budget = 4e6;
  for (bool from_floor : {false, true}) {
    CAPTURE(from_floor);
    Sim sim;
    auto L = ladder(kHigh, 1600, 1200);
    sim.add(kHigh, 1600, 1200, kCoeff, true, from_floor ? int(L.size()) - 1 : 0);
    CHECK(sim.actual_bps(0) > (from_floor ? 0 : budget));
    sim.run(budget, 40);   // 8 s
    CHECK(sim.total_radio_bps() <= budget);
    CHECK(sim.total_radio_bps() >= 0.3 * budget);   // uses a fair part of it, not the floor
    CHECK(sim.s[0].current > 0);
    CHECK(sim.s[0].current < int(L.size()) - 1);
  }
}

TEST_CASE("governor: shares fairly between identical streams; small streams keep what they need") {
  const double budget = 4e6;
  Sim sim;
  sim.add(kHigh, 1600, 1200, kCoeff);
  sim.add(kHigh, 1600, 1200, kCoeff);
  sim.run(budget, 50);
  CHECK(sim.s[0].current == sim.s[1].current);
  CHECK(sim.total_radio_bps() <= budget);

  // A small stream (low preset of a 640x480 camera) needs far less than half: it stays at its
  // request and the big one gets the rest.
  Sim sim2;
  sim2.add({10, 4, 50}, 640, 480, kCoeff);
  sim2.add(kHigh, 1600, 1200, kCoeff);
  sim2.run(budget, 50);
  CHECK(sim2.s[0].current == 0);
  CHECK(sim2.actual_bps(1) > budget / 2);
  CHECK(sim2.total_radio_bps() <= budget);

  // Loopback streams are not budgeted and not degraded.
  Sim sim3;
  sim3.add(kHigh, 1600, 1200, kCoeff, false);
  sim3.add(kHigh, 1600, 1200, kCoeff, true);
  sim3.run(budget, 50);
  CHECK(sim3.s[0].current == 0);
  CHECK(sim3.actual_bps(1) <= budget);
}

TEST_CASE("governor: 8 streams fit; the floor is reported when even it does not fit") {
  Sim sim;
  for (int i = 0; i < 8; ++i) sim.add(kHigh, 1600, 1200, kCoeff);
  auto r = sim.run(4e6, 60);
  CHECK(sim.total_radio_bps() <= 4e6);
  CHECK(r.limited);
  CHECK_FALSE(r.at_floor);
  CHECK_FALSE(r.over_at_floor);
  for (size_t i = 1; i < 8; ++i) CHECK(sim.s[i].current == sim.s[0].current);

  Sim tiny;
  tiny.add(kHigh, 1600, 1200, kCoeff);
  auto r2 = tiny.run(20e3, 60);   // 20 kbit/s: below the floor (~200x150 @ 2 fps)
  CHECK(tiny.s[0].current == int(ladder(kHigh, 1600, 1200).size()) - 1);
  CHECK(r2.at_floor);
  CHECK(r2.over_at_floor);
}

TEST_CASE("governor: other radio traffic (SSE / API) is taken out of the budget") {
  Sim a, b;
  a.add(kHigh, 1600, 1200, kCoeff);
  b.add(kHigh, 1600, 1200, kCoeff);
  a.run(4e6, 50, 0);
  b.run(4e6, 50, 2e6);
  CHECK(b.s[0].current > a.s[0].current);
  CHECK(b.total_radio_bps() + 2e6 <= 4e6);
}

TEST_CASE("governor: recovers when the budget is raised or removed, after the settle time") {
  Sim sim;
  sim.add(kHigh, 1600, 1200, kCoeff);
  sim.run(1e6, 50);
  const int low = sim.s[0].current;
  REQUIRE(low > 0);
  // Long since the last change: a raised budget is used at once.
  sim.step(1000e6);
  CHECK(sim.s[0].current == 0);
  // Right after a step down, up-steps wait for the settle time (1.5 s = 7.5 ticks).
  sim.step(1e6);
  REQUIRE(sim.s[0].current > 0);
  const int held = sim.s[0].current;
  for (int k = 0; k < 6; ++k) {
    sim.step(1000e6);
    CHECK(sim.s[0].current == held);
  }
  sim.run(1000e6, 3);
  CHECK(sim.s[0].current == 0);
  // And down again immediately (no settle when over).
  sim.step(1e6);
  CHECK(sim.s[0].current > 0);
  // Removing the budget entirely restores the request at once.
  sim.step(std::nullopt);
  CHECK(sim.s[0].current == 0);
}

TEST_CASE("governor: no oscillation with noisy frame sizes") {
  for (double budget : {1e6, 2.5e6, 4e6, 6e6}) {
    CAPTURE(budget);
    Sim sim;
    sim.noise = 0.15;
    sim.add(kHigh, 1600, 1200, kCoeff);
    sim.add(kHigh, 1280, 720, kCoeff * 1.3);
    sim.run(budget, 50);   // converge (10 s)
    const auto c0 = sim.changes;
    double worst = 0;
    for (int k = 0; k < 300; ++k) {   // 60 s
      sim.step(budget);
      worst = std::max(worst, sim.total_radio_bps());
    }
    // At most a couple of adjustments per stream in a minute, and never far over the budget.
    CHECK(sim.changes[0] - c0[0] <= 2);
    CHECK(sim.changes[1] - c0[1] <= 2);
    CHECK(worst <= budget * 1.1);
  }
}

TEST_CASE("governor: runtime admission refuses a stream whose floor cannot fit") {
  std::optional<double> budget = 4e6;
  PreviewGovernor g([&] { return budget; });
  std::string why;
  auto a = g.open("cam0", "10.0.0.5", true, kHigh, 1600, 1200, &why);
  REQUIRE(a);
  // Starts at the floor while a budget is in force; tick() raises it.
  CHECK(a->fps.load() == 2);
  g.on_frame(*a, 3000, a->scale.load(), a->quality.load(), 1'000'000);
  g.tick(1'000'000);
  g.tick(3'000'000);
  CHECK(a->fps.load() > 2);
  auto lo = g.open("cam0", "127.0.0.1", false, kHigh, 1600, 1200);
  REQUIRE(lo);
  CHECK(lo->fps.load() == 30);   // loopback: requested level
  budget = 1e3;                  // 1 kbit/s: nothing fits
  auto c = g.open("cam1", "10.0.0.6", true, kHigh, 1600, 1200, &why);
  CHECK_FALSE(c);
  CHECK(why.find("bandwidth budget") != std::string::npos);
  CHECK(g.info().refused_recently == 1);
  budget = std::nullopt;
  auto d = g.open("cam1", "10.0.0.6", true, kHigh, 1600, 1200);
  REQUIRE(d);
  CHECK(d->fps.load() == 30);
  auto info = g.info();
  CHECK(info.streams.size() == 3);
  g.close(a);
  g.close(lo);
  g.close(d);
  CHECK(g.info().streams.empty());
}

TEST_CASE("traffic: window rate and totals per category") {
  Traffic t;
  const int64_t t0 = 100'000'000;
  for (int k = 0; k < 20; ++k) t.add(Cat::Preview, 12'500, t0 + k * 100'000);   // 1 Mbit/s
  t.add(Cat::Api, 1000, t0);
  auto s = t.snapshot(t0 + 1'999'999);
  CHECK(s.bps[size_t(Cat::Preview)] == doctest::Approx(1e6).epsilon(0.06));
  CHECK(s.total[size_t(Cat::Preview)] == 250'000);
  CHECK(s.total[size_t(Cat::Api)] == 1000);
  // Old buckets fall out of the window.
  auto s2 = t.snapshot(t0 + 10'000'000);
  CHECK(s2.bps[size_t(Cat::Preview)] == 0);
  CHECK(s2.total[size_t(Cat::Preview)] == 250'000);
  CHECK(is_loopback("127.0.0.1"));
  CHECK(is_loopback("::1"));
  CHECK(is_loopback("::ffff:127.0.0.1"));
  CHECK_FALSE(is_loopback("10.12.34.5"));
  CHECK(cat_for("10.0.0.2", Cat::Sse) == Cat::Sse);
  CHECK(cat_for("127.0.0.1", Cat::Sse) == Cat::Loopback);
  CHECK(mbit_str(4e6) == "4");
  CHECK(mbit_str(0.5e6) == "0.5");
  CHECK(mbit_str(100e6) == "100");
  CHECK(mbit_str(12.25e6) == "12.25");
}

TEST_CASE("config: stream presets and network settings") {
  double f;
  int sc, q;
  REQUIRE(stream_preset_values("high", f, sc, q));
  CHECK((f == 30 && sc == 2 && q == 70));
  CHECK_FALSE(stream_preset_values("custom", f, sc, q));
  CHECK(stream_preset_of(10, 4, 50) == "low");
  CHECK(stream_preset_of(30, 1, 85) == "full");
  CHECK(stream_preset_of(30, 2, 71) == "custom");
  CHECK(CameraConfig{}.stream.preset == "high");

  json j = to_json(CameraConfig{});
  j["stream"] = {{"preset", "low"}};
  auto c = camera_config_from_json(j);
  CHECK((c.stream.max_fps == 10 && c.stream.scale == 4 && c.stream.quality == 50));
  j["stream"] = {{"maxFps", 12}, {"scale", 3}, {"quality", 40}};
  CHECK(camera_config_from_json(j).stream.preset == "custom");
  j["stream"] = {{"preset", "ultra"}};
  CHECK_THROWS_AS(camera_config_from_json(j), ConfigError);
  // Configs saved before presets existed: the preset follows the values.
  j = to_json(CameraConfig{});
  j["stream"].erase("preset");
  CHECK(camera_config_from_json(j).stream.preset == "high");

  Settings d;
  CHECK(d.network.field_mode == "auto");
  CHECK(d.network.competition_budget_mbps == 4.0);
  CHECK_FALSE(d.network.home_budget_mbps.has_value());
  CHECK(d.network.sse_frame_hz == 10);
  json s = to_json(Settings{});
  CHECK(s["network"]["homeBudgetMbps"].is_null());
  auto rt = settings_from_json(s);
  CHECK(to_json(rt) == s);
  s["network"]["fieldMode"] = "maybe";
  CHECK_THROWS_AS(settings_from_json(s), ConfigError);
  s = to_json(Settings{});
  s["network"]["competitionBudgetMbps"] = 0.1;
  CHECK_THROWS_AS(settings_from_json(s), ConfigError);
  s = to_json(Settings{});
  s["network"]["homeBudgetMbps"] = 20;
  CHECK(*settings_from_json(s).network.home_budget_mbps == 20);
  // Settings saved before the network section existed get the defaults.
  s = to_json(Settings{});
  s.erase("network");
  CHECK(to_json(settings_from_json(s)).at("network") == to_json(Settings{}).at("network"));
}
