#include "doctest.h"

#include <thread>

#include "core/latest.h"
#include "core/stats.h"
#include "core/zip.h"
#include "nt/orion_nt.h"
#include "pose/field_layout.h"

using namespace orion;

TEST_CASE("latest slot: never queues, counts drops") {
  LatestSlot<int> s;
  s.put(1);
  s.put(2);
  s.put(3);
  int v;
  REQUIRE(s.try_take(v));
  CHECK(v == 3);
  CHECK(s.drops() == 2);
  CHECK_FALSE(s.try_take(v));
  std::thread t([&] { s.put(7); });
  CHECK(s.take(v, std::chrono::milliseconds(1000)));
  t.join();
  CHECK(v == 7);
  s.close();
  CHECK_FALSE(s.take(v, std::chrono::milliseconds(10)));
}

TEST_CASE("rolling stats: median / p99") {
  RollingStat r;
  for (int i = 1; i <= 100; ++i) r.add(i);
  CHECK(r.median() == doctest::Approx(50.5).epsilon(0.02));
  CHECK(r.p99() >= 99);
}

TEST_CASE("heading buffer: interpolation and bounded extrapolation") {
  HeadingBuffer h;
  h.add(1'000'000, 0.0, 1.0);
  h.add(1'020'000, 0.02, 1.0);
  auto a = h.at(1'010'000);
  REQUIRE(a);
  CHECK(*a == doctest::Approx(0.01));
  auto b = h.at(1'040'000);   // 20 ms past newest: extrapolated with the rate
  REQUIRE(b);
  CHECK(*b == doctest::Approx(0.04).epsilon(0.05));
  CHECK_FALSE(h.at(1'200'000));   // too far past the newest sample
  CHECK_FALSE(h.at(500'000));     // before the buffer
  // wrap-around near ±pi
  HeadingBuffer w;
  w.add(0, 3.13, 0);
  w.add(10'000, -3.13, 0);
  auto c = w.at(5'000);
  REQUIRE(c);
  CHECK(std::fabs(std::fabs(*c) - M_PI) < 0.02);
}

TEST_CASE("field layouts: builtin 2025 + 2026 are embedded, 2026 welded is the default") {
  FieldLayoutStore st("/nonexistent-orion-layouts");
  st.load();
  auto names = st.names();
  CHECK(std::find(names.begin(), names.end(), "2025-reefscape-welded") != names.end());
  auto l = st.get(FieldLayoutStore::kDefault);
  REQUIRE(l);
  CHECK(l->tags.size() == 32);
  CHECK(l->length_m > 16);
  CHECK(l->builtin);
  // re-serialisation round trip
  FieldLayout r = parse_field_layout(field_layout_to_wpilib_json(*l), "x");
  CHECK(r.tags.size() == l->tags.size());
  CHECK(r.find(26)->pose.t.x == doctest::Approx(l->find(26)->pose.t.x));
  CHECK_THROWS_AS(parse_field_layout(json{{"tags", 5}}, "bad"), ConfigError);
}

TEST_CASE("zip: write and read back; size limit enforced") {
  std::string out, err;
  REQUIRE(zip::write({{"a.json", "{\"x\":1}", ""}, {"dir/b.txt", std::string(10000, 'z'), ""}}, out, 6, &err));
  std::map<std::string, std::string> files;
  REQUIRE(zip::read(out, files, 1 << 20, &err));
  CHECK(files["dir/b.txt"].size() == 10000);
  CHECK_FALSE(zip::read(out, files, 100, &err));   // zip bomb guard
  CHECK_FALSE(zip::read("not a zip", files, 1 << 20, &err));
}

TEST_CASE("match label from the robot's /FMSInfo") {
  CHECK(fms_match_label("CASJ", 2, 42, 2027) == "2027casj_qm42");
  CHECK(fms_match_label("casj", 3, 7, 0) == "casj_e7");
  CHECK(fms_match_label("CA SJ!", 1, 3, 2026) == "2026casj_p3");
  CHECK(fms_match_label("", 2, 42, 2027).empty());     // no event: not on a field
  CHECK(fms_match_label("CASJ", 0, 42, 2027).empty()); // match type none
  CHECK(fms_match_label("CASJ", 2, 0, 2027).empty());  // no match number
}
