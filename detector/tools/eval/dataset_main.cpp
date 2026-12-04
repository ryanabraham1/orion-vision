// hyperion-dataset: write the deterministic synthetic accuracy dataset to disk (PGM + GT text).
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <sys/stat.h>
#include <thread>
#include <vector>

#include "dataset.h"

using namespace hyperion::synth;

// Bump when the renderer's output changes, so an existing dataset directory is regenerated.
// 2: portable draws (prng.h), detmath, no FP contraction — same pixels on every platform.
constexpr int kSynthVersion = 2;

int main(int argc, char** argv) {
  std::string out = "build/dataset";
  int frames = 2000, jobs = static_cast<int>(std::thread::hardware_concurrency());
  uint64_t seed = 1;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() { return i + 1 < argc ? std::string(argv[++i]) : std::string(); };
    if (a == "--out") out = next();
    else if (a == "--frames") frames = std::atoi(next().c_str());
    else if (a == "--seed") seed = std::strtoull(next().c_str(), nullptr, 10);
    else if (a == "--jobs") jobs = std::atoi(next().c_str());
    else {
      std::fprintf(stderr, "usage: %s [--out DIR] [--frames N] [--seed S] [--jobs J]\n", argv[0]);
      return 2;
    }
  }
  ::mkdir(out.c_str(), 0755);
  const std::string stamp = out + "/DATASET";
  if (FILE* f = std::fopen(stamp.c_str(), "r")) {
    unsigned long long s = 0; int n = 0, v = 0;
    if (std::fscanf(f, "seed=%llu frames=%d synth=%d", &s, &n, &v) == 3 && s == seed && n == frames &&
        v == kSynthVersion) {
      std::fclose(f);
      std::printf("dataset %s up to date (seed=%llu frames=%d)\n", out.c_str(), s, n);
      return 0;
    }
    std::fclose(f);
  }
  std::atomic<int> next{0};
  std::vector<std::thread> th;
  for (int j = 0; j < std::max(1, jobs); ++j)
    th.emplace_back([&]() {
      Frame fr;
      for (int i; (i = next++) < frames;) {
        generate_dataset_frame(seed, i, fr);
        char p[1024];
        std::snprintf(p, sizeof p, "%s/%05d.pgm", out.c_str(), i);
        write_pgm(p, fr.img);
        std::snprintf(p, sizeof p, "%s/%05d.txt", out.c_str(), i);
        write_gt(p, fr);
      }
    });
  for (auto& t : th) t.join();
  if (FILE* f = std::fopen(stamp.c_str(), "w")) {
    std::fprintf(f, "seed=%llu frames=%d synth=%d\n", static_cast<unsigned long long>(seed), frames, kSynthVersion);
    std::fclose(f);
  }
  std::printf("wrote %d frames to %s\n", frames, out.c_str());
  return 0;
}
