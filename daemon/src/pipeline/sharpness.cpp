#include "pipeline/sharpness.h"

#include <algorithm>
#include <vector>

namespace orion {

double image_sharpness(const uint8_t* gray, int width, int height, int stride) {
  const int x0 = std::max(2, width / 4), x1 = std::min(width - 2, width - width / 4);
  const int y0 = std::max(2, height / 4), y1 = std::min(height - 2, height - height / 4);
  if (x1 - x0 < 8 || y1 - y0 < 8) return 0;
  // blurred[k] holds the 3x3 box sums (0..2295) of the rows y-1, y, y+1.
  const int w = x1 - x0 + 2;
  std::vector<int> rows[3];
  for (auto& r : rows) r.resize(size_t(w));
  auto blur = [&](int y, std::vector<int>& out) {
    const uint8_t* a = gray + ptrdiff_t(y - 1) * stride + x0 - 1;
    const uint8_t* b = a + stride;
    const uint8_t* c = b + stride;
    for (int i = 0; i < w; ++i)
      out[size_t(i)] = a[i - 1] + a[i] + a[i + 1] + b[i - 1] + b[i] + b[i + 1] + c[i - 1] + c[i] + c[i + 1];
  };
  blur(y0 - 1 < 1 ? 1 : y0 - 1, rows[0]);
  blur(y0, rows[1]);
  double energy = 0, sum = 0;
  int64_t n = 0;
  for (int y = y0; y < y1 - 1; ++y) {
    std::vector<int>&up = rows[size_t(y - y0) % 3], &mid = rows[size_t(y - y0 + 1) % 3], &down = rows[size_t(y - y0 + 2) % 3];
    blur(y + 1, down);
    int64_t e = 0, s = 0;
    for (int i = 1; i < w - 1; ++i) {
      const int64_t l = 4 * mid[size_t(i)] - mid[size_t(i - 1)] - mid[size_t(i + 1)] - up[size_t(i)] - down[size_t(i)];
      e += l * l;
      s += mid[size_t(i)];
    }
    energy += double(e);
    sum += double(s);
    n += w - 2;
  }
  const double mean = sum / double(n);
  if (mean < 9) return 0;   // darker than 1/255: nothing to see
  return 1000.0 * energy / double(n) / (mean * mean);
}

}  // namespace orion
