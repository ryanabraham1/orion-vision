#include "pipeline/preview.h"

#include <algorithm>
#include <string>

#include <opencv2/imgproc.hpp>

namespace hyperion {

bool encode_preview(const FrameRef& gray, const FrameResultData* result, const PreviewOptions& opt, JpegEncoder& enc,
                    std::vector<uint8_t>& scratch, std::vector<uint8_t>& out) {
  if (!gray) return false;
  const FrameMeta& m = gray->meta;
  const int scale = std::clamp(opt.scale, 1, 8);
  const int w = m.width / scale, h = m.height / scale;
  if (w < 8 || h < 8) return false;
  cv::Mat src(m.height, m.width, CV_8UC1, const_cast<uint8_t*>(gray->pixels()), size_t(m.stride));
  scratch.resize(size_t(w) * size_t(h));
  cv::Mat dst(h, w, CV_8UC1, scratch.data(), size_t(w));
  if (scale == 1) src.copyTo(dst);
  else cv::resize(src, dst, dst.size(), 0, 0, cv::INTER_AREA);
  if (opt.overlay && result && result->valid && result->width == m.width && result->height == m.height) {
    const double s = 1.0 / scale;
    for (const auto& t : result->tags) {
      for (int k = 0; k < 4; ++k) {
        const auto& a = t.corners[k];
        const auto& b = t.corners[(k + 1) % 4];
        cv::line(dst, cv::Point2d(a[0] * s, a[1] * s), cv::Point2d(b[0] * s, b[1] * s), cv::Scalar(255),
                 std::max(1, 3 / scale), cv::LINE_AA);
      }
      double cx = 0, cy = 0;
      for (const auto& c : t.corners) {
        cx += c[0] * s / 4;
        cy += c[1] * s / 4;
      }
      cv::putText(dst, std::to_string(t.id), cv::Point2d(cx - 8, cy + 6), cv::FONT_HERSHEY_SIMPLEX,
                  std::max(0.4, 1.2 / scale), cv::Scalar(255), 2);
      cv::putText(dst, std::to_string(t.id), cv::Point2d(cx - 8, cy + 6), cv::FONT_HERSHEY_SIMPLEX,
                  std::max(0.4, 1.2 / scale), cv::Scalar(0), 1);
    }
  }
  return enc.encode_gray(scratch.data(), w, h, w, std::clamp(opt.quality, 10, 100), out);
}

}  // namespace hyperion
