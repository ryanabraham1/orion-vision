// Orion Vision robot library — field-frame map of detected objects across frames and cameras.
//
//   orion::OrionObjectTracker tracker;
//
//   // in Periodic(), for every camera:
//   for (const auto& frame : intake.ReadObjectFrames()) {
//     tracker.Update(frame, [&](un::second_t t) { return poseEstimator.SampleAt(t); });
//   }
//   tracker.Prune(now);
//   auto nearest = tracker.Nearest(poseEstimator.GetEstimatedPosition(), "fuel");
//
// How it works:
//  * Every detection with a valid position is moved to the field frame with the robot pose at
//    the frame's capture time.
//  * A detection is matched to the nearest track of the same class (same label) whose field XY
//    distance is within `gate + gateStdFactor · rangeStd`; the closest pairs are matched first
//    and a track takes at most one detection per frame. An unmatched detection starts a track.
//  * A matched track's position is the inverse-variance weighted mean of its old position and
//    the detection (std = max(rangeStd, minStd), the same for x, y and z). Before that its
//    variance grows by processNoise² · dt, so an object that moves is followed.
//  * A track not seen for `maxAge` is dropped.
//  * Negative evidence: when a frame's camera should see a track (the track projects inside the
//    image, `viewMargin` away from the border and nearer than `maxMissRange`) but the frame has
//    no detection matched to it, the track gets a miss; `maxMisses` misses in a row drop it. Only
//    frames of the model that last detected the track count, and a detection resets the count.
//    An object hidden behind another object is not told apart from one that is gone.
//
// Not thread-safe: call everything from one thread (the robot loop). Deterministic: the same
// frames in the same order give the same tracks and ids. After warm-up Update() allocates only
// when a track is created.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "orion/OrionObject.h"
#include "orion/OrionObjectSolver.h"
#include "orion/WpilibCompat.h"

namespace orion {

class OrionObjectTracker {
 public:
  struct Config {
    /// Base association distance (field XY) between a detection and a track.
    un::meter_t gate{0.3};
    /// The gate widens by this many rangeStd of the detection.
    double gateStdFactor = 2.0;
    /// Floor for a detection's position std (rangeStd says nothing about the robot pose error).
    un::meter_t minStd{0.03};
    /// How much an object may move, in m/√s: a track's variance grows by processNoise² · dt
    /// between detections. 0 = objects never move (the position converges and stays).
    double processNoise = 0.1;
    /// A track not detected for this long is dropped.
    un::second_t maxAge{1.0};
    /// Consecutive "should be visible but is not" frames after which a track is dropped.
    /// 0 turns negative evidence off.
    int maxMisses = 3;
    /// Fraction of the image width / height a track must be away from the border to count as
    /// "should be visible".
    double viewMargin = 0.1;
    /// A track further than this from the camera is never counted as missed.
    un::meter_t maxMissRange{4.0};
    /// Ignore frames captured before the coprocessor clock was synchronised (their timestamps,
    /// and so the robot pose looked up for them, are not trustworthy).
    bool requireTimeSync = true;
    /// Detections below this confidence are ignored.
    double minConfidence = 0.0;
    /// Upper bound on the number of tracks; further new objects are ignored.
    int maxTracks = 128;
  };

  /// One object on the field.
  struct Track {
    int id = 0;  ///< unique for the life of the tracker, starting at 1
    int classId = 0;  ///< class id of the latest detection
    std::string label;
    geo::Translation3d position;  ///< field frame (of the selected layout)
    un::meter_t positionStd{0};  ///< 1-sigma estimate, as of lastSeen
    un::second_t firstSeen{0};  ///< capture time of the first detection
    un::second_t lastSeen{0};  ///< capture time of the latest detection
    int hits = 1;  ///< detections fused into the track
    int misses = 0;  ///< consecutive frames that should have shown it and did not
    uint32_t modelHash = 0;  ///< model of the latest detection
  };

  OrionObjectTracker() = default;
  explicit OrionObjectTracker(const Config& config) : m_config{config} {}

  const Config& GetConfig() const { return m_config; }
  void SetConfig(const Config& config) { m_config = config; }

  /// Adds one frame, with the robot pose looked up at the frame's capture time.
  /// @return false if the frame was ignored (not time-synced, or no pose for that time)
  bool Update(const OrionObjectFrame& frame, const OrionPoseLookup& poseAt) {
    if (m_config.requireTimeSync && !frame.timeSynced) return false;
    const std::optional<geo::Pose2d> pose = poseAt(frame.timestamp);
    if (!pose) return false;
    return Update(frame, *pose);
  }

  /// Adds one frame. `robotPoseAtCapture` must be the robot pose at frame.timestamp.
  /// @return false if the frame was ignored (not time-synced)
  bool Update(const OrionObjectFrame& frame, const geo::Pose2d& robotPoseAtCapture) {
    if (m_config.requireTimeSync && !frame.timeSynced) return false;
    const double t = frame.timestamp.value();
    const double px = robotPoseAtCapture.X().value(), py = robotPoseAtCapture.Y().value();
    const double cs = robotPoseAtCapture.Rotation().Cos(), sn = robotPoseAtCapture.Rotation().Sin();

    // Detections in the field frame.
    m_dets.clear();
    for (size_t i = 0; i < frame.objects.size(); ++i) {
      const OrionObject& o = frame.objects[i];
      if (!o.PositionValid() || o.confidence < m_config.minConfidence) continue;
      const double rx = o.robotToObject.X().value(), ry = o.robotToObject.Y().value();
      const double rz = o.robotToObject.Z().value(), rangeStd = o.rangeStd.value();
      if (!std::isfinite(rx) || !std::isfinite(ry) || !std::isfinite(rz) ||
          !std::isfinite(rangeStd)) {
        continue;
      }
      Det d;
      d.object = i;
      d.label = LabelKey(o.label);
      d.x = px + cs * rx - sn * ry;
      d.y = py + sn * rx + cs * ry;
      d.z = rz;
      d.gate = m_config.gate.value() + m_config.gateStdFactor * std::max(0.0, rangeStd);
      d.sigma = std::max(rangeStd, m_config.minStd.value());
      m_dets.push_back(d);
    }

    // Distances of the candidate pairs; the closest pair is matched first.
    const size_t numDets = m_dets.size(), numTracks = m_tracks.size();
    m_dist.assign(numDets * numTracks, kNone);
    m_trackHit.assign(numTracks, 0);
    for (size_t d = 0; d < numDets; ++d) {
      for (size_t k = 0; k < numTracks; ++k) {
        if (m_trackLabel[k] != m_dets[d].label) continue;
        const double dist = Dist(m_dets[d].x - m_tracks[k].position.X().value(),
                                 m_dets[d].y - m_tracks[k].position.Y().value());
        if (dist <= m_dets[d].gate) m_dist[d * numTracks + k] = dist;
      }
    }
    for (;;) {
      double best = kNone;
      size_t bestDet = 0, bestTrack = 0;
      for (size_t d = 0; d < numDets; ++d) {
        if (m_dets[d].matched) continue;
        for (size_t k = 0; k < numTracks; ++k) {
          if (!m_trackHit[k] && m_dist[d * numTracks + k] < best) {
            best = m_dist[d * numTracks + k];
            bestDet = d;
            bestTrack = k;
          }
        }
      }
      if (best == kNone) break;
      m_dets[bestDet].matched = true;
      m_trackHit[bestTrack] = 1;
      Fuse(m_tracks[bestTrack], m_dets[bestDet], frame, t);
    }

    // Negative evidence, for the tracks that existed before this frame.
    if (m_config.maxMisses > 0 && frame.focalPx > 0) {
      const OrionObjectSolver::Camera cam = frame.SolverCamera();
      const double mx = m_config.viewMargin * frame.imageWidth;
      const double my = m_config.viewMargin * frame.imageHeight;
      for (size_t k = 0; k < numTracks; ++k) {
        Track& tr = m_tracks[k];
        if (m_trackHit[k] || tr.modelHash != frame.modelHash || !(t > tr.lastSeen.value())) {
          continue;
        }
        // Field → robot frame at the capture time, then into the image.
        const double dx = tr.position.X().value() - px, dy = tr.position.Y().value() - py;
        const auto pr = OrionObjectSolver::Project(cam, cs * dx + sn * dy, -sn * dx + cs * dy,
                                                   tr.position.Z().value());
        if (pr.inFront && pr.range <= m_config.maxMissRange.value() && pr.u >= mx &&
            pr.u <= frame.imageWidth - mx && pr.v >= my && pr.v <= frame.imageHeight - my) {
          ++tr.misses;
        }
      }
    }

    // New tracks from the detections nothing claimed.
    for (const Det& d : m_dets) {
      if (d.matched || static_cast<int>(m_tracks.size()) >= m_config.maxTracks) continue;
      const OrionObject& o = frame.objects[d.object];
      Track tr;
      tr.id = m_nextId++;
      tr.classId = o.classId;
      tr.label = o.label;
      tr.position = geo::Translation3d{un::meter_t{d.x}, un::meter_t{d.y}, un::meter_t{d.z}};
      tr.positionStd = un::meter_t{d.sigma};
      tr.firstSeen = tr.lastSeen = frame.timestamp;
      tr.modelHash = frame.modelHash;
      m_tracks.push_back(std::move(tr));
      m_trackLabel.push_back(d.label);
    }

    Remove(t);
    return true;
  }

  /// Drops the tracks not seen for maxAge as of `now` (FPGA time). Update() does this with the
  /// frame's capture time; call Prune() every loop so tracks also expire when a camera stops
  /// sending frames.
  void Prune(un::second_t now) { Remove(now.value()); }

  /// Forgets everything (ids keep counting up).
  void Clear() {
    m_tracks.clear();
    m_trackLabel.clear();
  }

  /// All tracks, oldest first. The reference is invalidated by the next Update / Prune / Clear.
  const std::vector<Track>& Tracks() const { return m_tracks; }

  /// The tracks of one class.
  std::vector<Track> Tracks(std::string_view label) const {
    std::vector<Track> out;
    for (const Track& tr : m_tracks) {
      if (tr.label == label) out.push_back(tr);
    }
    return out;
  }

  /// The track of a class nearest to the robot (field XY distance), if there is one.
  std::optional<Track> Nearest(const geo::Pose2d& robotPose, std::string_view label) const {
    return NearestIf(robotPose, [&](const Track& tr) { return tr.label == label; });
  }
  /// The nearest track of any class.
  std::optional<Track> Nearest(const geo::Pose2d& robotPose) const {
    return NearestIf(robotPose, [](const Track&) { return true; });
  }

 private:
  static constexpr double kNone = std::numeric_limits<double>::infinity();

  struct Det {
    size_t object = 0;  // index into frame.objects
    int label = 0;
    double x = 0, y = 0, z = 0;  // field
    double gate = 0;
    double sigma = 0;  // position std used for the fusion
    bool matched = false;
  };

  static double Dist(double dx, double dy) { return std::sqrt(dx * dx + dy * dy); }

  // Labels are compared as small integers in the association loops.
  int LabelKey(const std::string& label) {
    for (size_t i = 0; i < m_labels.size(); ++i) {
      if (m_labels[i] == label) return static_cast<int>(i);
    }
    m_labels.push_back(label);
    return static_cast<int>(m_labels.size() - 1);
  }

  void Fuse(Track& tr, const Det& d, const OrionObjectFrame& frame, double t) const {
    const double dt = std::max(0.0, t - tr.lastSeen.value());
    const double trackVar = tr.positionStd.value() * tr.positionStd.value() +
                            m_config.processNoise * m_config.processNoise * dt;
    const double wt = 1.0 / trackVar, wd = 1.0 / (d.sigma * d.sigma);
    const double w = wt + wd;
    tr.position = geo::Translation3d{
        un::meter_t{(tr.position.X().value() * wt + d.x * wd) / w},
        un::meter_t{(tr.position.Y().value() * wt + d.y * wd) / w},
        un::meter_t{(tr.position.Z().value() * wt + d.z * wd) / w}};
    tr.positionStd = un::meter_t{std::sqrt(1.0 / w)};
    tr.lastSeen = un::second_t{std::max(tr.lastSeen.value(), t)};
    tr.classId = frame.objects[d.object].classId;
    tr.modelHash = frame.modelHash;
    ++tr.hits;
    tr.misses = 0;
  }

  void Remove(double now) {
    size_t keep = 0;
    for (size_t k = 0; k < m_tracks.size(); ++k) {
      const Track& tr = m_tracks[k];
      const bool missed = m_config.maxMisses > 0 && tr.misses >= m_config.maxMisses;
      if (missed || now - tr.lastSeen.value() > m_config.maxAge.value()) continue;
      if (keep != k) {
        m_tracks[keep] = std::move(m_tracks[k]);
        m_trackLabel[keep] = m_trackLabel[k];
      }
      ++keep;
    }
    m_tracks.resize(keep);
    m_trackLabel.resize(keep);
  }

  template <typename Pred>
  std::optional<Track> NearestIf(const geo::Pose2d& robotPose, Pred pred) const {
    const Track* best = nullptr;
    double bestDist = kNone;
    for (const Track& tr : m_tracks) {
      if (!pred(tr)) continue;
      const double dist = Dist(tr.position.X().value() - robotPose.X().value(),
                               tr.position.Y().value() - robotPose.Y().value());
      if (dist < bestDist) {
        bestDist = dist;
        best = &tr;
      }
    }
    return best ? std::optional<Track>{*best} : std::nullopt;
  }

  Config m_config;
  std::vector<Track> m_tracks;
  std::vector<int> m_trackLabel;  // label key of each track, parallel to m_tracks
  std::vector<std::string> m_labels;
  int m_nextId = 1;
  // Scratch, reused between calls.
  std::vector<Det> m_dets;
  std::vector<double> m_dist;
  std::vector<uint8_t> m_trackHit;
};

}  // namespace orion
