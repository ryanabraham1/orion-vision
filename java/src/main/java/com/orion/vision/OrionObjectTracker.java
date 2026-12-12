package com.orion.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation3d;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;

/**
 * Field-frame map of detected objects across frames and cameras.
 *
 * <pre>{@code
 * OrionObjectTracker tracker = new OrionObjectTracker();
 *
 * // in periodic(), for every camera:
 * for (OrionObjectFrame frame : intake.readObjectFrames()) {
 *   tracker.update(frame, poseEstimator::sampleAt);
 * }
 * tracker.prune(Timer.getFPGATimestamp());
 * Optional<OrionObjectTracker.Track> nearest =
 *     tracker.nearest(poseEstimator.getEstimatedPosition(), "fuel");
 * }</pre>
 *
 * <p>How it works:
 *
 * <ul>
 *   <li>Every detection with a valid position is moved to the field frame with the robot pose at
 *       the frame's capture time.
 *   <li>A detection is matched to the nearest track of the same class (same label) whose field XY
 *       distance is within {@code gate + gateStdFactor · rangeStd}; the closest pairs are matched
 *       first and a track takes at most one detection per frame. An unmatched detection starts a
 *       track.
 *   <li>A matched track's position is the inverse-variance weighted mean of its old position and
 *       the detection (std = max(rangeStd, minStd), the same for x, y and z). Before that its
 *       variance grows by processNoise² · dt, so an object that moves is followed.
 *   <li>A track not seen for {@code maxAge} is dropped.
 *   <li>Negative evidence: when a frame's camera should see a track (the track projects inside the
 *       image, {@code viewMargin} away from the border and nearer than {@code maxMissRange}) but
 *       the frame has no detection matched to it, the track gets a miss; {@code maxMisses} misses
 *       in a row drop it. Only frames of the model that last detected the track count, and a
 *       detection resets the count. An object hidden behind another object is not told apart from
 *       one that is gone.
 * </ul>
 *
 * <p>Not thread-safe: call everything from one thread (the robot loop). Deterministic: the same
 * frames in the same order give the same tracks and ids. After warm-up {@code update} allocates
 * nothing per detection: one small object per frame, and one per new track.
 */
public class OrionObjectTracker {
  /** Tuning. The fields may be changed at any time between calls. */
  public static final class Config {
    /** Base association distance (field XY) between a detection and a track, metres. */
    public double gateMeters = 0.3;

    /** The gate widens by this many rangeStd of the detection. */
    public double gateStdFactor = 2.0;

    /** Floor for a detection's position std (rangeStd says nothing about the robot pose error). */
    public double minStdMeters = 0.03;

    /**
     * How much an object may move, in m/√s: a track's variance grows by processNoise² · dt between
     * detections. 0 = objects never move (the position converges and stays).
     */
    public double processNoise = 0.1;

    /** A track not detected for this long is dropped. */
    public double maxAgeSeconds = 1.0;

    /**
     * Consecutive "should be visible but is not" frames after which a track is dropped. 0 turns
     * negative evidence off.
     */
    public int maxMisses = 3;

    /**
     * Fraction of the image width / height a track must be away from the border to count as
     * "should be visible".
     */
    public double viewMargin = 0.1;

    /** A track further than this from the camera is never counted as missed. */
    public double maxMissRangeMeters = 4.0;

    /**
     * Ignore frames captured before the coprocessor clock was synchronised (their timestamps, and
     * so the robot pose looked up for them, are not trustworthy).
     */
    public boolean requireTimeSync = true;

    /** Detections below this confidence are ignored. */
    public double minConfidence = 0.0;

    /** Upper bound on the number of tracks; further new objects are ignored. */
    public int maxTracks = 128;
  }

  /**
   * One object on the field. The tracker updates a track in place: an instance obtained earlier
   * shows the current state, and stops changing once the track is dropped.
   */
  public static final class Track {
    private final int id;
    private final String label;
    private final int labelKey;
    private final double firstSeen;
    private int classId;
    private double x;
    private double y;
    private double z;
    private double std;
    private double lastSeen;
    private int hits = 1;
    private int misses;
    private long modelHash;

    private Track(int id, String label, int labelKey, double firstSeen) {
      this.id = id;
      this.label = label;
      this.labelKey = labelKey;
      this.firstSeen = firstSeen;
      this.lastSeen = firstSeen;
    }

    /** Unique for the life of the tracker, starting at 1. */
    public int id() {
      return id;
    }

    /** Class id of the latest detection. */
    public int classId() {
      return classId;
    }

    public String label() {
      return label;
    }

    /** Position in the field frame (WPILib blue origin). */
    public Translation3d position() {
      return new Translation3d(x, y, z);
    }

    public double x() {
      return x;
    }

    public double y() {
      return y;
    }

    public double z() {
      return z;
    }

    /** 1-sigma estimate of the position error in metres, as of {@link #lastSeenSeconds()}. */
    public double positionStdMeters() {
      return std;
    }

    /** Capture time of the first detection. */
    public double firstSeenSeconds() {
      return firstSeen;
    }

    /** Capture time of the latest detection. */
    public double lastSeenSeconds() {
      return lastSeen;
    }

    /** Detections fused into the track. */
    public int hits() {
      return hits;
    }

    /** Consecutive frames that should have shown the object and did not. */
    public int misses() {
      return misses;
    }

    /** Model of the latest detection. */
    public long modelHash() {
      return modelHash;
    }
  }

  private static final double NONE = Double.POSITIVE_INFINITY;

  private final Config config;
  private final ArrayList<Track> tracks = new ArrayList<>();
  private final List<Track> tracksView = Collections.unmodifiableList(tracks);
  private final ArrayList<String> labels = new ArrayList<>();
  private int nextId = 1;

  // Scratch, reused between calls.
  private int[] detObject = new int[16];
  private int[] detLabel = new int[16];
  private double[] detX = new double[16];
  private double[] detY = new double[16];
  private double[] detZ = new double[16];
  private double[] detGate = new double[16];
  private double[] detSigma = new double[16];
  private boolean[] detMatched = new boolean[16];
  private double[] dist = new double[64];
  private boolean[] trackHit = new boolean[16];
  private final double[] projection = new double[3];

  public OrionObjectTracker() {
    this(new Config());
  }

  public OrionObjectTracker(Config config) {
    this.config = config;
  }

  /** The tuning in use; its fields may be changed. */
  public Config getConfig() {
    return config;
  }

  /**
   * Adds one frame, with the robot pose looked up at the frame's capture time: pass {@code
   * poseEstimator::sampleAt}.
   *
   * @return false if the frame was ignored (not time-synced, or no pose for that time)
   */
  public boolean update(OrionObjectFrame frame, DoubleFunction<Optional<Pose2d>> poseAt) {
    if (config.requireTimeSync && !frame.timeSynced()) {
      return false;
    }
    Optional<Pose2d> pose = poseAt.apply(frame.timestampSeconds());
    return pose.isPresent() && update(frame, pose.get());
  }

  /**
   * Adds one frame. {@code robotPoseAtCapture} must be the robot pose at {@link
   * OrionObjectFrame#timestampSeconds}.
   *
   * @return false if the frame was ignored (not time-synced)
   */
  public boolean update(OrionObjectFrame frame, Pose2d robotPoseAtCapture) {
    if (config.requireTimeSync && !frame.timeSynced()) {
      return false;
    }
    final double t = frame.timestampSeconds();
    final double px = robotPoseAtCapture.getX();
    final double py = robotPoseAtCapture.getY();
    final double cs = robotPoseAtCapture.getRotation().getCos();
    final double sn = robotPoseAtCapture.getRotation().getSin();
    final List<OrionObject> objects = frame.objects();

    // Detections in the field frame.
    ensureDetCapacity(objects.size());
    int numDets = 0;
    for (int i = 0; i < objects.size(); i++) {
      OrionObject o = objects.get(i);
      if (!o.positionValid() || o.confidence() < config.minConfidence) {
        continue;
      }
      double rx = o.robotToObject().getX();
      double ry = o.robotToObject().getY();
      double rz = o.robotToObject().getZ();
      double rangeStd = o.rangeStdMeters();
      if (!Double.isFinite(rx)
          || !Double.isFinite(ry)
          || !Double.isFinite(rz)
          || !Double.isFinite(rangeStd)) {
        continue;
      }
      detObject[numDets] = i;
      detLabel[numDets] = labelKey(o.label());
      detX[numDets] = px + cs * rx - sn * ry;
      detY[numDets] = py + sn * rx + cs * ry;
      detZ[numDets] = rz;
      detGate[numDets] = config.gateMeters + config.gateStdFactor * Math.max(0.0, rangeStd);
      detSigma[numDets] = Math.max(rangeStd, config.minStdMeters);
      detMatched[numDets] = false;
      numDets++;
    }

    // Distances of the candidate pairs; the closest pair is matched first.
    final int numTracks = tracks.size();
    if (dist.length < numDets * numTracks) {
      dist = new double[Math.max(numDets * numTracks, dist.length * 2)];
    }
    if (trackHit.length < numTracks) {
      trackHit = new boolean[Math.max(numTracks, trackHit.length * 2)];
    }
    for (int k = 0; k < numTracks; k++) {
      trackHit[k] = false;
    }
    for (int d = 0; d < numDets; d++) {
      for (int k = 0; k < numTracks; k++) {
        Track tr = tracks.get(k);
        double v = NONE;
        if (tr.labelKey == detLabel[d]) {
          double distance = dist(detX[d] - tr.x, detY[d] - tr.y);
          if (distance <= detGate[d]) {
            v = distance;
          }
        }
        dist[d * numTracks + k] = v;
      }
    }
    while (true) {
      double best = NONE;
      int bestDet = 0;
      int bestTrack = 0;
      for (int d = 0; d < numDets; d++) {
        if (detMatched[d]) {
          continue;
        }
        for (int k = 0; k < numTracks; k++) {
          if (!trackHit[k] && dist[d * numTracks + k] < best) {
            best = dist[d * numTracks + k];
            bestDet = d;
            bestTrack = k;
          }
        }
      }
      if (best == NONE) {
        break;
      }
      detMatched[bestDet] = true;
      trackHit[bestTrack] = true;
      fuse(tracks.get(bestTrack), bestDet, objects.get(detObject[bestDet]), frame, t);
    }

    // Negative evidence, for the tracks that existed before this frame.
    if (config.maxMisses > 0 && frame.focalPx() > 0 && numTracks > 0) {
      final OrionObjectSolver.Camera cam = frame.solverCamera();
      final double mx = config.viewMargin * frame.imageWidth();
      final double my = config.viewMargin * frame.imageHeight();
      for (int k = 0; k < numTracks; k++) {
        Track tr = tracks.get(k);
        if (trackHit[k] || tr.modelHash != frame.modelHash() || !(t > tr.lastSeen)) {
          continue;
        }
        // Field → robot frame at the capture time, then into the image.
        double dx = tr.x - px;
        double dy = tr.y - py;
        boolean inFront =
            OrionObjectSolver.project(
                cam, cs * dx + sn * dy, -sn * dx + cs * dy, tr.z, projection);
        if (inFront
            && projection[2] <= config.maxMissRangeMeters
            && projection[0] >= mx
            && projection[0] <= frame.imageWidth() - mx
            && projection[1] >= my
            && projection[1] <= frame.imageHeight() - my) {
          tr.misses++;
        }
      }
    }

    // New tracks from the detections nothing claimed.
    for (int d = 0; d < numDets; d++) {
      if (detMatched[d] || tracks.size() >= config.maxTracks) {
        continue;
      }
      OrionObject o = objects.get(detObject[d]);
      Track tr = new Track(nextId++, o.label(), detLabel[d], t);
      tr.classId = o.classId();
      tr.x = detX[d];
      tr.y = detY[d];
      tr.z = detZ[d];
      tr.std = detSigma[d];
      tr.modelHash = frame.modelHash();
      tracks.add(tr);
    }

    remove(t);
    return true;
  }

  /**
   * Drops the tracks not seen for maxAge as of {@code nowSeconds} (FPGA time). {@code update} does
   * this with the frame's capture time; call {@code prune} every loop so tracks also expire when a
   * camera stops sending frames.
   */
  public void prune(double nowSeconds) {
    remove(nowSeconds);
  }

  /** Forgets everything (ids keep counting up). */
  public void clear() {
    tracks.clear();
  }

  /** All tracks, oldest first: a read-only view that follows the tracker. */
  public List<Track> tracks() {
    return tracksView;
  }

  /** The tracks of one class. */
  public List<Track> tracks(String label) {
    List<Track> out = new ArrayList<>();
    for (Track tr : tracks) {
      if (tr.label.equals(label)) {
        out.add(tr);
      }
    }
    return out;
  }

  /** The track of a class nearest to the robot (field XY distance), if there is one. */
  public Optional<Track> nearest(Pose2d robotPose, String label) {
    Track best = null;
    double bestDist = NONE;
    for (Track tr : tracks) {
      if (label != null && !tr.label.equals(label)) {
        continue;
      }
      double distance = dist(tr.x - robotPose.getX(), tr.y - robotPose.getY());
      if (distance < bestDist) {
        bestDist = distance;
        best = tr;
      }
    }
    return Optional.ofNullable(best);
  }

  /** The nearest track of any class. */
  public Optional<Track> nearest(Pose2d robotPose) {
    return nearest(robotPose, null);
  }

  private static double dist(double dx, double dy) {
    return Math.sqrt(dx * dx + dy * dy);
  }

  // Labels are compared as small integers in the association loops.
  private int labelKey(String label) {
    for (int i = 0; i < labels.size(); i++) {
      if (labels.get(i).equals(label)) {
        return i;
      }
    }
    labels.add(label);
    return labels.size() - 1;
  }

  private void ensureDetCapacity(int n) {
    if (detObject.length >= n) {
      return;
    }
    detObject = new int[n];
    detLabel = new int[n];
    detX = new double[n];
    detY = new double[n];
    detZ = new double[n];
    detGate = new double[n];
    detSigma = new double[n];
    detMatched = new boolean[n];
  }

  private void fuse(Track tr, int d, OrionObject o, OrionObjectFrame frame, double t) {
    final double dt = Math.max(0.0, t - tr.lastSeen);
    final double trackVar = tr.std * tr.std + config.processNoise * config.processNoise * dt;
    final double wt = 1.0 / trackVar;
    final double wd = 1.0 / (detSigma[d] * detSigma[d]);
    final double w = wt + wd;
    tr.x = (tr.x * wt + detX[d] * wd) / w;
    tr.y = (tr.y * wt + detY[d] * wd) / w;
    tr.z = (tr.z * wt + detZ[d] * wd) / w;
    tr.std = Math.sqrt(1.0 / w);
    tr.lastSeen = Math.max(tr.lastSeen, t);
    tr.classId = o.classId();
    tr.modelHash = frame.modelHash();
    tr.hits++;
    tr.misses = 0;
  }

  private void remove(double now) {
    int keep = 0;
    for (int k = 0; k < tracks.size(); k++) {
      Track tr = tracks.get(k);
      boolean missed = config.maxMisses > 0 && tr.misses >= config.maxMisses;
      if (missed || now - tr.lastSeen > config.maxAgeSeconds) {
        continue;
      }
      if (keep != k) {
        tracks.set(keep, tr);
      }
      keep++;
    }
    for (int k = tracks.size() - 1; k >= keep; k--) {
      tracks.remove(k);
    }
  }
}
