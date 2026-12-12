package com.orion.vision;

import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import java.util.Optional;

/**
 * The object 3D solve of docs/OBJECT_DETECTION.md ("3D position").
 *
 * <p>The same solve oriond runs before it publishes a detection, so robot code can redo it with
 * its own class geometry or camera mounting ({@link OrionObject#solve}). The arithmetic is on
 * plain doubles and needs no NetworkTables, so it can be unit tested on its own; the constants and
 * validity limits are the ones of the specification and must not be changed on one side only.
 */
public final class OrionObjectSolver {
  public static final double MIN_DEPRESSION_RAD = 2.0 * (Math.PI / 180.0);
  public static final double MAX_RANGE_M = 20.0;
  public static final double CENTER_NOISE_PX = 1.5;
  public static final double CENTER_NOISE_FRAC = 0.03;
  public static final double MOUNT_SIGMA_RAD = 0.5 * (Math.PI / 180.0);
  public static final double SIZE_NOISE_PX = 2.0;
  public static final double SIZE_NOISE_FRAC = 0.06;
  public static final double CLIP_MARGIN_PX = 1.0;

  private OrionObjectSolver() {}

  /**
   * The camera a detection was made with: what the {@code orion.objects.v1} header carries.
   *
   * @param focalPx (fx + fy) / 2; 0 = not calibrated
   * @param tx robot → camera translation, metres
   * @param qw robot → camera rotation quaternion
   */
  public record Camera(
      double focalPx,
      int imageWidth,
      int imageHeight,
      double tx,
      double ty,
      double tz,
      double qw,
      double qx,
      double qy,
      double qz) {

    public static Camera of(
        double focalPx, int imageWidth, int imageHeight, Transform3d robotToCamera) {
      var q = robotToCamera.getRotation().getQuaternion();
      return new Camera(
          focalPx,
          imageWidth,
          imageHeight,
          robotToCamera.getX(),
          robotToCamera.getY(),
          robotToCamera.getZ(),
          q.getW(),
          q.getX(),
          q.getY(),
          q.getZ());
    }

    /** The same camera mounted somewhere else. */
    public Camera with(Transform3d robotToCamera) {
      return of(focalPx, imageWidth, imageHeight, robotToCamera);
    }
  }

  /** One bounding box: raw pixels and undistorted normalized coordinates (docs/NT_SCHEMA.md). */
  public record Box(
      double x1,
      double y1,
      double x2,
      double y2,
      double ncx,
      double ncy,
      double nx1,
      double ny1,
      double nx2,
      double ny2) {}

  /**
   * The outcome of a solve.
   *
   * @param flags {@code ObjectsPacket.OBJECT_FLAG_*} bits, exactly as oriond would publish them
   * @param yawRadians positive = left; NaN without a bearing
   * @param elevationRadians positive = up; NaN without a bearing
   * @param x robot → object, metres; NaN without a position
   * @param rangeStdMeters 1-sigma uncertainty of the camera → object distance
   * @param distanceMeters camera → object distance
   */
  public record Result(
      int flags,
      double yawRadians,
      double elevationRadians,
      double x,
      double y,
      double z,
      double rangeStdMeters,
      double distanceMeters) {

    public boolean bearingValid() {
      return (flags & ObjectsPacket.OBJECT_FLAG_BEARING_VALID) != 0;
    }

    public boolean positionValid() {
      return (flags & ObjectsPacket.OBJECT_FLAG_POSITION_VALID) != 0;
    }

    public Optional<ObjectSolution> toSolution() {
      if (!positionValid()) {
        return Optional.empty();
      }
      return Optional.of(
          new ObjectSolution(
              new Translation3d(x, y, z),
              rangeStdMeters,
              distanceMeters,
              (flags & ObjectsPacket.OBJECT_FLAG_GROUND) != 0,
              (flags & ObjectsPacket.OBJECT_FLAG_SIZE) != 0,
              (flags & ObjectsPacket.OBJECT_FLAG_FLOOR_CONTACT) != 0));
    }
  }

  /** Bearing of the box centre: positive = left (counter-clockwise, like every WPILib angle). */
  public static double yaw(double ncx) {
    return Math.atan2(-ncx, 1.0);
  }

  /** Elevation of the box centre: positive = up. */
  public static double elevation(double ncx, double ncy) {
    return Math.atan2(-ncy, Math.sqrt(1.0 + ncx * ncx));
  }

  /** Angle between the rays through the left and right edge midpoints. */
  public static double angularWidth(Box b) {
    return angle(1, -b.nx1, -b.ncy, 1, -b.nx2, -b.ncy);
  }

  /** Angle between the rays through the top and bottom edge midpoints. */
  public static double angularHeight(Box b) {
    return angle(1, -b.ncx, -b.ny1, 1, -b.ncx, -b.ny2);
  }

  /** The solve. Follows docs/OBJECT_DETECTION.md step by step. */
  public static Result solve(Box o, Camera cam, ObjectGeometry geometry, SolveMode mode) {
    int flags = 0;
    final boolean clipX = o.x1 <= CLIP_MARGIN_PX || o.x2 >= cam.imageWidth - CLIP_MARGIN_PX;
    final boolean clipY = o.y1 <= CLIP_MARGIN_PX || o.y2 >= cam.imageHeight - CLIP_MARGIN_PX;
    if (clipX || clipY) {
      flags |= ObjectsPacket.OBJECT_FLAG_CLIPPED;
    }
    // No calibration (or a detection published without normalized coordinates): no bearing.
    if (!(cam.focalPx > 0) || !hasBearing(o)) {
      return noPosition(flags, Double.NaN, Double.NaN);
    }
    flags |= ObjectsPacket.OBJECT_FLAG_BEARING_VALID;
    final double yaw = yaw(o.ncx);
    final double elevation = elevation(o.ncx, o.ncy);
    if (mode == SolveMode.OFF) {
      return noPosition(flags, yaw, elevation);
    }

    final double[] r = rotationMatrix(cam);
    final double[] p = {cam.tx, cam.ty, cam.tz};
    final double[] u = rotateUnit(r, 1, -o.ncx, -o.ncy);
    final double thW = angularWidth(o);
    final double thH = angularHeight(o);
    final double sigPhi =
        Math.sqrt(
            sq(Math.max(CENTER_NOISE_PX / cam.focalPx, CENTER_NOISE_FRAC * thH))
                + sq(MOUNT_SIGMA_RAD));

    final boolean hasW = geometry.widthMeters().isPresent();
    final boolean hasH = geometry.heightMeters().isPresent();
    final double w = hasW ? geometry.widthMeters().getAsDouble() : 0.0;
    final double h = hasH ? geometry.heightMeters().getAsDouble() : 0.0;
    final boolean hasCenter = geometry.centerHeightMeters().isPresent() || hasH;
    final double centerHeight =
        geometry.centerHeightMeters().isPresent()
            ? geometry.centerHeightMeters().getAsDouble()
            : h / 2.0;
    final boolean noGeometry = !hasW && !hasH && geometry.centerHeightMeters().isEmpty();

    double[] ground = null; // {range, sigma}
    double[] size = null;
    if (mode == SolveMode.AUTO || mode == SolveMode.GROUND) {
      if (noGeometry || (mode == SolveMode.GROUND && !hasCenter)) {
        // Floor contact: the bottom ray on the floor z = 0.
        final double[] ub = rotateUnit(r, 1, -o.ncx, -o.ny2);
        final double[] g = plane(p, ub, 0.0, sigPhi);
        if (g == null) {
          return noPosition(flags, yaw, elevation);
        }
        flags |=
            ObjectsPacket.OBJECT_FLAG_POSITION_VALID
                | ObjectsPacket.OBJECT_FLAG_GROUND
                | ObjectsPacket.OBJECT_FLAG_FLOOR_CONTACT;
        return position(flags, yaw, elevation, p, ub, g);
      }
      if (hasCenter) {
        ground = plane(p, u, centerHeight, sigPhi);
      }
    }
    if (mode == SolveMode.AUTO || mode == SolveMode.SIZE) {
      double sum = 0;
      double sig = 0;
      int n = 0;
      if (hasW && !clipX && thW > 0) {
        sum += w / (2.0 * Math.tan(thW / 2.0));
        sig = Math.max(sig, Math.max(SIZE_NOISE_PX / (cam.focalPx * thW), SIZE_NOISE_FRAC));
        n++;
      }
      if (hasH && !clipY && thH > 0) {
        sum += h / (2.0 * Math.tan(thH / 2.0));
        sig = Math.max(sig, Math.max(SIZE_NOISE_PX / (cam.focalPx * thH), SIZE_NOISE_FRAC));
        n++;
      }
      if (n > 0) {
        final double rs = sum / n;
        if (rs > 0 && rs <= MAX_RANGE_M) {
          size = new double[] {rs, rs * sig};
        }
      }
    }

    final double[] fused;
    if (ground != null && size != null) {
      final double wg = 1.0 / sq(ground[1]);
      final double ws = 1.0 / sq(size[1]);
      fused = new double[] {(ground[0] * wg + size[0] * ws) / (wg + ws), Math.sqrt(1.0 / (wg + ws))};
      flags |= ObjectsPacket.OBJECT_FLAG_GROUND | ObjectsPacket.OBJECT_FLAG_SIZE;
    } else if (ground != null) {
      fused = ground;
      flags |= ObjectsPacket.OBJECT_FLAG_GROUND;
    } else if (size != null) {
      fused = size;
      flags |= ObjectsPacket.OBJECT_FLAG_SIZE;
    } else {
      return noPosition(flags, yaw, elevation);
    }
    flags |= ObjectsPacket.OBJECT_FLAG_POSITION_VALID;
    return position(flags, yaw, elevation, p, u, fused);
  }

  /**
   * Where a point given in the robot frame appears in the camera's image, for an ideal pinhole
   * camera with the principal point at the image centre (the packet carries neither the principal
   * point nor the distortion, so this is good to a few percent of the image size).
   *
   * @param out receives u (pixels), v (pixels) and the camera → point distance (metres); u and v
   *     are meaningless when the point is behind the lens
   * @return true if the point is in front of the lens
   */
  public static boolean project(Camera cam, double rx, double ry, double rz, double[] out) {
    // No allocation here: the tracker calls this for every track of every frame.
    final double n =
        Math.sqrt(cam.qw * cam.qw + cam.qx * cam.qx + cam.qy * cam.qy + cam.qz * cam.qz);
    final boolean ok = n > 0;
    final double qw = ok ? cam.qw / n : 1.0;
    final double qx = ok ? cam.qx / n : 0.0;
    final double qy = ok ? cam.qy / n : 0.0;
    final double qz = ok ? cam.qz / n : 0.0;
    final double dx = rx - cam.tx;
    final double dy = ry - cam.ty;
    final double dz = rz - cam.tz;
    // Camera frame = Rᵀ · d, R as in rotationMatrix().
    final double x =
        (1 - 2 * (qy * qy + qz * qz)) * dx
            + 2 * (qx * qy + qw * qz) * dy
            + 2 * (qx * qz - qw * qy) * dz;
    final double y =
        2 * (qx * qy - qw * qz) * dx
            + (1 - 2 * (qx * qx + qz * qz)) * dy
            + 2 * (qy * qz + qw * qx) * dz;
    final double z =
        2 * (qx * qz + qw * qy) * dx
            + 2 * (qy * qz - qw * qx) * dy
            + (1 - 2 * (qx * qx + qy * qy)) * dz;
    out[2] = Math.sqrt(x * x + y * y + z * z);
    final boolean inFront = x > 1e-6;
    out[0] = inFront ? cam.imageWidth / 2.0 + cam.focalPx * (-y / x) : 0.0;
    out[1] = inFront ? cam.imageHeight / 2.0 + cam.focalPx * (-z / x) : 0.0;
    return inFront;
  }

  private static Result noPosition(int flags, double yaw, double elevation) {
    return new Result(
        flags, yaw, elevation, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
  }

  private static Result position(
      int flags, double yaw, double elevation, double[] p, double[] u, double[] range) {
    return new Result(
        flags,
        yaw,
        elevation,
        p[0] + range[0] * u[0],
        p[1] + range[0] * u[1],
        p[2] + range[0] * u[2],
        range[1],
        range[0]);
  }

  private static double sq(double v) {
    return v * v;
  }

  private static boolean hasBearing(Box b) {
    return Double.isFinite(b.ncx)
        && Double.isFinite(b.ncy)
        && Double.isFinite(b.nx1)
        && Double.isFinite(b.ny1)
        && Double.isFinite(b.nx2)
        && Double.isFinite(b.ny2);
  }

  private static double angle(
      double ax, double ay, double az, double bx, double by, double bz) {
    final double c =
        (ax * bx + ay * by + az * bz)
            / (Math.sqrt(ax * ax + ay * ay + az * az) * Math.sqrt(bx * bx + by * by + bz * bz));
    return Math.acos(Math.max(-1.0, Math.min(1.0, c)));
  }

  /** Row-major 3x3 rotation matrix of the camera's (normalized) quaternion. */
  private static double[] rotationMatrix(Camera cam) {
    final double n =
        Math.sqrt(cam.qw * cam.qw + cam.qx * cam.qx + cam.qy * cam.qy + cam.qz * cam.qz);
    final boolean ok = n > 0; // a zero quaternion is the identity, as in Rotation3d
    final double w = ok ? cam.qw / n : 1.0;
    final double x = ok ? cam.qx / n : 0.0;
    final double y = ok ? cam.qy / n : 0.0;
    final double z = ok ? cam.qz / n : 0.0;
    return new double[] {
      1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
      2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
      2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)
    };
  }

  /** Unit vector of R · d. */
  private static double[] rotateUnit(double[] r, double dx, double dy, double dz) {
    final double x = r[0] * dx + r[1] * dy + r[2] * dz;
    final double y = r[3] * dx + r[4] * dy + r[5] * dz;
    final double z = r[6] * dx + r[7] * dy + r[8] * dz;
    final double n = Math.sqrt(x * x + y * y + z * z);
    return new double[] {x / n, y / n, z / n};
  }

  /**
   * Intersects the ray p + s·u (u unit) with the horizontal plane z = h.
   *
   * @return {range, sigma}, or null when the intersection is not usable
   */
  private static double[] plane(double[] p, double[] u, double h, double sigPhi) {
    if (Math.abs(u[2]) < Math.sin(MIN_DEPRESSION_RAD)) {
      return null;
    }
    final double s = (h - p[2]) / u[2];
    if (!(s > 0) || s > MAX_RANGE_M) {
      return null;
    }
    return new double[] {
      s, s * Math.sqrt(Math.max(0.0, 1.0 - u[2] * u[2])) / Math.abs(u[2]) * sigPhi
    };
  }
}
