package com.orion.vision;

import java.util.OptionalDouble;

/**
 * What is known about the real object of a class. Every field is optional; with none the solve
 * gives the floor-contact point under the bottom edge of the box.
 *
 * @param widthMeters real width as the camera sees it (a ball: its diameter)
 * @param heightMeters real height
 * @param centerHeightMeters height of the object's centre above the floor. Empty: height / 2 (the
 *     object rests on the floor) when the height is known
 */
public record ObjectGeometry(
    OptionalDouble widthMeters, OptionalDouble heightMeters, OptionalDouble centerHeightMeters) {

  /** No geometry: floor contact. */
  public static ObjectGeometry none() {
    return new ObjectGeometry(OptionalDouble.empty(), OptionalDouble.empty(), OptionalDouble.empty());
  }

  /** A ball of the given diameter resting on the floor. */
  public static ObjectGeometry sphere(double diameterMeters) {
    return onFloor(diameterMeters, diameterMeters);
  }

  /** An object of the given apparent width and height resting on the floor. */
  public static ObjectGeometry onFloor(double widthMeters, double heightMeters) {
    return new ObjectGeometry(
        OptionalDouble.of(widthMeters),
        OptionalDouble.of(heightMeters),
        OptionalDouble.of(heightMeters / 2.0));
  }

  /** Only the height of the object's centre above the floor is known (ground-plane solve only). */
  public static ObjectGeometry atHeight(double centerHeightMeters) {
    return new ObjectGeometry(
        OptionalDouble.empty(), OptionalDouble.empty(), OptionalDouble.of(centerHeightMeters));
  }

  /**
   * The same size with the centre at another height (an object on a shelf, a ball in the air when
   * used with {@link SolveMode#SIZE}).
   */
  public ObjectGeometry withCenterHeight(double centerHeightMeters) {
    return new ObjectGeometry(widthMeters, heightMeters, OptionalDouble.of(centerHeightMeters));
  }
}
