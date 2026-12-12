package com.orion.vision;

import edu.wpi.first.math.geometry.Translation3d;

/**
 * A solved object position (see {@link OrionObject#solve}).
 *
 * @param robotToObject object centre (or floor contact point) in the robot frame
 * @param rangeStdMeters 1-sigma uncertainty of the camera → object distance
 * @param distanceMeters camera → object distance
 * @param usedGroundPlane the ground-plane solve contributed
 * @param usedSize the known-size solve contributed
 * @param floorContact the position is the floor point under the box, not the object's centre
 */
public record ObjectSolution(
    Translation3d robotToObject,
    double rangeStdMeters,
    double distanceMeters,
    boolean usedGroundPlane,
    boolean usedSize,
    boolean floorContact) {}
