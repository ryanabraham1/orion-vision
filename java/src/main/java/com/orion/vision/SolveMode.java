package com.orion.vision;

/**
 * Which measurement the object 3D solve uses ({@code solve} in the camera's object-detection
 * settings; docs/OBJECT_DETECTION.md, "3D position").
 */
public enum SolveMode {
  /** Ground plane and known size, fused by their variances. */
  AUTO,
  /** Ground plane only (floor contact when the centre height is unknown). */
  GROUND,
  /** Known size only. */
  SIZE,
  /** Bearings only, no position. */
  OFF
}
