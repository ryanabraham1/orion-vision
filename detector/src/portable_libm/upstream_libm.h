/* Force-included (-include) into every upstream AprilTag translation unit of the reference
 * backend. The upstream sources stay byte-identical; this header only redirects the libm calls
 * that can change detection results (edge normals in refine_edges: atan2f / sinf / cosf; filter
 * taps: exp; critical angle and rotations: sin / cos / atan2) to the portable implementations in
 * src/detmath.h, so the reference backend gives the same bits on every platform (glibc 2.39 vs
 * 2.43, glibc vs musl, x86-64 vs aarch64). Without it the oracle itself differs between the CI
 * runner and a dev machine, and so does the accuracy gate. See detector/docs/DESIGN.md. */
#ifndef ORION_UPSTREAM_LIBM_H
#define ORION_UPSTREAM_LIBM_H
#include <math.h>
#ifdef __cplusplus
extern "C" {
#endif
float orion_det_atan2f(float y, float x);
float orion_det_sinf(float x);
float orion_det_cosf(float x);
double orion_det_atan2(double y, double x);
double orion_det_sin(double x);
double orion_det_cos(double x);
double orion_det_exp(double x);
#ifdef __cplusplus
}
#endif
#define atan2f(y, x) orion_det_atan2f((y), (x))
#define sinf(x) orion_det_sinf(x)
#define cosf(x) orion_det_cosf(x)
#define atan2(y, x) orion_det_atan2((y), (x))
#define sin(x) orion_det_sin(x)
#define cos(x) orion_det_cos(x)
#define exp(x) orion_det_exp(x)
#endif
