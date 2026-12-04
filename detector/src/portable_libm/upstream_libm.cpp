// C entry points for upstream_libm.h (portable libm for the vendored AprilTag sources).
#include "../detmath.h"

extern "C" {
float orion_det_atan2f(float y, float x) { return orion::detmath::atan2f(y, x); }
float orion_det_sinf(float x) { return orion::detmath::sinf(x); }
float orion_det_cosf(float x) { return orion::detmath::cosf(x); }
double orion_det_atan2(double y, double x) { return orion::detmath::atan2(y, x); }
double orion_det_sin(double x) { return orion::detmath::sin(x); }
double orion_det_cos(double x) { return orion::detmath::cos(x); }
double orion_det_exp(double x) { return orion::detmath::exp(x); }
}
