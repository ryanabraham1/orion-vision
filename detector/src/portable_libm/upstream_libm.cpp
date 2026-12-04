// C entry points for upstream_libm.h (portable libm for the vendored AprilTag sources).
#include "../detmath.h"

extern "C" {
float hyperion_det_atan2f(float y, float x) { return hyperion::detmath::atan2f(y, x); }
float hyperion_det_sinf(float x) { return hyperion::detmath::sinf(x); }
float hyperion_det_cosf(float x) { return hyperion::detmath::cosf(x); }
double hyperion_det_atan2(double y, double x) { return hyperion::detmath::atan2(y, x); }
double hyperion_det_sin(double x) { return hyperion::detmath::sin(x); }
double hyperion_det_cos(double x) { return hyperion::detmath::cos(x); }
double hyperion_det_exp(double x) { return hyperion::detmath::exp(x); }
}
