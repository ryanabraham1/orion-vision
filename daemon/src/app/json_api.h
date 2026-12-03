// Struct -> API JSON (docs/API.md object shapes).
#pragma once

#include <string>

#include "camera/source.h"
#include "config/types.h"
#include "core/log.h"
#include "pipeline/camera_pipeline.h"
#include "record/recorder.h"

namespace hyperion::api {

json error_body(const std::string& code, const std::string& message);
json video_mode(const VideoMode& m);
json control(const ControlInfo& c);
json camera_status(const CameraStatusData& s);
json transform(const Pose3& p);   // WPILib Transform3d {x,y,z,rollDeg,pitchDeg,yawDeg}
json frame_result(const FrameResultData& r);
json recording_state(const RecordingState& s);
json log_line(const LogLine& l);
/// Replace NaN / inf by null everywhere (JSON cannot carry them, and they must never leak).
void sanitize_numbers(json& j);

}  // namespace hyperion::api
