#pragma once

#include <QString>

#include "tools/video_tuner/binary_stream.hpp"
#include "tools/video_tuner/recording_types.hpp"

namespace dart::tools::video_tuner {
QImage read_frame_image(const Frame& frame, QString& error);

} // namespace dart::tools::video_tuner
