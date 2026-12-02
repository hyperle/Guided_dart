#pragma once

#include <memory>

#include "recorder/encoding/video_encoder.hpp"

namespace dart::recorder::k230 {

/* 硬件 VENC 的逐帧 MJPEG 编码器。
 *
 * 与 H.264 适配器的区别只有两点：payload 类型是 K_PT_JPEG、速率控制是
 * MJPEG_FIXQP（按画质档位固定量化）；每次 encode() 都产出一张完整 JPEG，
 * 因此它天然对应"逐帧 .jpg 文件"的录像格式，不需要 GOP / 码率控制。
 */
std::unique_ptr<IVideoEncoder> create_jpeg_encoder() noexcept;

} // namespace dart::recorder::k230
