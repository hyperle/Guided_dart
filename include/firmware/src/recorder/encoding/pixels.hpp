#pragma once

#include <cstddef>
#include <cstdint>

#include "camera/frame_view.hpp"

namespace dart::recorder::pixels {

// Color camera frames reach the recorder as RGB565 (camera/frame_view.hpp).
// Both conversions read any valid view and write dense output; the caller
// owns the buffers. RGB565 channels expand by bit replication, as in CanMV.

// 8-bit full-range luma, CanMV's COLOR_RGB888_TO_Y: (38R + 75G + 15B) >> 7.
// `luma` receives width * height bytes. Y8 views are copied row by row.
void to_luma(const camera::FrameView& view, std::byte* luma) noexcept;

// NV12 for the hardware encoder: BT.601 limited-range Y plane and an
// interleaved Cb/Cr plane averaged over each 2x2 block. Width and height must
// be even. Y8 views produce neutral chroma (128).
void to_nv12(const camera::FrameView& view, std::uint8_t* y, std::uint32_t y_stride,
             std::uint8_t* uv, std::uint32_t uv_stride) noexcept;

} // namespace dart::recorder::pixels
