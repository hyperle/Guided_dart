#pragma once

#include <array>
#include <cstddef>
#include <span>
#include <chrono>
#include <cstdint>
#include <string_view>

#include "recorder/encoding/video_encoder.hpp"

namespace dart::recorder {
enum class EventDecision : std::uint8_t {
    kAccepted,
    kDownsampled,
    kBusy,
    kStopped,
    kInvalidFrame,
    kTimedOut,
    kBufferFull,
    kWriteError,
};

class FrameEvent {
public:
    std::uint64_t input_index = 0;
    std::uint64_t source_sequence = 0;
    std::uint64_t source_pts = 0;
    std::int64_t received_us = 0;
    bool source_pts_timebase_validated = false;
    std::uint64_t image_index = 0;
    std::uint64_t file_offset = 0;
    std::uint64_t file_bytes = 0;
    EventDecision decision = EventDecision::kStopped;
    std::array<char, 48> image_name{};
};

using FrameEventSink = void (*)(const FrameEvent&, void*) noexcept;

enum class ImageFormat : std::uint8_t { kPgm, kPbm, kPng, kPngColor, kDbv, kPngStream, kH264, kJpeg };

// Views refer either to the held camera frame or to this encoder's workspace.
// They remain valid until the next encode/reset; borrowed_input retains the lease.
struct EncodedImage {
    std::span<const std::byte> header{};
    std::span<const std::byte> pixels{};
    std::uint32_t width = 0, height = 0, stride = 0;
    bool borrowed_input = false;
    bool valid() const noexcept { return !pixels.empty(); }
    std::size_t payload_bytes() const noexcept {
        return borrowed_input ? static_cast<std::size_t>(width) * height : pixels.size();
    }
    std::size_t size() const noexcept { return header.size() + payload_bytes(); }
};

class Config {
public:
    static constexpr std::uint64_t kMaxFileBytes = 500'000'000;
    static constexpr std::uint64_t kMaxStorageBytes = 2'000'000'000;
    static constexpr std::uint64_t kStorageReserveBytes = 64U * 1024U * 1024U;
    static constexpr std::uint32_t kImagesPerGroup = 32;
    static constexpr std::uint32_t kGroupsPerBucket = 32;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    /* Target images per second, sampled using the monotonic receipt timestamp.
     * Checked before queue availability; busy slots still drop without waiting. */
    std::uint32_t fps = 60;
    /* Discard input frames that wait this long before encoding starts.
     * Zero uses one target frame period (16,667 us at 60 FPS). */
    std::chrono::milliseconds frame_timeout{0};
    /* Total image bytes per session, including headers. Smaller caps are useful for
     * short runs; the 500 MB ceiling cannot be disabled or raised. */
    std::uint64_t max_file_bytes = kMaxFileBytes;
    /* Total used bytes on the output volume, including earlier sessions and
     * other files. Zero leaves only the physical free-space guard enabled.
     * dart_app applies the 2 GB ceiling to recordings under /data. */
    std::uint64_t max_storage_bytes = 0;
    /* Separate bounded metadata queue for one CSV row per enqueued submission; drops
     * are counted instead of blocking capture. */
    std::uint32_t event_slots = 512;
    /* Owned output slots, including the one currently being written. Full
     * buffers reject new inputs before encoding; existing frames stay FIFO. */
    std::uint32_t queue_slots = 32;
    /* Recheck free space at most this many images apart. Single-file formats
     * charge actual bytes; independent PNGs retain the conservative 2 MiB charge. */
    std::uint32_t storage_check_frames = 32;
    ImageFormat image_format = ImageFormat::kPgm;
    VideoEncoderFactory video_encoder_factory = nullptr;
    /* 逐帧 JPEG 用的硬件编码器工厂与画质档位（q_factor，1..99）。
     * 档案经验：这颗 VENC 的 q_factor 越大文件越小（20 → 约 218 KiB，
     * 30 → 约 52 KiB，1088×1280），所以"画质更好"要往小调。 */
    VideoEncoderFactory jpeg_encoder_factory = nullptr;
    std::uint32_t jpeg_quality = 20;
    std::uint8_t pbm_threshold = 128;
    std::string_view output_directory = "records";
    std::uint32_t keep_sessions = 0; /* 0 = never remove earlier sessions */
    FrameEventSink event_sink = nullptr;
    void* event_sink_context = nullptr;

    bool variable_record_size() const noexcept;
};

} // namespace dart::recorder
