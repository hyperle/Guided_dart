#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <new>
#include <span>
#include <vector>

#include "recorder/encoding/pixels.hpp"
#include "src/recorder/encode.hpp"
#include "src/recorder/record.hpp"

namespace dart::tests {

class RecorderColorTest final {
public:
    static void run() {
        primaries();
        luma_matches_canmv();
        still_formats_store_luma();
        video_receives_color();
    }

private:
    static constexpr std::uint32_t kWidth = 4, kHeight = 2;

    static std::uint16_t rgb565(unsigned r, unsigned g, unsigned b) {
        return static_cast<std::uint16_t>(((r & 0xF8U) << 8) | ((g & 0xFCU) << 3) | (b >> 3));
    }

    // Row-major RGB565 frame, little-endian words, with padded rows.
    struct Frame {
        static constexpr std::uint32_t kStride = kWidth * 2 + 6;
        std::array<std::byte, kStride * kHeight> bytes{};
        void set(std::uint32_t x, std::uint32_t y, std::uint16_t value) {
            bytes[y * kStride + 2 * x] = std::byte(value & 0xFFU);
            bytes[y * kStride + 2 * x + 1] = std::byte(value >> 8);
        }
        camera::FrameView view() const {
            camera::FrameView view{};
            view.pixels = bytes;
            view.width = kWidth;
            view.height = kHeight;
            view.stride = kStride;
            view.format = camera::PixelFormat::kRgb565;
            return view;
        }
    };

    static Frame solid(std::uint16_t value) {
        Frame frame{};
        for (std::uint32_t y = 0; y < kHeight; ++y)
            for (std::uint32_t x = 0; x < kWidth; ++x)
                frame.set(x, y, value);
        return frame;
    }

    // BT.601 limited range, 8-bit integer form: red 82/90/240, green 144/54/34, blue 41/240/110.
    static void primaries() {
        struct Case { std::uint16_t pixel; int y, u, v; };
        const Case cases[] = {
            {rgb565(255, 0, 0), 82, 90, 240}, {rgb565(0, 255, 0), 144, 54, 34},
            {rgb565(0, 0, 255), 41, 240, 110}, {rgb565(255, 255, 255), 235, 128, 128},
            {0, 16, 128, 128}};
        for (const auto& c : cases) {
            const Frame frame = solid(c.pixel);
            std::array<std::uint8_t, kWidth * kHeight> y{};
            std::array<std::uint8_t, kWidth * kHeight / 2> uv{};
            recorder::pixels::to_nv12(frame.view(), y.data(), kWidth, uv.data(), kWidth);
            for (const auto value : y)
                assert(value == c.y);
            for (std::uint32_t i = 0; i < uv.size(); i += 2) {
                assert(uv[i] == c.u);
                assert(uv[i + 1] == c.v);
            }
        }
        // A Y8 frame keeps its luma and gets neutral chroma.
        std::array<std::byte, kWidth * kHeight> gray{};
        for (std::size_t i = 0; i < gray.size(); ++i)
            gray[i] = std::byte(i * 30);
        camera::FrameView view{};
        view.pixels = gray;
        view.width = kWidth;
        view.height = kHeight;
        view.stride = kWidth;
        std::array<std::uint8_t, kWidth * kHeight> y{};
        std::array<std::uint8_t, kWidth * kHeight / 2> uv{};
        recorder::pixels::to_nv12(view, y.data(), kWidth, uv.data(), kWidth);
        for (std::size_t i = 0; i < y.size(); ++i)
            assert(y[i] == std::to_integer<std::uint8_t>(gray[i]));
        for (const auto value : uv)
            assert(value == 128);
    }

    static void luma_matches_canmv() {
        Frame frame{};
        const unsigned values[][3] = {{255, 0, 0}, {0, 255, 0}, {0, 0, 255}, {255, 255, 255},
                                      {0, 0, 0}, {200, 100, 50}, {17, 230, 99}, {128, 128, 128}};
        for (std::uint32_t i = 0; i < kWidth * kHeight; ++i)
            frame.set(i % kWidth, i / kWidth, rgb565(values[i][0], values[i][1], values[i][2]));
        std::array<std::byte, kWidth * kHeight> luma{};
        recorder::pixels::to_luma(frame.view(), luma.data());
        for (std::uint32_t i = 0; i < kWidth * kHeight; ++i) {
            // CanMV: expand 5/6/5 bits by replication, then (38R + 75G + 15B) >> 7.
            const unsigned r5 = values[i][0] >> 3, g6 = values[i][1] >> 2, b5 = values[i][2] >> 3;
            const unsigned r = (r5 << 3) | (r5 >> 2), g = (g6 << 2) | (g6 >> 4), b = (b5 << 3) | (b5 >> 2);
            assert(std::to_integer<unsigned>(luma[i]) == ((r * 38 + g * 75 + b * 15) >> 7));
        }
    }

    static void still_formats_store_luma() {
        recorder::Config config{};
        config.width = kWidth;
        config.height = kHeight;
        config.image_format = recorder::ImageFormat::kPgm;
        recorder::Encoder encoder{config};
        assert(encoder.prepare());
        const Frame frame = solid(rgb565(255, 255, 255));
        assert(encoder.valid_view(frame.view()));
        assert(recorder::Record{config}.valid_view(frame.view()));
        const auto image = encoder.encode(frame.view());
        assert(image.valid() && !image.borrowed_input);
        assert(image.pixels.size() == kWidth * kHeight && image.size() == encoder.record_bytes());
        for (const auto value : image.pixels)
            assert(std::to_integer<unsigned>(value) == 255U);
    }

    class FakeVideo final : public recorder::IVideoEncoder {
    public:
        static inline camera::PixelFormat seen = camera::PixelFormat::kY8;
        static inline std::uint16_t first = 0;
        bool prepare(std::uint32_t, std::uint32_t, std::uint32_t) noexcept override { return true; }
        std::size_t max_output_bytes() const noexcept override { return 16; }
        bool reset() noexcept override { return true; }
        std::span<const std::byte> encode(const camera::FrameView& frame) noexcept override {
            seen = frame.format;
            first = static_cast<std::uint16_t>(std::to_integer<unsigned>(frame.row(0)[0])
                                               | (std::to_integer<unsigned>(frame.row(0)[1]) << 8));
            return {output_.data(), output_.size()};
        }
    private:
        std::array<std::byte, 4> output_{};
    };

    static void video_receives_color() {
        recorder::Config config{};
        config.width = kWidth;
        config.height = kHeight;
        config.image_format = recorder::ImageFormat::kH264;
        config.video_encoder_factory = []() noexcept -> std::unique_ptr<recorder::IVideoEncoder> {
            return std::unique_ptr<recorder::IVideoEncoder>{new (std::nothrow) FakeVideo};
        };
        recorder::Encoder encoder{config};
        assert(encoder.prepare());
        const Frame frame = solid(rgb565(255, 0, 0));
        const auto image = encoder.encode(frame.view());
        assert(image.valid());
        assert(FakeVideo::seen == camera::PixelFormat::kRgb565 && FakeVideo::first == 0xF800U);
    }
};

} // namespace dart::tests

int main() { dart::tests::RecorderColorTest::run(); }
