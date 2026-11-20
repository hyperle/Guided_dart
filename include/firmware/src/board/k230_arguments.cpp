#include "board/k230_arguments.hpp"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <expected>
#include <string>
#include <string_view>
#include <utility>

namespace dart::board {

std::expected<Arguments, int> Arguments::parse(int argc, char* argv[]) {
    Arguments result{};
    const app::ArgumentExtension extension{&result.camera, parse_camera, camera_usage};
    auto application = app::parse_args(argc, argv, extension);
    if (!application)
        return std::unexpected(application.error());
    result.application = std::move(*application);
    return result;
}

std::expected<bool, int> Arguments::parse_camera(
    void* context, int argc, char* argv[], int& index) noexcept {
    auto& config = *static_cast<CameraConfig*>(context);
    const std::string_view option{argv[index]};
    if (option == "--ae") {
        std::fprintf(stderr, "%s: 当前相机后端只支持固定曝光（--exp/--gain）\n", argv[0]);
        return std::unexpected(2);
    }
    if (option != "--exp" && option != "--gain" && option != "--raw-layout"
        && option != "--camera-format" && option != "--camera-size")
        return false;
    if (index + 1 >= argc) {
        std::fprintf(stderr, "%s: %.*s 缺少参数\n", argv[0],
                     static_cast<int>(option.size()), option.data());
        return std::unexpected(2);
    }
    const std::string_view value{argv[++index]};
    if (option == "--exp") {
        const auto lines = app::parse_int(value);
        if (lines < 0 || lines > UINT32_MAX) {
            std::fprintf(stderr, "%s: --exp 需要非负整数行数\n", argv[0]);
            return std::unexpected(2);
        }
        config.initial_exposure_lines = static_cast<std::uint32_t>(lines);
        return true;
    }
    if (option == "--gain") {
        const std::string text{value};
        char* end = nullptr;
        const double gain = std::strtod(text.c_str(), &end);
        if (text.empty() || end != text.c_str() + text.size() || !(gain == 0.0 || gain >= 1.0)
            || gain > 64.0) {
            std::fprintf(stderr, "%s: --gain 需要 0（保留传感器增益）或 1..64 的倍数\n", argv[0]);
            return std::unexpected(2);
        }
        config.analog_gain_milli = static_cast<std::uint32_t>(gain * 1000.0 + 0.5);
        return true;
    }
    if (option == "--camera-format") {
        using Format = dart::camera::k230::OutputFormat;
        if (value == "auto")
            config.output_format = Format::kAuto;
        else if (value == "rgb565")
            config.output_format = Format::kRgb565;
        else if (value == "y8")
            config.output_format = Format::kY8;
        else {
            std::fprintf(stderr, "%s: --camera-format 需要 auto|rgb565|y8\n", argv[0]);
            return std::unexpected(2);
        }
        return true;
    }
    if (option == "--camera-size") {
        if (value == "auto") {
            config.output_width = config.output_height = 0;
            return true;
        }
        const auto separator = value.find('x');
        const auto width = separator == std::string_view::npos ? -1 : app::parse_int(value.substr(0, separator));
        const auto height = separator == std::string_view::npos ? -1 : app::parse_int(value.substr(separator + 1));
        // The camera validates the geometry against the sensor at init.
        if (width <= 0 || height <= 0 || width > 3840 || height > 2160) {
            std::fprintf(stderr, "%s: --camera-size 需要 auto 或 宽x高，例如 1080x1280\n", argv[0]);
            return std::unexpected(2);
        }
        config.output_width = static_cast<std::uint32_t>(width);
        config.output_height = static_cast<std::uint32_t>(height);
        return true;
    }
    using Layout = dart::camera::k230::Raw10Layout;
    if (value == "le16-lsb")
        config.raw10_layout = Layout::kLe16Lsb;
    else if (value == "le16-msb")
        config.raw10_layout = Layout::kLe16Msb;
    else if (value == "mipi10")
        config.raw10_layout = Layout::kMipi;
    else if (value == "packed10-lsb")
        config.raw10_layout = Layout::kPackedLsb;
    else {
        std::fprintf(stderr, "%s: --raw-layout 需要 packed10-lsb|le16-lsb|le16-msb|mipi10\n",
                     argv[0]);
        return std::unexpected(2);
    }
    return true;
}

void Arguments::camera_usage() noexcept {
    std::printf("  --exp LINES      固定曝光行数（默认 400；0 保留传感器初始曝光）\n");
    std::printf("                   SC132GS 1080x1280@120：1 行约 6.17 us，上限 1342 行\n");
    std::printf("  --gain X         SC132GS 模拟增益倍数 1..28.5（默认 0 保留传感器增益）\n");
    std::printf("  --camera-format F auto（默认：SC132GS 为 ISP 彩色 rgb565，SC038HGS 为 y8）|rgb565|y8\n");
    std::printf("  --camera-size S  auto（默认：SC132GS 全视场缩放到 480x640）| 宽x高；1080x1280 为原生\n");
    std::printf("                   原生录 h264 时每个写盘槽约 2.8 MB，需 --rec-queue 8 左右\n");
    std::printf("  --raw-layout F   packed10-lsb（默认，K230 实板验证）\n");
}

} // namespace dart::board
