/* venc_2d —— 录像链路 2D 硬件转换探针（CSC → VENC 直接编码）
 *
 * 问题（方案二）：录像线程拿到的帧是 RGB565（相机 2D 输出），当前 encoder 用
 * CPU 做 RGB565→NV12（1080×1280 约 9.2 ms/帧）。目标改由硬件 2D 在录像线程里
 * 完成转换，再把 2D 输出块直接交给 VENC 编码，CPU 转换时间降为 0。
 *
 * 板端结论（2026-11-29 第一轮）：
 *   - NONAI_2D CSC 接受 RGB565 输入，输出 PIXEL_FORMAT_YUV_SEMIPLANAR_420；
 *   - 但输出 stride=1080（密集行宽），不是 VENC 推导所需的 16 对齐 1088。
 * 因此本探针验证两条候选路径：
 *
 *   路径 A（--mode csc，默认）：独立 2D 的 send→get，把 YUV420 帧再手动送 VENC。
 *     --pad-width 把输入帧描述成 1088 宽（stride 2176），让 2D 输出 stride=1088，
 *     与编码通道 pic_width 对齐。
 *   路径 B（--mode attach2d）：VENC 编码通道 attach_2d + CSC 参数，send_frame
 *     直接送 RGB565 帧，由 VENC 内部 2D 转 NV12 再编码（零拷贝，最理想）。
 *
 * 判据：RESULT 行；enc_ok=frames 表示路径成立，并给出转换与编码耗时。
 *
 * 用法（板端 msh）：
 *   /sdcard/app/board_venc_2d                         路径 A，RGB565 输入
 *   /sdcard/app/board_venc_2d --pad-width             路径 A，输入按 1088 宽
 *   /sdcard/app/board_venc_2d --mode attach2d         路径 B（VENC 内部 2D CSC）
 *   /sdcard/app/board_venc_2d --input rgb888          输入 RGB888（路径 B 备用）
 *   /sdcard/app/board_venc_2d --dst i420              路径 A 输出 YUV420P
 *   /sdcard/app/board_venc_2d --frames 10
 */

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include <unistd.h>

#include "k_module.h"
#include "k_nonai_2d_comm.h"
#include "k_sys_comm.h"
#include "k_vb_comm.h"
#include "k_venc_comm.h"
#include "k_video_comm.h"
#include "mpi_nonai_2d_api.h"
#include "mpi_sys_api.h"
#include "mpi_vb_api.h"
#include "mpi_venc_api.h"

namespace {

using Clock = std::chrono::steady_clock;

constexpr std::uint32_t kWidth = 1080;
constexpr std::uint32_t kHeight = 1280;
/* 输入行按 16 像素对齐（相机 2D 输出与 VICAP 的输出都按这个约束）。 */
constexpr std::uint32_t kPitchPixels = (kWidth + 15U) & ~15U;
constexpr std::size_t kMaxJpegBytes = 512U * 1024U;
constexpr std::uint32_t kStreamBlocks = 4U;

std::uint32_t align_page(std::size_t bytes) noexcept {
    constexpr std::size_t kPage = 4096U;
    return static_cast<std::uint32_t>((bytes + kPage - 1U) & ~(kPage - 1U));
}

double ms_since(Clock::time_point begin) noexcept {
    return std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
}

struct Timing {
    std::vector<double> samples;
    void add(double ms) { samples.push_back(ms); }
    double mean() const noexcept {
        double total = 0.0;
        for (const double value : samples) total += value;
        return samples.empty() ? 0.0 : total / static_cast<double>(samples.size());
    }
    double max() const noexcept {
        double worst = 0.0;
        for (const double value : samples) worst = std::max(worst, value);
        return worst;
    }
};

struct Rng {
    std::uint32_t state = 0x12345678U;
    std::uint32_t next() noexcept {
        state ^= state << 13U;
        state ^= state >> 17U;
        state ^= state << 5U;
        return state;
    }
    int noise(int amplitude) noexcept {
        if (amplitude <= 0) return 0;
        return static_cast<int>(next() % static_cast<unsigned>(2 * amplitude + 1)) - amplitude;
    }
};

/* 合成一帧输入（渐变 + 小噪声），按 width 列填充；stride 之外的行尾保持原样。 */
void fill_input(std::uint8_t* pixels, std::uint32_t stride, std::uint32_t width,
                bool rgb888) noexcept {
    Rng rng{};
    for (std::uint32_t y = 0; y < kHeight; ++y) {
        auto* row = pixels + static_cast<std::size_t>(y) * stride;
        for (std::uint32_t x = 0; x < width; ++x) {
            const int jitter = rng.noise(2);
            const int r = std::clamp(static_cast<int>(x * 255U / kWidth) + jitter, 0, 255);
            const int g = std::clamp(static_cast<int>(y * 255U / kHeight) + jitter, 0, 255);
            const int b = std::clamp(32 + jitter * 3, 0, 255);
            if (rgb888) {
                row[x * 3U + 0U] = static_cast<std::uint8_t>(r);
                row[x * 3U + 1U] = static_cast<std::uint8_t>(g);
                row[x * 3U + 2U] = static_cast<std::uint8_t>(b);
            } else {
                const auto r5 = static_cast<std::uint16_t>(r >> 3U);
                const auto g6 = static_cast<std::uint16_t>(g >> 2U);
                const auto b5 = static_cast<std::uint16_t>(b >> 3U);
                const auto value = static_cast<std::uint16_t>((r5 << 11U) | (g6 << 5U) | b5);
                row[x * 2U + 0U] = static_cast<std::uint8_t>(value & 0xFFU);
                row[x * 2U + 1U] = static_cast<std::uint8_t>(value >> 8U);
            }
        }
    }
}

bool le16_format = false;
bool rgb888_input = false;
bool i420_output = false;
bool pad_width = false;
bool attach_2d = false;
bool dst_rgb565 = false;
bool in_stride_override = false;
std::uint32_t in_stride_value = 0;

int run(int frames) noexcept {
    const std::uint32_t source_width = pad_width ? kPitchPixels : kWidth;
    const k_u32 in_stride = in_stride_override
        ? in_stride_value
        : (rgb888_input ? kPitchPixels * 3U : kPitchPixels * 2U);
    const std::size_t in_bytes = align_page(static_cast<std::size_t>(in_stride) * kHeight);
    const std::size_t out_bytes =
        align_page(static_cast<std::size_t>(kPitchPixels) * kHeight * 3U / 2U);

    /* ---- VB 初始化（进程级） ---- */
    k_vb_config vb{};
    vb.max_pool_cnt = 64;
    if (kd_mpi_vb_set_config(&vb) != 0 || kd_mpi_vb_init() != 0) {
        std::printf("LEVEL=ERROR stage=vb_init\n");
        return 1;
    }

    auto cleanup = [&](k_u32 chn_2d, k_u32 chn_venc, std::int32_t in_pool,
                       std::int32_t out_pool, std::int32_t stream_pool,
                       k_vb_blk_handle in_block) noexcept {
        if (chn_2d != 0xFFFFFFFFU) {
            (void)kd_mpi_nonai_2d_stop_chn(chn_2d);
            (void)kd_mpi_nonai_2d_detach_vb_pool(chn_2d);
            (void)kd_mpi_nonai_2d_destroy_chn(chn_2d);
            (void)kd_mpi_nonai_2d_release_chn(chn_2d);
        }
        if (chn_venc != 0xFFFFFFFFU) {
            (void)kd_mpi_venc_stop_chn(chn_venc);
            (void)kd_mpi_venc_destroy_chn(chn_venc);
            (void)kd_mpi_venc_release_chn(chn_venc);
        }
        if (in_block != VB_INVALID_HANDLE) (void)kd_mpi_vb_release_block(in_block);
        if (stream_pool >= 0) (void)kd_mpi_vb_destory_pool(static_cast<k_u32>(stream_pool));
        if (out_pool >= 0) (void)kd_mpi_vb_destory_pool(static_cast<k_u32>(out_pool));
        if (in_pool >= 0) (void)kd_mpi_vb_destory_pool(static_cast<k_u32>(in_pool));
        (void)kd_mpi_vb_exit();
    };

    /* ---- 输入帧池（CPU 写、2D/VENC 读） ---- */
    k_vb_pool_config in_config{};
    in_config.blk_cnt = 2;
    in_config.blk_size = in_bytes;
    in_config.mode = VB_REMAP_MODE_CACHED;
    const std::int32_t in_pool = kd_mpi_vb_create_pool(&in_config);
    if (in_pool < 0) {
        std::printf("LEVEL=ERROR stage=in_pool rc=%d\n", in_pool);
        cleanup(0xFFFFFFFFU, 0xFFFFFFFFU, -1, -1, -1, VB_INVALID_HANDLE);
        return 1;
    }
    const k_vb_blk_handle in_block =
        kd_mpi_vb_get_block(static_cast<k_u32>(in_pool), in_bytes, nullptr);
    if (in_block == VB_INVALID_HANDLE) {
        std::printf("LEVEL=ERROR stage=in_block\n");
        cleanup(0xFFFFFFFFU, 0xFFFFFFFFU, in_pool, -1, -1, VB_INVALID_HANDLE);
        return 1;
    }
    const std::uint64_t in_phys = kd_mpi_vb_handle_to_phyaddr(in_block);
    void* const in_virt =
        in_phys != 0 ? kd_mpi_sys_mmap_cached(in_phys, in_bytes) : nullptr;
    if (in_virt == nullptr || in_virt == reinterpret_cast<void*>(-1)) {
        std::printf("LEVEL=ERROR stage=in_map\n");
        cleanup(0xFFFFFFFFU, 0xFFFFFFFFU, in_pool, -1, -1, in_block);
        return 1;
    }
    fill_input(static_cast<std::uint8_t*>(in_virt), in_stride, source_width, rgb888_input);
    if (kd_mpi_sys_mmz_flush_cache(in_phys, in_virt, in_bytes) != 0) {
        std::printf("LEVEL=ERROR stage=in_flush\n");
        cleanup(0xFFFFFFFFU, 0xFFFFFFFFU, in_pool, -1, -1, in_block);
        return 1;
    }

    /* ---- 2D 输出池（路径 A 用） ---- */
    std::int32_t out_pool = -1;
    if (!attach_2d) {
        k_vb_pool_config out_config{};
        out_config.blk_cnt = 4;
        out_config.blk_size = out_bytes;
        out_config.mode = VB_REMAP_MODE_NOCACHE;
        out_pool = kd_mpi_vb_create_pool(&out_config);
        if (out_pool < 0) {
            std::printf("LEVEL=ERROR stage=out_pool rc=%d\n", out_pool);
            cleanup(0xFFFFFFFFU, 0xFFFFFFFFU, in_pool, -1, -1, in_block);
            return 1;
        }
    }

    /* ---- 路径 A：独立 NONAI_2D CSC 通道 ---- */
    k_u32 chn_2d = 0xFFFFFFFFU;
    k_u32 coded_width = kPitchPixels;
    k_video_frame_info in_frame{};
    in_frame.mod_id = K_ID_NONAI_2D;
    in_frame.pool_id = static_cast<k_u32>(in_pool);
    in_frame.v_frame.width = source_width;
    in_frame.v_frame.height = kHeight;
    in_frame.v_frame.stride[0] = in_stride;
    in_frame.v_frame.phys_addr[0] = in_phys;
    in_frame.v_frame.virt_addr[0] = reinterpret_cast<k_u64>(in_virt);
    if (rgb888_input) {
        in_frame.v_frame.pixel_format = PIXEL_FORMAT_RGB_888;
    } else {
        in_frame.v_frame.pixel_format = le16_format ? PIXEL_FORMAT_RGB_565_LE : PIXEL_FORMAT_RGB_565;
    }
    if (!attach_2d) {
        if (kd_mpi_nonai_2d_request_chn(&chn_2d) != 0) {
            std::printf("LEVEL=ERROR stage=2d_request\n");
            cleanup(0xFFFFFFFFU, 0xFFFFFFFFU, in_pool, out_pool, -1, in_block);
            return 1;
        }
        std::printf("LEVEL=INFO stage=2d_request chn=%u\n", chn_2d);
        if (kd_mpi_nonai_2d_attach_vb_pool(chn_2d, static_cast<k_u32>(out_pool)) != 0) {
            std::printf("LEVEL=ERROR stage=2d_attach_pool\n");
            cleanup(chn_2d, 0xFFFFFFFFU, in_pool, out_pool, -1, in_block);
            return 1;
        }
        k_nonai_2d_chn_attr attr_2d{};
        attr_2d.mode = K_NONAI_2D_CALC_MODE_CSC;
        attr_2d.dst_fmt = dst_rgb565 ? PIXEL_FORMAT_RGB_565
                                    : (i420_output ? PIXEL_FORMAT_YVU_PLANAR_420
                                                   : PIXEL_FORMAT_YUV_SEMIPLANAR_420);
        if (kd_mpi_nonai_2d_create_chn(chn_2d, &attr_2d) != 0) {
            std::printf("LEVEL=ERROR stage=2d_create\n");
            cleanup(chn_2d, 0xFFFFFFFFU, in_pool, out_pool, -1, in_block);
            return 1;
        }
        if (kd_mpi_nonai_2d_start_chn(chn_2d) != 0) {
            std::printf("LEVEL=ERROR stage=2d_start\n");
            cleanup(chn_2d, 0xFFFFFFFFU, in_pool, out_pool, -1, in_block);
            return 1;
        }

        /* 预跑一帧：拿到 2D 输出的真实几何（stride 决定编码通道 pic_width）。 */
        k_video_frame_info probe_out{};
        const int sent = kd_mpi_nonai_2d_send_frame(chn_2d, &in_frame, 1000);
        if (sent != 0) {
            std::printf("LEVEL=ERROR stage=2d_send_probe rc=%d\n", sent);
            cleanup(chn_2d, 0xFFFFFFFFU, in_pool, out_pool, -1, in_block);
            return 1;
        }
        const int got = kd_mpi_nonai_2d_get_frame(chn_2d, &probe_out, 1000);
        if (got != 0) {
            std::printf("LEVEL=ERROR stage=2d_get_probe rc=%d\n", got);
            cleanup(chn_2d, 0xFFFFFFFFU, in_pool, out_pool, -1, in_block);
            return 1;
        }
        const auto& pv = probe_out.v_frame;
        std::printf(
            "LEVEL=INFO stage=2d_probe fmt=%d w=%u h=%u stride0=%u stride1=%u phys0=0x%llx "
            "phys1=0x%llx pool=%u\n",
            static_cast<int>(pv.pixel_format), pv.width, pv.height, pv.stride[0], pv.stride[1],
            static_cast<unsigned long long>(pv.phys_addr[0]),
            static_cast<unsigned long long>(pv.phys_addr[1]), probe_out.pool_id);
        const bool format_ok = dst_rgb565
            ? (pv.pixel_format == PIXEL_FORMAT_RGB_565 || pv.pixel_format == PIXEL_FORMAT_RGB_565_LE)
            : (pv.pixel_format == PIXEL_FORMAT_YUV_SEMIPLANAR_420
               || pv.pixel_format == PIXEL_FORMAT_YVU_PLANAR_420);
        std::printf(
            "INFO 2d_out dst_rgb565=%d fmt=%d w=%u stride0=%u\n", dst_rgb565 ? 1 : 0,
            static_cast<int>(pv.pixel_format), pv.width, pv.stride[0]);
        if (!format_ok || pv.stride[0] < kWidth) {
            std::printf(
                "LEVEL=ERROR stage=2d_output_format format_ok=%d stride0=%u\n",
                format_ok ? 1 : 0, pv.stride[0]);
            (void)kd_mpi_nonai_2d_release_frame(chn_2d, &probe_out);
            cleanup(chn_2d, 0xFFFFFFFFU, in_pool, out_pool, -1, in_block);
            return 1;
        }
        coded_width = pv.stride[0];
        std::printf("INFO coded_width=%u (input_width=%u pad=%d)\n", coded_width,
                    source_width, pad_width ? 1 : 0);
        (void)kd_mpi_nonai_2d_release_frame(chn_2d, &probe_out);
    }

    /* ---- VENC MJPEG 编码通道 ---- */
    k_u32 chn_venc = 0xFFFFFFFFU;
    if (kd_mpi_venc_request_chn(&chn_venc) != 0) {
        std::printf("LEVEL=ERROR stage=venc_request\n");
        cleanup(chn_2d, 0xFFFFFFFFU, in_pool, out_pool, -1, in_block);
        return 1;
    }
    std::printf("LEVEL=INFO stage=venc_request chn=%u coded_width=%u\n", chn_venc, coded_width);
    k_vb_pool_config stream_config{};
    stream_config.blk_cnt = kStreamBlocks;
    stream_config.blk_size = align_page(kMaxJpegBytes);
    stream_config.mode = VB_REMAP_MODE_NOCACHE;
    const std::int32_t stream_pool = kd_mpi_vb_create_pool(&stream_config);
    if (stream_pool < 0 || kd_mpi_venc_attach_vb_pool(chn_venc, static_cast<k_u32>(stream_pool)) != 0) {
        std::printf("LEVEL=ERROR stage=stream_pool\n");
        cleanup(chn_2d, chn_venc, in_pool, out_pool, stream_pool, in_block);
        return 1;
    }
    k_venc_chn_attr vattr{};
    vattr.venc_attr.type = K_PT_JPEG;
    vattr.venc_attr.profile = VENC_PROFILE_NONE;
    vattr.venc_attr.pic_width = coded_width;
    vattr.venc_attr.pic_height = kHeight;
    vattr.rc_attr.rc_mode = K_VENC_RC_MODE_MJPEG_FIXQP;
    vattr.rc_attr.mjpeg_fixqp.src_frame_rate = 30;
    vattr.rc_attr.mjpeg_fixqp.dst_frame_rate = 30;
    vattr.rc_attr.mjpeg_fixqp.q_factor = 20;
    if (kd_mpi_venc_create_chn(chn_venc, &vattr) != 0) {
        std::printf("LEVEL=ERROR stage=venc_create\n");
        cleanup(chn_2d, chn_venc, in_pool, out_pool, stream_pool, in_block);
        return 1;
    }
    if (attach_2d) {
        /* 路径 B：编码通道挂 2D，CSC 参数由本通道解释，输入帧保持原格式。 */
        const int att = kd_mpi_venc_attach_2d(chn_venc);
        const int mode = kd_mpi_venc_set_2d_mode(chn_venc, K_VENC_2D_CALC_MODE_CSC);
        k_venc_2d_csc_attr csc{};
        csc.dst_fmt = K_VENC_2D_SRC_DST_FMT_YUV420_NV12;
        const int param = kd_mpi_venc_set_2d_csc_param(chn_venc, &csc);
        std::printf("LEVEL=INFO stage=venc_2d attach=%d mode=%d param=%d\n", att, mode, param);
        if (att != 0 || mode != 0 || param != 0) {
            std::printf("LEVEL=ERROR stage=venc_2d_setup\n");
            cleanup(chn_2d, chn_venc, in_pool, out_pool, stream_pool, in_block);
            return 1;
        }
    }
    if (kd_mpi_venc_start_chn(chn_venc) != 0) {
        std::printf("LEVEL=ERROR stage=venc_start\n");
        cleanup(chn_2d, chn_venc, in_pool, out_pool, stream_pool, in_block);
        return 1;
    }

    /* ---- 正式循环 ---- */
    Timing t_2d, t_enc;
    std::size_t total_bytes = 0;
    int enc_ok = 0;
    bool failed = false;
    for (int index = 0; index < frames; ++index) {
        if (kd_mpi_sys_mmz_flush_cache(in_phys, in_virt, in_bytes) != 0) {
            std::printf("LEVEL=ERROR stage=flush frame=%d\n", index);
            failed = true;
            break;
        }
        double t2d = 0.0;
        k_video_frame_info out{};
        const auto begin = Clock::now();
        if (attach_2d) {
            /* 路径 B：直接送原始帧，VENC 内部 2D 做 CSC。 */
            out.mod_id = K_ID_VENC;
            out.pool_id = static_cast<k_u32>(in_pool);
            out.v_frame = in_frame.v_frame;
            t2d = ms_since(begin);
        } else {
            if (kd_mpi_nonai_2d_send_frame(chn_2d, &in_frame, 1000) != 0) {
                std::printf("LEVEL=ERROR stage=2d_send frame=%d\n", index);
                failed = true;
                break;
            }
            if (kd_mpi_nonai_2d_get_frame(chn_2d, &out, 1000) != 0) {
                std::printf("LEVEL=ERROR stage=2d_get frame=%d\n", index);
                failed = true;
                break;
            }
            t2d = ms_since(begin);
        }

        const auto enc_begin = Clock::now();
        const int sent = kd_mpi_venc_send_frame(chn_venc, &out, 200);
        std::size_t bytes = 0;
        if (sent != 0) {
            std::printf("LEVEL=ERROR stage=venc_send frame=%d rc=%d\n", index, sent);
        } else {
            for (unsigned batch = 0; batch < 8; ++batch) {
                k_venc_chn_status status{};
                if (kd_mpi_venc_query_status(chn_venc, &status) != 0) break;
                std::array<k_venc_pack, 32> packs{};
                const k_u32 count = status.cur_packs != 0 ? status.cur_packs : 1U;
                if (count > packs.size()) break;
                k_venc_stream stream{packs.data(), count};
                if (kd_mpi_venc_get_stream(chn_venc, &stream, 200) != 0) break;
                bool ok = stream.pack_cnt <= packs.size();
                for (k_u32 i = 0; ok && i < stream.pack_cnt; ++i) {
                    const auto& pack = packs[i];
                    void* data = kd_mpi_sys_mmap(pack.phys_addr, pack.len);
                    if (data == nullptr || data == reinterpret_cast<void*>(-1)) {
                        ok = false;
                        break;
                    }
                    bytes += pack.len;
                    if (kd_mpi_sys_munmap(data, pack.len) != 0) ok = false;
                }
                (void)kd_mpi_venc_release_stream(chn_venc, &stream);
                if (!ok) break;
                if (bytes != 0) break;
            }
        }
        const double tenc = ms_since(enc_begin);
        if (!attach_2d) (void)kd_mpi_nonai_2d_release_frame(chn_2d, &out);

        t_2d.add(t2d);
        if (sent == 0 && bytes != 0) {
            t_enc.add(tenc);
            total_bytes += bytes;
            ++enc_ok;
        }
        std::printf(
            "LEVEL=INFO stage=frame index=%d t_2d_ms=%.2f t_enc_ms=%.2f bytes=%zu\n", index,
            t2d, tenc, bytes);
    }

    const double mean_ms = t_2d.mean();
    std::printf(
        "RESULT mode=%s input=%s dst=%s pad=%d frames=%d 2d_mean_ms=%.2f 2d_max_ms=%.2f "
        "enc_mean_ms=%.2f enc_max_ms=%.2f frame_bytes=%zu enc_ok=%d fps_2d_limit=%.1f "
        "coded_width=%u in_stride=%u\n",
        attach_2d ? "attach2d" : "csc", rgb888_input ? "rgb888" : "rgb565",
        dst_rgb565 ? "rgb565" : (i420_output ? "i420" : "nv12"), pad_width ? 1 : 0, frames, mean_ms, t_2d.max(),
        t_enc.mean(), t_enc.max(),
        enc_ok != 0 ? total_bytes / static_cast<std::size_t>(enc_ok) : 0U, enc_ok,
        mean_ms > 0.0 ? 1000.0 / mean_ms : 0.0, coded_width, in_stride);

    cleanup(chn_2d, chn_venc, in_pool, out_pool, stream_pool, in_block);
    return failed ? 2 : (enc_ok == frames ? 0 : 3);
}

} // namespace

int main(int argc, char** argv) noexcept {
    int frames = 6;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--mode") == 0 && i + 1 < argc) {
            attach_2d = std::strcmp(argv[++i], "attach2d") == 0;
        } else if (std::strcmp(argv[i], "--input") == 0 && i + 1 < argc) {
            rgb888_input = std::strcmp(argv[++i], "rgb888") == 0;
        } else if (std::strcmp(argv[i], "--le") == 0) {
            le16_format = true;
        } else if (std::strcmp(argv[i], "--dst") == 0 && i + 1 < argc) {
            const char* dst = argv[++i];
            dst_rgb565 = std::strcmp(dst, "rgb565") == 0;
            i420_output = std::strcmp(dst, "i420") == 0;
        } else if (std::strcmp(argv[i], "--pad-width") == 0) {
            pad_width = true;
        } else if (std::strcmp(argv[i], "--in-stride") == 0 && i + 1 < argc) {
            in_stride_value = static_cast<std::uint32_t>(std::atoi(argv[++i]));
            in_stride_override = in_stride_value != 0;
        } else if (std::strcmp(argv[i], "--frames") == 0 && i + 1 < argc) {
            frames = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "-h") == 0 || std::strcmp(argv[i], "--help") == 0) {
            std::printf(
                "usage: %s [--mode csc|attach2d] [--input rgb565|rgb888] [--le] "
                "[--dst nv12|i420] [--pad-width] [--frames N]\n",
                argv[0]);
            return 0;
        }
    }
    if (frames <= 0) frames = 1;
    return run(frames);
}
