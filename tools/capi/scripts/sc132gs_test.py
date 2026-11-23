"""SC132GS 采集/预览/取色测试（工具侧 C 封装版）；在 CanMV IDE 中运行。

相机不再经过 CanMV 的 `sensor` 模块，而是调用 `dart`（tools/capi 的 C 封装），
因此几何与格式与 `dart_app` 完全一致：RGB565、1080×1280、行跨度 2176 字节。

与旧脚本的差异，全部是能力取舍而不是口味：

1. **曝光单位是行数**（`dart_app --exposure` 同义），增益用 milli（1000 = 1.0x）。
   业务层的曝光接口只有行数，微秒换算需要 ISP 单行曝光时间，本封装不提供。
2. **预览走 `Display.show_image`**，不是旧脚本的 `bind_layer(chn=2)`。后者需要固件
   媒体图的源描述符，只有 CanMV 自己的 `sensor` 模块能生产；我们的通道在 C 封装里。
3. **图像宽度按 `stride // 2`（1088）**，因为 `image.Image` 没有 stride 字段；
   右侧 8 列是 ISP 行尾填充，绘制时遮黑，统计与选区一律限制在可见宽度 1080 内。
4. **不含**：检测（按约定不进 C 封装）、RAW10 检查（相机是 ONLINE 模式，RAW
   不落 DDR）、H.264 存图（需要第二路 YUV 通道）、I2C/芯片 ID 诊断。

保留：实时预览、两点取色（触摸或终端键）、Lab 统计与阈值输出、ISP 输出监视。
"""

import json
import math
import os
import time

import dart
import image
from media.display import Display

# ---------------- 运行前修改这一段 ----------------

EXPOSURE_LINES = 400             # 行数；0 表示保留驱动初始化值
GAIN_MILLI = 1000                # 1000 = 1.0x，上限 28546
FRAME_TIMEOUT_MS = 1000
ACQUIRE_TIMEOUT_MS = 200

PREVIEW_ENABLED = True
PREVIEW_FPS = 10                 # 预览上限；每次预览都要把整帧拷进 VO 层
TEST_SECONDS = 1200              # 0 表示一直跑到 IDE 停止

OUTPUT_MONITOR_ENABLED = False   # 每帧打印 ISP 输出中央四分之一的 Lab 均值

COLOR_SAMPLING_ENABLED = True
COLOR_ROI = None                 # (x, y, w, h)，坐标基于可见区域；None 用两点点击
COLOR_SAMPLE_FRAMES = 30         # 选区确认后继续采集的实时帧数
COLOR_PERCENTILES = (0.05, 0.95)
COLOR_THRESHOLD_MARGIN = (3, 5, 5)   # L / a / b 的额外容差
COLOR_SAMPLE_LABEL = "green"
COLOR_RESULT_PATH = "/sdcard/sc132gs_color_sample.json"   # "" 表示只打印


# ---------------- 基本几何 ----------------


class Geometry:
    """可见区域与画布宽度。画布 = stride/2，比可见宽度多出 ISP 行尾填充。"""

    def __init__(self):
        self.visible_width = 0
        self.height = 0
        self.stride = 0

    @property
    def canvas_width(self):
        return self.stride // 2

    def update(self, visible_width, height, stride):
        self.visible_width, self.height, self.stride = visible_width, height, stride


GEOMETRY = Geometry()


def validate_config():
    if EXPOSURE_LINES < 0 or EXPOSURE_LINES > 100000:
        raise ValueError("EXPOSURE_LINES 非法")
    if GAIN_MILLI != 0 and (GAIN_MILLI < 1000 or GAIN_MILLI > 28546):
        raise ValueError("GAIN_MILLI 必须在 1000..28546 之间")
    if PREVIEW_FPS <= 0 or PREVIEW_FPS > 60:
        raise ValueError("PREVIEW_FPS 必须在 1..60 之间")
    if COLOR_SAMPLE_FRAMES <= 0 or COLOR_SAMPLE_FRAMES > 600:
        raise ValueError("COLOR_SAMPLE_FRAMES 必须在 1..600 之间")
    if not (0.0 < COLOR_PERCENTILES[0] < COLOR_PERCENTILES[1] < 1.0):
        raise ValueError("COLOR_PERCENTILES 必须是递增的 (低, 高) 分位")


def visible_roi(roi):
    """把 ROI 限制在可见区域内；越界直接报错，不静默裁剪。"""
    x, y, w, h = roi
    if w < 4 or h < 4:
        raise ValueError("取色选区至少 4x4")
    if x < 0 or y < 0 or x + w > GEOMETRY.visible_width or y + h > GEOMETRY.height:
        raise ValueError("取色选区超出可见区域 %dx%d" %
                         (GEOMETRY.visible_width, GEOMETRY.height))
    return (x, y, w, h)


# ---------------- 相机 ----------------


class Camera:
    """dart 封装的薄包装：一帧一借一还。"""

    def open(self):
        dart.open(exposure_lines=EXPOSURE_LINES, gain_milli=GAIN_MILLI,
                  acquire_timeout_ms=ACQUIRE_TIMEOUT_MS)
        dart.start()

    def close(self):
        try:
            dart.stop()
        finally:
            dart.close()

    def readback(self):
        return dart.exposure_lines(), dart.gain_milli()

    def frame(self):
        width, height, stride, buffer = dart.acquire(timeout_ms=FRAME_TIMEOUT_MS)
        GEOMETRY.update(min(width, stride // 2), height, stride)
        img = image.Image(stride // 2, height, image.RGB565,
                          alloc=image.ALLOC_REF, data=buffer)
        return img, dart.release


# ---------------- 预览 ----------------


class Preview:
    """ISP 输出直接经 show_image 送虚拟显示，Python 只画透明 OSD。"""

    def __init__(self):
        self.display = Display
        self.overlay = None
        self.interval_ms = max(1, 1000 // PREVIEW_FPS)
        self.reported = None
        Display.init(Display.VIRT, width=GEOMETRY.canvas_width, height=GEOMETRY.height,
                     fps=PREVIEW_FPS, to_ide=True)
        self.overlay = image.Image(GEOMETRY.canvas_width, GEOMETRY.height, image.ARGB8888)

    def due(self, now):
        return self.reported is None or time.ticks_diff(now, self.reported) >= self.interval_ms

    def begin_frame(self):
        self.overlay.clear()
        if GEOMETRY.canvas_width != GEOMETRY.visible_width:
            # 遮住 ISP 行尾填充；图像坐标原点仍在左上角。
            self.overlay.draw_rectangle(GEOMETRY.visible_width, 0,
                                        GEOMETRY.canvas_width - GEOMETRY.visible_width,
                                        GEOMETRY.height, color=(255, 0, 0, 0), fill=True)
        return self.overlay

    def show(self, frame, overlay, now):
        self.display.show_image(frame)
        self.display.show_image(overlay, layer=self.display.LAYER_OSD0)
        self.reported = now

    def deinit(self):
        self.display.deinit()
        self.overlay = None


# ---------------- 取色 ----------------


class ColorSampler:
    """选区确认后采集固定数量的实时帧，输出 Lab 均值、包络与阈值。"""

    def __init__(self):
        self.touch = None
        self.corner = None
        self.roi = None
        self.result = None
        self.samples = 0
        self.sums = [0.0, 0.0, 0.0]
        self.second_moments = [0.0, 0.0, 0.0]
        self.low = [100, 127, 127]
        self.high = [0, -128, -128]
        if COLOR_ROI is not None:
            self.select(visible_roi(COLOR_ROI))

    def start(self):
        try:
            from machine import TOUCH

            self.touch_down = TOUCH.EVENT_DOWN
            self.touch = TOUCH(TOUCH.DEV_IDE, range_x=GEOMETRY.canvas_width,
                               range_y=GEOMETRY.height)
        except (ImportError, AttributeError, OSError, RuntimeError) as error:
            if str(error) == "IDE interrupt":
                raise
            print("[COLOR] IDE 触摸不可用: %s；请设置 COLOR_ROI" % error)
        if self.touch is not None:
            print("[COLOR] 在预览里点击两个对角；再点一对即可重新采样")
        print("[COLOR] 采样 %d 帧，曝光行数=%d，增益 milli=%d" %
              (COLOR_SAMPLE_FRAMES, EXPOSURE_LINES, GAIN_MILLI))

    def select(self, roi):
        self.roi = tuple(roi)
        self.corner = None
        self.result = None
        self.samples = 0
        self.sums = [0.0, 0.0, 0.0]
        self.second_moments = [0.0, 0.0, 0.0]
        self.low = [100, 127, 127]
        self.high = [0, -128, -128]
        print("[COLOR] roi=%s；开始采集 %d 帧，请保持目标在选区内" %
              (self.roi, COLOR_SAMPLE_FRAMES))

    def select_point(self, x, y):
        x = max(0, min(GEOMETRY.visible_width - 1, x))
        y = max(0, min(GEOMETRY.height - 1, y))
        if self.corner is None:
            # 立刻作废旧采样，避免两个选区混在一起。
            self.roi = None
            self.result = None
            self.samples = 0
            self.corner = (x, y)
            print("[COLOR] 第一个角点=%s；请点击对角" % ((x, y),))
            return
        x0, y0 = self.corner
        width, height = abs(x - x0) + 1, abs(y - y0) + 1
        if width < 4 or height < 4:
            print("[COLOR] 选区至少 4x4；请重新点击对角")
            return
        self.select((min(x0, x), min(y0, y), width, height))

    def cancel_corner(self):
        self.corner = None

    def poll(self):
        if self.touch is None:
            return
        for point in self.touch.read(5):
            if point.event == self.touch_down:
                self.select_point(point.x, point.y)

    def sampling(self):
        return self.roi is not None and self.samples < COLOR_SAMPLE_FRAMES

    def process(self, frame, frame_index):
        self.poll()
        if not self.sampling():
            return
        if self.samples == 0:
            self.started = time.ticks_ms()
            self.first_frame = frame_index
        histogram = frame.get_histogram(roi=self.roi)
        stats = histogram.get_statistics()
        mean = (stats.l_mean(), stats.a_mean(), stats.b_mean())
        stdev = (stats.l_stdev(), stats.a_stdev(), stats.b_stdev())
        low = histogram.get_percentile(COLOR_PERCENTILES[0])
        high = histogram.get_percentile(COLOR_PERCENTILES[1])
        lower = (low.l_value(), low.a_value(), low.b_value())
        upper = (high.l_value(), high.a_value(), high.b_value())
        for channel in range(3):
            self.sums[channel] += mean[channel]
            # 同尺寸 ROI：E[x^2] = 方差 + 均值^2，把帧间漂移也算进去。
            self.second_moments[channel] += stdev[channel] ** 2 + mean[channel] ** 2
            self.low[channel] = min(self.low[channel], lower[channel])
            self.high[channel] = max(self.high[channel], upper[channel])
        self.samples += 1
        if self.samples == COLOR_SAMPLE_FRAMES:
            self.finish(frame_index)

    def finish(self, frame_index):
        mean = [value / self.samples for value in self.sums]
        stdev = [max(0.0, self.second_moments[i] / self.samples - mean[i] ** 2) ** 0.5
                 for i in range(3)]
        threshold = []
        for i, (minimum, maximum) in enumerate(((0, 100), (-128, 127), (-128, 127))):
            threshold.extend((max(minimum, self.low[i] - COLOR_THRESHOLD_MARGIN[i]),
                              min(maximum, self.high[i] + COLOR_THRESHOLD_MARGIN[i])))
        lines_readback, gain_readback = dart.exposure_lines(), dart.gain_milli()
        self.result = {
            "version": 2, "kind": "roi_color_feature", "sensor": "SC132GS",
            "sensor_mode": "native", "frame_size": (GEOMETRY.visible_width, GEOMETRY.height),
            "canvas_size": (GEOMETRY.canvas_width, GEOMETRY.height),
            "stride": GEOMETRY.stride,
            "pixel_format": "RGB565", "color_space": "CanMV Lab",
            "color_label": COLOR_SAMPLE_LABEL,
            "roi": self.roi, "sample_frames": self.samples,
            "sample_pixels": self.samples * self.roi[2] * self.roi[3],
            "first_frame": self.first_frame, "last_frame": frame_index,
            "elapsed_ms": time.ticks_diff(time.ticks_ms(), self.started),
            "requested_exposure_lines": EXPOSURE_LINES,
            "requested_gain_milli": GAIN_MILLI,
            "exposure_lines_readback": lines_readback,
            "gain_milli_readback": gain_readback,
            "lab_mean": mean, "lab_stdev": stdev,
            "percentiles": COLOR_PERCENTILES,
            "percentile_envelope_low": self.low, "percentile_envelope_high": self.high,
            "threshold_margin": COLOR_THRESHOLD_MARGIN, "lab_threshold": threshold,
        }
        print("[COLOR] 完成: roi=%s frames=%d Lab mean=%s stdev=%s" %
              (self.roi, self.samples, mean, stdev))
        print("COLOR_THRESHOLD = %s  # (L_min, L_max, a_min, a_max, b_min, b_max)" %
              (tuple(threshold),))
        print("[COLOR] result_json=%s" % json.dumps(self.result))
        if COLOR_RESULT_PATH:
            try:
                with open(COLOR_RESULT_PATH, "w") as output:
                    json.dump(self.result, output)
                print("[COLOR] saved: %s" % COLOR_RESULT_PATH)
            except OSError as error:
                print("[COLOR] 保存失败: %s；请使用控制台的 result_json" % error)

    def draw(self, overlay):
        if self.corner is not None:
            overlay.draw_cross(self.corner[0], self.corner[1], color=(255, 255, 0))
            text = "点击对角"
        elif self.roi is not None:
            color = (255, 255, 255) if self.result is not None else (255, 255, 0)
            overlay.draw_rectangle(self.roi, color=color, thickness=2)
            overlay.draw_string_advanced(self.roi[0] + 2, self.roi[1] + 2, 14, "取色选区",
                                         color=color)
            if self.result is not None:
                text = "Lab mean: %.1f %.1f %.1f" % tuple(self.result["lab_mean"])
            else:
                text = "Color sample: %d/%d" % (self.samples, COLOR_SAMPLE_FRAMES)
        elif self.touch is not None:
            text = "Color sample: 点击两个对角"
        else:
            return
        overlay.draw_string_advanced(8, 8, 16, text, color=(255, 255, 255))

    def deinit(self):
        if self.roi is not None and self.samples < COLOR_SAMPLE_FRAMES:
            print("[COLOR] 采样未完成: %d/%d 帧；未保存结果" %
                  (self.samples, COLOR_SAMPLE_FRAMES))
        if self.touch is not None:
            self.touch.deinit()
            self.touch = None


# ---------------- 终端按键 ----------------


class Keys:
    """只保留取色相关的键：c 取色 / x 取消；预览按钮同样只有取色。"""

    def __init__(self, sampler):
        self.sampler = sampler
        self.poller = None
        self.stdin = None

    def start(self):
        try:
            import select
            import sys

            poller = select.poll()
            poller.register(sys.stdin, select.POLLIN)
            self.poller, self.stdin = poller, sys.stdin
            self.pollin = select.POLLIN
            self.poll_errors = getattr(select, "POLLHUP", 0) | getattr(select, "POLLERR", 0)
        except (ImportError, AttributeError, OSError, RuntimeError, ValueError, TypeError) as error:
            if str(error) == "IDE interrupt":
                raise
            print("[INPUT] 终端按键不可用: %s；请直接点击预览" % error)
            return
        print("[INPUT] 终端键: c=取色（点两个对角）, x=取消未完成的角点")

    def poll(self):
        if self.poller is None:
            return
        # 每帧最多处理 16 个字符，且绝不等待。
        for _ in range(16):
            ready = self.poller.poll(0)
            if any(event[1] & self.poll_errors for event in ready):
                self.poller.unregister(self.stdin)
                self.poller = self.stdin = None
                print("[INPUT] 终端已关闭")
                break
            if not ready or not any(event[1] & self.pollin for event in ready):
                break
            key = self.stdin.read(1)
            if not key:
                break
            key = key.lower()
            if key == "c":
                print("[INPUT] 取色模式；请点击两个对角")
            elif key == "x":
                self.sampler.cancel_corner()
                print("[INPUT] 已取消未完成的角点")

    def draw(self, overlay):
        width = min(120, (GEOMETRY.canvas_width - 12) // 2)
        y = GEOMETRY.height - 40
        label = "C 取色" if self.sampler.roi is None else "C 重选"
        overlay.draw_rectangle((8, y, width, 26), color=(0, 0, 0), fill=True)
        overlay.draw_rectangle((8, y, width, 26), color=(255, 255, 0), thickness=1)
        overlay.draw_string_advanced(12, y + 4, 16, label, color=(255, 255, 0))

    def deinit(self):
        try:
            if self.poller is not None:
                self.poller.unregister(self.stdin)
        finally:
            self.poller = self.stdin = None


# ---------------- ISP 输出监视 ----------------


class OutputMonitor:
    """每帧统计 ISP 输出中央四分之一（可见区域）的 Lab 均值。

    在 IDE 里看到闪烁而这里没有跳变，说明闪烁来自预览传输路径而不是 ISP。
    紫色表现为 a > 0 且 b < 0。测试时保持画面静止。
    """

    JUMP = 8
    JUMP_LINES = 3

    def __init__(self):
        self.previous = None
        self.total_jumps = 0
        self.frames = 0
        self.reset_window()

    def reset_window(self):
        self.low = None
        self.high = None
        self.jumps = 0

    def roi(self):
        return (GEOMETRY.visible_width // 4, GEOMETRY.height // 4,
                GEOMETRY.visible_width // 2, GEOMETRY.height // 2)

    def process(self, frame, frame_index):
        stats = frame.get_statistics(roi=self.roi())
        value = (stats.l_mean(), stats.a_mean(), stats.b_mean())
        self.frames += 1
        previous = self.previous
        self.previous = value
        if self.low is None:
            self.low = list(value)
            self.high = list(value)
        else:
            for i in range(3):
                self.low[i] = min(self.low[i], value[i])
                self.high[i] = max(self.high[i], value[i])
        if previous is not None and max(abs(value[i] - previous[i]) for i in range(3)) >= self.JUMP:
            self.jumps += 1
            self.total_jumps += 1
            if self.jumps <= self.JUMP_LINES:
                print("[ISP] jump at frame %d: Lab %s -> %s" % (frame_index, previous, value))

    def report_window(self):
        if self.low is not None:
            print("[ISP] center Lab L=%d..%d a=%d..%d b=%d..%d jumps=%d" %
                  (self.low[0], self.high[0], self.low[1], self.high[1],
                   self.low[2], self.high[2], self.jumps))
        self.reset_window()

    def finish(self):
        self.report_window()
        print("[ISP] output jumps=%d over %d frames" % (self.total_jumps, self.frames))


# ---------------- 主流程 ----------------


def run():
    validate_config()
    camera = Camera()
    preview = None
    sampler = None
    keys = None
    monitor = None
    frames = 0
    report_frames = 0
    try:
        camera.open()
        lines_readback, gain_readback = camera.readback()
        print("[INFO] camera open: 曝光行数=%d 增益milli=%d（请求 %d / %d）" %
              (lines_readback, gain_readback, EXPOSURE_LINES, GAIN_MILLI))
        frame, release = camera.frame()
        try:
            print("[PASS] first frame: 可见 %dx%d，画布 %d，stride=%d，RGB565" %
                  (GEOMETRY.visible_width, GEOMETRY.height,
                   GEOMETRY.canvas_width, GEOMETRY.stride))
        finally:
            release()

        if PREVIEW_ENABLED:
            preview = Preview()
        if COLOR_SAMPLING_ENABLED:
            sampler = ColorSampler()
            sampler.start()
        if COLOR_SAMPLING_ENABLED or PREVIEW_ENABLED:
            keys = Keys(sampler) if sampler is not None else None
            if keys is not None:
                keys.start()
        if OUTPUT_MONITOR_ENABLED:
            monitor = OutputMonitor()

        started = time.ticks_ms()
        reported = started
        while TEST_SECONDS == 0 or time.ticks_diff(time.ticks_ms(), started) < TEST_SECONDS * 1000:
            os.exitpoint()
            frame, release = camera.frame()
            try:
                received = time.ticks_ms()   # 取到帧的时刻，早于统计与绘制
                frames += 1
                if keys is not None:
                    keys.poll()
                if sampler is not None:
                    sampler.process(frame, frames)
                if monitor is not None:
                    monitor.process(frame, frames)
                now = time.ticks_ms()
                if preview is not None and preview.due(now):
                    overlay = preview.begin_frame()
                    if sampler is not None:
                        sampler.draw(overlay)
                    if keys is not None:
                        keys.draw(overlay)
                    preview.show(frame, overlay, now)
            finally:
                release()
            now = time.ticks_ms()
            report_ms = time.ticks_diff(now, reported)
            if report_ms >= 1000:
                print("[INFO] frames=%d received_fps=%.1f elapsed_ms=%d" %
                      (frames, (frames - report_frames) * 1000.0 / report_ms,
                       time.ticks_diff(now, started)))
                if monitor is not None:
                    monitor.report_window()
                reported = now
                report_frames = frames
        if monitor is not None:
            monitor.finish()
        print("[PASS] capture: frames=%d 用时 %d ms" %
              (frames, time.ticks_diff(time.ticks_ms(), started)))
    finally:
        # 顺序：先停 OSD/触摸，再停相机；相机由 dart.close 释放硬件。
        if keys is not None:
            keys.deinit()
        if sampler is not None:
            sampler.deinit()
        if preview is not None:
            preview.deinit()
        camera.close()
        print("[CLEANUP] done")


if __name__ == "__main__":
    run()
