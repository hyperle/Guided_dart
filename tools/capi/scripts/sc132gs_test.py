"""SC132GS 采集/预览/取色测试；在 CanMV IDE 中运行。

相机有两套后端，脚本按固件实际提供的能力自动选择（见 `Camera`）：

- **dart**：tools/capi 的 C 封装（`libdart_capi.a` + `src/mpy_module.c`）。它直接
  驱动业务相机层，与 `dart_app` 同一套代码，取帧是零拷贝的 stride 视图：RGB565、
  1080×1280、行跨度 2176 字节。**该模块必须先编译进固件**，否则 `import dart` 失败。
- **sensor**：固件自带的 CanMV `media.sensor`（配合冻结的 `dart_board` 取传感器模式）。
  `snapshot()` 直接返回 `image.Image`，行距已压紧，不需要 stride 处理。

两条后端的对外语义一致：曝光单位**微秒**（驱动内部按行量化，本传感器 1 行 ≈
6.1728 µs），增益用 milli（1000 = 1.0x）。

绘图与统计始终走 CanMV 的 `Display.show_image` + `image` 模块，不使用
`bind_layer(chn=2)`：后者需要固件媒体图的源描述符。

**不含**：检测（按约定不进 C 封装）、RAW10 检查（相机是 ONLINE 模式，RAW 不落
DDR）、H.264 存图（需要第二路 YUV 通道）、I2C/芯片 ID 诊断。

保留：实时预览、两点取色（触摸或终端键）、Lab 统计与阈值输出、ISP 输出监视。
"""

import json
import math
import os
import time

import image
from media.display import Display

# ---------------- 运行前修改这一段 ----------------

CAMERA_BACKEND = "auto"          # "auto"（有 dart 就用）/ "dart" / "sensor"
SENSOR_WIDTH = 1080              # 仅 sensor 后端：传感器模式内的输出尺寸
SENSOR_HEIGHT = 1280

EXPOSURE_US = 2500               # 微秒（≈旧的 400 行）；0 表示保留驱动初始化值
GAIN_MILLI = 1000                # 1000 = 1.0x，上限 28546
FRAME_TIMEOUT_MS = 1000
ACQUIRE_TIMEOUT_MS = 200

PREVIEW_ENABLED = True
PREVIEW_FPS = 10
PREVIEW_TO_IDE = True            # 经 USB 送 IDE（=VO writeback + JPEG 编码）；纯 HDMI/串口调试可关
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


def align16(value):
    """VO 层要求 16 像素对齐的行距；1080 宽显示时按 1088 摆画布。"""
    return (value + 15) & ~15


def validate_config():
    if CAMERA_BACKEND not in ("auto", "dart", "sensor"):
        raise ValueError("CAMERA_BACKEND 只能是 auto / dart / sensor")
    if SENSOR_WIDTH < 64 or SENSOR_WIDTH > 1080:
        raise ValueError("SENSOR_WIDTH 必须在 64..1080 之间")
    if SENSOR_HEIGHT < 64 or SENSOR_HEIGHT > 1280:
        raise ValueError("SENSOR_HEIGHT 必须在 64..1280 之间")
    if EXPOSURE_US < 0 or EXPOSURE_US > 100000:
        raise ValueError("EXPOSURE_US 非法")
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


def load_backend():
    """按固件实际提供的能力选后端，返回 ("dart", 模块) 或 ("sensor", (dart_board, Sensor))。"""
    if CAMERA_BACKEND in ("auto", "dart"):
        try:
            import dart

            return "dart", dart
        except ImportError:
            if CAMERA_BACKEND == "dart":
                raise
            print("[CAM] 固件没有 dart 模块（需把 tools/capi/src/mpy_module.c 编进固件）；"
                  "改用 CanMV Sensor")
    from media.sensor import Sensor
    import dart_board

    if dart_board.CAMERA_MODE is None:
        raise RuntimeError("固件没有编译 SC132GS 驱动；dart_board.CAMERA_MODE 为空")
    return "sensor", (dart_board, Sensor)


def release_noop():
    """sensor 后端的"归还"：snapshot 下一次调用自会释放上一帧，这里只是占位。"""


class Camera:
    """两套后端，对外只用 open/close/readback/set_point/frame。"""

    def __init__(self):
        self.backend, self.module = load_backend()
        if self.backend == "sensor":
            self.board, self.Sensor = self.module
            self.sensor = None
        else:
            self.board = self.Sensor = self.sensor = None

    def describe(self):
        return self.backend

    def open(self):
        """配置相机并确定几何。sensor 后端**不**启动采集，留给 start()。"""
        if self.backend == "dart":
            self.module.open(exposure_us=EXPOSURE_US, gain_milli=GAIN_MILLI,
                             acquire_timeout_ms=ACQUIRE_TIMEOUT_MS)
            self.module.start()
            # 借一帧拿到几何后立刻归还；dart 没有配置期几何可读。
            width, height, stride, _ = self.module.acquire(timeout_ms=FRAME_TIMEOUT_MS)
            try:
                GEOMETRY.update(min(width, stride // 2), height, stride)
            finally:
                self.module.release()
            return
        # sensor 后端：chn0 = RGB565 采集/统计；chn2 = YUV420SP 预览通道（ISP 直接喂 VO）。
        sensor = self.board.camera_sensor()
        try:
            sensor.reset()
            sensor.set_framesize(width=SENSOR_WIDTH, height=SENSOR_HEIGHT)
            sensor.set_pixformat(self.Sensor.RGB565)
            sensor.set_framesize(width=SENSOR_WIDTH, height=SENSOR_HEIGHT, chn=2)
            sensor.set_pixformat(self.Sensor.YUV420SP, chn=2)
            sensor.auto_exposure(False)
        except BaseException:
            try:
                sensor.stop(is_del=True)
            except Exception:
                pass
            raise
        self.sensor = sensor
        # VO 层按 16 像素对齐的行距读，1080 要按 1088 摆画布。
        GEOMETRY.update(SENSOR_WIDTH, SENSOR_HEIGHT, align16(SENSOR_WIDTH) * 2)

    def start(self):
        """启动采集并在采集跑起来之后下发曝光/增益（sensor 侧要求先 run 再设参数）。

        必须等 Display 初始化并绑定完预览层再调这里：先 init Display 再 run sensor
        是这块板验证过的顺序，反过来会把 VO/VB 搞崩。
        """
        if self.backend == "dart":
            return
        self.sensor.run()
        self.set_point(EXPOSURE_US, GAIN_MILLI)

    def bind_info(self):
        """sensor 后端的预览绑定信息；dart 后端没有硬件预览通道，返回 None。

        VO 按层宽度推导读取行距，而 VICAP 只按可见宽度写、实际行距是 16 像素对齐的
        1088，因此这里必须把 rect 宽度改成对齐后的 pitch。
        """
        if self.backend != "sensor":
            return None
        info = self.sensor.bind_info(chn=2)
        info["rect"] = (0, 0, align16(SENSOR_WIDTH), SENSOR_HEIGHT)
        return info

    def close(self):
        if self.backend == "dart":
            try:
                self.module.stop()
            finally:
                self.module.close()
            return
        if self.sensor is not None:
            try:
                self.sensor.stop()
            finally:
                self.sensor = None

    def readback(self):
        if self.backend == "dart":
            return self.module.exposure_us(), self.module.gain_milli()
        exposure = self.sensor.exposure()
        gain = self.sensor.again()
        values = getattr(gain, "gain", None)
        milli = int(round(float(values[0]) * 1000.0)) if values else 0
        return (0 if exposure is None else int(round(exposure))), milli

    def set_point(self, exposure_us, gain_milli):
        """曝光/增益立刻下发；0 表示保留驱动当前值（与 dart.open 的约定一致）。"""
        if self.backend == "dart":
            if exposure_us:
                self.module.set_exposure(exposure_us, gain_milli)
            return
        if gain_milli:
            self.sensor.again(gain_milli / 1000.0)
        if exposure_us:
            if not self.sensor.exposure(exposure_us):
                raise RuntimeError("sensor 设置曝光 %d us 失败" % exposure_us)

    def frame(self):
        if self.backend == "dart":
            width, height, stride, buffer = self.module.acquire(timeout_ms=FRAME_TIMEOUT_MS)
            GEOMETRY.update(min(width, stride // 2), height, stride)
            img = image.Image(stride // 2, height, image.RGB565,
                              alloc=image.ALLOC_REF, data=buffer)
            return img, self.module.release
        img = self.sensor.snapshot(timeout=FRAME_TIMEOUT_MS, auto_reboot=False)
        width, height = img.width(), img.height()
        # 采集帧本身是 1080 宽、行距压紧（stride = width*2）；但 VO 层要求 16 像素
        # 对齐，1080 直接送显会错行，所以画布按 1088 上报，右侧 8 列由预览遮黑。
        GEOMETRY.update(width, height, align16(width) * 2)
        return img, release_noop


# ---------------- 预览 ----------------


class Preview:
    """视频画面由硬件送显，Python 只画透明 OSD。

    sensor 后端把 ISP 的第二路（chn2, YUV420SP）直接 bind 到 VO 的 VIDEO1 层：
    零拷贝、不占 CPU，这也是旧脚本在这块板上验证过的路径。VICAP 只按可见宽度
    1080 写数据、行距实际是 1088，所以绑定的 rect 宽度要报对齐后的 1088。

    dart 后端没有可绑定的 ISP 通道，仍用 show_image 拷贝（帧本身就是 stride//2 宽）。
    """

    def __init__(self, camera=None):
        self.display = Display
        self.overlay = None
        self.interval_ms = max(1, 1000 // PREVIEW_FPS)
        self.reported = None
        self.bound = False
        self.canvas = None
        Display.init(Display.VIRT, width=GEOMETRY.canvas_width, height=GEOMETRY.height,
                     fps=PREVIEW_FPS, to_ide=PREVIEW_TO_IDE)
        self.overlay = image.Image(GEOMETRY.canvas_width, GEOMETRY.height, image.ARGB8888)
        info = camera.bind_info() if camera is not None else None
        if info is not None:
            try:
                self.display.bind_layer(**info, layer=self.display.LAYER_VIDEO1)
                self.bound = True
            except Exception as error:
                print("[PREVIEW] 硬件绑定失败(%s)，回退到整帧拷贝（1080 宽可能错行）" % error)
        if not self.bound and GEOMETRY.canvas_width != GEOMETRY.visible_width:
            # 回退路径：把帧摆进对齐画布再送显，右侧 8 列由 OSD 遮黑。
            self.canvas = image.Image(GEOMETRY.canvas_width, GEOMETRY.height, image.RGB565)
            self.canvas.clear()

    def aligned(self, frame):
        if (self.canvas is None) or (frame.width() == GEOMETRY.canvas_width):
            return frame
        self.canvas.draw_image(frame, 0, 0)
        return self.canvas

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
        if not self.bound:
            self.display.show_image(self.aligned(frame))
        self.display.show_image(overlay, layer=self.display.LAYER_OSD0)
        self.reported = now

    def deinit(self):
        # 顺序：先解绑 VO 层的 ISP 帧，再关显示；否则 VICAP 拆池时 VO 还持有帧。
        if self.bound:
            try:
                self.display.unbind_layer(self.display.LAYER_VIDEO1)
                self.display.disable_layer(self.display.LAYER_VIDEO1)
            finally:
                self.bound = False
        self.display.deinit()
        self.overlay = None
        self.canvas = None


# ---------------- 取色 ----------------


class ColorSampler:
    """选区确认后采集固定数量的实时帧，输出 Lab 均值、包络与阈值。"""

    def __init__(self, camera):
        self.camera = camera
        self.backend = camera.backend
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
        print("[COLOR] 采样 %d 帧，曝光 us=%d，增益 milli=%d" %
              (COLOR_SAMPLE_FRAMES, EXPOSURE_US, GAIN_MILLI))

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
        us_readback, gain_readback = self.camera.readback()
        self.result = {
            "version": 2, "kind": "roi_color_feature", "sensor": "SC132GS",
            "sensor_mode": "native", "camera_backend": self.backend,
            "frame_size": (GEOMETRY.visible_width, GEOMETRY.height),
            "canvas_size": (GEOMETRY.canvas_width, GEOMETRY.height),
            "stride": GEOMETRY.stride,
            "pixel_format": "RGB565", "color_space": "CanMV Lab",
            "color_label": COLOR_SAMPLE_LABEL,
            "roi": self.roi, "sample_frames": self.samples,
            "sample_pixels": self.samples * self.roi[2] * self.roi[3],
            "first_frame": self.first_frame, "last_frame": frame_index,
            "elapsed_ms": time.ticks_diff(time.ticks_ms(), self.started),
            "requested_exposure_us": EXPOSURE_US,
            "requested_gain_milli": GAIN_MILLI,
            "exposure_us_readback": us_readback,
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
    print("[CAM] backend=%s" % camera.describe())
    preview = None
    sampler = None
    keys = None
    monitor = None
    frames = 0
    report_frames = 0
    try:
        camera.open()
        # Display 必须在 sensor.run() 之前初始化并绑定预览层；顺序反了会把 VO/VB 搞崩。
        if PREVIEW_ENABLED:
            preview = Preview(camera)
        camera.start()
        us_readback, gain_readback = camera.readback()
        print("[INFO] camera open: 曝光us=%d 增益milli=%d（请求 %d / %d）" %
              (us_readback, gain_readback, EXPOSURE_US, GAIN_MILLI))
        frame, release = camera.frame()
        try:
            print("[PASS] first frame: 可见 %dx%d，画布 %d，stride=%d，RGB565" %
                  (GEOMETRY.visible_width, GEOMETRY.height,
                   GEOMETRY.canvas_width, GEOMETRY.stride))
        finally:
            release()
        if COLOR_SAMPLING_ENABLED:
            sampler = ColorSampler(camera)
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
        # 顺序：先停 OSD/触摸，再停相机；相机由 camera.close() 释放硬件。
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
