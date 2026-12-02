"""SC132GS 颜色扫描；在 CanMV IDE 中运行。

相机后端按固件实际提供的能力自动选择（见 `Camera`），扫描逻辑与输出格式不变：

- **dart**：tools/capi 的 C 封装（`libdart_capi.a` + `src/mpy_module.c`）。它与
  `dart_app` 同一套相机代码，取帧零拷贝：RGB565、1080×1280、行跨度 2176 字节
  （16 像素对齐）。**该模块必须先编进固件**，否则 `import dart` 失败。
- **sensor**：固件自带的 CanMV `media.sensor`（配合冻结的 `dart_board` 取模式）。
  `snapshot()` 返回 `image.Image`，行距已压紧，没有行尾填充。

两条后端的对外语义一致：

1. **曝光单位是微秒**（驱动内部按行量化，本传感器 1 行 ≈ 6.1728 µs），增益用
   milli（1000 = 1.0x）。`FIXED_EXPOSURE_US` 与 `EXPOSURE_*_US` 都是微秒。
2. **统计只在 ROI 内进行**，ROI 不得越过可见宽度；sensor 后端的可见宽度就是画布宽度。

检测不参与本脚本；本脚本只做曝光/增益扫描与颜色统计。
"""

import json
import math
import os
import time

import image
from media.display import Display

# ---------------- 运行前修改这一段 ----------------

CAMERA_BACKEND = "auto"               # "auto"（有 dart 就用）/ "dart" / "sensor"
SENSOR_WIDTH = 1080                   # 仅 sensor 后端：传感器模式内的输出尺寸
SENSOR_HEIGHT = 1280

PREVIEW_ENABLED = True
PREVIEW_FPS = 15
PREVIEW_TO_IDE = True            # 经 USB 送 IDE（=VO writeback + JPEG 编码）；纯 HDMI/串口调试可关
PREVIEW_EVERY = 4                     # 每 N 帧推一次预览，避免 VO 拷贝拖慢采集

COLOR_ROI = None                      # (x, y, w, h)，以可见区域为准；None 取中央四分之一

GAIN_SWEEP_ENABLED = True
FIXED_EXPOSURE_US = 2500              # 微秒（≈旧的 400 行）
GAIN_STEPS_MILLI = (1000, 2000, 4000, 8000, 16000, 24000, 28000)   # 1000 = 1.0x

EXPOSURE_SWEEP_ENABLED = True
FIXED_GAIN_MILLI = 1000
EXPOSURE_MIN_US = 300
EXPOSURE_MAX_US = 2500                # 含上限；生成步长不会越过它
EXPOSURE_STEP_US = 60
EXPOSURE_STEPS_US = None              # 设为元组/列表可覆盖上面的范围

SETTLE_FRAMES = 12                    # 每个设置点先丢弃这么多帧
SAMPLE_FRAMES = 30
FRAME_TIMEOUT_MS = 1000
ACQUIRE_TIMEOUT_MS = 200

RGB_MAX_SAMPLES_PER_FRAME = 1024      # RGB/饱和/暗像素用均匀网格抽样
RGB_CLIP_MIN = (248, 252, 248)        # RGB565 展开到 8 位后的近满量程
RGB_DARK_MAX = 8
MIN_LAB_CHROMA = 10.0                 # 低于此色度时色相无意义

RESULT_PREFIX = "/sdcard/sc132gs_color_scan"   # 递增编号的 .csv/.jsonl；"" 只打印


CSV_FIELDS = (
    "sweep", "point", "sample", "frame", "received_ms",
     "exposure_us_requested", "gain_milli_requested",
     "exposure_us_readback", "gain_milli_readback",
    "l_mean", "a_mean", "b_lab_mean", "l_stdev", "a_stdev", "b_lab_stdev",
    "l_p05", "l_p95", "a_p05", "a_p95", "b_lab_p05", "b_lab_p95",
    "lab_hue_deg", "lab_chroma",
    "r_mean", "g_mean", "b_mean",
    "rgb_r_fraction", "rgb_g_fraction", "rgb_b_fraction",
    "any_clip_fraction", "dark_fraction", "rgb_sample_pixels",
)


def align16(value):
    """VO 层要求 16 像素对齐的行距；1080 宽显示时按 1088 摆画布。"""
    return (value + 15) & ~15


# ---------------- 配置校验 ----------------


def validate_roi(roi, width, height):
    if roi is None:
        return (width // 4, height // 4, width // 2, height // 2)
    if not isinstance(roi, (tuple, list)) or len(roi) != 4:
        raise ValueError("COLOR_ROI 必须是 (x, y, width, height)")
    for value in roi:
        if type(value) is not int:
            raise ValueError("COLOR_ROI 的四个分量都必须是整数")
    x, y, w, h = roi
    if w < 4 or h < 4:
        raise ValueError("COLOR_ROI 宽高至少 4")
    if x < 0 or y < 0 or x + w > width or y + h > height:
        raise ValueError("COLOR_ROI 超出可见区域 %dx%d" % (width, height))
    return (x, y, w, h)


def exposure_steps():
    if EXPOSURE_STEPS_US is not None:
        steps = list(EXPOSURE_STEPS_US)
        if not steps or any(type(v) is not int or v <= 0 for v in steps):
            raise ValueError("EXPOSURE_STEPS_US 必须是正整数序列")
        return steps
    if EXPOSURE_STEP_US <= 0:
        raise ValueError("EXPOSURE_STEP_US 必须为正")
    if EXPOSURE_MIN_US <= 0 or EXPOSURE_MIN_US > EXPOSURE_MAX_US:
        raise ValueError("曝光行数范围非法")
    steps = []
    value = EXPOSURE_MIN_US
    while value <= EXPOSURE_MAX_US:
        steps.append(value)
        value += EXPOSURE_STEP_US
    if not steps:
        raise ValueError("曝光行数范围没有产生任何步长")
    if len(steps) > 256:
        raise ValueError("单组扫描最多 256 档")
    return steps


def sweep_points():
    points = []
    if GAIN_SWEEP_ENABLED:
        for gain in GAIN_STEPS_MILLI:
            if type(gain) is not int or gain <= 0:
                raise ValueError("GAIN_STEPS_MILLI 必须是正整数（1000 = 1.0x）")
            points.append(("gain", FIXED_EXPOSURE_US, gain))
    if EXPOSURE_SWEEP_ENABLED:
        for exposure_us in exposure_steps():
            points.append(("exposure", exposure_us, FIXED_GAIN_MILLI))
    if not points:
        raise ValueError("两组扫描都关闭，没有设置点")
    return points


# ---------------- 相机与帧 ----------------


def load_backend():
    """按固件实际提供的能力选后端，返回 ("dart", 模块) 或 ("sensor", (dart_board, Sensor))。"""
    if CAMERA_BACKEND not in ("auto", "dart", "sensor"):
        raise ValueError("CAMERA_BACKEND 只能是 auto / dart / sensor")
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
    """一帧一借一还，两套后端对外一致：dart（零拷贝 C 封装）与 sensor（CanMV）。"""

    def __init__(self):
        self.backend, self.module = load_backend()
        if self.backend == "sensor":
            self.board, self.Sensor = self.module
            self.sensor = None
        else:
            self.board = self.Sensor = self.sensor = None
        self.width = 0
        self.height = 0
        self.stride = 0
        self.exposure_us = 0
        self.gain_milli = 0

    def describe(self):
        return self.backend

    def open(self, exposure_us, gain_milli):
        """配置相机并确定几何。sensor 后端**不**启动采集，留给 start()。"""
        self.exposure_us = exposure_us or 0
        self.gain_milli = gain_milli or 0
        if self.backend == "dart":
            self.module.open(exposure_us=exposure_us, gain_milli=gain_milli,
                             acquire_timeout_ms=ACQUIRE_TIMEOUT_MS)
            self.module.start()
            # 借一帧拿到几何后立刻归还；dart 没有配置期几何可读。
            width, height, stride, _ = self.module.acquire(timeout_ms=FRAME_TIMEOUT_MS)
            try:
                self.width, self.height, self.stride = width, height, stride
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
        self.width, self.height = SENSOR_WIDTH, SENSOR_HEIGHT
        self.stride = align16(SENSOR_WIDTH) * 2

    def start(self):
        """启动采集后再下发曝光/增益。

        必须等 Display 初始化并绑定完预览层再调这里：先 init Display 再 run sensor
        是这块板验证过的顺序，反过来会把 VO/VB 搞崩。
        """
        if self.backend == "dart":
            return
        self.sensor.run()
        self.set_point(self.exposure_us, self.gain_milli)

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

    def set_point(self, exposure_us, gain_milli):
        """曝光/增益立刻下发；0 表示保留驱动当前值。sensor 后端不排队。"""
        self.exposure_us = exposure_us or 0
        self.gain_milli = gain_milli or 0
        if self.backend == "dart":
            if exposure_us:
                self.module.set_exposure(exposure_us, gain_milli)
            return
        if gain_milli:
            self.sensor.again(gain_milli / 1000.0)
        if exposure_us:
            if not self.sensor.exposure(exposure_us):
                raise RuntimeError("sensor 设置曝光 %d us 失败" % exposure_us)

    def readback(self):
        if self.backend == "dart":
            return self.module.exposure_us(), self.module.gain_milli()
        exposure = self.sensor.exposure()
        gain = self.sensor.again()
        values = getattr(gain, "gain", None)
        milli = int(round(float(values[0]) * 1000.0)) if values else 0
        return (0 if exposure is None else int(round(exposure))), milli

    def frame(self):
        """取一帧，返回 (image, 归还函数)。归还函数必须调用。"""
        if self.backend == "dart":
            width, height, stride, buffer = self.module.acquire(timeout_ms=FRAME_TIMEOUT_MS)
            self.width, self.height, self.stride = width, height, stride
            # Image 没有 stride 字段：按 stride//2 构造，右侧为 ISP 行尾填充。
            img = image.Image(stride // 2, height, image.RGB565,
                              alloc=image.ALLOC_REF, data=buffer)
            return img, self.module.release
        img = self.sensor.snapshot(timeout=FRAME_TIMEOUT_MS, auto_reboot=False)
        width, height = img.width(), img.height()
        # 采集帧是 1080 宽、行距压紧（stride = width*2）；VO 层要求 16 像素对齐，
        # 1080 直接送显会错行，所以画布按 1088 记，右侧 8 列由预览遮黑。
        self.width, self.height = width, height
        self.stride = align16(width) * 2
        return img, release_noop


# ---------------- 预览 ----------------


class Preview:
    """视频由硬件送显，Python 只画透明 OSD。

    sensor 后端把 ISP 第二路（chn2, YUV420SP）bind 到 VO 的 VIDEO1：零拷贝、不占 CPU。
    VICAP 只按可见宽度 1080 写数据、行距实际是 1088，所以 rect 宽度要报对齐的 1088。
    dart 后端没有可绑定的 ISP 通道，退回 show_image 拷贝。
    """

    def __init__(self, visible_width, stride, height, camera=None):
        self.display = Display
        self.visible_width = visible_width
        self.height = height
        self.canvas_width = stride // 2
        self.overlay = None
        self.canvas = None
        self.bound = False
        self.enabled = PREVIEW_ENABLED
        if self.enabled:
            Display.init(Display.VIRT, width=self.canvas_width, height=height,
                         fps=PREVIEW_FPS, to_ide=PREVIEW_TO_IDE)
            self.overlay = image.Image(self.canvas_width, height, image.ARGB8888)
            info = camera.bind_info() if camera is not None else None
            if info is not None:
                try:
                    self.display.bind_layer(**info, layer=self.display.LAYER_VIDEO1)
                    self.bound = True
                except Exception as error:
                    print("[PREVIEW] 硬件绑定失败(%s)，回退到整帧拷贝（1080 宽可能错行）" % error)
            if not self.bound and self.canvas_width != self.visible_width:
                # 回退路径：帧先摆进对齐画布，右侧 8 列由 OSD 遮黑。
                self.canvas = image.Image(self.canvas_width, height, image.RGB565)
                self.canvas.clear()

    def aligned(self, img):
        if (self.canvas is None) or (img.width() == self.canvas_width):
            return img
        self.canvas.draw_image(img, 0, 0)
        return self.canvas

    def show(self, img, text, roi, sequence):
        if not self.enabled or self.overlay is None:
            return
        if PREVIEW_EVERY > 0 and sequence % PREVIEW_EVERY != 0:
            return
        self.overlay.clear()
        if self.canvas_width != self.visible_width:
            # 遮住 ISP 行尾填充，图像坐标原点保持不变。
            self.overlay.draw_rectangle(self.visible_width, 0,
                                        self.canvas_width - self.visible_width,
                                        self.height, color=(255, 0, 0, 0), fill=True)
        if roi is not None:
            self.overlay.draw_rectangle(roi[0], roi[1], roi[2], roi[3],
                                        color=(255, 255, 255, 0))
        self.overlay.draw_string_advanced(8, 8, 16, text, color=(255, 255, 0))
        if not self.bound:
            self.display.show_image(self.aligned(img))
        self.display.show_image(self.overlay, layer=self.display.LAYER_OSD0)

    def deinit(self):
        # 顺序：先解绑 VO 层的 ISP 帧，再关显示；否则 VICAP 拆池时 VO 还持有帧。
        if self.bound:
            try:
                self.display.unbind_layer(self.display.LAYER_VIDEO1)
                self.display.disable_layer(self.display.LAYER_VIDEO1)
            finally:
                self.bound = False
        if self.enabled:
            self.display.deinit()
        self.overlay = None
        self.canvas = None


# ---------------- 统计 ----------------


def sample_grid(roi):
    x, y, w, h = roi
    step = max(1, int(math.sqrt((w * h) / RGB_MAX_SAMPLES_PER_FRAME)))
    return [(px, py) for py in range(y, y + h, step) for px in range(x, x + w, step)], step


def measure(img, roi, sequence, received_ms, context):
    histogram = img.get_histogram(roi=roi)
    stats = histogram.get_statistics()
    lo = histogram.get_percentile(0.05)
    hi = histogram.get_percentile(0.95)
    lab_a, lab_b = stats.a_mean(), stats.b_mean()
    chroma = math.sqrt(lab_a * lab_a + lab_b * lab_b)
    hue = (math.degrees(math.atan2(lab_b, lab_a)) % 360.0) if chroma >= MIN_LAB_CHROMA else None

    points, _ = sample_grid(roi)
    sums = [0, 0, 0]
    clipped = 0
    dark = 0
    for px, py in points:
        os.exitpoint()
        red, green, blue = img.get_pixel(px, py, rgbtuple=True)
        sums[0] += red
        sums[1] += green
        sums[2] += blue
        if red >= RGB_CLIP_MIN[0] or green >= RGB_CLIP_MIN[1] or blue >= RGB_CLIP_MIN[2]:
            clipped += 1
        if red <= RGB_DARK_MAX and green <= RGB_DARK_MAX and blue <= RGB_DARK_MAX:
            dark += 1
    count = len(points) or 1
    total = sum(sums) or 1
    return {
        "sweep": context["sweep"], "point": context["point"], "sample": context["sample"],
        "frame": sequence, "received_ms": received_ms,
         "exposure_us_requested": context["exposure_us_requested"],
        "gain_milli_requested": context["gain_requested"],
         "exposure_us_readback": context["exposure_us_readback"],
        "gain_milli_readback": context["gain_readback"],
        "l_mean": stats.l_mean(), "a_mean": lab_a, "b_lab_mean": lab_b,
        "l_stdev": stats.l_stdev(), "a_stdev": stats.a_stdev(), "b_lab_stdev": stats.b_stdev(),
        "l_p05": lo.l_value(), "l_p95": hi.l_value(),
        "a_p05": lo.a_value(), "a_p95": hi.a_value(),
        "b_lab_p05": lo.b_value(), "b_lab_p95": hi.b_value(),
        "lab_hue_deg": None if hue is None else round(hue, 3),
        "lab_chroma": round(chroma, 3),
        "r_mean": round(sums[0] / count, 2),
        "g_mean": round(sums[1] / count, 2),
        "b_mean": round(sums[2] / count, 2),
        "rgb_r_fraction": round(sums[0] / total, 4),
        "rgb_g_fraction": round(sums[1] / total, 4),
        "rgb_b_fraction": round(sums[2] / total, 4),
        "any_clip_fraction": round(clipped / count, 4),
        "dark_fraction": round(dark / count, 4),
        "rgb_sample_pixels": len(points),
    }


# ---------------- 输出 ----------------


class Report:
    def __init__(self, metadata):
        self.csv = None
        self.jsonl = None
        if RESULT_PREFIX:
            stem = self._free_stem(RESULT_PREFIX)
            self.csv = open(stem + ".csv", "w")
            self.jsonl = open(stem + ".jsonl", "w")
            self.csv.write(",".join(CSV_FIELDS) + "\n")
            print("[SCAN] 输出: %s.csv 与 %s.jsonl" % (stem, stem))
        else:
            print("[SCAN_CSV] " + ",".join(CSV_FIELDS))
        self.event({"event": "scan_start", "config": metadata})

    @staticmethod
    def _free_stem(prefix):
        for index in range(0, 1000):
            stem = "%s_%04d" % (prefix, index)
            try:
                os.stat(stem + ".csv")
            except OSError:
                try:
                    os.stat(stem + ".jsonl")
                except OSError:
                    return stem
        raise RuntimeError("找不到可用的输出编号")

    def event(self, value):
        if self.jsonl is not None:
            self.jsonl.write(json.dumps(value) + "\n")
            self.jsonl.flush()

    def row(self, value):
        line = ",".join("" if value[k] is None else str(value[k]) for k in CSV_FIELDS)
        if self.csv is not None:
            self.csv.write(line + "\n")
        else:
            print("[SCAN_CSV] " + line)

    def close(self):
        for stream in (self.csv, self.jsonl):
            if stream is not None:
                stream.close()


# ---------------- 主流程 ----------------


def run():
    points = sweep_points()
    camera = Camera()
    print("[CAM] backend=%s" % camera.describe())
    preview = None
    report = None
    started = time.ticks_ms()
    try:
        camera.open(points[0][1], points[0][2])
        width, height, stride = camera.width, camera.height, camera.stride
        visible = min(width, stride // 2)
        roi = validate_roi(COLOR_ROI, visible, height)
        # Display 必须在 sensor.run() 之前初始化并绑定预览层；顺序反了会把 VO/VB 搞崩。
        if PREVIEW_ENABLED:
            preview = Preview(visible, stride, height, camera)
        camera.start()
        img, release = camera.frame()
        release()
        print("[SCAN] %d 个设置点，ROI=%s，可见 %dx%d，stride=%d"
              % (len(points), roi, visible, height, stride))
        report = Report({
            "width": visible, "height": height, "stride": stride, "roi": roi,
            "settle_frames": SETTLE_FRAMES, "sample_frames": SAMPLE_FRAMES,
            "points": len(points), "rgb_max_samples": RGB_MAX_SAMPLES_PER_FRAME,
            "gain_steps_milli": list(GAIN_STEPS_MILLI),
        })

        for index, (sweep, exposure_us, gain) in enumerate(points):
            camera.set_point(exposure_us, gain)
            context = {
                "sweep": sweep, "point": index, "sample": 0,
                "exposure_us_requested": exposure_us, "gain_requested": gain,
                "exposure_us_readback": exposure_us, "gain_readback": gain,
            }
            for _ in range(SETTLE_FRAMES):
                _, release = camera.frame()
                release()
            us_readback, gain_readback = camera.readback()
            if us_readback != exposure_us or gain_readback != gain:
                report.event({"event": "point_mismatch", "point": index,
                              "requested": [exposure_us, gain],
                              "readback": [us_readback, gain_readback]})
            context["exposure_us_readback"] = us_readback
            context["gain_readback"] = gain_readback
            report.event({"event": "point_start", "point": index, "sweep": sweep,
                          "exposure_us": exposure_us, "gain_milli": gain,
                          "readback": [us_readback, gain_readback]})

            for sample in range(SAMPLE_FRAMES):
                img, release = camera.frame()
                try:
                    received = time.ticks_ms()
                    context["sample"] = sample
                    row = measure(img, roi, index * SAMPLE_FRAMES + sample,
                                  time.ticks_diff(received, started), context)
                finally:
                    release()
                report.row(row)
                text = "%s #%d E=%d G=%d Lab=%.1f,%.1f,%.1f" % (
                    sweep, index, exposure_us, gain,
                    row["l_mean"], row["a_mean"], row["b_lab_mean"])
                if preview is not None:
                    preview.show(img, text, roi, sample)
            report.event({"event": "point_done", "point": index, "sweep": sweep,
                          "exposure_us": exposure_us, "gain_milli": gain})
            print("[SCAN] %d/%d %s 完成" % (index + 1, len(points), sweep))

        report.event({"event": "scan_end", "points": len(points),
                      "elapsed_ms": time.ticks_diff(time.ticks_ms(), started)})
        print("[PASS] scan")
    finally:
        if report is not None:
            report.close()
        if preview is not None:
            preview.deinit()
        camera.close()


if __name__ == "__main__":
    run()
