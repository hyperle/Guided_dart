"""SC132GS 黑白电平标定（工具侧 C 封装版）；在 CanMV IDE 中运行。

先测**黑电平**，再测**白电平**，最后只用"扣掉黑电平之后的白电平"算白平衡修正：

1. `CALIBRATION_STAGE = "both"`（默认）：遮住镜头点"继续"→ 采黑场；放白卡或 18% 灰卡
   再点"继续"→ 采白场。等待期间画面都是实时 ISP 输出，遮没遮住一眼能看出来。
2. `"black"`：只存黑场参考。
3. `"white"`：读回已存的黑场参考，只采白场。换白卡要重启脚本时用这个。

结果写 `BLACK_RESULT_PATH` 与 `RESULT_PATH`，再由 `sc132gs_wb_apply.py` 写进 ISP 场景。

与旧 `sc132gs_wb_calibrate.py`（RAW10 四相位）的差别只有测量通道，必须说清：

* 现固件的相机是 `VICAP_WORK_ONLINE_MODE`：RAW10 直接进 ISP、**不落 DDR**，
  `tools/capi` 的 C ABI 只交付 ISP 之后的 RGB565（1080×1280，行跨度 2176 字节）。
  拿不到 ISP 之前的 Bayer 四相位，所以这里量的是**视频电平**而不是 RAW 码值
  （旧脚本按 10 bit 码值算，这里按 RGB565 展开的 8 bit 算）。
* 因此产物是**相对当前 ISP 增益的修正比**，不是绝对 `CManualWb.gain`：

      relative_gain = [G'/R', 1.0, 1.0, G'/B']      # 撇号 = 已扣黑电平

  绝对值由 `sc132gs_wb_apply.py` 乘上场景里现有的 `CManualWb.gain` 得到。这样板端
  场景被手工改过也不会像旧版硬编码的 `CURRENT_PROFILE_GAIN` 那样算出失真的比值。
* ISP 增益是线性乘子，但测量落在 CCM 与 gamma **之后**，所以修正只是一次线性近似：
  写完必须用白卡复查 a、b 是否接近 0；不接近就重跑一次本脚本迭代。
* 两步必须同一曝光、同一增益、同一光路：白场会核对黑场文件里的曝光/增益。

参考 `camera/README.md` 的"白平衡与色彩"：`CManualWb` 是唯一真值，`awb_enable` /
`wb_enable` 必须保持关闭，否则自适应会顶掉这组固定增益。黑白电平与色彩矩阵不是
色偏来源，标定时不要一起动。

**扣黑电平在线性域做**（`GAMMA = 2.2` 近似 ISP gamma 曲线）：ISP 的 WB 增益是线性
乘子，输出码值却过了一遍 gamma，在码值域相减会把黑电平的相对权重算大。板上实测过
黑电平占量程 30%、B 的黑电平比 B 的信号还大的工况——那时码值域与线性域的 B 通道
修正方向相反。脚本把两个域都算出来打印，并对"黑电平/信号过大"和"两域方向不一致"
告警；`sc132gs_wb_apply.py` 也会读这条信息决定是否拦下写入。

相机生命周期按板端验证过的顺序：`open()`（只配置）→ 建预览 → `start()`（开流）。
`Display.init()` 必须早于 `sensor.run()`，反过来会把 VO/VB 拖崩、板子复位。

板端模块都在用到的地方导入，因此 `SELF_CHECK = True` 时本脚本可在主机上跑，
只校验标定数学与拒绝条件。

取帧与 `sc132gs_test.py` 一致：`dart`（tools/capi 的 C 封装）优先，固件没编进 `dart`
时退回 CanMV `media.sensor`。两条后端对黑白电平测量等价——要的都是 ISP 之后的
RGB565 通道码值。
"""

import json
import math
import os
import time

# ---------------- 运行前修改这一段 ----------------

CALIBRATION_STAGE = "both"        # "black" / "white" / "both"
SELF_CHECK = False                # True：只跑标定数学自检，不开相机

CAMERA_BACKEND = "auto"           # "auto"（有 dart 就用）/ "dart" / "sensor"
SENSOR_WIDTH = 1080               # 仅 sensor 后端：传感器模式内的输出尺寸
SENSOR_HEIGHT = 1280

EXPOSURE_US = 2500                # 微秒（≈ 旧的 400 行）；两步必须一致
GAIN_MILLI = 1000                 # 1000 = 1.0x
ACQUIRE_TIMEOUT_MS = 200
FRAME_TIMEOUT_MS = 1000

WARMUP_FRAMES = 8                 # 每步先丢这么多帧，等曝光稳定
SAMPLE_FRAMES = 30
ROI_FRACTION = 0.70               # 只取中央区域：避开暗角、镜头边缘与卡纸边
GRID_STEP = 6                     # 采样网格步长（像素）
MAX_SAMPLES_PER_FRAME = 3000      # 网格步长会自动放大，采样数不超过这个值

CLIP_CODE = 250                   # 任一通道 >= 此值算接近饱和
DARK_CODE = 8                     # 三通道都 <= 此值算暗像素
BLACK_WARN_CODE = 48              # 黑场均值高于此值提示残留黑电平/漏光（ISP 扣除后应更低）
BLACK_SKEW_RATIO = 1.5            # 黑场最大/最小通道比 >= 它：判为增益放大的残留黑电平
MIN_SIGNAL_FRACTION = 0.10        # 三通道平均：黑电平之上至少要有量程的 10%
# 平均通过不算通过：某一个通道可能已经贴着自己的噪声底，而均值被其他通道抬着走。
# 板上实测过 B 通道信号 5.49 码、黑场 stdev 3.85 码（SNR 1.4）却算出 3.96 倍增益的工况。
MIN_CHANNEL_SIGNAL_FRACTION = 0.05   # 每个通道扣黑后的信号占该通道剩余量程
MIN_SIGNAL_SNR = 6.0                 # 每个通道的信号 / 该通道黑场 stdev（噪声底）
# 相对判据不够：白卡暗时信号占剩余量程 20% 也"过线"，但只有 40 码、黑场噪声 ±4 码，
# 增益误差能到 10% 以上。所以再加一条绝对下限（黑场之上的码数）。
MIN_SIGNAL_CODES = 80.0
MAX_CLIP_FRACTION = 0.001         # 饱和采样一多，白电平就不可信
MAX_FRAME_CV = 0.03               # 帧间亮度变化（频闪、曝光不稳）
MIN_GAIN_FACTOR = 0.25            # 修正比越界说明测错了，不是"帮人调得更狠"
MAX_GAIN_FACTOR = 4.0

# 黑电平扣除所在的域。ISP 的 WB 增益是**线性**乘子，输出码值却过了一遍 gamma：
# 在码值域扣黑电平会把黑电平的相对权重算大，黑电平越大错得越多（板上实测过黑电平
# 占量程 30% 的工况，码值域与线性域的 B 通道方向相反）。GAMMA=1.0 等价于旧行为，
# 2.2 近似 sRGB；两个域都会算，方向不一致会告警。
GAMMA = 2.2
MAX_PEDESTAL_SIGNAL = 0.5         # 黑电平/信号超过它：先修 Bls，别指望增益能救

PREVIEW_ENABLED = True
PREVIEW_FPS = 10
# to_ide=True 只在 IDE 真的在取帧时安全：它启用 VO writeback + VENC JPEG，
# 没人消费时编码器 VB 池会被填满、把板子拖复位。串口/HDMI 调试设 False。
PREVIEW_TO_IDE = True
# 首帧做一次"横向色条"检查：IDE 预览的紫条来自 WBC/VENC 色度错行，帧缓冲里若也有条带，
# 这一项会抓出来（同一帧不同行的 B−G / R−G 相差很大）。测量前先确认帧数据是干净的。
ROW_PROFILE_ENABLED = True
ROW_PROFILE_LIMIT = 12            # |B−G| 或 |R−G| 超过它就算一行异常（8 bit 码值）
PROMPT_TIMEOUT_MS = 0             # 0 表示一直等；正整数为超时后放弃并报错

BLACK_RESULT_PATH = "/sdcard/sc132gs_wb_black.json"
RESULT_PATH = "/sdcard/sc132gs_wb_calibration.json"

CHANNEL_NAMES = ("R", "G", "B")
MANUAL_GAIN_NAMES = ("R", "Gr", "Gb", "B")   # SC132GS ISP CManualWb 的顺序
FULL_SCALE = 255                             # RGB565 展开到 8 位
LEVEL_BITS = 8
SENSOR_NAME = "SC132GS"
RESULT_KIND = "sc132gs_wb_black_white_level"


# ---------------- 基本几何 ----------------


def align16(value):
    """VO 层按 16 像素对齐的行距读；1080 宽显示时必须按 1088 摆画布。"""
    return (value + 15) & ~15


def exitpoint():
    """让出 CanMV 调度；主机上没有 os.exitpoint。"""
    try:
        os.exitpoint()
    except AttributeError:
        pass


def sample_roi(width, height):
    """中央 ROI_FRACTION 的区域，边界对齐到偶数（采样不跨行尾填充）。"""
    margin_x = int(width * (1.0 - ROI_FRACTION) / 2.0) & ~1
    margin_y = int(height * (1.0 - ROI_FRACTION) / 2.0) & ~1
    x1 = (width - margin_x) & ~1
    y1 = (height - margin_y) & ~1
    if x1 - margin_x < 64 or y1 - margin_y < 64:
        raise ValueError("采样区域太小：%dx%d" % (x1 - margin_x, y1 - margin_y))
    return (margin_x, margin_y, x1 - margin_x, y1 - margin_y)


def grid_points(roi):
    """均匀网格采样点；步长按采样数上限自动放大，避免一帧跑几十万次 get_pixel。

    每个点再按固定种子的伪随机量抖动半个步长以内：规则网格只要与画面里的周期性
    结构同相（摩尔纹、灯条、条纹、卡纸纹理），整组采样点就一直落在同一相位上，
    均值会带上系统性偏置，而黑白电平标定直接用这个均值算增益。

    种子固定，所以同一份配置每次采到的是同一组点：可复现，不是随机不可查。
    抖动取 LCG 的**高位**：线性同余的低位有短周期，用它算出来的偏移会重新变成规则网格。
    """
    x, y, width, height = roi
    needed = math.sqrt((width * height) / float(MAX_SAMPLES_PER_FRAME))
    # 只用 math.sqrt：CanMV 的 math 不保证有 ceil/floor，整数向上取整自己算。
    step = int(needed)
    if step < needed:
        step += 1
    step = max(GRID_STEP, step)
    right, bottom = x + width - 1, y + height - 1
    seed = 20261201
    points = []
    for py in range(y, y + height, step):
        for px in range(x, x + width, step):
            seed = (seed * 1103515245 + 12345) & 0x7FFFFFFF
            jitter_x = px + ((seed >> 16) % step)
            seed = (seed * 1103515245 + 12345) & 0x7FFFFFFF
            jitter_y = py + ((seed >> 16) % step)
            points.append((min(jitter_x, right), min(jitter_y, bottom)))
    return points


class Geometry:
    """可见区域、画布宽度与采样网格。画布 = stride/2，比可见宽度多出行尾填充。"""

    def __init__(self):
        self.visible_width = 0
        self.height = 0
        self.stride = 0
        self.roi = None
        self.points = None

    @property
    def canvas_width(self):
        return self.stride // 2

    def update(self, visible_width, height, stride):
        if (visible_width, height, stride) == (self.visible_width, self.height, self.stride):
            return
        self.visible_width, self.height, self.stride = visible_width, height, stride
        # ROI 与网格只跟几何有关：几何不变就不重建，采样循环里不再计算。
        self.roi = sample_roi(self.visible_width, self.height)
        self.points = grid_points(self.roi)


GEOMETRY = Geometry()


def validate_config():
    """配置错误一律在开相机之前报，不等到采了一半才发现。"""
    if SELF_CHECK:
        return
    if CALIBRATION_STAGE not in ("black", "white", "both"):
        raise ValueError("CALIBRATION_STAGE 必须是 'black' / 'white' / 'both'")
    if CAMERA_BACKEND not in ("auto", "dart", "sensor"):
        raise ValueError("CAMERA_BACKEND 只能是 auto / dart / sensor")
    if SENSOR_WIDTH < 64 or SENSOR_WIDTH > 1080:
        raise ValueError("SENSOR_WIDTH 必须在 64..1080 之间")
    if SENSOR_HEIGHT < 64 or SENSOR_HEIGHT > 1280:
        raise ValueError("SENSOR_HEIGHT 必须在 64..1280 之间")
    if type(EXPOSURE_US) is not int or EXPOSURE_US < 0 or EXPOSURE_US > 100000:
        raise ValueError("EXPOSURE_US 非法")
    if GAIN_MILLI != 0 and (type(GAIN_MILLI) is not int or GAIN_MILLI < 1000 or GAIN_MILLI > 28546):
        raise ValueError("GAIN_MILLI 必须在 1000..28546 之间（0 表示保留驱动值）")
    for name, value in (("WARMUP_FRAMES", WARMUP_FRAMES), ("SAMPLE_FRAMES", SAMPLE_FRAMES),
                        ("GRID_STEP", GRID_STEP), ("MAX_SAMPLES_PER_FRAME", MAX_SAMPLES_PER_FRAME),
                        ("FRAME_TIMEOUT_MS", FRAME_TIMEOUT_MS)):
        if type(value) is not int or value < 1:
            raise ValueError("%s 必须是正整数" % name)
    if not 0.01 <= ROI_FRACTION <= 1.0:
        raise ValueError("ROI_FRACTION 必须在 0.01..1.0 之间")
    if CLIP_CODE < 1 or CLIP_CODE > FULL_SCALE:
        raise ValueError("CLIP_CODE 必须在 1..%d 之间" % FULL_SCALE)
    if not 0 <= DARK_CODE < CLIP_CODE:
        raise ValueError("DARK_CODE 必须小于 CLIP_CODE")
    if not 0.0 <= MAX_CLIP_FRACTION < 1.0:
        raise ValueError("MAX_CLIP_FRACTION 必须在 0..1 之间")
    if not 0.0 < MIN_SIGNAL_FRACTION < 1.0:
        raise ValueError("MIN_SIGNAL_FRACTION 必须在 0..1 之间")
    if not 0.0 < MIN_CHANNEL_SIGNAL_FRACTION < 1.0:
        raise ValueError("MIN_CHANNEL_SIGNAL_FRACTION 必须在 0..1 之间")
    if MIN_SIGNAL_SNR <= 0:
        raise ValueError("MIN_SIGNAL_SNR 必须为正")
    if MIN_SIGNAL_CODES <= 0:
        raise ValueError("MIN_SIGNAL_CODES 必须为正")
    if not 0.0 < MIN_GAIN_FACTOR < 1.0 < MAX_GAIN_FACTOR:
        raise ValueError("增益修正比范围非法")
    if not 0.5 <= GAMMA <= 4.0:
        raise ValueError("GAMMA 必须在 0.5..4.0 之间（1.0 = 码值域，2.2 近似 sRGB）")
    if not 0.0 < MAX_PEDESTAL_SIGNAL <= 2.0:
        raise ValueError("MAX_PEDESTAL_SIGNAL 必须在 0..2 之间")
    if PREVIEW_FPS <= 0 or PREVIEW_FPS > 60:
        raise ValueError("PREVIEW_FPS 必须在 1..60 之间")
    for name, path in (("BLACK_RESULT_PATH", BLACK_RESULT_PATH), ("RESULT_PATH", RESULT_PATH)):
        if not isinstance(path, str) or not path.startswith("/"):
            raise ValueError("%s 必须是绝对路径" % name)


# ---------------- 文件 ----------------


def _exists(path):
    try:
        os.stat(path)
        return True
    except OSError as error:
        if error.args and error.args[0] == 2:
            return False
        raise


def _read_json(path):
    stream = open(path, "r")
    try:
        return json.loads(stream.read())
    finally:
        stream.close()


def _write_json(path, value):
    stream = open(path, "w")
    try:
        stream.write(json.dumps(value))
        stream.write("\n")
        stream.flush()
    finally:
        stream.close()


# ---------------- 统计 ----------------


class LevelStatistics:
    """多帧、三通道的有界统计。

    每帧样本带二阶矩，池化后仍能给出跨帧方差：光照轻微变化时 stdev 不会失真。
    """

    def __init__(self):
        self.frames = 0
        self.pixels = 0
        self.sums = [0.0] * 3
        self.squares = [0.0] * 3
        self.clipped = 0
        self.dark = 0
        self.frame_levels = []
        self.width = 0
        self.height = 0
        self.stride = 0
        self.roi = None

    def add(self, sample):
        count = sample["pixels"]
        self.frames += 1
        self.pixels += count
        for index in range(3):
            self.sums[index] += sample["mean"][index] * count
            self.squares[index] += sample["second_moment"][index] * count
        self.clipped += sample["clipped"]
        self.dark += sample["dark"]
        self.frame_levels.append(sample["level"])
        self.width, self.height = sample["width"], sample["height"]
        self.stride, self.roi = sample["stride"], sample["roi"]

    def result(self):
        if self.frames == 0 or self.pixels == 0:
            raise RuntimeError("没有采到任何样本")
        mean = [value / self.pixels for value in self.sums]
        stdev = [math.sqrt(max(0.0, self.squares[i] / self.pixels - mean[i] ** 2))
                 for i in range(3)]
        level = sum(self.frame_levels) / len(self.frame_levels)
        frame_cv = 0.0
        if level > 0 and len(self.frame_levels) > 1:
            variance = sum((value - level) ** 2 for value in self.frame_levels)
            frame_cv = math.sqrt(variance / len(self.frame_levels)) / level
        return {
            "frames": self.frames,
            "pixels_per_frame": self.pixels // self.frames,
            "mean_code": mean,
            "stdev_code": stdev,
            "clip_fraction": self.clipped / float(self.pixels),
            "dark_fraction": self.dark / float(self.pixels),
            "frame_level_mean": level,
            "frame_level_cv": frame_cv,
            "width": self.width,
            "height": self.height,
            "stride": self.stride,
            "roi": list(self.roi) if self.roi is not None else None,
        }


def measure_levels(img, points, roi, width, height, stride):
    """一帧的通道电平：均匀网格采样，返回均值、二阶矩、饱和与暗像素计数。

    用 get_pixel 而不是 get_histogram：histogram 只给 Lab 统计，而黑白电平要的是
    **通道原始码值**的比例，Lab 已经把增益混进去了。
    """
    sums = [0, 0, 0]
    squares = [0, 0, 0]
    clipped = 0
    dark = 0
    for index, point in enumerate(points):
        if (index & 0x3F) == 0:
            exitpoint()
        red, green, blue = img.get_pixel(point[0], point[1], rgbtuple=True)
        if red >= CLIP_CODE or green >= CLIP_CODE or blue >= CLIP_CODE:
            clipped += 1
        if red <= DARK_CODE and green <= DARK_CODE and blue <= DARK_CODE:
            dark += 1
        sums[0] += red
        sums[1] += green
        sums[2] += blue
        squares[0] += red * red
        squares[1] += green * green
        squares[2] += blue * blue
    count = len(points)
    if count == 0:
        raise RuntimeError("采样点为空")
    mean = [value / float(count) for value in sums]
    return {
        "mean": mean,
        "second_moment": [value / float(count) for value in squares],
        "pixels": count,
        "clipped": clipped,
        "dark": dark,
        "level": sum(mean) / 3.0,
        "width": width,
        "height": height,
        "stride": stride,
        "roi": list(roi),
    }


def report_row_profile(img, limit=ROW_PROFILE_LIMIT):
    """逐行采样，判断**帧数据**里有没有横向色条（与预览链路无关）。

    判据是**行间差异**，不是绝对值：整帧偏蓝是白平衡的事，横向条带的特征是
    "某些行的 B−G / R−G 与其它行明显不同"。所以取各行的色差，看得数的极差。

    预览的紫条来自 WBC/VENC 的色度错行，不进帧缓冲；但若 CSI/ISP 本身在丢行，
    帧数据里同样会看到条带——这一项就是用来把两者分开的。
    """
    width, height = img.width(), img.height()
    columns = (width // 8, width // 4, width // 2, (3 * width) // 4, (7 * width) // 8)
    step = max(1, height // 128)
    deltas_bg = []
    deltas_rg = []
    for y in range(0, height, step):
        exitpoint()
        red = green = blue = 0
        for x in columns:
            r, g, b = img.get_pixel(x, y, rgbtuple=True)
            red += r
            green += g
            blue += b
        count = float(len(columns))
        deltas_bg.append(blue / count - green / count)
        deltas_rg.append(red / count - green / count)
    spread_bg = max(deltas_bg) - min(deltas_bg)
    spread_rg = max(deltas_rg) - min(deltas_rg)
    worst = max(spread_bg, spread_rg)
    print("[WB] 帧数据横向色条检查：采样 %d 行，行间 B-G 极差 %.1f、R-G 极差 %.1f（上限 %.0f）"
          % (len(deltas_bg), spread_bg, spread_rg, limit))
    if worst > limit:
        print("[WARN] 帧数据里就有横向色条（不是预览问题）：CSI/ISP 在丢行或行错位，"
              "颜色标定与黑电平都会被污染，先修这个再测")
        return False
    print("[PASS] 帧数据没有横向色条：预览里的紫条来自 IDE 预览链路（WBC/VENC），不影响测量")
    return True


# ---------------- 标定数学 ----------------


def to_linear(code, gamma=GAMMA, full_scale=FULL_SCALE):
    """把 ISP 输出的码值还原成线性光。gamma 是 ISP gamma 的近似指数。"""
    if code < 0.0:
        raise ValueError("码值不能为负：%r" % (code,))
    return (code / float(full_scale)) ** gamma


def from_linear(value, gamma=GAMMA, full_scale=FULL_SCALE):
    """线性光回到码值；用来预测"写入增益之后白卡该是多少"。"""
    if value <= 0.0:
        return 0.0
    return float(full_scale) * (value ** (1.0 / gamma))


def _channel_gains(signal):
    """三通道信号 → ``CManualWb`` 四项 [R, Gr, Gb, B]；绿色两个相位都保持 1.0。"""
    green = signal[1]
    return [green / signal[0], 1.0, 1.0, green / signal[2]]


def calculate_correction(white_mean, black_mean, gamma=GAMMA, full_scale=FULL_SCALE,
                         black_stdev=None):
    """由黑电平与白电平给出相对当前 ISP 增益的修正比。

    ``white_mean`` / ``black_mean`` 按 [R, G, B]，返回的 ``relative_gain`` 按
    ``CManualWb`` 的 [R, Gr, Gb, B]。``black_stdev`` 可选：给出来就同时算每通道的
    信噪比（信号 / 黑场噪声底），用来判断这个通道的增益到底是不是噪声。

    **扣黑电平在线性域做，不在码值域做。** ISP 的 WB 增益是**线性**乘子，输出码值
    却过了一遍 gamma：在码值域相减，会把黑电平的相对权重算大（gamma 把暗部抬起），
    黑电平越大错得越多——板上实测过黑电平占到量程 30% 的工况，码值域与线性域给出的
    B 通道方向是**相反**的。所以这里以线性域为准，同时算出码值域（``gamma=1.0``）
    作对照，并给出两域方向是否一致，让人看到结果稳不稳。
    """
    if len(white_mean) != 3 or len(black_mean) != 3:
        raise ValueError("黑白电平必须各含三个通道")
    white = [float(value) for value in white_mean]
    black = [float(value) for value in black_mean]
    for value in white + black:
        if not math.isfinite(value) or value < 0.0 or value > float(full_scale):
            raise ValueError("黑白电平必须落在 0..%d：%r" % (full_scale, value))
    signal_code = [white[index] - black[index] for index in range(3)]
    if any(value <= 0.0 for value in signal_code):
        raise ValueError("扣掉黑电平后存在非正的白电平：白卡没铺满、曝光过高或黑场漏光")

    # 线性域：只有这个域里"增益 × 信号"才是线性的。
    linear_white = [to_linear(value, gamma, full_scale) for value in white]
    linear_black = [to_linear(value, gamma, full_scale) for value in black]
    signal_linear = [linear_white[index] - linear_black[index] for index in range(3)]
    if any(value <= 0.0 for value in signal_linear):
        raise ValueError("线性域扣掉黑电平后非正：黑电平接近白电平，先修 Bls 或提高曝光")
    gains = _channel_gains(signal_linear)
    code_gains = _channel_gains(signal_code)
    if any(not math.isfinite(value) or value <= 0 for value in gains + code_gains):
        raise ValueError("算出的增益修正比无效")

    # 两域方向是否一致：不一致说明结论取决于假定的 gamma，不能照写。
    directions_agree = all((gains[index] - 1.0) * (code_gains[index] - 1.0) >= 0.0
                           for index in (0, 3))
    black_level = sum(black) / 3.0
    span = max(float(full_scale) - black_level, 1.0)
    # 通道 → 增益下标：R→0、G→1（Gr/Gb 共用绿通道）、B→3。
    channel_slots = (0, 1, 3)
    # 每通道信号够不够：平均能过 10% 而单通道贴着噪声底是真实工况（B 曾经只剩 5.49 码）。
    channel_fraction = [signal_code[index] / max(float(full_scale) - black[index], 1.0)
                        for index in range(3)]
    snr = None
    if black_stdev is not None and len(black_stdev) == 3:
        # stdev 太小（量化到 0）时噪声底无法估计：记 None，别报一个假的大信噪比。
        snr = [None if float(black_stdev[index]) < 0.05
               else signal_code[index] / float(black_stdev[index]) for index in range(3)]
    return {
        "gamma": float(gamma),
        "black_mean": black,
        "white_mean": white,
        "signal": signal_code,
        "signal_linear": signal_linear,
        "green_signal": signal_code[1],
        "signal_fraction": (sum(signal_code) / 3.0) / span,
        "signal_fraction_channel": channel_fraction,
        "snr_channel": snr,
        "black_stdev_code": None if black_stdev is None else [float(v) for v in black_stdev],
        "black_fraction": black_level / float(full_scale),
        "black_domain": "linear",
        "relative_gain": gains,
        "relative_gain_code_domain": code_gains,
        "directions_agree": directions_agree,
        "gain_spread": [abs(gains[index] - code_gains[index]) for index in range(4)],
        # 码值域通道比：这是画面/检测器直接看到的偏色，与增益域是两回事。
        "ratio_before": [white[0] / white[1], 1.0, white[2] / white[1]],
        "ratio_signal": [signal_code[0] / signal_code[1], 1.0,
                         signal_code[2] / signal_code[1]],
        # 黑电平 / 信号：>1 表示黑电平比该通道的信号还大，扣黑电平非常不可靠。
        "pedestal_signal_ratio": max([black[index] / signal_code[index] for index in range(3)]),
        # 把修正比写进 ISP 之后，白卡预期落在这些码值上（预测，用来和复查对照）。
        "predicted_white_code": [from_linear(linear_white[index] * gains[channel_slots[index]],
                                             gamma, full_scale)
                                 for index in range(3)],
    }


def _weak_channel(correction):
    """找出信号最不够用的通道，返回 (下标, 说明)；都够用时返回 (None, None)。

    判据有两条：信号占该通道剩余量程的比例，以及信号 / 黑场噪声底。两条都要过：
    单看比例会放过"黑电平很低但信号也贴着噪声"的通道，单看信噪比会放过"噪声很小
    但信号本来就没多少"的通道。
    """
    worst = None
    for index in range(3):
        fraction = correction["signal_fraction_channel"][index]
        if correction["signal"][index] < MIN_SIGNAL_CODES:
            worst = (index, "%s 通道扣黑后只有 %.1f 码信号（下限 %.0f 码）：白卡太暗，"
                            "增益误差会被噪声放大" %
                     (CHANNEL_NAMES[index], correction["signal"][index], MIN_SIGNAL_CODES))
            break
        if fraction < MIN_CHANNEL_SIGNAL_FRACTION:
            reason = ("%s 通道扣黑后只剩 %.2f 码（占该通道剩余量程 %.1f%%，下限 %.0f%%）"
                      % (CHANNEL_NAMES[index], correction["signal"][index],
                         fraction * 100.0, MIN_CHANNEL_SIGNAL_FRACTION * 100.0))
            worst = (index, reason)
            break
    snr = correction["snr_channel"]
    if worst is None and snr is not None:
        for index in range(3):
            if snr[index] is not None and snr[index] < MIN_SIGNAL_SNR:
                worst = (index,
                         "%s 通道信号 %.1f 码 / 黑场噪声 %.2f 码 = 信噪比 %.1f（下限 %.0f）"
                         % (CHANNEL_NAMES[index], correction["signal"][index],
                            correction["black_stdev_code"][index], snr[index], MIN_SIGNAL_SNR))
                break
    return (None, None) if worst is None else worst


def check_correction(correction, white):
    """拒绝条件集中在一处：先报硬错误，再报"结果不稳健"的警告。"""
    if correction["signal_fraction"] < MIN_SIGNAL_FRACTION:
        raise RuntimeError("目标信号只占量程的 %.1f%%（下限 %.0f%%）；请提高曝光或增益"
                           % (correction["signal_fraction"] * 100.0,
                              MIN_SIGNAL_FRACTION * 100.0))
    # 逐通道再判一次：平均够不代表每个通道都够，单通道贴着噪声底算出的增益是噪声。
    index, reason = _weak_channel(correction)
    if index is not None:
        raise RuntimeError("白场在该通道上不可信：%s；这个通道的增益会是噪声。"
                           "提高曝光/照明让白卡更亮，或先把黑电平修小（Bls）再重测"
                           % reason)
    if white["clip_fraction"] > MAX_CLIP_FRACTION:
        raise RuntimeError("白场有 %.2f%% 接近饱和的采样（上限 %.2f%%）；请降低曝光或增益"
                           % (white["clip_fraction"] * 100.0, MAX_CLIP_FRACTION * 100.0))
    if white["frame_level_cv"] > MAX_FRAME_CV:
        raise RuntimeError("白场帧间亮度变化 %.2f%%（上限 %.0f%%）；换直流光源或缩短曝光"
                           % (white["frame_level_cv"] * 100.0, MAX_FRAME_CV * 100.0))
    gains = correction["relative_gain"]
    if min(gains) < MIN_GAIN_FACTOR or max(gains) > MAX_GAIN_FACTOR:
        raise RuntimeError("增益修正比 %s 超出 %g..%g；检查黑场漏光与白卡是否铺满"
                           % ([round(value, 3) for value in gains],
                              MIN_GAIN_FACTOR, MAX_GAIN_FACTOR))
    # 以下是"能算但不该照写"的情形：只警告，最终决定权在操作者。
    if correction["pedestal_signal_ratio"] > MAX_PEDESTAL_SIGNAL:
        print("[WARN] 黑电平已占该通道信号的 %.0f%%（阈值 %.0f%%）：扣黑电平的误差会被放大。"
              "先修 Bls（传感器残留黑电平）再重标，收益比调增益大"
              % (correction["pedestal_signal_ratio"] * 100.0, MAX_PEDESTAL_SIGNAL * 100.0))
    if not correction["directions_agree"]:
        print("[WARN] 线性域与码值域给出的修正方向不一致：结果取决于假定的 gamma=%.2f。"
              "这说明黑电平太大，两种算法各说各话——先修 Bls，或换更亮的目标重测"
              % correction["gamma"])


def snr_text(correction, index):
    """逐通道信噪比的显示文本；噪声底无法估计（黑场 stdev≈0）时说"未知"。"""
    snr = correction.get("snr_channel")
    if snr is None or snr[index] is None:
        return "/信噪比 未知"
    return "/信噪比 %0.1f" % snr[index]


def gains_for_target(scene_gain, relative):
    """把相对修正比乘到场景现有增益上，得到要写入的绝对 ``CManualWb.gain``。"""
    if len(scene_gain) != 4 or len(relative) != 4:
        raise ValueError("增益必须是四项 [R, Gr, Gb, B]")
    return [float(scene_gain[index]) * float(relative[index]) for index in range(4)]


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
            print("[WB] 固件没有 dart 模块（需把 tools/capi/src/mpy_module.c 编进固件）；"
                  "改用 CanMV Sensor")
    from media.sensor import Sensor
    import dart_board

    if dart_board.CAMERA_MODE is None:
        raise RuntimeError("固件没有编译 SC132GS 驱动；dart_board.CAMERA_MODE 为空")
    return "sensor", (dart_board, Sensor)


def release_noop():
    """sensor 后端的"归还"：下一次 snapshot 自会释放上一帧，这里只是占位。"""


class Camera:
    """两套后端，对外只用 open/start/close/readback/set_point/frame。

    **open() 只配置，start() 才开流。** 板端验证过的硬顺序：`Display.init()`
    必须在 `sensor.run()` 之前，反过来会直接把 VO/VB 搞崩、板子复位（见
    `tools/capi/README.md` 的"预览必须走硬件绑定"）。所以先 `open()` → 建预览 →
    再 `start()`。

    黑场与白场必须走同一条后端：两条后端的 ISP 参数来源、行对齐与时间戳都不同，
    混着采会让"黑白电平之比"带上驱动差异。
    """

    def __init__(self):
        self.backend, self.module = load_backend()
        if self.backend == "sensor":
            self.board, self.Sensor = self.module
            self.sensor = None
        else:
            self.board = self.Sensor = self.sensor = None
        self.started = False

    def describe(self):
        return self.backend

    def preview_geometry(self):
        """建预览用的画布尺寸，不需要先取帧。

        `dart` 后端的 stride 是 16 像素对齐后的结果（1080 → 1088，右侧 8 列填充）；
        `sensor` 后端的 snapshot 已压紧行距，画布就是采集宽度。
        """
        # 两种后端都按 16 对齐：dart 的 stride 本来就是对对齐后的（1088）；
        # sensor 的帧是 1080 密排，必须由 Preview 摆进 1088 画布再送显，否则
        # WBC / VENC（IDE 预览）会色度错行，出现品红/紫色横条。
        return (align16(SENSOR_WIDTH), SENSOR_HEIGHT)

    def open(self):
        if self.backend == "dart":
            self.module.open(exposure_us=EXPOSURE_US, gain_milli=GAIN_MILLI,
                             acquire_timeout_ms=ACQUIRE_TIMEOUT_MS)
            return
        # CanMV 顺序：reset → framesize → pixformat → 手动曝光；run() 留到 start()。
        sensor = self.board.camera_sensor()
        try:
            sensor.reset()
            sensor.set_framesize(width=SENSOR_WIDTH, height=SENSOR_HEIGHT)
            sensor.set_pixformat(self.Sensor.RGB565)
            sensor.auto_exposure(False)
        except BaseException:
            try:
                sensor.stop(is_del=True)
            except Exception:
                pass
            raise
        self.sensor = sensor

    def start(self):
        if self.backend == "dart":
            self.module.start()
        else:
            self.sensor.run()
            # run() 之后才有有效句柄，此时下发曝光/增益。
            self.set_point(EXPOSURE_US, GAIN_MILLI)
        self.started = True

    def close(self):
        if self.backend == "dart":
            # 没起来就失败时也要保证 close()：否则硬件不释放，下次 open 报忙。
            try:
                self.module.stop()
            except Exception as error:
                print("[WARN] dart.stop 失败: %s" % error)
            self.module.close()
            return
        if self.sensor is not None:
            try:
                self.sensor.stop()
            except Exception as error:
                print("[WARN] sensor.stop 失败: %s" % error)
            finally:
                self.sensor = None
        self.started = False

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
        import image

        if self.backend == "dart":
            width, height, stride, buffer = self.module.acquire(timeout_ms=FRAME_TIMEOUT_MS)
            GEOMETRY.update(min(width, stride // 2), height, stride)
            # Image 没有 stride 字段：按 stride//2 构造，右侧 8 列是 ISP 行尾填充。
            img = image.Image(stride // 2, height, image.RGB565,
                              alloc=image.ALLOC_REF, data=buffer)
            return img, self.module.release
        img = self.sensor.snapshot(timeout=FRAME_TIMEOUT_MS, auto_reboot=False)
        width, height = img.width(), img.height()
        # 帧本身是 width*2 密排；这里报的对齐 pitch 只用来算预览画布宽度，
        # 采样与 ROI 一律按 visible_width（真实帧宽）走。
        GEOMETRY.update(width, height, align16(width) * 2)
        return img, release_noop


# ---------------- 预览与确认 ----------------


class Preview:
    """实时 ISP 输出 + 透明 OSD。遮镜头、摆白卡都要看着画面来做。

    画布尺寸由调用方在**开流之前**给（`Camera.preview_geometry()`）：这版固件上
    `Display.init()` 必须早于 `sensor.run()`，否则 VO/VB 会被拖崩、板子复位。
    """

    def __init__(self, canvas_width, height):
        import image
        from media.display import Display

        self.display = Display
        self.canvas_width = canvas_width
        self.height = height
        self.interval_ms = max(1, 1000 // PREVIEW_FPS)
        self.reported = None
        self.overlay = None
        Display.init(Display.VIRT, width=canvas_width, height=height,
                     fps=PREVIEW_FPS, to_ide=PREVIEW_TO_IDE)
        self.overlay = image.Image(canvas_width, height, image.ARGB8888)
        # 窄帧（sensor 后端的 1080）先摆进对齐画布：VO 层按层宽推导行距，
        # 直接送 1080 宽的帧会让 WBC/VENC 色度错行 → 预览出现品红/紫色横条。
        self.canvas = None

    def due(self, now):
        return self.reported is None or time.ticks_diff(now, self.reported) >= self.interval_ms

    def begin_frame(self):
        self.overlay.clear()
        if self.canvas_width != GEOMETRY.visible_width:
            # 遮住 ISP 行尾填充；图像坐标原点仍在左上角。
            self.overlay.draw_rectangle(GEOMETRY.visible_width, 0,
                                        self.canvas_width - GEOMETRY.visible_width,
                                        self.height, color=(255, 0, 0, 0), fill=True)
        return self.overlay

    def matches(self):
        """实际帧的画布是否与建预览时假设的一致。"""
        return (self.canvas_width == GEOMETRY.canvas_width and
                self.height == GEOMETRY.height)

    def aligned(self, frame):
        """帧宽与画布宽不一致时，先拷进对齐画布；一致就原样送。"""
        if frame.width() == self.canvas_width:
            return frame
        import image

        if self.canvas is None:
            self.canvas = image.Image(self.canvas_width, self.height, image.RGB565)
            self.canvas.clear()
        self.canvas.draw_image(frame, 0, 0)
        return self.canvas

    def show(self, frame, overlay, now):
        self.display.show_image(self.aligned(frame))
        self.display.show_image(overlay, layer=self.display.LAYER_OSD0)
        self.reported = now

    def deinit(self):
        self.display.deinit()
        self.overlay = None
        self.canvas = None


class Terminal:
    """终端按键：非阻塞、一次最多读 16 个字符；IDE 终端关掉也不能拖住采集。"""

    def __init__(self):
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
            print("[WB] 终端按键不可用: %s；请点击画面按钮" % error)

    def read(self, limit=16):
        """读走并返回最多 limit 个字符；没有输入时立刻返回空串。"""
        if self.poller is None:
            return ""
        collected = ""
        for _ in range(limit):
            ready = self.poller.poll(0)
            if any(event[1] & self.poll_errors for event in ready):
                self.deinit()
                print("[WB] 终端已关闭")
                break
            if not ready or not any(event[1] & self.pollin for event in ready):
                break
            char = self.stdin.read(1)
            if not char:
                break
            collected += char
        return collected

    def deinit(self):
        try:
            if self.poller is not None:
                self.poller.unregister(self.stdin)
        finally:
            self.poller = self.stdin = None


class Confirmation:
    """等操作者准备好再采样。

    按一次才能过一步：上一步的点击不会自动放行下一步，否则"遮镜头"与"放白卡"
    会被一次点击一起跳过。没有预览时只能靠终端回车，且必须显式告知。
    """

    def __init__(self, camera, preview):
        self.camera = camera
        self.preview = preview
        self.touch = None
        self.terminal = Terminal()
        self.terminal.start()
        if preview is not None:
            try:
                from machine import TOUCH

                self.touch_down = TOUCH.EVENT_DOWN
                self.touch = TOUCH(TOUCH.DEV_IDE, range_x=GEOMETRY.canvas_width,
                                   range_y=GEOMETRY.height)
            except (ImportError, AttributeError, OSError, RuntimeError) as error:
                if str(error) == "IDE interrupt":
                    raise
                print("[WB] IDE 触摸不可用: %s；请用终端回车确认" % error)

    @staticmethod
    def layout(lines):
        """面板与按钮的位置只算一次，绘制与命中判定用同一份结果。"""
        top = 8
        title_height = 34
        line_height = 26
        button = (24, top + title_height + line_height * len(lines) + 16, 300, 56)
        panel_height = button[1] - top + button[3] + 12
        return (top, title_height, line_height, button, panel_height)

    def wait(self, title, lines):
        print("[WB] " + title)
        for line in lines:
            print("[WB]   " + line)
        print("[WB] 准备好后点击画面上的“继续”（或终端回车）")
        self._drain()
        started = time.ticks_ms()
        while True:
            exitpoint()
            frame, release = self.camera.frame()
            try:
                if self.preview is not None:
                    now = time.ticks_ms()
                    if self.preview.due(now):
                        overlay = self.preview.begin_frame()
                        self.draw(overlay, title, lines)
                        self.preview.show(frame, overlay, now)
            finally:
                release()
            if self._accepted(lines):
                print("[WB] 已确认：%s" % title)
                return
            if PROMPT_TIMEOUT_MS and time.ticks_diff(time.ticks_ms(), started) > PROMPT_TIMEOUT_MS:
                raise RuntimeError("等待确认超时（%d ms）：%s" % (PROMPT_TIMEOUT_MS, title))
            time.sleep_ms(50)

    def _drain(self):
        if self.touch is not None:
            while self.touch.read(5):
                exitpoint()
        self.terminal.read()

    def _accepted(self, lines):
        if self.touch is not None:
            x, y, width, height = self.layout(lines)[3]
            for point in self.touch.read(5):
                if point.event != self.touch_down:
                    continue
                if x <= point.x < x + width and y <= point.y < y + height:
                    return True
        return bool(self.terminal.read())

    def draw(self, overlay, title, lines):
        top, title_height, line_height, button, panel_height = self.layout(lines)
        overlay.draw_rectangle(8, top, GEOMETRY.canvas_width - 16, panel_height,
                              color=(200, 0, 0, 0), fill=True)
        overlay.draw_string_advanced(16, top + 8, 26, title, color=(255, 255, 255))
        for index, line in enumerate(lines):
            overlay.draw_string_advanced(16, top + title_height + index * line_height, 18, line,
                                        color=(255, 255, 0))
        overlay.draw_rectangle(button[0], button[1], button[2], button[3],
                              color=(32, 128, 64), fill=True)
        overlay.draw_string_advanced(button[0] + 100, button[1] + 14, 28, "继续",
                                     color=(255, 255, 255))
        if GEOMETRY.roi is not None:
            overlay.draw_rectangle(GEOMETRY.roi, color=(255, 255, 255))

    def deinit(self):
        self.terminal.deinit()
        if self.touch is not None:
            self.touch.deinit()
            self.touch = None


# ---------------- 标定流程 ----------------


class Calibrator:
    """两步流程：提示 → 预热 → 采样 → 接受或拒绝。"""

    def __init__(self, camera, preview):
        self.camera = camera
        self.preview = preview
        self.confirm = Confirmation(camera, preview)

    def sample(self, label, title, lines):
        """一个阶段的采样：遮镜头与摆白卡都走这一条路径，判据只在最后分支。"""
        if self.preview is None:
            print("[WB] 预览已关闭：请按提示准备好后回车确认；否则会采到错误画面")
        self.confirm.wait(title, lines)
        print("[WB] %s: 预热 %d 帧，再采 %d 帧" % (label, WARMUP_FRAMES, SAMPLE_FRAMES))
        stats = LevelStatistics()
        total = WARMUP_FRAMES + SAMPLE_FRAMES
        for index in range(total):
            exitpoint()
            frame, release = self.camera.frame()
            try:
                if index >= WARMUP_FRAMES:
                    stats.add(measure_levels(frame, GEOMETRY.points, GEOMETRY.roi,
                                             GEOMETRY.visible_width, GEOMETRY.height,
                                             GEOMETRY.stride))
                done = max(0, index + 1 - WARMUP_FRAMES)
                if self.preview is not None:
                    now = time.ticks_ms()
                    if self.preview.due(now):
                        overlay = self.preview.begin_frame()
                        self.draw_progress(overlay, label, done)
                        self.preview.show(frame, overlay, now)
                if done and (done % 5 == 0 or index + 1 == total):
                    print("[WB] %s: %d/%d 帧" % (label, done, SAMPLE_FRAMES))
            finally:
                release()
        result = stats.result()
        print("[WB] %s 电平 [R,G,B]=%s stdev=%s clip=%.3f%% frame_cv=%.2f%%" %
              (label, [round(value, 2) for value in result["mean_code"]],
               [round(value, 2) for value in result["stdev_code"]],
               result["clip_fraction"] * 100.0, result["frame_level_cv"] * 100.0))
        return result

    @staticmethod
    def draw_progress(overlay, label, done):
        if GEOMETRY.roi is not None:
            overlay.draw_rectangle(GEOMETRY.roi, color=(255, 255, 255))
        overlay.draw_string_advanced(8, 8, 18, "%s 采样 %d/%d" % (label, done, SAMPLE_FRAMES),
                                     color=(255, 255, 0))

    # ---- 两个阶段 ----

    def black_record(self, statistics):
        return {
            "version": 2,
            "kind": RESULT_KIND,
            "sensor": SENSOR_NAME,
            "stage": "black",
            "captured_ms": time.ticks_ms(),
            "exposure_us": EXPOSURE_US,
            "gain_milli": GAIN_MILLI,
            "signal_path": "isp_rgb565",
            "pixel_format": "RGB565",
            "level_bits": LEVEL_BITS,
            "full_scale": FULL_SCALE,
            "channel_order": list(CHANNEL_NAMES),
            "grid_step": GRID_STEP,
            "roi_fraction": ROI_FRACTION,
            "statistics": statistics,
        }

    @staticmethod
    def check_black(statistics):
        means = statistics["mean_code"]
        if statistics["clip_fraction"] > MAX_CLIP_FRACTION:
            raise RuntimeError("黑场有 %.2f%% 接近饱和的采样：镜头没遮住或遮光材料透光"
                               % (statistics["clip_fraction"] * 100.0))
        if max(means) > BLACK_WARN_CODE:
            skew = max(means) / max(min(means), 1e-9)
            if skew >= BLACK_SKEW_RATIO:
                # 板上实测：黑电平 B 102.6 / R 72.5 / G 57.7，正好按出厂 CManualWb
                # 增益 [1.12, 1, 1, 2.51] 排序——是残留黑电平被增益放大、再被 gamma
                # 抬起，不是漏光。这类偏置换增益治不好，要修 Bls。
                print("[WARN] 黑场 [R,G,B]=%s 分通道偏置（最大/最小=%.2f 倍）："
                      "更像传感器残留黑电平被 ISP 固定增益放大后又被 gamma 抬起，"
                      "而不是漏光。Bls.bls 目前只扣掉了一部分，先修它比调增益收益大"
                      % ([round(value, 1) for value in means], skew))
            else:
                # 三通道拉平（无偏色）但绝对码值偏高：可能是漏光，也可能是管线固定偏置
                # （gamma 曲线首点 154/1023 本身就有约 38 码）。换曝光再测一次就能分开：
                # 漏光随曝光变，固定偏置不变。本板实测（2026-12-02）是固定偏置。
                print("[WARN] 黑场 [R,G,B]=%s 三通道已拉平（最大/最小=%.2f 倍），"
                      "但绝对码值高于 %d" % ([round(value, 1) for value in means],
                                            skew, BLACK_WARN_CODE))
                print("[WARN] 判别方法：换一个明显不同的曝光再测——数值跟着变是漏光，"
                      "数值不变是 gamma/后级的固定偏置（本板实测为后者），可继续采白场")
        if statistics["frame_level_cv"] > MAX_FRAME_CV:
            print("[WARN] 黑场帧间变化 %.2f%%：检查遮光漏光与光源频闪"
                  % (statistics["frame_level_cv"] * 100.0))

    def load_black(self):
        if not _exists(BLACK_RESULT_PATH):
            raise RuntimeError("找不到黑场文件 %s；先跑 CALIBRATION_STAGE='black'" % BLACK_RESULT_PATH)
        record = _read_json(BLACK_RESULT_PATH)
        if record.get("kind") != RESULT_KIND or record.get("stage") != "black":
            raise RuntimeError("%s 不是本脚本的黑场结果" % BLACK_RESULT_PATH)
        if record.get("level_bits") != LEVEL_BITS or record.get("pixel_format") != "RGB565":
            raise RuntimeError("黑场文件不是 RGB565 8 bit 电平结果")
        if record.get("channel_order") != list(CHANNEL_NAMES):
            raise RuntimeError("黑场文件的通道顺序不是 %s" % (list(CHANNEL_NAMES),))
        if record.get("exposure_us") != EXPOSURE_US or record.get("gain_milli") != GAIN_MILLI:
            raise RuntimeError("黑场文件是 %s us / %s milli，当前设置是 %d us / %d milli"
                               % (record.get("exposure_us"), record.get("gain_milli"),
                                  EXPOSURE_US, GAIN_MILLI))
        return record["statistics"]

    def deinit(self):
        self.confirm.deinit()


def run_black(calibrator):
    statistics = calibrator.sample(
        "black", "黑场：请完全遮住镜头",
        ("曝光、增益、光路都不要动", "遮到画面全黑且不反光后点“继续”"))
    Calibrator.check_black(statistics)
    _write_json(BLACK_RESULT_PATH, calibrator.black_record(statistics))
    print("[WB] 黑场参考已保存: %s" % BLACK_RESULT_PATH)
    return statistics


def run_white(calibrator, black):
    white = calibrator.sample(
        "white", "白场：放白卡或 18% 灰卡",
        ("填满中央 70% 视野，照明均匀、不要反光", "保持同一曝光与增益，摆好后点“继续”"))
    calibration = calculate_correction(white["mean_code"], black["mean_code"],
                                       black_stdev=black.get("stdev_code"))
    check_correction(calibration, white)
    gains = calibration["relative_gain"]
    us_readback, gain_readback = calibrator.camera.readback()
    result = {
        "version": 3,
        "kind": RESULT_KIND,
        "sensor": SENSOR_NAME,
        "stage": "white",
        "captured_ms": time.ticks_ms(),
        "signal_path": "isp_rgb565",
        "pixel_format": "RGB565",
        "level_bits": LEVEL_BITS,
        "full_scale": FULL_SCALE,
        "channel_order": list(CHANNEL_NAMES),
        "manual_gain_order": list(MANUAL_GAIN_NAMES),
        "frame_size": (GEOMETRY.visible_width, GEOMETRY.height),
        "stride": GEOMETRY.stride,
        "grid_step": GRID_STEP,
        "roi_fraction": ROI_FRACTION,
        "roi": GEOMETRY.roi,
        "exposure_us": EXPOSURE_US,
        "gain_milli": GAIN_MILLI,
        "exposure_us_readback": us_readback,
        "gain_milli_readback": gain_readback,
        "black": black,
        "white": white,
        "calibration": calibration,
        # 只有这一项会被 sc132gs_wb_apply.py 写进场景。
        "relative_gain": gains,
    }
    print("[WB] 黑电平 [R,G,B]=%s（占量程 %.1f%%）" %
          ([round(value, 2) for value in calibration["black_mean"]],
           calibration["black_fraction"] * 100.0))
    print("[WB] 白场信号 [R,G,B]=%s（占量程 %.1f%%）" %
          ([round(value, 2) for value in calibration["signal"]],
           calibration["signal_fraction"] * 100.0))
    print("[WB] 逐通道可信度: %s" %
          ("；".join("%s 信号 %0.2f 码/占 %0.1f%%%s"
                     % (CHANNEL_NAMES[index], calibration["signal"][index],
                        calibration["signal_fraction_channel"][index] * 100.0,
                        snr_text(calibration, index))
                     for index in range(3)),))
    print("[WB] 当前通道比（码值）R/G=%.4f B/G=%.4f；扣黑后（信号）R/G=%.4f B/G=%.4f" %
          (calibration["ratio_before"][0], calibration["ratio_before"][2],
           calibration["ratio_signal"][0], calibration["ratio_signal"][2]))
    print("[WB] 相对修正比（线性域，gamma=%.2f）[R,Gr,Gb,B] = [%0.6f, %0.6f, %0.6f, %0.6f]" %
          ((calibration["gamma"],) + tuple(gains)))
    print("[WB] 对照：码值域（gamma=1.0）[R,Gr,Gb,B] = [%0.6f, %0.6f, %0.6f, %0.6f]%s" %
          (tuple(calibration["relative_gain_code_domain"]) +
           ("" if calibration["directions_agree"] else "  ← 方向与线性域相反",)))
    print("[WB] 写入后白卡预期码值 R/G/B = %s（复查时对照这一组）" %
          ([round(value, 1) for value in calibration["predicted_white_code"]],))
    _write_json(RESULT_PATH, result)
    print("[WB] 标定结果已保存: %s" % RESULT_PATH)
    print("[WB] 下一步：运行 sc132gs_wb_apply.py 写入 CManualWb；写完用白卡复查 a、b")
    return result


# ---------------- 自检 ----------------


def run_self_check():
    """标定数学与拒绝条件的自检；不开相机，主机上也能跑。"""
    checks = []

    def expect(label, condition):
        checks.append((label, bool(condition)))
        print("[%s] %s" % ("PASS" if condition else "FAIL", label))

    def refuse(label, function, *args):
        try:
            function(*args)
        except (ValueError, RuntimeError):
            expect(label, True)
        else:
            expect(label, False)

    def accept(label, function, *args):
        try:
            function(*args)
        except (ValueError, RuntimeError) as error:
            print("[SELF] %s: %s" % (label, error))
            expect(label, False)
        else:
            expect(label, True)

    # 中性目标：修正比与通道比都必须是 1。
    neutral = calculate_correction([176.0, 176.0, 176.0], [16.0, 16.0, 16.0])
    expect("中性目标的修正比是 1",
           all(abs(value - 1.0) < 1e-9 for value in neutral["relative_gain"]))
    expect("中性目标的通道比是 1",
           all(abs(value - 1.0) < 1e-9 for value in neutral["ratio_before"]))

    # 偏蓝只压 B，偏红只压 R：绿色永远是分母。
    blue = calculate_correction([150.0, 150.0, 240.0], [16.0, 16.0, 16.0], gamma=1.0)
    expect("码值域（gamma=1）偏蓝只压 B 增益",
           abs(blue["relative_gain"][0] - 1.0) < 1e-9 and
           abs(blue["relative_gain"][3] - 134.0 / 224.0) < 1e-9)
    red = calculate_correction([220.0, 150.0, 150.0], [10.0, 10.0, 10.0], gamma=1.0)
    expect("码值域（gamma=1）偏红只压 R 增益",
           abs(red["relative_gain"][0] - 140.0 / 210.0) < 1e-9 and
           abs(red["relative_gain"][3] - 1.0) < 1e-9)

    # 黑电平确实参与计算：白电平相同、黑电平不同，结果必须不同。
    flat_black = calculate_correction([150.0, 160.0, 170.0], [0.0, 0.0, 0.0])
    dark_black = calculate_correction([150.0, 160.0, 170.0], [30.0, 20.0, 10.0])
    expect("黑电平影响修正比",
           abs(flat_black["relative_gain"][3] - dark_black["relative_gain"][3]) > 1e-6)

    # 码值 ↔ 线性 往返。
    for code in (0.0, 1.0, 57.66, 255.0):
        expect("码值↔线性往返 %g" % code,
               abs(from_linear(to_linear(code), GAMMA) - code) < 1e-9)

    # 板上实测工况（2026-12-01）：黑电平占量程 30%，B 黑电平比 B 信号还大。
    # 这一组必须报出"两域方向不一致"，否则就不是在防这个问题。
    board = calculate_correction([180.10, 157.10, 187.52], [72.45, 57.66, 102.62])
    expect("板上工况：两域方向不一致被抓到", board["directions_agree"] is False)
    expect("板上工况：码值域抬 B、线性域压 B",
           board["relative_gain_code_domain"][3] > 1.0 and board["relative_gain"][3] < 1.0)
    expect("板上工况：黑电平/信号 > 1 被标记",
           board["pedestal_signal_ratio"] > MAX_PEDESTAL_SIGNAL)
    expect("板上工况：预测码值比原始更接近中性",
           abs(board["predicted_white_code"][2] / board["predicted_white_code"][1] - 1.0) <
           abs(board["white_mean"][2] / board["white_mean"][1] - 1.0))

    # 修正比在**信号**上确实归一：乘上增益后三个通道的信号（线性域）相等。
    channel_slots = (0, 1, 3)
    neutral_signals = [board["signal_linear"][index] * board["relative_gain"][channel_slots[index]]
                       for index in range(3)]
    expect("修正比在**信号**上确实归一",
           (max(neutral_signals) - min(neutral_signals)) / max(neutral_signals) < 1e-9)

    # 板上第二次实测（2026-12-01 下午）：白卡偏暗，B 通道扣黑后只剩 5.49 码，
    # 而 B 的黑场 stdev 有 3.85 码——这一组必须被**拒绝**，不能算出 3.96 倍增益。
    weak = calculate_correction([114.86, 94.26, 123.26], [57.02, 56.09, 117.77],
                                black_stdev=[0.46, 0.62, 3.85])
    expect("弱信号工况：单通道被判为不可信（B 只剩 5.5 码）",
           _weak_channel(weak)[0] is not None and weak["snr_channel"][2] < MIN_SIGNAL_SNR)
    refuse("弱信号工况被拒绝", check_correction, weak,
           {"clip_fraction": 0.0, "frame_level_cv": 0.0015})
    # 同一次实测的第一次（白卡亮、B 信号 84.9 码）是能用的：只该告警，不该拒绝。
    usable = calculate_correction([180.10, 157.10, 187.52], [72.45, 57.66, 102.62],
                                  black_stdev=[3.99, 2.00, 4.08])
    expect("可用工况：三通道信噪比都过线",
           all(value >= MIN_SIGNAL_SNR for value in usable["snr_channel"]))
    accept("可用工况不被拒绝", check_correction, usable,
           {"clip_fraction": 0.0, "frame_level_cv": 0.009})

    # 板上实测（2026-12-02）：白卡欠曝，信号只有 40 码、黑场 stdev 有 0 和 4.5，必须拒绝。
    dim = calculate_correction([105.45, 101.34, 106.49], [66.00, 64.47, 61.48],
                               black_stdev=[0.0, 1.54, 4.50])
    expect("黑场 stdev=0 时 SNR 记为未知，不报假天文数字",
           dim["snr_channel"][0] is None and dim["snr_channel"][2] is not None)
    refuse("白卡欠曝（信号仅 40 码）被拒绝", check_correction, dim,
           {"clip_fraction": 0.0, "frame_level_cv": 0.0029})
    # 同一台相机、白卡够亮的那一轮必须放行（信号 110 码）。
    bright = calculate_correction([162.05, 159.75, 177.48], [51.92, 53.38, 74.16],
                                  black_stdev=[3.85, 1.92, 1.21])
    accept("白卡够亮（信号 110 码）被放行", check_correction, bright,
           {"clip_fraction": 0.0, "frame_level_cv": 0.0101})

    # 拒绝条件。
    refuse("白电平不高于黑电平时拒绝",
           calculate_correction, [20.0, 20.0, 20.0], [20.0, 20.0, 20.0])
    refuse("通道数不是三个时拒绝", calculate_correction, [1.0, 2.0], [1.0, 2.0])
    refuse("电平超出量程时拒绝", calculate_correction, [300.0, 150.0, 150.0], [10.0, 10.0, 10.0])
    weak = calculate_correction([20.0, 20.0, 20.0], [18.0, 18.0, 18.0])
    refuse("信号不足量程 10% 时拒绝", check_correction, weak,
           {"clip_fraction": 0.0, "frame_level_cv": 0.0})
    good = calculate_correction([176.0, 176.0, 176.0], [16.0, 16.0, 16.0])
    refuse("白场饱和过多时拒绝", check_correction, good,
           {"clip_fraction": 0.5, "frame_level_cv": 0.0})
    refuse("白场频闪过大时拒绝", check_correction, good,
           {"clip_fraction": 0.0, "frame_level_cv": 0.5})
    wild = calculate_correction([250.0, 30.0, 250.0], [0.0, 0.0, 0.0])
    refuse("修正比越界时拒绝", check_correction, wild,
           {"clip_fraction": 0.0, "frame_level_cv": 0.0})
    accept("合法结果不被拒绝", check_correction, good,
           {"clip_fraction": 0.0, "frame_level_cv": 0.0})

    # 相对修正比 × 场景现有增益 = 要写入的绝对增益。
    applied = gains_for_target([1.1226616, 1.0, 1.0, 2.511838], [0.9, 1.0, 1.0, 1.1])
    expect("绝对增益按通道相乘",
           abs(applied[0] - 1.1226616 * 0.9) < 1e-9 and abs(applied[1] - 1.0) < 1e-9 and
           abs(applied[3] - 2.511838 * 1.1) < 1e-9)
    refuse("增益项数不是四项时拒绝", gains_for_target, [1.0, 1.0, 1.0], [1.0, 1.0, 1.0, 1.0])

    failures = [label for label, passed in checks if not passed]
    print("[SELF] %d 项通过，%d 项失败" % (len(checks) - len(failures), len(failures)))
    if failures:
        print("[FAIL] 自检失败: %s" % (failures,))
        return False
    print("[PASS] 自检通过：标定数学与拒绝条件符合预期")
    return True


# ---------------- 主流程 ----------------


def run():
    if SELF_CHECK:
        run_self_check()
        return
    validate_config()
    camera = Camera()
    preview = None
    calibrator = None
    try:
        camera.open()
        print("[CAM] backend=%s" % camera.describe())
        # 预览必须在开流之前建：这版固件上 Display.init() 晚了会把 VO/VB 拖崩。
        if PREVIEW_ENABLED:
            preview = Preview(*camera.preview_geometry())
        camera.start()
        us_readback, gain_readback = camera.readback()
        print("[INFO] camera open: 曝光us=%d 增益milli=%d（请求 %d / %d）" %
              (us_readback, gain_readback, EXPOSURE_US, GAIN_MILLI))
        frame, release = camera.frame()
        try:
            print("[PASS] first frame: 可见 %dx%d，画布 %d，stride=%d，RGB565" %
                  (GEOMETRY.visible_width, GEOMETRY.height,
                   GEOMETRY.canvas_width, GEOMETRY.stride))
            print("[INFO] 采样 ROI=%s，每帧 %d 个采样点" %
                  (GEOMETRY.roi, len(GEOMETRY.points)))
            if ROW_PROFILE_ENABLED:
                report_row_profile(frame)
            if preview is not None and not preview.matches():
                # 尺寸对不上只会让 OSD 被裁/留边，不重开显示（重开正是危险顺序）。
                print("[WARN] 预览画布 %dx%d 与实际帧画布 %dx%d 不一致；"
                      "把 SENSOR_WIDTH/HEIGHT 对齐，或关掉 PREVIEW_ENABLED"
                      % (preview.canvas_width, preview.height,
                         GEOMETRY.canvas_width, GEOMETRY.height))
        finally:
            release()

        calibrator = Calibrator(camera, preview)

        black = None
        if CALIBRATION_STAGE in ("black", "both"):
            black = run_black(calibrator)
            if CALIBRATION_STAGE == "black":
                print("[PASS] 只存了黑场；换 CALIBRATION_STAGE='white' 再跑白场")
                return
        if black is None:
            black = calibrator.load_black()
            print("[WB] 已读回黑场参考: %s" % BLACK_RESULT_PATH)
        run_white(calibrator, black)
        print("[PASS] 黑白电平标定完成")
    finally:
        # 顺序：先停 OSD/触摸/终端，再停相机；相机由 dart.close 释放硬件。
        if calibrator is not None:
            calibrator.deinit()
        if preview is not None:
            preview.deinit()
        camera.close()
        print("[CLEANUP] done")


if __name__ == "__main__":
    run()
