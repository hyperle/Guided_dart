"""按实测黑电平修正 ISP 场景的 `Bls.bls`（黑电平扣除），在 CanMV IDE 中运行。

黑电平扣除是**源头**：ISP 先把 `Bls.bls` 从 RAW 码值里减掉，再乘 `CManualWb` 增益、
过 `CCcm` 矩阵、过 `CGamma64` 曲线。所以只要 `Bls` 少扣了几十码，后面三步会把它放大成
可见的暗部偏色——板上实测：遮住镜头时 ISP 输出 `[R,G,B] = [57.0, 56.1, 117.8]`，
B 比 G 高出一倍多，就是"暗部发蓝"的来源。这类偏置**换增益治不好**：增益会同时缩放
黑电平和信号，暗部仍被偏置顶着。

本脚本做的是反问题：由"遮住镜头时测到的输出码值"反推出 ISP 之前还有多少黑电平没扣掉，
再给出新的 `Bls.bls`。

模型（顺序与实体 ISP 一致，参数全部**读自场景文件本身**，不硬编码）：

    code8 = Gamma64( CCcm( gain × (raw - bls) ) )

于是反推链是：实测码值 → Gate 反查 Gamma64 → 乘 `CCcm` 的逆矩阵 → 除以 `CManualWb.gain`
→ 得到每通道残留 RAW 码值 → `bls_new = bls_old + residual`。

三条必须知道的前提：

1. **一次只走一步**：`STEP < 1` 只扣掉估计残留的一部分。模型对 gamma 与 CCM 的假设、
   以及遮光时可能的漏光都会带来误差，尤其 B 通道（它被 2.5 倍增益放大，反推最敏感）。
   扣多了会把真实的暗部细节压成 0，而且三个通道压得不一样时**又**会出现色偏。
   流程固定为：改 `Bls` → 重启板子 → 重跑 `sc132gs_wb_calibrate.py` 的 `"black"` 阶段
   → 再跑本脚本，直到残留降到几码、三个通道拉平。
2. **黑电平最低只能到 gamma 曲线的下限**：本 SDK 的 `CGamma64` 是标准曲线，首点
   154/1023，即输入 0 也会输出约 38 码（8 bit）。所以修好 `Bls` 之后遮挡镜头仍会读到
   ~38–45 码，那是色调曲线抬起来的**设计值**，不是没扣干净；要更低只能改 gamma，
   而那会整体改变 Lab 阈值，不在这个脚本的范围内。
3. **`Bls.bls` 是四通道** `[R, Gr, Gb, B]`，两个绿通道共用同一个绿通道估计值。

场景改完不会立刻生效：VICAP 只在初始化时解析参数文件，要重启采集（重跑取帧脚本或
重启 `dart_app`）；出镜像还要 `k230 make` + 烧录。写前自动备份，写后回读校验。
"""

import json
import math
import os

# ---------------- 运行前修改这一段 ----------------

# 上一次"遮住镜头"的测量结果（sc132gs_wb_calibrate.py 的 black 阶段产物）。
BLACK_RESULT_PATH = "/sdcard/sc132gs_wb_black.json"

SCENE_PATHS = (
    "/bin/sc132gs-1080x1280_manual.json",
)

# 被测的那份场景：黑场码值是从它这条链路（增益/CCM/gamma）出来的，只有它能反推。
# 其余场景共用同一个"传感器黑电平"，各自按自己的增益换算。
MEASURED_SCENE = "/bin/sc132gs-1080x1280_manual.json"

# 测量时场景里生效的 Bls。None = 就是场景现在这份（只有"测完立刻跑本脚本"时才成立）。
# 改过 Bls 之后没有重新测量，又跑本脚本，等于把"我们自己的改动"当成"还有多少没扣"。
MEASURED_BLS = None

# 只扣掉估计残留的这个比例。1.0 = 一次扣干净（不推荐：模型误差会让某些通道过扣）。
STEP = 0.75

CHECK_ONLY = False          # True：只打印将要写入的值，不改文件
SELF_CHECK = False          # True：跑模型自检，不碰任何文件

BACKUP_SUFFIX = ".before-bls"     # 已有备份不覆盖
MIN_BLS = 0
MAX_BLS = 512                     # RAW10 量程的 1/2：再大就是填错单位了
MIN_RESIDUAL_CODES = 1.0          # 估计残留低于它：已经扣到位，不再动
FULL_SCALE = 1023                 # RAW10
OUT_BITS = 255                    # ISP 输出按 8 bit 码值处理

BLACK_KIND = "sc132gs_wb_black_white_level"
# 三通道 → 场景四项增益的下标：R→0、G→1（Gr；Gb 通常与它相等）、B→3。
CHANNEL_SLOTS = (0, 1, 3)


# ---------------- 文件 ----------------


def _exists(path):
    try:
        os.stat(path)
        return True
    except OSError as error:
        if error.args and error.args[0] == 2:
            return False
        raise


def _read_text(path):
    stream = open(path, "r")
    try:
        return stream.read()
    finally:
        stream.close()


def _write_text(path, text):
    stream = open(path, "w")
    try:
        stream.write(text)
        stream.flush()
    finally:
        stream.close()


def _read_json(path):
    return json.loads(_read_text(path))


# ---------------- 场景模型 ----------------


def _block(scene, name):
    """在场景里按 class 名找唯一模块块。"""
    found = []

    def walk(node):
        if isinstance(node, dict):
            if node.get("class") == name:
                found.append(node)
            for value in node.values():
                walk(value)
        elif isinstance(node, list):
            for value in node:
                walk(value)

    walk(scene)
    if len(found) != 1:
        raise RuntimeError("场景里 %s 块数量为 %d，期望 1 个" % (name, len(found)))
    return found[0]


def invert3(matrix):
    """3×3 逆矩阵（行主序）。奇异时报错，不返回半个矩阵。"""
    if len(matrix) != 9:
        raise ValueError("CCM 必须是 3×3")
    a, b, c, d, e, f, g, h, i = [float(value) for value in matrix]
    det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    if abs(det) < 1e-9:
        raise ValueError("CCM 奇异，无法求逆（det=%r）" % det)
    return [(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det,
            (f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det,
            (d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det]


class SceneModel:
    """从场景读出的 ISP 参数与正/反向模型。参数不硬编码，换板换传感器都一样。"""

    def __init__(self, scene):
        bls = _block(scene, "Bls").get("bls")
        if not isinstance(bls, list) or len(bls) != 4:
            raise RuntimeError("Bls.bls 必须是四项 [R, Gr, Gb, B]")
        self.bls = [float(value) for value in bls]
        wb = _block(scene, "CManualWb").get("gain")
        if not isinstance(wb, list) or len(wb) != 4:
            raise RuntimeError("CManualWb.gain 必须是四项 [R, Gr, Gb, B]")
        self.gain = [float(value) for value in wb]
        ccm = _block(scene, "CCcm").get("ccmatrix")
        if not isinstance(ccm, list) or len(ccm) != 9:
            raise RuntimeError("CCcm.ccmatrix 必须是 3×3")
        self.ccm = [float(value) for value in ccm]
        self.ccm_inv = invert3(self.ccm)
        curve = _block(scene, "CGamma64").get("curve")
        if not isinstance(curve, list) or len(curve) < 2:
            raise RuntimeError("CGamma64.curve 至少要有两个点")
        self.curve = [float(value) for value in curve]
        if any(self.curve[i] > self.curve[i + 1] for i in range(len(self.curve) - 1)):
            raise RuntimeError("CGamma64.curve 不是单调递增，反查会不唯一")
        dgain = _block(scene, "CDgain")
        self.dgain = [float(dgain.get("digital_gain_r", 1) or 1),
                      float(dgain.get("digital_gain_gr", 1) or 1),
                      float(dgain.get("digital_gain_b", 1) or 1)]
        # 场景里的增益是四项 [R, Gr, Gb, B]，通道是三通道 [R, G, B]：
        # 绿通道用 Gr（Gr/Gb 在参数文件里通常相等），B 在第 4 项。
        # 踩过一次：按 gain[2] 取 B，取到的是 Gb=1.0，B 的残留被高估了 2.5 倍。
        self.inverse_gain = [0.0, 0.0, 0.0]
        for index, slot in enumerate(CHANNEL_SLOTS):
            if self.gain[slot] <= 0.0:
                raise RuntimeError("CManualWb.gain 第 %d 项必须为正：%r"
                                   % (slot, self.gain[slot]))
            self.inverse_gain[index] = 1.0 / (self.gain[slot] * self.dgain[index])

    # ---- 曲线 ----

    def gamma_curve_of(self, out_value):
        """输出码值 → 曲线输入（10 bit 单位）。低于首点时按 0 处理。"""
        value = out_value * FULL_SCALE / float(OUT_BITS)
        curve = self.curve
        if value <= curve[0]:
            return 0.0
        span = FULL_SCALE / float(len(curve) - 1)
        for index in range(len(curve) - 1):
            if curve[index] <= value <= curve[index + 1]:
                ratio = (value - curve[index]) / (curve[index + 1] - curve[index])
                return (index + ratio) * span
        return FULL_SCALE

    def gamma_apply(self, input_10):
        """曲线输入（10 bit）→ 输出码值（8 bit）。"""
        curve = self.curve
        if input_10 <= 0.0:
            return curve[0] * OUT_BITS / float(FULL_SCALE)
        span = FULL_SCALE / float(len(curve) - 1)
        position = input_10 / span
        index = min(int(position), len(curve) - 2)
        value = curve[index] + (position - index) * (curve[index + 1] - curve[index])
        return value * OUT_BITS / float(FULL_SCALE)

    # ---- 反推：输出码值 → 每通道 RAW 残留 ----

    def residual_from_codes(self, codes):
        """遮住镜头测到的三通道码值 → 每通道仍未被扣掉的 RAW 码值。"""
        if len(codes) != 3:
            raise ValueError("码值必须三个通道")
        after_gamma = [self.gamma_curve_of(value) / FULL_SCALE for value in codes]
        after_ccm = [sum(self.ccm_inv[row * 3 + column] * after_gamma[column]
                         for column in range(3)) for row in range(3)]
        return [after_ccm[index] * FULL_SCALE * self.inverse_gain[index]
                for index in range(3)]

    # ---- 正向：RAW 残留 → 预测输出码值 ----

    def predict_codes(self, residual):
        after_gain = [residual[index] / (FULL_SCALE * self.inverse_gain[index])
                      for index in range(3)]
        after_ccm = [sum(self.ccm[row * 3 + column] * after_gain[column]
                         for column in range(3)) for row in range(3)]
        return [self.gamma_apply(max(value, 0.0) * FULL_SCALE) for value in after_ccm]

    def propose(self, black_codes, step=STEP):
        """由一次黑场测量给出新的 Bls.bls（四项，绿通道共用）。

        **只有"被测的那份场景"可以这么用**：测量码值是这份场景的增益/CCM/gamma 走出来的，
        换成另一份增益不同的场景（例如 VGA 模式那份）再反推，会把增益差异当成黑电平差异。
        多场景落地请用 ``estimate_sensor_black()`` + ``propose_bls()``。
        """
        sensor_black = self.estimate_sensor_black(black_codes)
        result = self.propose_bls(sensor_black, step)
        result["residual"] = [sensor_black[index] - self.bls[index] for index in range(3)]
        return result

    def estimate_sensor_black(self, black_codes):
        """遮住镜头的码值 → 传感器黑电平（RAW 码值，与场景增益无关的物理量）。"""
        residual = self.residual_from_codes(black_codes)
        return [self.bls[index] + residual[index] for index in range(3)]

    def propose_bls(self, sensor_black, step=STEP):
        """给定传感器黑电平，算这份场景该用的 Bls.bls 与改完之后的预测码值。

        传感器黑电平是硬件属性，同一颗传感器在各份场景里都一样；每份场景只差在
        它自己当前扣了多少、增益多大。所以：``bls_new = bls_old + step × (sensor_black - bls_old)``。
        """
        if len(sensor_black) != 3:
            raise ValueError("传感器黑电平必须三个通道")
        proposal = []
        for index in range(3):
            value = self.bls[index] + step * (float(sensor_black[index]) - self.bls[index])
            if not math.isfinite(value):
                raise ValueError("bls 估计不是有限值：%r" % (value,))
            # RAW 码值是整数级别的偏置，小数位没有意义：取整再写回场景。
            proposal.append(min(max(round(value), MIN_BLS), MAX_BLS))
        return {
            "sensor_black": [float(value) for value in sensor_black],
            "bls": [proposal[0], proposal[1], proposal[1], proposal[2]],
            "predicted_codes": self.predict_codes(
                [float(sensor_black[index]) - proposal[index] for index in range(3)]),
            "floor_codes": self.gamma_apply(0.0),
        }


def load_black(path):
    """读一次 black 阶段的测量结果，返回三通道码值与噪声（stdev 可选）。"""
    if not _exists(path):
        raise RuntimeError("找不到黑场测量结果 %s；先跑 sc132gs_wb_calibrate.py 的 black 阶段"
                           % path)
    value = _read_json(path)
    if value.get("kind") != BLACK_KIND or value.get("stage") != "black":
        raise RuntimeError("%s 不是 black 阶段的测量结果（stage=%r）" % (path, value.get("stage")))
    statistics = value.get("statistics") or {}
    codes = statistics.get("mean_code")
    if not isinstance(codes, list) or len(codes) != 3:
        raise RuntimeError("%s 缺少三通道 mean_code" % path)
    codes = [float(item) for item in codes]
    if any(not math.isfinite(item) or item < 0 or item > OUT_BITS for item in codes):
        raise RuntimeError("黑场码值超出 0..%d：%r" % (OUT_BITS, codes))
    stdev = statistics.get("stdev_code")
    if isinstance(stdev, list) and len(stdev) == 3:
        stdev = [float(item) for item in stdev]
    else:
        stdev = None
    return {"codes": codes, "stdev": stdev,
            "exposure_us": value.get("exposure_us"), "gain_milli": value.get("gain_milli")}


# ---------------- 写入场景 ----------------


def patch_scene(scene, bls):
    """把新的四通道 bls 写进场景，返回旧值；不改其它任何字段。"""
    node = _block(scene, "Bls")
    old = node.get("bls")
    if not isinstance(old, list) or len(old) != 4:
        raise RuntimeError("Bls.bls 必须是四项 [R, Gr, Gb, B]")
    old = [float(value) for value in old]
    values = [float(value) for value in bls]
    if len(values) != 4:
        raise ValueError("新的 bls 必须是四项 [R, Gr, Gb, B]")
    for value in values:
        if not math.isfinite(value) or value < MIN_BLS or value > MAX_BLS:
            raise RuntimeError("bls 取值 %r 超出 %d..%d" % (value, MIN_BLS, MAX_BLS))
    node["bls"] = values
    return old


def apply_scene(path, bls):
    """改一个场景文件：备份 → 写临时文件 → rename → 回读校验。"""
    text = _read_text(path)
    try:
        scene = json.loads(text)
    except ValueError as error:
        raise RuntimeError("场景 JSON 解析失败 %s: %s" % (path, error))
    old = patch_scene(scene, bls)
    print("[BLS] scene: %s" % path)
    print("[BLS] Bls.bls %s -> %s" % ([round(value, 1) for value in old],
                                      [value for value in bls]))
    if old == [float(value) for value in bls]:
        print("[BLS] 与现值相同，无需写入")
        return {"path": path, "old": old, "new": bls, "written": False}
    if CHECK_ONLY:
        print("[BLS] CHECK_ONLY=True：未写入")
        return {"path": path, "old": old, "new": bls, "written": False}

    backup = path + BACKUP_SUFFIX
    if _exists(backup):
        print("[BLS] 保留已有备份: %s" % backup)
    else:
        _write_text(backup, text)
        print("[BLS] 备份原文件: %s" % backup)

    temporary = path + ".tmp"
    _write_text(temporary, json.dumps(scene))
    try:
        os.rename(temporary, path)
    except OSError:
        try:
            os.remove(path)
        except OSError:
            pass
        os.rename(temporary, path)

    written = [float(value) for value in _block(_read_json(path), "Bls")["bls"]]
    if any(abs(written[index] - bls[index]) > 1e-9 for index in range(4)):
        raise RuntimeError("回读失败：Bls.bls 为 %r，期望 %r；用备份 %s 恢复"
                           % (written, bls, backup))
    print("[BLS] 回读确认: Bls.bls = %s" % ([round(value, 1) for value in written],))
    return {"path": path, "old": old, "new": bls, "written": True}


# ---------------- 自检 ----------------


def run_self_check():
    """模型与写入逻辑的自检；用合成场景，不碰任何真实文件。"""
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

    def scene_with(bls=(32, 32, 32, 32), gain=(1.1226616, 1.0, 1.0, 2.511838)):
        # 用最小但结构完整的场景：一个 root、一个 driver 列表。
        return {"ARCH": "ISP8000_V2201.Manual_ext",
                "root": [{"driver": [
                    {"class": "CManualWb", "enable": True, "gain": list(gain)},
                    {"class": "CCcm", "bit": 13, "enable": True,
                     "ccmatrix": [1.588925, -0.369739, -0.219185,
                                  0.1628, 0.963526, -0.126327,
                                  0.329318, -0.4923343, 1.163015]},
                    {"class": "CDgain", "digital_gain_r": 1, "digital_gain_gr": 1,
                     "digital_gain_gb": 1, "digital_gain_b": 1},
                    {"class": "Bls", "bls": list(bls)},
                    {"class": "CGamma64", "enable": True, "standard": True,
                     "curve": [154, 211, 254, 290, 321, 349, 374, 397, 419, 440,
                               459, 478, 496, 513, 529, 545, 560, 575, 589, 603,
                               617, 630, 643, 655, 667, 679, 691, 703, 714, 725,
                               736, 747, 757, 767, 777, 787, 797, 806, 815, 824,
                               833, 841, 850, 858, 866, 874, 882, 890, 897, 905,
                               912, 919, 926, 933, 940, 947, 954, 961, 968, 975,
                               982, 989, 996, 1023]},
                ]}]}

    model = SceneModel(scene_with())
    expect("CCM 行和≈1（灰进灰出）",
           all(abs(sum(model.ccm[row * 3:(row + 1) * 3]) - 1.0) < 1e-3 for row in range(3)))
    expect("gamma 下限 = 输入 0 的输出（约 38 码）",
           abs(model.gamma_apply(0.0) - 38.4) < 0.5)

    # 正/反向模型必须互相抵消：随便挑一个 RAW 残留。
    # 只测不饱和的区间：残留大到把 CCM/曲线推到满量程时，反查天然回到满值，往返不成立。
    for residual in ([0.0, 0.0, 0.0], [40.0, 32.0, 60.0], [90.0, 80.0, 120.0]):
        codes = model.predict_codes(residual)
        back = model.residual_from_codes(codes)
        expect("正向↔反向往返 %s" % ([round(v) for v in residual],),
               all(abs(back[index] - residual[index]) < 1.5 for index in range(3)))

    # 当前 bls=32 时，用板上实测的两组黑场反推。
    floor = model.gamma_apply(0.0)
    board1 = model.propose([72.45, 57.66, 102.62], step=1.0)
    board2 = model.propose([57.02, 56.09, 117.77], step=1.0)
    expect("板上第一组：推出传感器黑电平在 bls..量程 之内",
           all(32 <= value <= FULL_SCALE for value in board1["sensor_black"]))
    expect("板上第二组：B 的黑电平高于 R",
           board2["sensor_black"][2] > board2["sensor_black"][0] + 10.0)
    expect("满量程残留会饱和（这时反查已无信息）",
           model.predict_codes([FULL_SCALE] * 3)[0] > 200.0 and
           model.residual_from_codes([255, 255, 255])[0] > 300.0)
    expect("扣满之后预测输出落在 gamma 下限附近",
           max(board2["predicted_codes"]) <= floor + 1.0)
    expect("两组的 R 通道估计接近（同一硬件，相差应远小于 B）",
           abs(board1["sensor_black"][0] - board2["sensor_black"][0]) <
           abs(board1["sensor_black"][2] - board2["sensor_black"][2]))

    # STEP 只走一步时必须比扣满更保守。
    half = model.propose([57.02, 56.09, 117.77], step=0.5)
    expect("STEP 越小改动越小",
           half["bls"][3] < board2["bls"][3] and
           half["predicted_codes"][2] > board2["predicted_codes"][2])

    # 多场景：传感器黑电平是硬件属性，增益不同的场景必须得到**同一个** bls。
    # （踩过一次：拿 1080x1280 的黑场码值直接套 VGA 场景的 1:1:1 增益反推，
    #   把增益差异算成了黑电平差异，B 从 169 变成 189。）
    model_vga = SceneModel(scene_with(gain=(1.0, 1.0, 1.0, 1.0)))
    plain = model.propose_bls([70.8, 66.9, 184.0], 0.9)
    vga = model_vga.propose_bls([70.8, 66.9, 184.0], 0.9)
    expect("同黑电平、不同增益的场景得到相同 bls", plain["bls"] == vga["bls"])
    expect("但按各自增益反推会分叉（旧写法的坑）",
           model.propose([57.02, 56.09, 117.77], 0.9)["bls"][3] !=
           model_vga.propose([57.02, 56.09, 117.77], 0.9)["bls"][3])

    # 写入逻辑。
    scene = scene_with()
    old = patch_scene(scene, [70.8, 66.9, 66.9, 184.0])
    expect("写入改的是 Bls 且保留旧值",
           old == [32.0, 32.0, 32.0, 32.0] and
           _block(scene, "Bls")["bls"] == [70.8, 66.9, 66.9, 184.0])
    refuse("四项之外的 bls 被拒绝", patch_scene, scene_with(), [1, 2, 3])
    refuse("超出量程的 bls 被拒绝", patch_scene, scene_with(), [700, 32, 32, 32])
    refuse("缺 Bls 块被拒绝", _block, scene_with(), "CNoSuchBlock")
    refuse("奇异 CCM 被拒绝", invert3, [1, 1, 1, 1, 1, 1, 1, 1, 1])

    failures = [label for label, passed in checks if not passed]
    print("[SELF] %d 项通过，%d 项失败" % (len(checks) - len(failures), len(failures)))
    if failures:
        print("[FAIL] 自检失败: %s" % (failures,))
        return False
    print("[PASS] 自检通过：反推模型与写入逻辑符合预期")
    return True


# ---------------- 主流程 ----------------


def main():
    if SELF_CHECK:
        run_self_check()
        return
    black = load_black(BLACK_RESULT_PATH)
    print("[BLS] 黑场测量: R/G/B = %s 码（曝光 %s us，增益 %s milli）" %
          ([round(value, 2) for value in black["codes"]],
           black["exposure_us"], black["gain_milli"]))
    if black["stdev"] is not None:
        print("[BLS] 黑场噪声 stdev = %s 码" %
              ([round(value, 2) for value in black["stdev"]],))
    if not 0.0 < STEP <= 1.0:
        raise ValueError("STEP 必须在 0..1 之间")
    for path in SCENE_PATHS:
        if not _exists(path):
            raise RuntimeError("找不到场景文件 %s" % path)

    # 传感器黑电平是硬件属性：只从"被测的那份场景"反推一次，再套到所有场景上。
    # 否则把一份场景的增益差异当成黑电平差异（VGA 场景的 CManualWb 是 1:1:1 的）。
    reference = SceneModel(_read_json(MEASURED_SCENE))
    if MEASURED_BLS is not None:
        if len(MEASURED_BLS) != 3:
            raise ValueError("MEASURED_BLS 必须是三项 [R, G, B]")
        measured_bls = [float(value) for value in MEASURED_BLS]
    else:
        measured_bls = reference.bls[:3]
        print("[BLS] 注意：MEASURED_BLS=None，按“测量时生效的 Bls = 场景现值 %s”处理。"
              % ([round(value, 1) for value in measured_bls],))
        print("[BLS]       改过 Bls 却没重新测量就跑本脚本，会把我们自己的改动当成残留。")
    # 反推用"测量时"的 bls，而不是场景现值：两次之间的改动不算残留。
    residual = reference.residual_from_codes(black["codes"])
    sensor_black = [measured_bls[index] + residual[index] for index in range(3)]
    print("[BLS] 由 %s 反推：残留 %s + 测量时 Bls %s → 传感器黑电平 %s 码（RAW10）" %
          (MEASURED_SCENE, [round(value, 1) for value in residual],
           [round(value, 1) for value in measured_bls],
           [round(value, 1) for value in sensor_black]))
    if max(sensor_black) < MIN_RESIDUAL_CODES:
        print("[BLS] 传感器黑电平已接近 0：无需改动")
    for path in SCENE_PATHS:
        model = SceneModel(_read_json(path))
        proposal = model.propose_bls(sensor_black, STEP)
        print("\n[BLS] %s" % path)
        print("[BLS] 当前 Bls.bls   = %s" % ([round(value, 1) for value in model.bls],))
        print("[BLS] 还差多少没扣   = %s 码" %
              ([round(sensor_black[index] - model.bls[index], 1) for index in range(3)],))
        print("[BLS] 建议 Bls.bls   = [%g, %g, %g, %g]（STEP=%.2f）" %
              tuple(proposal["bls"] + [STEP]))
        print("[BLS] 改为建议值后，遮挡镜头预期 R/G/B = %s 码（gamma 下限 %.1f）" %
              ([round(value, 1) for value in proposal["predicted_codes"]], proposal["floor_codes"]))
        remaining = [sensor_black[index] - proposal["bls"][index] for index in range(3)]
        if max(remaining) <= 0.5 and min(remaining) >= -0.5:
            print("[BLS] 已扣到估计值：不再改动")
            continue
        if min(remaining) < -8.0:
            print("[WARN] 有通道会过扣（估计黑电平低于当前 Bls 超过 8 码）：遮光可能漏光，"
                  "或模型误差偏大；上板后先看该通道暗部是否被压平")
        apply_scene(path, proposal["bls"])
    print("\n[BLS] 改完要**重启采集**（重跑取帧脚本或重启 dart_app）才生效；出镜像要 "
          "k230 make + 烧录")
    print("[BLS] 然后重跑 sc132gs_wb_calibrate.py 的 CALIBRATION_STAGE=\"black\"，"
          "三通道应明显拉平（不要求降到 0：gamma 曲线的下限就在那）")


if __name__ == "__main__":
    main()
