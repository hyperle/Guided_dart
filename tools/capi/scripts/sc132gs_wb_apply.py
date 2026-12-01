"""把 SC132GS 黑白电平标定的增益修正写进板端 ISP 场景；在 CanMV IDE 中运行。

`sc132gs_wb_calibrate.py` 只做测量；本脚本只做**文件写入**：把结果里的
`relative_gain` 乘到场景 JSON 的 `CManualWb.gain` 上，再把 `enable` 置 True。
它不开相机、不碰 VICAP/ISP 句柄，所以别的程序占着相机时也能跑。

与旧 `sc132gs_wb_apply.py` 的差别只有一处来源：旧脚本把一个**绝对**增益
（按硬编码的出厂 `CURRENT_PROFILE_GAIN` 反推）直接写进场景，板端场景被手工改过
那个比值就失真；现固件只有 ISP 之后的 RGB565，量不到 RAW 四相位，所以标定产出的是
**相对修正比**，这里乘上场景里**现有的** `CManualWb.gain`，不依赖任何出厂常量。

写法与判据沿用旧脚本：

* 只认 `stage == "white"` 的标定结果（黑场文件没有增益）；
* 场景里 `CManualWb` 必须**恰好一个**，`gain` 必须四项，否则报错而不是猜；
* 先备份（`BACKUP_SUFFIX`，已有备份不覆盖），再写同目录临时文件并 rename，
  中途断电不会留下截断的场景；
* 写完回读校验 `enable` 与四个增益，不对就用备份恢复。

VICAP 只在初始化时解析场景，所以新增益要**重启采集**（重跑取帧脚本或重启
`dart_app`）才生效，且 `awb_enable` / `wb_enable` 必须保持关闭——打开自适应等于
放弃这组标定。固件的数据库解析模式默认是 XML/JSON，改 JSON 就够；只有显式选择
BIN 解析模式的固件才读同名的 `.bin`，那时要用 SDK 的 `gen_isp_config_bin` 重新生成。

固定增益只中和**标定时的那个光源**：换灯、换曝光/增益、换白卡之后要重标。
"""

import json
import math
import os

# ---------------- 运行前修改这一段 ----------------

CALIBRATION_PATH = "/sdcard/sc132gs_wb_calibration.json"

# 全幅手动场景是 dart_app 用的那一份（SC132GS 跑 1080x1280，ISP 不缩放）。
# 只有在跑 640x480 裁剪模式时才需要把 "/bin/sc132gs-640x480_manual.json" 加进来。
SCENE_PATHS = (
    "/bin/sc132gs-1080x1280_manual.json",
)

BACKUP_SUFFIX = ".before-wb-calibrated"   # 已有备份不覆盖
CHECK_ONLY = False                        # True：只打印将要写入的值，不改文件
SELF_CHECK = False                        # True：跑写入逻辑自检，不碰任何场景文件

# 记录"哪份场景已经写成多少增益"。相对修正比是**乘法**，重复执行会再乘一次，
# 所以这里只做事后核对与提醒：写不进去只警告，不影响写入本身。
APPLIED_LOG_PATH = "/sdcard/sc132gs_wb_applied.json"

MIN_GAIN = 0.25                           # 写入后的绝对增益范围，防单位/顺序搞错
MAX_GAIN = 8.0

# 标定结果里，线性域与码值域的修正方向相反时，说明结论取决于假定的 gamma
# （黑电平太大，两种算法各说各话）。默认只警告：这类结果常常"越写越糟"，
# 但最终决定权在操作者；想直接拦住就把这里改成 True。
REFUSE_UNROBUST = False

MANUAL_GAIN_ORDER = ("R", "Gr", "Gb", "B")
CHANNEL_ORDER = ("R", "G", "B")
RESULT_KIND = "sc132gs_wb_black_white_level"
SENSOR_NAME = "SC132GS"
GREEN_SLOTS = (1, 2)                      # 黑白电平标定不动绿色相位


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


def _finite_positive(value):
    return type(value) in (int, float) and math.isfinite(value) and value > 0


# ---------------- 标定结果 ----------------


def validate_calibration(value):
    """校验一份标定结果，返回要用的字段；任何含糊都报错，不猜。"""
    if not isinstance(value, dict):
        raise RuntimeError("标定结果不是 JSON 对象")
    if value.get("kind") != RESULT_KIND or value.get("sensor") != SENSOR_NAME:
        raise RuntimeError("这不是 %s 的黑白电平标定结果（kind=%r sensor=%r）"
                           % (SENSOR_NAME, value.get("kind"), value.get("sensor")))
    if value.get("stage") != "white":
        raise RuntimeError("这不是白场结果（stage=%r）；黑场文件没有增益" % (value.get("stage"),))
    if value.get("channel_order") is not None and tuple(value["channel_order"]) != CHANNEL_ORDER:
        raise RuntimeError("channel_order=%r，期望 %r"
                           % (value.get("channel_order"), list(CHANNEL_ORDER)))
    order = value.get("manual_gain_order")
    if order is not None and tuple(order) != MANUAL_GAIN_ORDER:
        raise RuntimeError("manual_gain_order=%r，期望 %r" % (order, list(MANUAL_GAIN_ORDER)))
    relative = value.get("relative_gain")
    if not isinstance(relative, list) or len(relative) != 4:
        raise RuntimeError("relative_gain 必须是四项 [R,Gr,Gb,B]")
    gains = [float(item) for item in relative]
    for index, item in enumerate(gains):
        if not _finite_positive(item):
            raise RuntimeError("relative_gain 含非正或非有限值：%r" % (relative,))
    for index in GREEN_SLOTS:
        if abs(gains[index] - 1.0) > 1e-9:
            raise RuntimeError("relative_gain[%d]=%r：黑白电平标定只动 R/B，绿色应为 1.0"
                               % (index, gains[index]))
    if any(value <= 0 for value in (gains[0], gains[3])):
        raise RuntimeError("R/B 修正比必须为正：%r" % (relative,))
    calibration = value.get("calibration") or {}
    white = value.get("white") or {}
    robust = calibration.get("directions_agree")
    return {
        "relative_gain": gains,
        "exposure_us": value.get("exposure_us"),
        "gain_milli": value.get("gain_milli"),
        "gamma": calibration.get("gamma"),
        "directions_agree": None if robust is None else bool(robust),
        "signal_fraction": calibration.get("signal_fraction"),
        "ratio_before": calibration.get("ratio_before"),
        "predicted_white_code": calibration.get("predicted_white_code"),
        "clip_fraction": white.get("clip_fraction"),
        "frame_cv": white.get("frame_level_cv"),
    }


def load_calibration(path):
    if not _exists(path):
        raise RuntimeError("找不到标定结果 %s；先运行 sc132gs_wb_calibrate.py" % path)
    try:
        value = _read_json(path)
    except ValueError as error:
        raise RuntimeError("标定结果解析失败 %s: %s" % (path, error))
    return validate_calibration(value)


# ---------------- 场景 ----------------


def find_manual_wb(node, found=None):
    """收集场景里所有 ``CManualWb`` 块，不管它嵌在哪一层。"""
    if found is None:
        found = []
    if isinstance(node, dict):
        if node.get("class") == "CManualWb":
            found.append(node)
        for value in node.values():
            find_manual_wb(value, found)
    elif isinstance(node, list):
        for value in node:
            find_manual_wb(value, found)
    return found


def bin_path_for(scene_path):
    """场景 JSON 对应的 ``.bin`` 数据库路径（只用于提示，不写它）。"""
    head, _, name = scene_path.rpartition("/")
    for suffix in ("_manual.json", "_auto.json", ".json"):
        if name.endswith(suffix):
            name = name[:-len(suffix)]
            break
    return head + "/" + name + ".bin"


def patch_scene(scene, relative, path="<scene>"):
    """把相对修正比乘进场景的 ``CManualWb``；返回改动描述。"""
    arch = scene.get("ARCH")
    if isinstance(arch, str) and not arch.startswith("ISP8000"):
        print("[WARN] %s 的 ARCH=%r 不是 ISP8000 场景" % (path, arch))
    nodes = find_manual_wb(scene)
    if len(nodes) != 1:
        raise RuntimeError("%s 中 CManualWb 块数量为 %d，期望 1 个" % (path, len(nodes)))
    node = nodes[0]
    gain = node.get("gain")
    if not isinstance(gain, list) or len(gain) != 4:
        raise RuntimeError("%s 的 CManualWb.gain 不是四个数" % path)
    old_gain = [float(item) for item in gain]
    if any(not _finite_positive(item) for item in old_gain):
        raise RuntimeError("%s 的现有 CManualWb.gain 无效：%r" % (path, old_gain))
    new_gain = [old_gain[index] * relative[index] for index in range(4)]
    if min(new_gain) < MIN_GAIN or max(new_gain) > MAX_GAIN:
        raise RuntimeError("%s 写入后的增益 %r 超出 %g..%g；先检查标定结果与增益顺序"
                           % (path, [round(value, 6) for value in new_gain], MIN_GAIN, MAX_GAIN))
    changed = (node.get("enable") is not True or
               any(abs(new_gain[index] - old_gain[index]) > 1e-12 for index in range(4)))
    old_enable = node.get("enable")
    enable_changed = old_enable is not True
    node["enable"] = True
    node["gain"] = new_gain
    return {
        "path": path,
        "old_gain": old_gain,
        "new_gain": new_gain,
        "old_enable": old_enable,
        "enable_changed": enable_changed,
        "changed": changed,
    }


def detect_reapplied(old_gain, record):
    """场景里现有的增益是否正是上一次本脚本写进去的那一组。

    相对修正比是乘法，重复执行会把修正再乘一遍（0.63 写两次变 0.40）。备份能救回来，
    但先提醒一句更省事：这里只在"现增益正好等于上次写入值"时才判定，不做猜测。
    """
    if not isinstance(record, dict):
        return False
    written = record.get("gain")
    if not isinstance(written, list) or len(written) != 4:
        return False
    return all(abs(float(written[index]) - old_gain[index]) <= 1e-9 for index in range(4))


def _load_applied(path):
    if not _exists(path):
        return {}
    try:
        value = _read_json(path)
    except (ValueError, OSError):
        return {}
    return value if isinstance(value, dict) else {}


def _save_applied(path, records):
    try:
        _write_text(path, json.dumps(records) + "\n")
    except OSError as error:
        print("[WARN] 应用记录写入失败 %s: %s；不影响场景本身" % (path, error))


def apply_scene(path, relative, applied=None):
    """改一个场景文件：备份 → 写临时文件 → rename → 回读校验。"""
    text = _read_text(path)
    try:
        scene = json.loads(text)
    except ValueError as error:
        raise RuntimeError("场景 JSON 解析失败 %s: %s" % (path, error))
    change = patch_scene(scene, relative, path)
    print("[WB] scene: %s" % path)
    print("[WB] CManualWb enable=%r gain %s -> %s" %
          (change["old_enable"], [round(value, 6) for value in change["old_gain"]],
           [round(value, 6) for value in change["new_gain"]]))
    print("[WB] 相对旧增益 = %s" % ([round(value, 4) for value in relative],))
    if change["enable_changed"]:
        print("[WB] CManualWb.enable 曾不是 True，已置为 True：否则这组增益不生效")
    if not change["changed"]:
        print("[WB] 增益无变化")
    if isinstance(applied, dict) and detect_reapplied(change["old_gain"], applied.get(path)):
        print("[WARN] 现增益就是上一次本脚本写入的那组：相对修正是乘法，再写一次会再乘一遍")
        print("[WARN] 若上次写入已生效，请先用 %s 恢复再决定" % (path + BACKUP_SUFFIX))
    if CHECK_ONLY:
        print("[WB] CHECK_ONLY=True：未写入")
        change["written"] = False
        return change

    backup = path + BACKUP_SUFFIX
    if _exists(backup):
        print("[WB] 保留已有备份: %s" % backup)
    else:
        _write_text(backup, text)
        print("[WB] 备份原文件: %s" % backup)

    # 先写同目录临时文件再 rename：中途断电不会留下截断的场景。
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

    verify = find_manual_wb(_read_json(path))
    if len(verify) != 1 or verify[0].get("enable") is not True:
        raise RuntimeError("回读失败：%s 的 CManualWb 状态不正确；用备份 %s 恢复"
                           % (path, backup))
    written = [float(value) for value in verify[0]["gain"]]
    if len(written) != 4 or any(abs(written[i] - change["new_gain"][i]) > 1e-6 for i in range(4)):
        raise RuntimeError("回读失败：%s 增益为 %r，期望 %r；用备份 %s 恢复" %
                           (path, written, change["new_gain"], backup))
    print("[WB] 回读确认: CManualWb.enable=True gain=%s" %
          ([round(value, 6) for value in written],))
    if isinstance(applied, dict):
        applied[path] = {"gain": change["new_gain"],
                         "relative_gain": list(relative)}
    change["written"] = True
    return change


def check_robust(calibration):
    """结果是否稳健：线性域与码值域方向一致才算。

    不一致说明结论取决于标定脚本假定的 gamma 指数——这种结果写进去常常"越写越糟"。
    ``REFUSE_UNROBUST = True`` 时直接拦下，否则只警告。
    """
    if calibration.get("directions_agree") is not False:
        return
    message = ("这份标定的线性域与码值域修正方向相反（gamma=%s）：黑电平太大，"
               "结论取决于 gamma 假设。先修场景的 Bls（传感器残留黑电平）再重标更可靠"
               % calibration.get("gamma"))
    if REFUSE_UNROBUST:
        raise RuntimeError(message + "；REFUSE_UNROBUST=True 已拒绝写入")
    print("[WARN] " + message)
    if calibration.get("predicted_white_code"):
        print("[WARN] 写入后白卡预期码值 = %s；复查时对照它，变差就用备份恢复"
              % ([round(value, 1) for value in calibration["predicted_white_code"]],))


def apply_calibration(calibration, scene_paths=None):
    """把一份标定写进所有配置的场景，返回每处改动。"""
    if scene_paths is None:
        scene_paths = SCENE_PATHS
    if not scene_paths:
        raise RuntimeError("SCENE_PATHS 为空")
    check_robust(calibration)
    relative = calibration["relative_gain"]
    print("[WB] 标定: exposure=%s us gain=%s milli 信号=%.1f%% 通道比=%s" %
          (calibration["exposure_us"], calibration["gain_milli"],
           (calibration["signal_fraction"] or 0.0) * 100.0,
           [round(value, 4) for value in (calibration["ratio_before"] or [])]))
    print("[WB] 写入 relative_gain [R,Gr,Gb,B] = %s" %
          ([round(value, 6) for value in relative],))
    applied = _load_applied(APPLIED_LOG_PATH)
    changes = []
    for path in scene_paths:
        if not _exists(path):
            raise RuntimeError("找不到场景文件 %s" % path)
        if _exists(bin_path_for(path)):
            print("[WB] 注意：%s 也存在；只有显式选择 BIN 解析模式的固件才读它"
                  % bin_path_for(path))
        changes.append(apply_scene(path, relative, applied))
    if any(change.get("written") for change in changes):
        _save_applied(APPLIED_LOG_PATH, applied)
        print("[WB] 应用记录: %s（重复执行时据此提醒）" % APPLIED_LOG_PATH)
    return changes


# ---------------- 自检 ----------------


def run_self_check():
    """写入逻辑的自检；只在内存里改字典，不碰任何场景文件。"""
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

    def scene_with(gain, enable=True):
        return {"ARCH": "ISP8000_V2201.Manual_ext",
                "root": [{"driver": [{"class": "CManualWb", "enable": enable, "gain": gain}]}]}

    good = {"version": 2, "kind": RESULT_KIND, "sensor": SENSOR_NAME, "stage": "white",
            "channel_order": list(CHANNEL_ORDER), "manual_gain_order": list(MANUAL_GAIN_ORDER),
            "relative_gain": [0.8, 1.0, 1.0, 1.2],
            "calibration": {"signal_fraction": 0.5, "ratio_before": [1.2, 1.0, 0.9]}}
    valid = validate_calibration(good)
    expect("合法标定结果通过校验", valid["relative_gain"] == [0.8, 1.0, 1.0, 1.2])

    def mutate(**changes):
        value = dict(good)
        value.update(changes)
        return value

    refuse("黑场结果被拒绝", validate_calibration, mutate(stage="black"))
    refuse("别的 kind 被拒绝", validate_calibration, mutate(kind="roi_color_feature"))
    refuse("别的 sensor 被拒绝", validate_calibration, mutate(sensor="SC038HGS"))
    refuse("绿色相位被改被拒绝", validate_calibration, mutate(relative_gain=[0.8, 0.9, 1.0, 1.2]))
    refuse("增益项数不对被拒绝", validate_calibration, mutate(relative_gain=[0.8, 1.0, 1.0]))
    refuse("增益顺序不对被拒绝", validate_calibration,
           mutate(manual_gain_order=["B", "Gb", "Gr", "R"]))
    refuse("非数值增益被拒绝", validate_calibration, mutate(relative_gain=[0.8, "x", 1.0, 1.2]))

    # 写入：绝对增益 = 场景现有增益 × 相对修正比，绿色相位不动。
    scene = scene_with([1.1226616, 1.0, 1.0, 2.511838])
    change = patch_scene(scene, valid["relative_gain"], "scene.json")
    expect("绝对增益按通道相乘",
           abs(change["new_gain"][0] - 1.1226616 * 0.8) < 1e-9 and
           abs(change["new_gain"][1] - 1.0) < 1e-9 and
           abs(change["new_gain"][3] - 2.511838 * 1.2) < 1e-9)
    expect("写入后 enable 为 True",
           find_manual_wb(scene)[0]["enable"] is True and change["changed"])

    # enable 原本是 False 时要说出来，否则增益白写。
    disabled = scene_with([1.0, 1.0, 1.0, 1.0], enable=False)
    expect("enable=False 会被标记",
           patch_scene(disabled, [1.0, 1.0, 1.0, 1.0], "scene.json")["enable_changed"])

    # 相对修正比是乘法：现增益正好是上次写入值时要能认出来，否则会写第二次。
    expect("认出上一次的写入结果",
           detect_reapplied([1.0, 1.0, 1.0, 2.0], {"gain": [1.0, 1.0, 1.0, 2.0]}))
    expect("增益被改过就不算重复",
           not detect_reapplied([1.0, 1.0, 1.0, 2.0], {"gain": [1.0, 1.0, 1.0, 3.0]}))
    expect("没有记录时不算重复", not detect_reapplied([1.0, 1.0, 1.0, 2.0], None))

    # 方向不一致的结果：默认只警告（放行），开了 REFUSE_UNROBUST 才拦。
    global REFUSE_UNROBUST
    fragile = validate_calibration(mutate(calibration={"signal_fraction": 0.5,
                                                       "gamma": 2.2,
                                                       "directions_agree": False}))
    expect("脆弱的标定结果被识别", fragile["directions_agree"] is False)
    expect("方向一致的结果不算脆弱",
           validate_calibration(mutate(calibration={"directions_agree": True}))
           ["directions_agree"] is True)
    saved = REFUSE_UNROBUST
    REFUSE_UNROBUST = False
    accept("方向不一致默认只警告", check_robust, fragile)
    REFUSE_UNROBUST = True
    refuse("REFUSE_UNROBUST 时拦下方向不一致的结果", check_robust, fragile)
    REFUSE_UNROBUST = saved

    # 一个场景里两个 CManualWb 必须报错，不能挑一个写。
    doubled = scene_with([1.0, 1.0, 1.0, 1.0])
    doubled["root"].append({"class": "CManualWb", "enable": True, "gain": [1, 1, 1, 1]})
    refuse("两个 CManualWb 被拒绝", patch_scene, doubled, [1.0, 1.0, 1.0, 1.0], "scene.json")
    refuse("gain 项数不对被拒绝", patch_scene, scene_with([1.0, 1.0, 1.0]),
           [1.0, 1.0, 1.0, 1.0], "scene.json")
    refuse("现有增益非正被拒绝", patch_scene, scene_with([1.0, 0.0, 1.0, 1.0]),
           [1.0, 1.0, 1.0, 1.0], "scene.json")
    refuse("写入结果越界被拒绝", patch_scene, scene_with([8.0, 1.0, 1.0, 1.0]),
           [2.0, 1.0, 1.0, 1.0], "scene.json")

    failures = [label for label, passed in checks if not passed]
    print("[SELF] %d 项通过，%d 项失败" % (len(checks) - len(failures), len(failures)))
    if failures:
        print("[FAIL] 自检失败: %s" % (failures,))
        return False
    print("[PASS] 自检通过：写入逻辑与拒绝条件符合预期")
    return True


# ---------------- 主流程 ----------------


def main():
    if SELF_CHECK:
        run_self_check()
        return
    calibration = load_calibration(CALIBRATION_PATH)
    changes = apply_calibration(calibration)
    written = [change for change in changes if change.get("written")]
    if written:
        print("[PASS] 场景已写入；重启采集（重跑脚本或重启 dart_app）后 ISP 才生效")
        print("[WB] 用白卡/灰卡复查输出 Lab：a、b 应接近 0；AWB 必须保持关闭")
    else:
        print("[PASS] 仅检查，未写入任何文件")
    return changes


if __name__ == "__main__":
    main()
