"""Write an SC132GS RAW10 white-balance calibration into the board ISP scene.

``sc132gs_wb_calibrate.py`` only measures; this script writes the measured
``manual_gain`` into the ``CManualWb`` block of the SC132GS manual scene JSON
under ``/bin``, which is what the ISP applies.  It runs in the CanMV
MicroPython REPL and only touches files: it opens no camera, VICAP or ISP
handle, so it is safe while another program is using the camera.

VICAP parses the scene when it initialises, so the new gains take effect at the
next capture start: rerun the capture script, or restart ``dart_app``.  The
firmware's database parse mode defaults to XML/JSON, so editing this JSON is
enough; only firmware that explicitly selects ``VICAP_DATABASE_PARSE_HEADER``
reads ``sc132gs-1080x1280.bin`` instead, and then that file has to be
regenerated with the SDK tool ``src/rtsmart/mpp/tools/gen_isp_config_bin``.

Keep the ISP automatic white balance off (``awb_enable``/``wb_enable`` = 0) or
it overrides these gains, and remember that a fixed gain only neutralises the
illuminant that was calibrated.
"""

import json
import math
import os


# ---------------- Edit these settings before running ----------------
CALIBRATION_PATH = "/sdcard/sc132gs_wb_calibration.json"
# The full-sensor manual scene is the one dart_app uses: SC132GS runs its
# 1080x1280 mode and the ISP scales the whole view.  Add
# "/bin/sc132gs-640x480_manual.json" only when running the 640x480 crop mode.
SCENE_PATHS = (
    "/bin/sc132gs-1080x1280_manual.json",
)
BACKUP_SUFFIX = ".before-wb-calibrated"   # Never overwrites an existing backup.
CHECK_ONLY = False                        # True: print the change, write nothing.

MIN_GAIN = 0.25                           # Reject unit or order mistakes early.
MAX_GAIN = 8.0

MANUAL_GAIN_ORDER = ("R", "Gr", "Gb", "B")


def _finite_positive(value):
    return type(value) in (int, float) and math.isfinite(value) and value > 0


def _read_json(path):
    stream = open(path, "r")
    try:
        return json.loads(stream.read())
    finally:
        stream.close()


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


def _exists(path):
    try:
        os.stat(path)
        return True
    except OSError as error:
        if error.args and error.args[0] == 2:
            return False
        raise


def load_calibration(path):
    """Return the validated manual gains of a white-stage calibration file."""
    if not _exists(path):
        raise RuntimeError("找不到标定结果 %s；先运行 sc132gs_wb_calibrate.py" % path)
    value = _read_json(path)
    if value.get("sensor") != "SC132GS":
        raise RuntimeError("标定结果的 sensor 不是 SC132GS")
    if value.get("stage") != "white":
        raise RuntimeError("这不是白场标定结果（stage=%r）；黑场文件没有增益"
                           % value.get("stage"))
    if value.get("raw_bits") != 10:
        raise RuntimeError("标定结果不是 SC132GS RAW10")
    order = value.get("manual_gain_order")
    if order is not None and tuple(order) != MANUAL_GAIN_ORDER:
        raise RuntimeError("manual_gain_order=%r，期望 %r" % (order, list(MANUAL_GAIN_ORDER)))
    gain = value.get("manual_gain")
    if not isinstance(gain, list) or len(gain) != 4:
        raise RuntimeError("manual_gain 必须是四个数 [R,Gr,Gb,B]")
    result = [float(item) for item in gain]
    for item in result:
        if not _finite_positive(item):
            raise RuntimeError("manual_gain 含非正或非有限值：%r" % (gain,))
        if not MIN_GAIN <= item <= MAX_GAIN:
            raise RuntimeError("manual_gain=%r 超出手动增益范围 %g..%g，检查增益顺序"
                               % (gain, MIN_GAIN, MAX_GAIN))
    target = value.get("target") or {}
    calibration = value.get("calibration") or {}
    return {
        "manual_gain": result,
        "exposure_us": value.get("exposure_us"),
        "analog_gain": value.get("analog_gain"),
        "signal_fraction": calibration.get("signal_fraction"),
        "green_mismatch": calibration.get("green_mismatch"),
        "frame_cv": target.get("frame_level_cv"),
    }


def find_manual_wb(node, found=None):
    """Collect every ``CManualWb`` block, wherever the scene nests it."""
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
    """Return the matching ``.bin`` database path for a scene JSON path."""
    head, _, name = scene_path.rpartition("/")
    for suffix in ("_manual.json", "_auto.json", ".json"):
        if name.endswith(suffix):
            name = name[:-len(suffix)]
            break
    return head + "/" + name + ".bin"


def apply_scene(path, gain):
    """Patch one scene file and return the change description."""
    text = _read_text(path)
    try:
        scene = json.loads(text)
    except ValueError as error:
        raise RuntimeError("场景 JSON 解析失败 %s: %s" % (path, error))
    arch = scene.get("ARCH")
    if isinstance(arch, str) and not arch.startswith("ISP8000"):
        print("[WARN] %s 的 ARCH=%r 不是 ISP8000 场景" % (path, arch))
    nodes = find_manual_wb(scene)
    if len(nodes) != 1:
        raise RuntimeError("%s 中 CManualWb 块数量为 %d，期望 1 个" % (path, len(nodes)))
    node = nodes[0]
    if not isinstance(node.get("gain"), list) or len(node["gain"]) != 4:
        raise RuntimeError("%s 的 CManualWb.gain 不是四个数" % path)
    old_gain = [float(value) for value in node["gain"]]
    if any(value <= 0 or not math.isfinite(value) for value in old_gain):
        raise RuntimeError("%s 的现有 CManualWb.gain 无效：%r" % (path, old_gain))
    enable_changed = node.get("enable") is not True

    relative = [gain[index] / old_gain[index] for index in range(4)]
    print("[WB] scene: %s" % path)
    print("[WB] CManualWb enable=%r gain %s -> %s" %
          (node.get("enable"), [round(value, 6) for value in old_gain],
           [round(value, 6) for value in gain]))
    print("[WB] relative to the previous scene gain = %s" %
          ([round(value, 4) for value in relative],))
    if enable_changed:
        print("[WB] CManualWb.enable 由 %r 改为 True；否则这组增益不生效"
              % (node.get("enable"),))

    if CHECK_ONLY:
        print("[WB] CHECK_ONLY=True：未写入")
        return {"path": path, "old_gain": old_gain, "gain": gain,
                "relative": relative, "enable_changed": enable_changed, "written": False}

    node["enable"] = True
    node["gain"] = gain
    backup = path + BACKUP_SUFFIX
    if _exists(backup):
        print("[WB] 保留已有备份: %s" % backup)
    else:
        _write_text(backup, text)
        print("[WB] 备份原文件: %s" % backup)

    # Write a sibling temporary file and rename it, so an interrupted write
    # cannot leave a truncated scene behind.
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
        raise RuntimeError("回读失败：%s 的 CManualWb 状态不正确；用备份 %s 恢复" % (path, backup))
    written = [float(value) for value in verify[0]["gain"]]
    if len(written) != 4 or any(abs(written[i] - gain[i]) > 1e-6 for i in range(4)):
        raise RuntimeError("回读失败：%s 增益为 %r，期望 %r；用备份 %s 恢复" %
                           (path, written, gain, backup))
    print("[WB] 回读确认: CManualWb.enable=True gain=%s" %
          ([round(value, 6) for value in written],))
    return {"path": path, "old_gain": old_gain, "gain": gain,
            "relative": relative, "enable_changed": enable_changed, "written": True}


def apply_calibration(calibration, scene_paths=None):
    """Write one calibration into every configured scene; return the changes."""
    if scene_paths is None:
        scene_paths = SCENE_PATHS
    if not scene_paths:
        raise RuntimeError("SCENE_PATHS 为空")
    gain = calibration["manual_gain"]
    print("[WB] 标定: exposure=%s analog_gain=%s signal=%.1f%% mismatch=%.2f%% cv=%.2f%%" %
          (calibration["exposure_us"], calibration["analog_gain"],
           (calibration["signal_fraction"] or 0.0) * 100.0,
           (calibration["green_mismatch"] or 0.0) * 100.0,
           (calibration["frame_cv"] or 0.0) * 100.0))
    print("[WB] 写入 CManualWb.gain [R,Gr,Gb,B] = %s" %
          ([round(value, 6) for value in gain],))
    changes = []
    for path in scene_paths:
        if not _exists(path):
            raise RuntimeError("找不到场景文件 %s" % path)
        if _exists(bin_path_for(path)):
            print("[WB] 注意：%s 也存在；只有显式选择 BIN 解析模式的固件才读它"
                  % bin_path_for(path))
        changes.append(apply_scene(path, gain))
    return changes


def main():
    calibration = load_calibration(CALIBRATION_PATH)
    changes = apply_calibration(calibration)
    written = [change for change in changes if change["written"]]
    if written:
        print("[PASS] 场景已写入；重启采集（重跑脚本或重启 dart_app）后 ISP 才生效")
        print("[WB] 用白卡/灰卡复查输出 Lab：a、b 应接近 0；AWB 必须保持关闭")
    else:
        print("[PASS] 仅检查，未写入任何文件")
    return changes


if __name__ == "__main__":
    main()
