"""Host checks for writing an SC132GS white-balance calibration into the scene.

These tests exercise the file handling of ``tools/sc132gs_wb_apply.py`` against
synthetic scene JSON.  They say nothing about board behaviour: the ISP only
picks the gains up at the next VICAP init.
"""

import contextlib
import importlib.util
import io
import json
from pathlib import Path
import tempfile
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / "tools/sc132gs_wb_apply.py"

GAIN = [1.159337, 1.0, 1.0, 1.434301]
PREVIOUS_GAIN = [1.313244, 1.0, 1.0, 2.268352]


def scene_document():
    """A scene shaped like the SC132GS manual profile, with unrelated blocks."""
    return {
        "ARCH": "ISP8000_V2201.Manual_ext",
        "root": [
            {
                "nr_reloc": True,
                "driver": [
                    {"base_frame": 0, "bypass": False, "class": "CHdrv2"},
                    {"class": "Bls", "bls": [32, 32, 32, 32]},
                    {"class": "CManualWb", "enable": True, "gain": list(PREVIOUS_GAIN)},
                    {"class": "CCcm", "enable": True, "ccmatrix": [1.0] * 9},
                ],
            }
        ],
    }


def calibration_document(**overrides):
    value = {
        "version": 1,
        "sensor": "SC132GS",
        "stage": "white",
        "exposure_us": 500,
        "analog_gain": 5.0,
        "raw_bits": 10,
        "manual_gain_order": ["R", "Gr", "Gb", "B"],
        "manual_gain": list(GAIN),
        "target": {"frame_level_cv": 0.0133},
        "calibration": {"signal_fraction": 0.229, "green_mismatch": 0.0005},
    }
    value.update(overrides)
    return value


class WhiteBalanceApplyTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        spec = importlib.util.spec_from_file_location("sc132gs_wb_apply", SCRIPT)
        cls.script = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.script)

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.scene = self.root / "sc132gs-1080x1280_manual.json"
        self.scene.write_text(json.dumps(scene_document()))

    def tearDown(self):
        self.temporary.cleanup()

    def write_calibration(self, **overrides):
        path = self.root / "sc132gs_wb_calibration.json"
        path.write_text(json.dumps(calibration_document(**overrides)))
        return path

    def apply(self, scene_paths=None):
        calibration = self.script.load_calibration(str(self.write_calibration()))
        with contextlib.redirect_stdout(io.StringIO()):
            return self.script.apply_calibration(
                calibration, [str(self.scene)] if scene_paths is None else scene_paths)

    def manual_block(self, path=None):
        value = json.loads((path or self.scene).read_text())
        nodes = self.script.find_manual_wb(value)
        self.assertEqual(len(nodes), 1)
        return nodes[0]

    def test_writes_gain_and_keeps_the_rest_of_the_scene(self):
        changes = self.apply()
        self.assertTrue(changes[0]["written"])
        block = self.manual_block()
        self.assertTrue(block["enable"])
        for actual, wanted in zip(block["gain"], GAIN):
            self.assertAlmostEqual(actual, wanted, places=6)
        before = scene_document()
        after = json.loads(self.scene.read_text())
        for key in ("ARCH",):
            self.assertEqual(before[key], after[key])
        self.assertEqual(before["root"][0]["driver"][1], after["root"][0]["driver"][1])
        self.assertEqual(before["root"][0]["driver"][3], after["root"][0]["driver"][3])

    def test_reports_change_relative_to_the_scene_it_replaces(self):
        change = self.apply()[0]
        expected = [GAIN[index] / PREVIOUS_GAIN[index] for index in range(4)]
        for actual, wanted in zip(change["relative"], expected):
            self.assertAlmostEqual(actual, wanted, places=6)
        self.assertFalse(change["enable_changed"])

    def test_enable_false_is_turned_on_and_reported(self):
        value = scene_document()
        value["root"][0]["driver"][2]["enable"] = False
        value["root"][0]["driver"][2]["gain"] = [1, 1, 1, 1]
        self.scene.write_text(json.dumps(value))
        change = self.apply()[0]
        self.assertTrue(change["enable_changed"])
        self.assertTrue(self.manual_block()["enable"])

    def test_backup_keeps_the_first_copy(self):
        original = self.scene.read_text()
        self.apply()
        backup = Path(str(self.scene) + self.script.BACKUP_SUFFIX)
        self.assertTrue(backup.exists())
        self.assertEqual(backup.read_text(), original)
        self.scene.write_text(json.dumps(scene_document()))
        self.apply()
        self.assertEqual(backup.read_text(), original)

    def test_check_only_writes_nothing(self):
        original = self.scene.read_text()
        self.script.CHECK_ONLY = True
        try:
            changes = self.apply()
        finally:
            self.script.CHECK_ONLY = False
        self.assertFalse(changes[0]["written"])
        self.assertEqual(self.scene.read_text(), original)
        self.assertFalse(Path(str(self.scene) + self.script.BACKUP_SUFFIX).exists())

    def test_temporary_file_is_not_left_behind(self):
        self.apply()
        self.assertFalse(Path(str(self.scene) + ".tmp").exists())

    def test_bin_path_matches_the_database_name(self):
        self.assertEqual(self.script.bin_path_for("/bin/sc132gs-1080x1280_manual.json"),
                         "/bin/sc132gs-1080x1280.bin")
        self.assertEqual(self.script.bin_path_for("/bin/sc132gs-640x480_auto.json"),
                         "/bin/sc132gs-640x480.bin")

    def test_black_stage_calibration_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError, "stage"):
            self.script.load_calibration(str(self.write_calibration(stage="black")))

    def test_non_raw10_calibration_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError, "RAW10"):
            self.script.load_calibration(str(self.write_calibration(raw_bits=12)))

    def test_gain_order_mismatch_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError, "manual_gain_order"):
            self.script.load_calibration(
                str(self.write_calibration(manual_gain_order=["B", "G1", "G2", "R"])))

    def test_non_positive_gain_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError, "非正"):
            self.script.load_calibration(str(self.write_calibration(manual_gain=[1.1, 1.0, 1.0, 0])))

    def test_out_of_range_gain_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError, "范围"):
            self.script.load_calibration(
                str(self.write_calibration(manual_gain=[1.1, 1.0, 1.0, 9.5])))

    def test_missing_calibration_file_is_reported(self):
        with self.assertRaisesRegex(RuntimeError, "找不到标定结果"):
            self.script.load_calibration(str(self.root / "absent.json"))

    def test_missing_scene_file_is_reported(self):
        calibration = self.script.load_calibration(str(self.write_calibration()))
        with self.assertRaisesRegex(RuntimeError, "找不到场景文件"):
            with contextlib.redirect_stdout(io.StringIO()):
                self.script.apply_calibration(calibration, [str(self.root / "absent.json")])

    def test_scene_without_manual_wb_block_is_rejected(self):
        value = scene_document()
        value["root"][0]["driver"] = [entry for entry in value["root"][0]["driver"]
                                      if entry.get("class") != "CManualWb"]
        self.scene.write_text(json.dumps(value))
        with self.assertRaisesRegex(RuntimeError, "CManualWb"):
            self.apply()

    def test_nested_manual_wb_block_is_found(self):
        value = {
            "ARCH": "ISP8000_V2201.Manual_ext",
            "root": [{"isp": [{"driver": [{"class": "CManualWb", "enable": True,
                                           "gain": list(PREVIOUS_GAIN)}]}]}],
        }
        self.scene.write_text(json.dumps(value))
        self.assertEqual(len(self.script.find_manual_wb(json.loads(self.scene.read_text()))), 1)
        self.apply()
        block = self.manual_block()
        for actual, wanted in zip(block["gain"], GAIN):
            self.assertAlmostEqual(actual, wanted, places=6)

    def test_main_writes_and_reports_pass(self):
        calibration_path, self.script.CALIBRATION_PATH = (
            self.script.CALIBRATION_PATH, str(self.write_calibration()))
        scene_paths, self.script.SCENE_PATHS = (
            self.script.SCENE_PATHS, (str(self.scene),))
        try:
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                self.script.main()
        finally:
            self.script.CALIBRATION_PATH = calibration_path
            self.script.SCENE_PATHS = scene_paths
        self.assertIn("[PASS] 场景已写入", output.getvalue())
        block = self.manual_block()
        for actual, wanted in zip(block["gain"], GAIN):
            self.assertAlmostEqual(actual, wanted, places=6)


if __name__ == "__main__":
    unittest.main()
