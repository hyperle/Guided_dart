"""Host checks for pulling frame-dump runs over USB/MTP; no hardware involved.

A fake ``gio`` executable (implemented in this file) exposes a temporary
directory as an MTP store, so the GioSource code path is exercised through real
subprocess calls.  Whether a real board's MTP store lists and copies at the
expected speed can only be checked against the hardware.
"""

import contextlib
import importlib.util
import io
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch


SCRIPT = Path(__file__).resolve().parents[1] / "tools/usb_records_pull.py"

DEVICE = "Kendryte_CanMV_001000000"
DEVICE_URI = "gphoto2://%s" % DEVICE
STORE_URI = DEVICE_URI + "/store_ffff0002"
RECORDS_URI = STORE_URI + "/app/records/sc132gs_frames"

FAKE_GIO = '''#!__PYTHON__
"""Minimal gio stand-in: maps one gphoto2 store URI onto a local directory."""
import os, shutil, sys

ROOT = os.environ["FAKE_GIO_ROOT"]
URI_PREFIX = os.environ["FAKE_GIO_URI"]


def to_local(uri):
    if uri == URI_PREFIX:
        return ROOT
    if not uri.startswith(URI_PREFIX + "/"):
        sys.stderr.write("no such mount: %s\\n" % uri)
        sys.exit(3)
    return os.path.join(ROOT, uri[len(URI_PREFIX) + 1:])


def to_uri(path):
    relative = os.path.relpath(path, ROOT)
    return URI_PREFIX if relative == "." else URI_PREFIX + "/" + relative


def emit(path):
    sys.stdout.write("uri: %s\\n" % to_uri(path))
    sys.stdout.write("attributes:\\n")
    sys.stdout.write("  standard::type: %s\\n" % ("2" if os.path.isdir(path) else "1"))
    if os.path.isfile(path):
        sys.stdout.write("  standard::size: %d\\n" % os.path.getsize(path))


command = sys.argv[1:]
if command[:2] == ["mount", "-l"]:
    sys.stdout.write("%s/\\n" % URI_PREFIX)
    sys.exit(0)
if command[0] == "list" and command[1] == "-a":
    directory = to_local(command[3])
    for name in sorted(os.listdir(directory)):
        emit(os.path.join(directory, name))
        sys.stdout.write("\\n")
    sys.exit(0)
if command[0] == "info":
    emit(to_local(command[1]))
    sys.exit(0)
if command[0] == "cat":
    sys.stdout.buffer.write(open(to_local(command[1]), "rb").read())
    sys.exit(0)
if command[0] == "copy":
    shutil.copyfile(to_local(command[1]), command[2])
    sys.exit(0)
if command[0] == "remove":
    target = to_local(command[1])
    if os.path.isdir(target):
        os.rmdir(target)
    else:
        os.remove(target)
    sys.exit(0)
sys.stderr.write("unsupported: %s\\n" % " ".join(command))
sys.exit(2)
'''



def write_run(root, name, finished=True, jpeg_frames=2, video=b"video-bytes",
              extra=None):
    """frame-dump layout: JPEG + video.mp4 + frames.jsonl(run_end)."""
    run = Path(root) / name
    run.mkdir(parents=True)
    for index in range(jpeg_frames):
        (run / ("frame_%06d.jpg" % index)).write_bytes(b"\xff\xd8frame%d\xff\xd9" % index)
    (run / "video.mp4").write_bytes(video)
    events = [{"event": "run_start", "run": name}]
    if finished:
        events.append({"event": "run_end", "run": name, "stored": jpeg_frames})
    (run / "frames.jsonl").write_text(
        "\n".join(json.dumps(event) for event in events) + "\n")
    for extra_name, data in (extra or {}).items():
        (run / extra_name).write_bytes(data)
    return run


def write_still_run(root, name, stills=2, finished=True):
    """sc132gs_test layout: one .h264 still per frame, summary.json when closed."""
    run = Path(root) / name
    run.mkdir(parents=True)
    for index in range(stills):
        (run / ("frame_%06d.h264" % index)).write_bytes(
            b"\x00\x00\x00\x01\x67still%d\x00\x00\x01\x65" % index)
    if finished:
        (run / "summary.json").write_text(json.dumps({"version": 1, "finished": True,
                                                     "stills": stills}) + "\n")
    return run


class PullTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        spec = importlib.util.spec_from_file_location("usb_records_pull", SCRIPT)
        cls.script = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.script)

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.device = self.root / "device"
        self.board = self.device / "store_ffff0002" / "app/records/sc132gs_frames"
        self.dest = self.root / "host-records"
        self.board.mkdir(parents=True)
        write_run(self.board, "run_0001", jpeg_frames=3)
        write_run(self.board, "run_0002", finished=False, jpeg_frames=1, video=b"half")
        (self.board / "notes.txt").write_text("ignored")
        os.environ["FAKE_GIO_ROOT"] = str(self.device)
        os.environ["FAKE_GIO_URI"] = DEVICE_URI
        self.addCleanup(self._restore_env)
        self.gio = self.write_fake_gio()

    def tearDown(self):
        self.temporary.cleanup()

    def write_fake_gio(self):
        path = self.root / "gio"
        source = FAKE_GIO.replace("__PYTHON__", sys.executable).replace("__DEVICE__", DEVICE)
        path.write_text(source)
        path.chmod(0o755)
        return str(path)

    def _restore_env(self):
        os.environ.pop("FAKE_GIO_ROOT", None)
        os.environ.pop("FAKE_GIO_URI", None)

    def gio_source(self):
        return self.script.GioSource(RECORDS_URI, self.gio)

    def quiet(self):
        return contextlib.redirect_stdout(io.StringIO())

    # ---------------- sources ----------------
    def test_local_source_lists_sizes_and_copies(self):
        source = self.script.LocalSource(str(self.board))
        self.assertEqual([name for name, kind in source.listdir("") if kind == "dir"],
                         ["run_0001", "run_0002"])
        self.assertEqual(source.size("run_0001/frame_000000.jpg"),
                         len(b"\xff\xd8frame0\xff\xd9"))
        self.assertIn(b"run_end", source.read("run_0001/frames.jsonl"))
        local = self.root / "one.jpg"
        source.copy("run_0001/frame_000000.jpg", str(local))
        self.assertTrue(local.exists())

    def test_gio_source_parses_a_real_command_line(self):
        source = self.gio_source()
        entries = dict(source.listdir("run_0001"))
        self.assertEqual(entries["frames.jsonl"], "file")
        self.assertEqual(source.size("run_0001/video.mp4"), len(b"video-bytes"))
        self.assertIn(b"run_end", source.read("run_0001/frames.jsonl"))
        local = self.root / "gio.jpg"
        source.copy("run_0001/frame_000001.jpg", str(local))
        self.assertEqual(local.read_bytes(), b"\xff\xd8frame1\xff\xd9")
        source.remove("run_0001/frame_000001.jpg")
        self.assertFalse((self.board / "run_0001/frame_000001.jpg").exists())

    def test_gio_source_reports_a_missing_command(self):
        source = self.script.GioSource(RECORDS_URI, str(self.root / "missing-gio"))
        with self.assertRaisesRegex(self.script.PullError, "gio"):
            source.listdir("")

    def test_mtp_source_is_detected_from_gio_mount(self):
        self.assertEqual(self.script.detect_mtp_source(self.gio), STORE_URI)

    def test_make_source_accepts_a_mount_path_or_a_uri(self):
        self.assertEqual(self.script.make_source(str(self.board), self.gio).kind, "local")
        self.assertEqual(self.script.make_source(RECORDS_URI, self.gio).kind, "gio")
        # A gvfs FUSE path is a plain directory, so it must exist to be used.
        gvfs = self.root / "gvfs" / "records"
        gvfs.mkdir(parents=True)
        self.assertEqual(
            self.script.make_source(str(self.root / "gvfs" / "records"), self.gio).kind,
            "local")
        with self.assertRaisesRegex(self.script.PullError, "不存在"):
            self.script.make_source(str(self.root / "absent") + "/gvfs/x", self.gio)

    # ---------------- pull_once ----------------
    def test_finished_runs_are_copied_and_active_runs_skipped(self):
        source = self.script.LocalSource(str(self.board))
        with self.quiet():
            summary = self.script.pull_once(source, str(self.dest))
        self.assertEqual(summary["runs"], 1)
        self.assertEqual(summary["files"], 5)          # 3 jpg + video + jsonl
        self.assertEqual(summary["skipped_runs"], ["run_0002"])
        self.assertEqual(sorted(os.listdir(self.dest / "run_0001")),
                         ["frame_000000.jpg", "frame_000001.jpg", "frame_000002.jpg",
                          "frames.jsonl", "video.mp4"])
        self.assertFalse((self.dest / "run_0002").exists())
        self.assertFalse((self.dest / "notes.txt").exists())

    def test_second_pass_copies_nothing_new(self):
        source = self.script.LocalSource(str(self.board))
        with self.quiet():
            self.script.pull_once(source, str(self.dest))
            summary = self.script.pull_once(source, str(self.dest))
        self.assertEqual(summary["files"], 0)
        self.assertEqual(summary["bytes"], 0)

    def test_include_active_copies_immutable_files_only(self):
        source = self.script.LocalSource(str(self.board))
        with self.quiet():
            summary = self.script.pull_once(source, str(self.dest), include_active=True,
                                            stable_seconds=0.01)
        self.assertIn("run_0002", os.listdir(self.dest))
        self.assertEqual(sorted(os.listdir(self.dest / "run_0002")),
                         ["frame_000000.jpg", "frames.jsonl", "video.mp4"])
        self.assertEqual(summary["runs"], 2)

    def test_dry_run_copies_nothing(self):
        source = self.script.LocalSource(str(self.board))
        with self.quiet():
            summary = self.script.pull_once(source, str(self.dest), dry_run=True)
        self.assertFalse(self.dest.exists())
        self.assertEqual(summary["files"], 0)

    def test_delete_after_removes_only_verified_copies(self):
        source = self.script.LocalSource(str(self.board))
        with self.quiet():
            summary = self.script.pull_once(source, str(self.dest), delete_after=True)
        self.assertEqual(summary["removed"], 5)
        self.assertFalse((self.board / "run_0001").exists())
        self.assertTrue((self.board / "run_0002" / "video.mp4").exists())
        self.assertTrue((self.dest / "run_0001" / "video.mp4").exists())

    def test_size_mismatch_keeps_the_board_copy(self):
        source = self.script.LocalSource(str(self.board))
        original = source.copy

        def truncated(relative, local_path):
            original(relative, local_path)
            with open(local_path, "r+b") as stream:
                stream.truncate(2)

        source.copy = truncated
        with self.quiet():
            with self.assertRaisesRegex(self.script.PullError, "校验失败"):
                self.script.pull_once(source, str(self.dest), delete_after=True)
        self.assertTrue((self.board / "run_0001" / "video.mp4").exists())
        self.assertFalse((self.dest / "run_0001" / "video.mp4").exists())
        self.assertFalse(list(Path(self.dest / "run_0001").glob("*.part")))

    def test_pull_through_gio_source(self):
        source = self.gio_source()
        with self.quiet():
            summary = self.script.pull_once(source, str(self.dest))
        self.assertEqual(summary["files"], 5)
        self.assertEqual((self.dest / "run_0001" / "frames.jsonl").read_text().count("run_end"), 1)

    def test_still_run_with_summary_is_pulled(self):
        write_still_run(self.board, "sc132gs_0007", stills=3)
        source = self.script.LocalSource(str(self.board))
        self.assertEqual(self.script.run_names(source),
                         ["run_0001", "run_0002", "sc132gs_0007"])
        with self.quiet():
            summary = self.script.pull_once(source, str(self.dest), delete_after=True)
        self.assertEqual(summary["runs"], 2)
        self.assertEqual(sorted(os.listdir(self.dest / "sc132gs_0007")),
                         ["frame_000000.h264", "frame_000001.h264",
                          "frame_000002.h264", "summary.json"])
        self.assertFalse((self.board / "sc132gs_0007").exists())

    def test_still_run_without_summary_is_still_recording(self):
        write_still_run(self.board, "sc132gs_0008", stills=1, finished=False)
        source = self.script.LocalSource(str(self.board))
        with self.quiet():
            summary = self.script.pull_once(source, str(self.dest))
        self.assertIn("sc132gs_0008", summary["skipped_runs"])
        self.assertFalse((self.dest / "sc132gs_0008").exists())

    def test_run_without_a_log_is_not_treated_as_finished(self):
        run = self.board / "run_0003"
        run.mkdir()
        (run / "video.mp4").write_bytes(b"no log")
        source = self.script.LocalSource(str(self.board))
        self.assertFalse(self.script.run_finished(source, "run_0003"))
        with self.quiet():
            summary = self.script.pull_once(source, str(self.dest))
        self.assertIn("run_0003", summary["skipped_runs"])

    def test_corrupt_log_lines_do_not_hide_run_end(self):
        run = self.board / "run_0004"
        run.mkdir()
        (run / "frames.jsonl").write_text("not json\n{\"event\": \"run_end\"}\n")
        source = self.script.LocalSource(str(self.board))
        self.assertTrue(self.script.run_finished(source, "run_0004"))

    # ---------------- command line ----------------
    def test_default_board_root_is_detected_over_mtp(self):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            code = self.script.main(["--dest", str(self.dest), "--once",
                                     "--gio", self.gio])
        self.assertEqual(code, 0)
        self.assertIn("MTP", output.getvalue())
        self.assertTrue((self.dest / "run_0001" / "video.mp4").exists())

    def test_main_pulls_once_and_reports(self):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            code = self.script.main(["--board-root", str(self.board),
                                     "--dest", str(self.dest), "--once"])
        self.assertEqual(code, 0)
        self.assertIn("[pull]", output.getvalue())
        self.assertTrue((self.dest / "run_0001" / "video.mp4").exists())

    def test_main_reports_a_bad_board_root(self):
        errors = io.StringIO()
        with contextlib.redirect_stderr(errors):
            code = self.script.main(["--board-root", str(self.root / "absent"),
                                     "--dest", str(self.dest)])
        self.assertEqual(code, 1)
        self.assertIn("不存在", errors.getvalue())

    def test_main_fails_when_the_pull_raises(self):
        errors = io.StringIO()
        with patch.object(self.script, "pull_once",
                          side_effect=self.script.PullError("模拟失败")):
            with contextlib.redirect_stderr(errors), contextlib.redirect_stdout(io.StringIO()):
                code = self.script.main(["--board-root", str(self.board),
                                         "--dest", str(self.dest)])
        self.assertEqual(code, 1)
        self.assertIn("模拟失败", errors.getvalue())

    def test_watch_loop_stops_on_interrupt(self):
        calls = []

        def once(source, dest, **kwargs):
            calls.append(1)
            if len(calls) > 1:
                raise KeyboardInterrupt
            return {"runs": 0, "files": 0, "bytes": 0, "skipped_runs": [], "removed": 0}

        with patch.object(self.script, "pull_once", side_effect=once):
            with self.quiet():
                code = self.script.main(["--board-root", str(self.board),
                                         "--dest", str(self.dest), "--watch",
                                         "--interval", "0.01"])
        self.assertEqual(code, 130)
        self.assertEqual(len(calls), 2)


if __name__ == "__main__":
    unittest.main()
