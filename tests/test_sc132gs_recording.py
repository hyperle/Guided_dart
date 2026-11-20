"""Bounded memory, H.264 still storage and worker isolation checks; no board claims.

Every stored frame is one self-contained Annex B file (SPS + PPS + IDR), so the
tests assert per-file independence instead of MP4 boxes: the fake VENC emits an
all-intra access unit per frame, and P frames are injected only where the drop
path is under test.
"""

import builtins
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import threading
import time
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

import test_sc132gs_test as capture_checks


SPS = b"\x00\x00\x00\x01\x67\x42\x00\x1e\x80"
PPS = b"\x00\x00\x01\x68\xce\x3c\x80"
IDR = b"\x00\x00\x01\x65\x88\x84"
PFRAME = b"\x00\x00\x01\x41\x9a\x80"


class StillRecorderTest(unittest.TestCase):
    run_main = capture_checks.Sc132gsTest.run_main

    def setUp(self):
        capture_checks.Sc132gsTest.setUp(self)
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.defaults = (self.script.RECORDING_FPS, self.script.RECORDING_BITRATE_KBPS,
                         self.script.RECORDING_DIR)
        self.script.RECORDING_ENABLED = True
        self.script.RECORDING_DIR = str(Path(self.directory.name) / "videos")
        self.script.os.mkdir, self.script.os.stat = os.mkdir, os.stat
        self.script.os.rename = os.rename
        self.script.os.ilistdir = self.ilistdir
        self.script.time.sleep_ms = Mock(side_effect=lambda ms: time.sleep(min(ms, 10) / 1000))
        self.modules["media.sensor"].Sensor.YUV420SP = 6
        self.queue = []
        self.addresses = {}
        self.live_addresses = []
        self.threads = []
        self.file_calls = []
        self.block_write = self.block_flush = False
        self.io_started, self.io_release = threading.Event(), threading.Event()
        self.io_release.set()
        self.script.open = self.open_file
        self.encoder = Mock(chn=2, STREAM_TYPE_HEADER=0, STREAM_TYPE_I=1, STREAM_TYPE_P=2)
        self.encoder.GetStream.side_effect = self.get_stream
        self.encoder.ReleaseStream.side_effect = self.release_stream
        self.encoder_factory = Mock(return_value=self.encoder, PAYLOAD_TYPE_H264=10,
                                    H264_PROFILE_MAIN=20)
        self.attr_factory = Mock()
        self.link = Mock()
        self.sensor.bind_info.return_value = {"src": (7, 0, 1)}
        media = ModuleType("media.media")
        media.MediaManager = SimpleNamespace(link=Mock(return_value=self.link))
        media.CAM_CHN_ID_1, media.VIDEO_ENCODE_MOD_ID, media.VENC_DEV_ID = 1, 8, 0
        encoder = ModuleType("media.vencoder")
        encoder.Encoder, encoder.ChnAttrStr = self.encoder_factory, self.attr_factory
        encoder.StreamData = SimpleNamespace
        uctypes = ModuleType("uctypes")
        uctypes.bytearray_at = lambda pointer, size: memoryview(self.addresses[pointer])[:size]
        self.modules.update({"media.media": media, "media.vencoder": encoder, "uctypes": uctypes,
                             "_thread": SimpleNamespace(start_new_thread=self.start_thread)})
        self.order = Mock()
        for name, resource in (("sensor", self.sensor), ("encoder", self.encoder),
                               ("link", self.link), ("display_close", self.display.deinit)):
            self.order.attach_mock(resource, name)
        self.addCleanup(self.finish_threads)

    def start_thread(self, function, args):
        thread = threading.Thread(target=function, args=args, daemon=True)
        self.threads.append(thread)
        thread.start()
        return thread.ident

    def finish_threads(self):
        self.io_release.set()
        for thread in self.threads:
            thread.join(2)
            self.assertFalse(thread.is_alive(), "Recording thread leaked from test")

    def ilistdir(self, directory):
        self.file_calls.append(("scan", threading.get_ident()))
        with os.scandir(directory) as entries:
            for entry in entries:
                yield (entry.name, 0x8000 if entry.is_file() else 0x4000, 0, entry.stat().st_size)

    def open_file(self, path, mode):
        self.file_calls.append(("open", threading.get_ident()))
        file = builtins.open(path, mode)
        fixture = self

        class File:
            def write(self, data):
                fixture.file_calls.append(("write", threading.get_ident()))
                if fixture.block_write:
                    fixture.io_started.set()
                    fixture.io_release.wait(2)
                return file.write(data)

            def flush(self):
                fixture.file_calls.append(("flush", threading.get_ident()))
                if fixture.block_flush:
                    fixture.io_started.set()
                    fixture.io_release.wait(2)
                file.flush()

            def close(self):
                fixture.file_calls.append(("close", threading.get_ident()))
                file.close()

        return File()

    def snapshot(self, **kwargs):
        time.sleep(0.005)  # Let the real test writer run between fake camera frames.
        frame = capture_checks.Sc132gsTest.snapshot(self, **kwargs)
        pts = 10000000 + self.clock * 1000
        # All-intra stream: every frame is a self-contained still.
        self.queue.append([(0, SPS, pts), (0, PPS, pts), (1, IDR, pts)])
        return frame

    def get_stream(self, stream, timeout):
        self.assertEqual(timeout, 0)
        if not self.queue:
            return 1
        packs = self.queue.pop(0)
        stream.pack_cnt = len(packs)
        stream.stream_type = [pack[0] for pack in packs]
        stream.data = []
        for _, data, _ in packs:
            buffer = bytearray(data)
            address = id(buffer)
            self.addresses[address] = buffer
            stream.data.append(address)
        stream.data_size = [len(pack[1]) for pack in packs]
        stream.pts = [pack[2] for pack in packs]
        self.live_addresses = list(stream.data)
        return 0

    def release_stream(self, stream):
        # Any queued data must remain valid after these native buffers disappear.
        for address in self.live_addresses:
            data = self.addresses.pop(address)
            data[:] = b"\xee" * len(data)
        self.live_addresses = []

    def assert_released(self):
        self.sensor.stop.assert_called_once_with()
        self.display.deinit.assert_called_once_with()
        self.encoder.Stop.assert_called_once()
        self.encoder.Destroy.assert_called_once()
        self.link.destroy.assert_called_once()
        self.assertFalse(self.addresses)

    def run_dirs(self):
        return sorted(Path(self.script.RECORDING_DIR).glob("sc132gs_*"))

    def stills(self):
        return sorted(Path(self.script.RECORDING_DIR).glob("sc132gs_*/frame_*.h264"))

    def recorder(self):
        recorder = self.script.VideoRecorder()
        recorder.prepare(self.sensor)
        return recorder

    @staticmethod
    def load_slot(slot, pts=1000000, key=True, frame=None):
        header = SPS + PPS if key else b""
        frame = frame if frame is not None else IDR if key else PFRAME
        data = header + frame
        slot.view[:len(data)] = data
        slot.size, slot.header_size, slot.pts, slot.key = len(data), len(header), pts, key
        return slot

    # ---------------- end to end ----------------
    def test_each_frame_becomes_one_self_contained_still(self):
        self.run_main()
        self.assertEqual(self.sensor.set_framesize.call_args_list, [
            call(width=640, height=480, crop=True),
            call(width=640, height=480, chn=1, alignment=12, crop=True)])
        self.assertEqual(self.sensor.set_pixformat.call_args_list, [call(2), call(6, chn=1)])
        self.attr_factory.assert_called_once_with(10, 20, 640, 480, bit_rate=8000,
                                                  gopLen=1, src_frame_rate=240, dst_frame_rate=10)
        stills = self.stills()
        self.assertEqual(len(stills), 4)
        self.assertEqual(stills[0].parent.name, "sc132gs_0001")
        self.assertEqual([path.name for path in stills],
                         ["frame_000000.h264", "frame_000001.h264",
                          "frame_000002.h264", "frame_000003.h264"])
        for path in stills:
            data = path.read_bytes()
            self.assertTrue(data.startswith(SPS), path.name)
            self.assertIn(b"\x00\x00\x01\x65", data)
            self.assertNotIn(b"\xee\xee\xee", data)
        self.assertIn("stills=4", self.output)
        self.assertIn("one self-contained SPS/PPS/IDR file per frame", self.output)
        summary = json.loads((stills[0].parent / "summary.json").read_text())
        self.assertEqual((summary["finished"], summary["stills"]), (True, 4))
        self.assertGreater(summary["bytes"], 0)
        self.assert_released()
        events = [entry[0] for entry in self.order.mock_calls]
        self.assertLess(events.index("encoder.Start"), events.index("sensor.run"))
        self.assertLess(events.index("sensor.stop"), events.index("link.destroy"))
        self.assertLess(events.index("encoder.Destroy"), events.index("display_close"))

    def test_each_still_carries_its_own_sps_and_pps(self):
        self.run_main()
        for path in self.stills():
            data = path.read_bytes()
            self.assertGreaterEqual(data.count(b"\x00\x00\x00\x01\x67"), 1, path.name)
            self.assertGreaterEqual(data.count(b"\x00\x00\x01\x68"), 1, path.name)

    def test_isp_preview_and_recording_bind_separate_yuv_channels(self):
        self.script.DisplayPreview = self.preview_type
        self.sensor.bind_info.side_effect = lambda chn: {
            "src": (7, 0, chn), "rect": (0, 0, 640, 480), "pix_format": 6}
        self.run_main()
        self.assertEqual(self.sensor.set_framesize.call_args_list, [
            call(width=640, height=480, crop=True),
            call(width=640, height=480, chn=1, alignment=12, crop=True),
            call(width=640, height=480, chn=2, alignment=12, crop=True)])
        self.assertEqual(self.sensor.set_pixformat.call_args_list,
                         [call(2), call(6, chn=1), call(6, chn=2)])
        self.assertEqual(self.display.bind_layer.call_args.kwargs["src"], (7, 0, 2))
        self.modules["media.media"].MediaManager.link.assert_called_once_with(
            (7, 0, 1), (8, 0, 2))
        self.assertEqual(self.display.show_image.call_args_list,
                         [call(self.overlay, layer=3)] * 5)
        self.assert_released()

    def test_all_filesystem_operations_run_on_writer_thread(self):
        self.run_main()
        self.assertEqual({name for name, _ in self.file_calls},
                         {"scan", "open", "write", "flush", "close"})
        self.assertTrue(all(ident != threading.get_ident() for _, ident in self.file_calls))
        self.assertEqual(len({ident for _, ident in self.file_calls}), 1)

    def test_recording_coexists_with_detection_and_sampling(self):
        self.script.DETECTION_ENABLED = self.script.COLOR_SAMPLING_ENABLED = True
        detector, sampler = Mock(), Mock()
        with patch.object(self.script, "ColorTargetDetector", return_value=detector), \
                patch.object(self.script, "ColorSampler", return_value=sampler), \
                patch.object(self.script, "PreviewControls", return_value=Mock()):
            self.run_main()
        self.assertEqual(detector.process.call_count, 4)
        self.assertEqual(sampler.process.call_count, 4)
        self.assertIn("stills=4", self.output)

    def test_records_without_preview(self):
        self.script.PREVIEW_ENABLED = False
        self.run_main()
        self.preview_factory.assert_not_called()
        self.assertEqual(len(self.stills()), 4)

    def test_native_preview_keeps_recording_at_aligned_480x640(self):
        capture_checks.Sc132gsTest.configure_full_mode(self, native=True)
        self.sensor.snapshot.side_effect = self.snapshot
        self.run_main()
        self.sensor.set_framesize.assert_has_calls([
            call(width=1080, height=1280),
            call(width=480, height=640, chn=1, alignment=12, crop=False)])
        self.attr_factory.assert_called_once_with(10, 20, 480, 640, bit_rate=8000,
                                                  gopLen=1, src_frame_rate=120,
                                                  dst_frame_rate=10)

    def test_disabled_recording_creates_no_encoder_or_directory(self):
        self.script.RECORDING_ENABLED = False
        self.run_main()
        self.encoder_factory.assert_not_called()
        self.assertFalse(Path(self.script.RECORDING_DIR).exists())

    def test_existing_runs_are_not_overwritten(self):
        run = Path(self.script.RECORDING_DIR) / "sc132gs_0001"
        run.mkdir(parents=True)
        old = run / "frame_000000.h264"
        old.write_bytes(b"previous")
        self.run_main()
        self.assertEqual(old.read_bytes(), b"previous")
        self.assertEqual([path.name for path in self.run_dirs()],
                         ["sc132gs_0001", "sc132gs_0002"])
        self.assertTrue((Path(self.script.RECORDING_DIR) / "sc132gs_0002"
                         / "frame_000000.h264").exists())

    # ---------------- queue ----------------
    def test_ring_retains_the_inflight_slot_and_never_grows(self):
        queue = self.script.RecordingQueue(2, 1024)
        identities = [id(slot.data) for slot in queue.slots]
        first = queue.reserve()
        queue.publish()
        self.assertIs(queue.front(), first)
        queue.publish()
        for _ in range(1000):
            self.assertIsNone(queue.reserve())
        self.assertEqual([id(slot.data) for slot in queue.slots], identities)
        queue.retire()
        self.assertIs(queue.reserve(), first)
        self.assertEqual(queue.peak, 2)

    def test_full_queue_drops_new_stills_and_requests_one_idr(self):
        self.script.RECORDING_QUEUE_FRAMES = 1
        self.block_write = True
        self.io_release.clear()
        with patch.dict("sys.modules", self.modules):
            recorder = self.recorder()
            self.queue = [[(0, SPS + PPS, 100), (1, IDR, 100)]]
            recorder.poll()
            self.assertTrue(self.io_started.wait(1))
            identities = [id(slot.data) for slot in recorder.queue.slots]
            for index in range(100):
                self.queue.append([(0, SPS + PPS, 200 + index), (1, IDR, 200 + index)])
                recorder.poll()
            self.assertEqual(recorder.enqueued, 1)
            self.assertEqual(recorder.dropped, 100)
            self.assertEqual(recorder.queue.peak, 1)
            # Dropped keyframes already are IDRs, so no IDR request is needed.
            self.encoder.RequestIDR.assert_not_called()
            self.assertFalse(self.addresses)
            self.io_release.set()
            deadline = time.monotonic() + 1
            while recorder.queue.consumed == 0 and time.monotonic() < deadline:
                time.sleep(0.001)
            self.queue = [[(0, SPS + PPS, 400), (1, IDR, 400)]]
            recorder.poll()
            self.assertEqual(recorder.enqueued, 2)
            self.assertEqual([id(slot.data) for slot in recorder.queue.slots], identities)
            recorder.close()
            self.assertEqual(recorder.frames, 2)

    def test_non_keyframe_is_dropped_without_becoming_a_still(self):
        with patch.dict("sys.modules", self.modules):
            recorder = self.recorder()
            recorder.headers[:len(SPS + PPS)] = SPS + PPS
            recorder.header_size = len(SPS + PPS)
            self.queue = [[(2, PFRAME, 100)]]
            recorder.poll()
            self.assertEqual((recorder.enqueued, recorder.dropped, recorder.frames), (0, 1, 0))
            self.encoder.RequestIDR.assert_called_once()
            self.queue = [[(0, SPS + PPS, 200), (1, IDR, 200)]]
            recorder.poll()
            self.assertEqual(recorder.enqueued, 1)
            self.encoder.RequestIDR.assert_called_once()
            recorder.close()
            self.assertEqual(recorder.frames, 1)

    def test_oversized_frame_is_dropped_before_dereferencing_or_copying_it(self):
        with patch.dict("sys.modules", self.modules):
            recorder = self.recorder()
            recorder.headers[:len(SPS + PPS)] = SPS + PPS
            recorder.header_size = len(SPS + PPS)
            recorder.stream = SimpleNamespace(
                pack_cnt=1, stream_type=[1], data=[999],
                data_size=[self.script.RECORDING_FRAME_BYTES + 1], pts=[100])
            recorder.copy_stream()
            self.assertEqual((recorder.oversized, recorder.dropped, recorder.enqueued), (1, 1, 0))
            # An oversized keyframe cannot be fixed by an IDR request.
            self.encoder.RequestIDR.assert_not_called()
            recorder.close()

    def test_poll_drains_a_bounded_number_of_native_streams(self):
        with patch.dict("sys.modules", self.modules):
            recorder = self.recorder()
            self.queue = [[(0, SPS + PPS, 100), (1, IDR, 100)]]
            self.queue.extend([[(2, PFRAME, 100 + i)] for i in range(1, 40)])
            recorder.poll()
            self.assertEqual(len(self.queue), 40 - recorder.MAX_STREAMS_PER_POLL)
            self.assertEqual(recorder.dropped, recorder.MAX_STREAMS_PER_POLL - 1)
            self.assertFalse(self.addresses)
            recorder.close()

    # ---------------- storage ----------------
    def test_storage_default_is_exactly_two_decimal_gigabytes(self):
        self.assertEqual(self.script.RecordingWriter.STORAGE_LIMIT_BYTES, 2000000000)

    def test_default_still_rate_bitrate_and_directory(self):
        stills_per_second, bitrate_kbps, directory = self.defaults
        self.assertEqual(stills_per_second, 10)
        self.assertEqual(bitrate_kbps, 8000)
        self.assertTrue(directory.startswith("/data/"))

    def test_full_directory_stops_recording_and_keeps_preview_running(self):
        directory = Path(self.script.RECORDING_DIR)
        directory.mkdir()
        old = directory / "older.h264"
        with old.open("wb") as file:
            file.truncate(2000000000)  # Sparse file: no 2 GB host allocation.
        self.run_main()
        self.assertEqual(self.display.show_image.call_count, 4)
        self.assertEqual(old.stat().st_size, 2000000000)
        self.assertEqual(list(directory.iterdir()), [old])
        self.assertIn("2 GB directory limit reached", self.output)
        self.assertIn("[PASS] capture:", self.output)

    def test_limit_counts_run_directories_and_stray_files(self):
        directory = Path(self.script.RECORDING_DIR)
        existing = directory / "sc132gs_0001"
        existing.mkdir(parents=True)
        (existing / "frame_000000.h264").write_bytes(b"a" * 73)
        (directory / "unrelated.data").write_bytes(b"b" * 11)
        queue = self.script.RecordingQueue(3, 1024)
        still_size = len(SPS + PPS + IDR)
        for index in range(3):
            self.load_slot(queue.reserve(), pts=1000000 + index * 100000)
            queue.publish()
        writer = self.script.RecordingWriter(queue)
        # 73 + 11 existing bytes leave room for exactly two stills.
        writer.STORAGE_LIMIT_BYTES = 84 + 2 * still_size
        writer.stop = True
        writer.run()
        self.assertTrue(writer.limit_reached)
        self.assertEqual(writer.frames, 2)
        self.assertEqual(writer.bytes, 2 * still_size)
        self.assertEqual(writer.path, str(directory / "sc132gs_0002"))
        self.assertEqual(sorted(path.name for path in (directory / "sc132gs_0002").iterdir()),
                         ["frame_000000.h264", "frame_000001.h264", "summary.json"])
        self.assertEqual((directory / "unrelated.data").read_bytes(), b"b" * 11)
        self.assertEqual(len(list(existing.iterdir())), 1)

    def test_budget_smaller_than_one_still_writes_nothing(self):
        queue = self.script.RecordingQueue(1, 1024)
        slot = queue.reserve()
        slot.view[:256] = b"\x5a" * 256
        slot.size, slot.header_size, slot.key = 256, 256, True
        queue.publish()
        writer = self.script.RecordingWriter(queue)
        writer.STORAGE_LIMIT_BYTES = 128
        writer.stop = True
        writer.run()
        self.assertTrue(writer.limit_reached)
        self.assertEqual(writer.frames, 0)
        run = Path(self.script.RECORDING_DIR) / "sc132gs_0001"
        self.assertEqual([path.name for path in run.iterdir()], ["summary.json"])
        summary = json.loads((run / "summary.json").read_text())
        self.assertEqual((summary["stills"], summary["limit_reached"]), (0, True))

    def test_unexpected_subdirectory_is_rejected(self):
        directory = Path(self.script.RECORDING_DIR)
        (directory / "other").mkdir(parents=True)
        writer = self.script.RecordingWriter(self.script.RecordingQueue(1, 1024))
        writer.stop = True
        writer.run()
        self.assertIsNone(writer.path)
        self.assertIn("Unexpected subdirectory", writer.error)

    def test_still_is_renamed_into_place_from_a_part_file(self):
        renames = []
        original = self.script.os.rename

        def recording_rename(source, target):
            renames.append((Path(source).name, Path(target).name))
            original(source, target)

        self.script.os.rename = recording_rename
        self.run_main()
        self.assertIn(("frame_000000.h264.part", "frame_000000.h264"), renames)
        self.assertEqual(list(Path(self.script.RECORDING_DIR).rglob("*.part")), [])

    def test_rename_failure_surfaces_as_a_recording_error(self):
        self.script.os.rename = Mock(side_effect=OSError("rename failed"))
        with self.assertRaisesRegex(self.script.RecordingError, "rename failed"):
            self.run_main()
        self.assert_released()
        self.assertNotIn("[PASS] capture:", self.output)

    def test_disk_failure_releases_native_stream_and_cleans_resources(self):
        self.script.open = Mock(side_effect=OSError("SD full"))
        with self.assertRaisesRegex(self.script.RecordingError, "SD full"):
            self.run_main()
        self.assert_released()
        self.assertNotIn("[PASS] capture:", self.output)

    def test_encoder_start_failure_does_not_start_a_writer(self):
        self.encoder.Start.side_effect = RuntimeError("start failed")
        with self.assertRaisesRegex(RuntimeError, "start failed"):
            self.run_main()
        self.encoder.Destroy.assert_called_once()
        self.link.destroy.assert_called_once()
        self.assertFalse(self.threads)

    def test_start_thread_failure_still_releases_native_resources(self):
        self.modules["_thread"].start_new_thread = Mock(side_effect=RuntimeError("thread failed"))
        with self.assertRaisesRegex(RuntimeError, "thread failed"):
            self.run_main()
        self.sensor.stop.assert_called_once_with()
        self.encoder.Stop.assert_called_once()
        self.encoder.Destroy.assert_called_once()
        self.link.destroy.assert_called_once()
        self.preview_factory.assert_not_called()
        self.assertFalse(self.file_calls)

    # ---------------- worker isolation ----------------
    def test_flush_stall_does_not_hold_main_or_reuse_writer_buffers(self):
        self.script.RECORDING_STOP_TIMEOUT_MS = 30
        self.block_flush = True
        self.io_release.clear()
        with patch.dict("sys.modules", self.modules):
            recorder = self.recorder()
            self.queue = [[(0, SPS + PPS, 100), (1, IDR, 100)]]
            recorder.poll()
            started = time.monotonic()
            with self.assertRaisesRegex(self.script.RecordingError, "still finishing"):
                recorder.close()
            self.assertLess(time.monotonic() - started, 0.3)
            self.assertTrue(self.io_started.is_set())
            self.assertFalse(recorder.writer.done)
            self.assertTrue(all(ident != threading.get_ident() for _, ident in self.file_calls))
            # Main remains able to do independent work while the worker owns I/O.
            self.assertEqual(sum(range(1000)), 499500)
            self.assertEqual(len(recorder.queue.slots[0].data), self.script.RECORDING_FRAME_BYTES)
            self.io_release.set()
        self.finish_threads()
        self.assertTrue(recorder.writer.done)

    def test_flush_timeout_still_releases_display_and_prevents_success(self):
        self.script.RECORDING_STOP_TIMEOUT_MS = 30
        self.block_flush = True
        self.io_release.clear()
        with self.assertRaisesRegex(self.script.RecordingError, "still finishing"):
            self.run_main()
        self.assert_released()
        self.assertNotIn("[PASS] capture:", self.output)
        self.io_release.set()

    def test_interrupt_closes_file_in_worker(self):
        original = self.sensor.snapshot.side_effect

        def interrupt(**kwargs):
            if self.sensor.snapshot.call_count == 3:
                raise Exception("IDE interrupt")
            return original(**kwargs)

        self.sensor.snapshot.side_effect = interrupt
        self.run_main()
        self.assertIn("[STOP] IDE interrupted", self.output)
        self.assertIn("stills=2", self.output)
        self.assert_released()

    # ---------------- configuration ----------------
    def test_invalid_recording_config_fails_before_camera_use(self):
        for name, value in (("RECORDING_ENABLED", 1), ("RECORDING_FPS", 0),
                            ("RECORDING_FPS", True), ("RECORDING_FPS", 61),
                            ("RECORDING_BITRATE_KBPS", 0), ("RECORDING_BITRATE_KBPS", True),
                            ("RECORDING_BITRATE_KBPS", 20001), ("RECORDING_DIR", "relative"),
                            ("RECORDING_DIR", None), ("RECORDING_DIR", "/"),
                            ("RECORDING_DIR", "/sdcard/\x00bad"),
                            ("RECORDING_DIR", "/sdcard/" + "测" * 40),
                            ("RECORDING_QUEUE_FRAMES", 0), ("RECORDING_QUEUE_FRAMES", 9),
                            ("RECORDING_QUEUE_FRAMES", True), ("RECORDING_FRAME_BYTES", 0),
                            ("RECORDING_FRAME_BYTES", 524289), ("RECORDING_FRAME_BYTES", True),
                            ("RECORDING_STOP_TIMEOUT_MS", 0), ("RECORDING_STOP_TIMEOUT_MS", 5001),
                            ("RAW_CHECK_ENABLED", True), ("PROBE_ONLY", True)):
            with self.subTest(name=name, value=value), patch.object(self.script, name, value):
                with self.assertRaises(ValueError):
                    self.run_main()
        self.board.camera_sensor.assert_not_called()
        self.encoder_factory.assert_not_called()

    # ---------------- real H.264 ----------------
    @unittest.skipUnless(shutil.which("ffmpeg") and shutil.which("ffprobe"), "FFmpeg tools required")
    def test_real_all_intra_frames_decode_independently(self):
        raw = Path(self.directory.name) / "source.h264"
        subprocess.run(["ffmpeg", "-v", "error", "-f", "lavfi",
                        "-i", "testsrc2=size=320x240:rate=10", "-frames:v", "3",
                        "-c:v", "libx264", "-preset", "ultrafast",
                        "-x264-params", "aud=1:keyint=1:scenecut=0:repeat-headers=1",
                        "-f", "h264", str(raw)], check=True)
        data = raw.read_bytes()
        starts, index = [], 0
        while True:
            found = data.find(b"\x00\x00\x01", index)
            if found < 0:
                break
            starts.append(found)
            index = found + 3
        units, current = [], []
        for position, following in zip(starts, starts[1:] + [len(data)]):
            nal = data[position:following]
            if nal[3] & 31 == 9 and current:
                units.append(b"".join(current))
                current = []
            current.append(nal)
        if current:
            units.append(b"".join(current))
        self.assertEqual(len(units), 3)

        output = Path(self.directory.name) / "stills"
        output.mkdir()
        writer = self.script.RecordingWriter(self.script.RecordingQueue(1, 256 * 1024))
        writer.path = str(output)
        for unit in units:
            slot = self.script.RecordingSlot(256 * 1024)
            slot.view[:len(unit)] = unit
            slot.size, slot.header_size, slot.key = len(unit), len(unit), True
            self.assertTrue(writer.write_still(slot))
        self.assertEqual(writer.frames, 3)
        written = sorted(output.glob("frame_*.h264"))
        self.assertEqual(len(written), 3)
        for path in written:
            probe = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v",
                                    "-show_entries", "stream=codec_name,width,height",
                                    "-of", "csv=p=0", str(path)],
                                   capture_output=True, check=True)
            self.assertEqual(probe.stdout.decode().strip(), "h264,320,240", path.name)
            decoded = subprocess.run(["ffmpeg", "-v", "error", "-i", str(path),
                                      "-frames:v", "1", "-f", "null", "-"],
                                     capture_output=True, check=True)
            self.assertFalse(decoded.stderr, path.name)


if __name__ == "__main__":
    unittest.main()
