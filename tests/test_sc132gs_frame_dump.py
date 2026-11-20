"""Host checks for the CanMV SC132GS frame dump and H.264 recording, not hardware tests.

The camera, display, JPEG encoder and H.264 encoder are replaced by fakes, so
these tests only prove the scheduling, directory handling, MP4 muxing and event
log of ``tools/sc132gs_frame_dump.py``.  Whether the board keeps 10 JPEG frames
per second at 1080x1280, or records H.264 without drops, can only be measured on
the board.
"""

import contextlib
import importlib.util
import io
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch


SCRIPT = Path(__file__).resolve().parents[1] / "tools/sc132gs_frame_dump.py"

JPEG = b"\xff\xd8payload\xff\xd9"
SPS = b"\x00\x00\x00\x01\x67\x42\x00\x1e\x80"
PPS = b"\x00\x00\x01\x68\xce\x3c\x80"
IDR = b"\x00\x00\x01\x65\x88\x84"
PFRAME = b"\x00\x00\x01\x41\x9a\x80"


class FakeFrame:
    def __init__(self, width, height):
        self._width, self._height = width, height
        self.drawn = []

    def width(self):
        return self._width

    def height(self):
        return self._height

    def draw_string_advanced(self, x, y, size, text, color=None):
        self.drawn.append(text)


class FakeSensor:
    """Sensor stand-in that advances the fake clock and feeds the H.264 stream."""

    def __init__(self, clock, size, frame_ms):
        self.clock = clock
        self.size = size
        self.frame_ms = frame_ms
        self.stream = []
        self.calls = []
        self.stop_count = 0
        self._dev_attr = SimpleNamespace(
            sensor_info=SimpleNamespace(fps=120),
            pipe_ctrl=SimpleNamespace(bits=SimpleNamespace(
                ae_enable=1, awb_enable=1, wb_enable=1, dnr3_enable=1)))
        self.framesizes = []
        self.pixformats = []
        self.keyframe_first = True

    def reset(self):
        self.calls.append("reset")

    def set_framesize(self, **kwargs):
        self.framesizes.append(kwargs)

    def set_pixformat(self, fmt, chn=None):
        self.pixformats.append((fmt, chn))

    def bind_info(self, chn=None):
        return {"src": (7, 0, 0 if chn is None else chn)}

    def auto_exposure(self, enable):
        self._dev_attr.pipe_ctrl.bits.ae_enable = int(enable)
        return True

    def run(self):
        self.calls.append("run")

    def again(self, gain=None):
        return 0 if gain is not None else 1.0

    def exposure(self, microseconds=None):
        return True if microseconds is not None else 300.0

    def stop(self):
        self.stop_count += 1

    def snapshot(self, timeout=None, auto_reboot=False):
        # Let the real writer thread run between fake camera frames.
        time.sleep(0.002)
        self.clock[0] += self.frame_ms
        pts = 10000000 + self.clock[0] * 1000
        if self.keyframe_first and not self.stream:
            self.stream.append([(0, SPS, pts), (0, PPS, pts), (1, IDR, pts)])
        else:
            self.stream.append([(2, PFRAME, pts)])
        return FakeFrame(*self.size())


class FakeMjpegEncoder:
    instances = []
    failure = None

    def __init__(self, quality=None):
        self.quality = quality
        self.closed = 0
        self.calls = []
        FakeMjpegEncoder.instances.append(self)

    def encode(self, frame, timeout_ms=None):
        self.calls.append(timeout_ms)
        if FakeMjpegEncoder.failure is not None:
            raise FakeMjpegEncoder.failure
        return JPEG

    def close(self):
        self.closed += 1


class FrameDumpTest(unittest.TestCase):
    def setUp(self):
        spec = importlib.util.spec_from_file_location("sc132gs_frame_dump", SCRIPT)
        self.script = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.script)
        self.defaults = {name: getattr(self.script, name) for name in (
            "USE_VGA_MODE", "NATIVE_FULL_FRAME", "PREVIEW_ENABLED", "PREVIEW_FPS",
            "PREVIEW_OSD", "TEST_SECONDS", "IMAGE_RECORD_ENABLED", "IMAGE_RECORD_FPS",
            "IMAGE_QUALITY", "IMAGE_RECORD_DIR", "IMAGE_RECORD_MAX_BYTES",
            "IMAGE_RECORD_MAX_FRAMES", "EXPOSURE_US", "ANALOG_GAIN",
            "VIDEO_RECORD_ENABLED", "VIDEO_RECORD_SIZE", "VIDEO_RECORD_MAX_BYTES",
            "VIDEO_RECORD_FPS", "VIDEO_RECORD_STOP_TIMEOUT_MS")}
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.clock = [0]
        self.script.time = SimpleNamespace(
            ticks_ms=lambda: self.clock[0] % (1 << 30),
            ticks_diff=lambda end, start: (end - start + (1 << 29)) % (1 << 30) - (1 << 29),
            sleep_ms=Mock(side_effect=lambda ms: time.sleep(min(ms, 10) / 1000.0)))
        self.script.os = SimpleNamespace(
            exitpoint=Mock(), EXITPOINT_ENABLE_SLEEP=1, mkdir=os.mkdir, stat=os.stat)
        self.sensor = FakeSensor(self.clock, self.script.output_size, 33)
        self.board = SimpleNamespace(camera_sensor=Mock(return_value=self.sensor))
        self.display = SimpleNamespace(
            VIRT=0, init=Mock(), show_image=Mock(), deinit=Mock())
        self.packs = []
        self.addresses = {}
        self.live_addresses = []
        self.threads = []
        self.venc = Mock(chn=2, STREAM_TYPE_HEADER=0, STREAM_TYPE_I=1, STREAM_TYPE_P=2)
        self.venc.GetStream.side_effect = self.get_stream
        self.venc.ReleaseStream.side_effect = self.release_stream
        self.venc_factory = Mock(return_value=self.venc, PAYLOAD_TYPE_H264=10,
                                 H264_PROFILE_MAIN=20)
        self.attr_factory = Mock()
        self.link = Mock()
        sensor_module = ModuleType("media.sensor")
        sensor_module.Sensor = SimpleNamespace(
            RGB565=2, YUV420SP=6, DATABASE_PARSE_XML_JSON=0)
        display_module = ModuleType("media.display")
        display_module.Display = self.display
        mjpeg_module = ModuleType("media.mjpeg")
        mjpeg_module.MJPEGEncoder = FakeMjpegEncoder
        vencoder_module = ModuleType("media.vencoder")
        vencoder_module.Encoder = self.venc_factory
        vencoder_module.ChnAttrStr = self.attr_factory
        vencoder_module.StreamData = SimpleNamespace
        media_module = ModuleType("media.media")
        media_module.MediaManager = SimpleNamespace(link=Mock(return_value=self.link))
        media_module.CAM_CHN_ID_1 = 1
        media_module.VIDEO_ENCODE_MOD_ID = 8
        media_module.VENC_DEV_ID = 0
        uctypes_module = ModuleType("uctypes")
        uctypes_module.bytearray_at = \
            lambda pointer, size: memoryview(self.addresses[pointer])[:size]
        thread_module = SimpleNamespace(start_new_thread=self.start_thread)
        self.modules = {"dart_board": self.board, "media": ModuleType("media"),
                        "media.sensor": sensor_module, "media.display": display_module,
                        "media.mjpeg": mjpeg_module, "media.vencoder": vencoder_module,
                        "media.media": media_module, "uctypes": uctypes_module,
                        "_thread": thread_module}
        FakeMjpegEncoder.instances = []
        FakeMjpegEncoder.failure = None
        self.script.USE_VGA_MODE = True
        self.script.NATIVE_FULL_FRAME = True
        self.script.TEST_SECONDS = 1
        self.script.IMAGE_RECORD_DIR = str(self.root / "data/records/sc132gs_frames")
        self.record_dir = Path(self.script.IMAGE_RECORD_DIR)

    def tearDown(self):
        for name, value in self.defaults.items():
            setattr(self.script, name, value)
        for thread in self.threads:
            thread.join(2)
            self.assertFalse(thread.is_alive(), "writer thread leaked from test")
        self.temporary.cleanup()

    # ---------------- fakes ----------------
    def start_thread(self, function, args):
        thread = threading.Thread(target=function, args=args, daemon=True)
        self.threads.append(thread)
        thread.start()
        return thread.ident

    def get_stream(self, stream, timeout):
        self.assertEqual(timeout, 0)
        if not self.packs:
            return 1
        packs = self.packs.pop(0)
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
        for address in self.live_addresses:
            data = self.addresses.pop(address)
            data[:] = b"\xee" * len(data)
        self.live_addresses = []

    # ---------------- helpers ----------------
    def quiet(self):
        return contextlib.redirect_stdout(io.StringIO())

    def run_main(self):
        self.packs = self.sensor.stream
        output = io.StringIO()
        try:
            with patch.dict(sys.modules, self.modules), contextlib.redirect_stdout(output):
                self.script.main()
        finally:
            self.packs = []
            self.output = output.getvalue()
        return self.output

    def run_files(self):
        runs = sorted(path.name for path in self.record_dir.iterdir() if path.is_dir())
        self.assertEqual(len(runs), 1, runs)
        return self.record_dir / runs[0]

    def events(self, run_dir):
        with open(run_dir / "frames.jsonl", "r") as stream:
            return [json.loads(line) for line in stream.read().splitlines()]

    def make_store(self, **overrides):
        options = {"interval_ms": 100, "max_bytes": 0, "max_frames": 0, "image_enabled": True}
        options.update(overrides)
        return self.script.FrameStore(str(self.record_dir), options["interval_ms"],
                                      options["max_bytes"], options["max_frames"],
                                      quality=85, image_size=(1080, 1280),
                                      sensor_mode="full",
                                      image_enabled=options["image_enabled"])

    # ---------------- configuration ----------------
    def test_output_size_follows_the_mode(self):
        self.assertEqual(self.script.output_size(), (640, 480))
        self.script.USE_VGA_MODE = False
        self.assertEqual(self.script.output_size(), (1080, 1280))
        self.script.NATIVE_FULL_FRAME = False
        self.assertEqual(self.script.output_size(), (480, 640))

    def test_video_size_defaults_to_the_aligned_scaled_view(self):
        self.script.USE_VGA_MODE = False
        self.assertEqual(self.script.video_size(), (480, 640))
        self.script.USE_VGA_MODE = True
        self.assertEqual(self.script.video_size(), (640, 480))
        self.script.VIDEO_RECORD_SIZE = (1088, 1280)
        self.assertEqual(self.script.video_size(), (1088, 1280))

    def test_default_configuration_is_valid(self):
        self.script.validate_config()

    def test_invalid_rate_quality_and_directory_are_rejected(self):
        for name, value, message in (
                ("IMAGE_RECORD_FPS", 0, "IMAGE_RECORD_FPS"),
                ("IMAGE_RECORD_FPS", 2000, "IMAGE_RECORD_FPS"),
                ("IMAGE_QUALITY", 0, "IMAGE_QUALITY"),
                ("IMAGE_QUALITY", 100, "IMAGE_QUALITY"),
                ("IMAGE_RECORD_DIR", "records/frames", "IMAGE_RECORD_DIR"),
                ("IMAGE_RECORD_DIR", "/", "IMAGE_RECORD_DIR"),
                ("PREVIEW_FPS", True, "PREVIEW_FPS"),
                ("IMAGE_RECORD_MAX_BYTES", -1, "IMAGE_RECORD_MAX_BYTES"),
                ("TEST_SECONDS", -1, "TEST_SECONDS")):
            original = getattr(self.script, name)
            setattr(self.script, name, value)
            try:
                with self.assertRaisesRegex(ValueError, message):
                    self.script.validate_config()
            finally:
                setattr(self.script, name, original)

    def test_zero_caps_mean_no_cap(self):
        self.script.IMAGE_RECORD_MAX_FRAMES = 0
        self.script.VIDEO_RECORD_MAX_BYTES = 0
        self.script.validate_config()

    def test_video_size_must_be_two_dimensional_and_sixteen_aligned(self):
        for value in ((1080, 1280), (481, 640), (480,), (480, 0), "480x640"):
            original = self.script.VIDEO_RECORD_SIZE
            self.script.VIDEO_RECORD_SIZE = value
            try:
                with self.assertRaises(ValueError):
                    self.script.validate_config()
            finally:
                self.script.VIDEO_RECORD_SIZE = original

    def test_video_queue_limits_are_enforced(self):
        for name, value in (("VIDEO_RECORD_QUEUE_FRAMES", 9),
                            ("VIDEO_RECORD_FRAME_BYTES", 16384),
                            ("VIDEO_RECORD_FRAME_BYTES", 1048576),
                            ("VIDEO_RECORD_STOP_TIMEOUT_MS", 0),
                            ("VIDEO_RECORD_STOP_TIMEOUT_MS", 6000),
                            ("VIDEO_RECORD_FPS", 0),
                            ("VIDEO_RECORD_BITRATE_KBPS", 0)):
            original = getattr(self.script, name)
            setattr(self.script, name, value)
            try:
                with self.assertRaises(ValueError):
                    self.script.validate_config()
            finally:
                setattr(self.script, name, original)

    # ---------------- JPEG store ----------------
    def test_store_writes_frames_and_events_into_a_new_run_directory(self):
        store = self.make_store()
        self.assertTrue(store.run_dir.endswith("/run_0001"))
        self.assertEqual(store.store(JPEG, 7), "frame_000000.jpg")
        self.assertEqual(store.store(JPEG, 3), "frame_000001.jpg")
        self.assertTrue((Path(store.run_dir) / "frame_000000.jpg").exists())
        self.assertEqual((Path(store.run_dir) / "frame_000001.jpg").read_bytes(), JPEG)
        summary = store.close("complete")
        events = self.events(Path(store.run_dir))
        self.assertEqual(events[0]["event"], "run_start")
        self.assertEqual(events[0]["target_fps"], 10)
        self.assertTrue(events[0]["image_enabled"])
        self.assertEqual([event["file"] for event in events[1:-1]],
                         ["frame_000000.jpg", "frame_000001.jpg"])
        self.assertEqual(events[1]["encode_ms"], 7)
        self.assertEqual(events[-1]["event"], "run_end")
        self.assertEqual(events[-1]["stored"], 2)
        self.assertEqual(summary["stored"], 2)
        self.assertEqual(summary["stop_reason"], None)

    def test_each_run_gets_the_next_directory(self):
        first = self.make_store()
        first.close("complete")
        second = self.make_store()
        self.assertTrue(second.run_dir.endswith("/run_0002"))
        second.close("complete")

    def test_missing_directories_are_created(self):
        deeper = str(self.root / "a/b/c/frames")
        store = self.script.FrameStore(deeper, 100, 0, 0)
        self.assertTrue(Path(store.run_dir).is_dir())
        store.close("complete")

    def test_slot_scheduler_stores_one_frame_per_interval(self):
        store = self.make_store()
        start = store.start_ms
        self.assertTrue(store.due(start))
        self.assertFalse(store.due(start + 99))
        self.assertTrue(store.due(start + 100))
        self.assertTrue(store.due(start + 350))     # slots 2 and 3; slot 2 is missed
        self.assertEqual(store.missed, 1)
        store.close("complete")

    def test_begin_restarts_the_slot_clock(self):
        store = self.make_store()
        self.assertTrue(store.due(store.start_ms))
        self.assertTrue(store.due(store.start_ms + 100))
        self.clock[0] += 5000
        store.begin()
        self.assertEqual(store.last_slot, -1)
        self.assertTrue(store.due(store.start_ms))
        self.assertFalse(store.due(store.start_ms + 99))
        self.assertTrue(store.due(store.start_ms + 100))
        store.close("complete")

    def test_byte_cap_stops_storing_with_a_reason(self):
        store = self.make_store(max_bytes=len(JPEG) * 2)
        with self.quiet():
            self.assertIsNotNone(store.store(JPEG))
            self.assertIsNotNone(store.store(JPEG))
            self.assertIsNone(store.store(JPEG))
        self.assertEqual(store.stop_reason, "size_limit")
        self.assertFalse(store.due(store.start_ms + 1000))
        summary = store.close("size_limit")
        self.assertEqual(summary["stored"], 2)
        self.assertEqual(summary["stop_reason"], "size_limit")

    def test_frame_cap_stops_storing_with_a_reason(self):
        store = self.make_store(max_frames=1)
        with self.quiet():
            self.assertIsNotNone(store.store(JPEG))
            self.assertIsNone(store.store(JPEG))
        self.assertEqual(store.stop_reason, "frame_limit")
        store.close("frame_limit")

    def test_disabled_image_store_keeps_the_run_directory_usable(self):
        store = self.make_store(image_enabled=False)
        self.assertFalse(store.due(store.start_ms))
        self.assertIsNone(store.store(JPEG))
        summary = store.close("complete")
        self.assertEqual(summary["stored"], 0)
        self.assertEqual(self.events(Path(store.run_dir))[0]["image_enabled"], False)

    def test_run_end_reports_achieved_rate_and_extras(self):
        store = self.make_store()
        store.store(JPEG)
        self.clock[0] += 500
        summary = store.close("complete", None, {"exposure_us_readback": 300,
                                                 "video_frames": 7})
        self.assertAlmostEqual(summary["achieved_fps"], 2.0, places=3)
        self.assertEqual(summary["exposure_us_readback"], 300)
        events = self.events(Path(store.run_dir))
        self.assertEqual(events[-1]["video_frames"], 7)

    # ---------------- H.264 writer ----------------
    def test_h264_nals_strips_annex_b_prefixes(self):
        data = SPS + PPS + IDR
        ranges = list(self.script.h264_nals(data, len(data)))
        self.assertEqual(len(ranges), 3)
        self.assertEqual(data[ranges[0][0]:ranges[0][1]], SPS[4:])
        self.assertEqual(data[ranges[2][0]:ranges[2][1]], IDR[3:])

    def test_video_queue_is_bounded_and_reports_peak(self):
        queue = self.script.VideoQueue(2, 32)
        self.assertIsNotNone(queue.reserve())
        queue.publish()
        self.assertIsNotNone(queue.reserve())
        queue.publish()
        self.assertIsNone(queue.reserve())
        self.assertEqual(queue.peak, 2)
        queue.retire()
        self.assertEqual(queue.pending, 1)

    def load_slot(self, queue, payload, pts, key, header_size=0):
        slot = queue.reserve()
        slot.view[:len(payload)] = payload
        slot.size = len(payload)
        slot.header_size = header_size
        slot.pts, slot.key = pts, key
        queue.publish()

    def run_writer(self, writer):
        thread = threading.Thread(target=writer.run)
        thread.start()
        return thread

    def test_mp4_writer_counts_fragments_and_keeps_the_stream_intact(self):
        path = str(self.root / "video.mp4")
        queue = self.script.VideoQueue(2, 256)
        writer = self.script.Mp4Writer(queue, path, 480, 640, 30, None)
        key = SPS + PPS + IDR
        self.load_slot(queue, key, 1000, True, len(SPS) + len(PPS))
        self.load_slot(queue, PFRAME, 2000, False)
        thread = self.run_writer(writer)
        writer.stop = True
        thread.join(2)
        self.assertFalse(thread.is_alive())
        self.assertIsNone(writer.error)
        self.assertEqual(writer.frames, 2)
        data = Path(path).read_bytes()
        self.assertEqual(data.count(b"moof"), 2)
        self.assertIn(b"avcC", data)
        self.assertNotIn(b"\xee\xee", data)

    def test_mp4_writer_stops_before_exceeding_the_budget(self):
        path = str(self.root / "video.mp4")
        queue = self.script.VideoQueue(1, 256)
        writer = self.script.Mp4Writer(queue, path, 480, 640, 30, 16)
        self.load_slot(queue, SPS + PPS + IDR, 1000, True, len(SPS) + len(PPS))
        thread = self.run_writer(writer)
        thread.join(2)
        self.assertFalse(thread.is_alive())
        self.assertTrue(writer.limit_reached)
        self.assertEqual(writer.frames, 0)

    def test_mp4_rejects_a_stream_that_does_not_start_with_a_keyframe(self):
        queue = self.script.VideoQueue(1, 256)
        writer = self.script.Mp4Writer(queue, str(self.root / "video.mp4"), 480, 640, 30, None)
        self.load_slot(queue, PFRAME, 1000, False)
        thread = self.run_writer(writer)
        thread.join(2)
        self.assertFalse(thread.is_alive())
        self.assertIn("keyframe", writer.error)

    # ---------------- JPEG encoder ----------------
    def test_encoder_rejects_payload_without_a_jpeg_header(self):
        with patch.dict(sys.modules, self.modules):
            encoder = self.script.FrameEncoder(85)
        encoder.encoder.encode = lambda frame, timeout_ms=None: b"\x00\x00nope"
        with self.assertRaisesRegex(RuntimeError, "JPEG"):
            encoder.encode(FakeFrame(640, 480))

    def test_missing_mjpeg_module_reports_the_firmware_requirement(self):
        modules = dict(self.modules)
        modules.pop("media.mjpeg")
        modules["media"] = ModuleType("media")
        with patch.dict(sys.modules, modules):
            with self.assertRaisesRegex(RuntimeError, "MJPEGEncoder"):
                self.script.FrameEncoder(85)

    # ---------------- main ----------------
    def test_main_writes_about_ten_jpeg_frames_per_second_and_releases_everything(self):
        self.script.VIDEO_RECORD_ENABLED = False
        output = self.run_main()
        run_dir = self.run_files()
        frames = sorted(run_dir.glob("frame_*.jpg"))
        self.assertGreaterEqual(len(frames), 8)
        self.assertLessEqual(len(frames), 12)
        for frame in frames:
            self.assertEqual(frame.read_bytes(), JPEG)
        events = self.events(run_dir)
        self.assertEqual(events[-1]["event"], "run_end")
        self.assertEqual(events[-1]["status"], "complete")
        self.assertAlmostEqual(events[-1]["achieved_fps"], 10.0, delta=1.5)
        self.assertEqual(self.sensor.stop_count, 1)
        self.display.deinit.assert_called_once_with()
        self.assertEqual(len(FakeMjpegEncoder.instances), 1)
        self.assertEqual(FakeMjpegEncoder.instances[0].closed, 1)
        self.assertEqual(FakeMjpegEncoder.instances[0].quality, 85)
        self.script.time.sleep_ms.assert_any_call(100)
        self.assertIn("[PASS]", output)
        self.assertEqual(self.sensor.calls[:1], ["reset"])
        self.assertLess(self.sensor.calls.index("reset"), self.sensor.calls.index("run"))

    def test_main_records_h264_next_to_the_jpeg_frames(self):
        output = self.run_main()
        run_dir = self.run_files()
        video = run_dir / "video.mp4"
        self.assertTrue(video.exists())
        data = video.read_bytes()
        self.assertIn(b"avcC", data)
        self.assertGreater(data.count(b"moof"), 1)
        self.assertNotIn(b"\xee\xee\xee", data)
        events = self.events(run_dir)
        self.assertGreater(events[-1]["video_frames"], 1)
        self.assertGreater(events[-1]["video_bytes"], 0)
        self.assertEqual(events[-1]["video_path"], str(video))
        self.assertFalse(events[-1]["video_limit_reached"])
        self.assertIn("video_frames=", output)
        self.assertEqual(self.sensor.stop_count, 1)
        self.venc.Stop.assert_called_once()
        self.venc.Destroy.assert_called_once()
        self.link.destroy.assert_called_once()

    def test_h264_channel_is_a_separate_yuv420sp_channel(self):
        self.run_main()
        self.assertEqual(self.sensor.framesizes[0], {"width": 640, "height": 480, "crop": True})
        self.assertIn({"width": 640, "height": 480, "chn": 1, "alignment": 12, "crop": True},
                      self.sensor.framesizes)
        self.assertIn((6, 1), self.sensor.pixformats)
        self.attr_factory.assert_called_once_with(10, 20, 640, 480, bit_rate=4000,
                                                  gopLen=30, src_frame_rate=120,
                                                  dst_frame_rate=30)
        self.modules["media.media"].MediaManager.link.assert_called_once_with(
            (7, 0, 1), (8, 0, 2))
        self.venc.Start.assert_called_once()

    def test_video_only_run_skips_jpeg_encoding(self):
        self.script.IMAGE_RECORD_ENABLED = False
        output = self.run_main()
        run_dir = self.run_files()
        self.assertEqual(list(run_dir.glob("frame_*.jpg")), [])
        self.assertTrue((run_dir / "video.mp4").exists())
        self.assertEqual(FakeMjpegEncoder.instances, [])
        self.assertIn("JPEG 存图关闭", output)

    def test_video_disabled_records_no_encoder_channel(self):
        self.script.VIDEO_RECORD_ENABLED = False
        self.run_main()
        self.venc_factory.assert_not_called()
        for size in self.sensor.framesizes:
            self.assertNotIn("chn", size)
        self.assertEqual(list(self.run_files().glob("video.mp4")), [])

    def test_video_byte_cap_stops_recording_but_keeps_the_jpegs(self):
        self.script.VIDEO_RECORD_MAX_BYTES = 1
        output = self.run_main()
        run_dir = self.run_files()
        events = self.events(run_dir)
        self.assertTrue(events[-1]["video_limit_reached"])
        self.assertGreaterEqual(events[-1]["stored"], 8)
        self.assertIn("H.264 达到目录上限", output)

    def test_frame_limit_stops_storing_jpegs_but_keeps_the_run(self):
        self.script.IMAGE_RECORD_MAX_FRAMES = 3
        output = self.run_main()
        run_dir = self.run_files()
        self.assertEqual(len(list(run_dir.glob("frame_*.jpg"))), 3)
        events = self.events(run_dir)
        self.assertEqual(events[-1]["stop_reason"], "frame_limit")
        self.assertIn("[PASS]", output)

    def test_settle_frames_come_before_the_first_slot(self):
        self.script.SETTLE_FRAMES = 5
        self.script.VIDEO_RECORD_ENABLED = False
        self.run_main()
        events = self.events(self.run_files())
        first = events[1]
        self.assertEqual(first["slot"], 0)
        # The settle frames are dropped, so the first slot starts after them.
        self.assertGreaterEqual(first["elapsed_ms"], 1)
        self.assertLessEqual(first["elapsed_ms"], 100)

    def test_capture_failure_keeps_written_frames_and_reports_it(self):
        sensor = self.sensor
        original = sensor.snapshot
        calls = [0]

        def failing(**kwargs):
            calls[0] += 1
            if calls[0] > 25:
                raise RuntimeError("snapshot failed(3)")
            return original(**kwargs)

        sensor.snapshot = failing
        with self.assertRaisesRegex(RuntimeError, "snapshot failed"):
            self.run_main()
        run_dir = self.run_files()
        self.assertTrue(list(run_dir.glob("frame_*.jpg")))
        events = self.events(run_dir)
        self.assertEqual(events[-1]["status"], "failed")
        self.assertIn("snapshot failed", events[-1]["error"])
        self.assertEqual(sensor.stop_count, 1)
        self.venc.Stop.assert_called_once()

    def test_headless_mode_does_not_open_the_display(self):
        self.script.PREVIEW_ENABLED = False
        self.run_main()
        self.display.init.assert_not_called()

    def test_record_disabled_writes_nothing(self):
        self.script.IMAGE_RECORD_ENABLED = False
        self.script.VIDEO_RECORD_ENABLED = False
        output = self.run_main()
        self.assertFalse(self.record_dir.exists())
        self.assertIn("只预览", output)
        self.assertEqual(FakeMjpegEncoder.instances, [])


if __name__ == "__main__":
    unittest.main()
