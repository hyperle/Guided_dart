"""Dump native SC132GS frames as JPEG at a fixed 10 fps into the records folder.

This is the capture-only relative of ``sc132gs_test.py``: same sensor, ISP and
IDE preview setup, without detection, colour sampling or H.264 recording.  It
adds one job: every ``IMAGE_RECORD_FPS`` frame is encoded to JPEG by the K230
VENC hardware encoder (``media.mjpeg.MJPEGEncoder``) and written under
``IMAGE_RECORD_DIR`` on the board's data partition, which is where ``dart_app``
keeps its own recordings:

    /data/app/records/sc132gs_frames/run_0001/frame_000000.jpg
    /data/app/records/sc132gs_frames/run_0001/frames.jsonl

Each run gets the next free ``run_NNNN`` directory, so an interrupted run never
mixes its frames into the previous one.  ``frames.jsonl`` records the run
configuration, one event per stored frame (byte count, encode and write time)
and a ``run_end`` event with the achieved fps and the stop reason.

The scheduler stores at most one frame per slot (``1000 // IMAGE_RECORD_FPS``
ms) and counts a slot as missed when encoding or writing overruns it, so the
reported rate is the real write rate rather than an optimistic timer value.
``IMAGE_RECORD_MAX_BYTES`` stops storing when the directory budget is spent;
the preview keeps running.  JPEG files are written to the data partition, so
the frames can be pulled off with the deployed ``records`` data and deleted
with the usual cleanup scripts.

Each stored frame is one VENC encode of the RGB565 snapshot; the encoder copies
the image into its own page-aligned buffer, so a native 1080x1280 run needs that
extra frame-sized buffer in addition to the camera pool.  If the board cannot
hold the 10 Hz slot at native size, ``NATIVE_FULL_FRAME=False`` stores the ISP
scaled 480x640 view instead; the run_end ``achieved_fps``/``missed_slots`` show
what the board actually managed.

Run the script from the CanMV IDE.  Like the other board scripts it is
self-contained: no host build step, no camera sharing with ``dart_app``.

The board has no USB network class, so it cannot push these files to the host by
itself; copy a finished run over USB/MTP with ``tools/usb_records_pull.py``.
"""

import json
import math
import os
import time


# ---------------- Edit these settings before running ----------------
USE_VGA_MODE = False             # True: 640x480 sensor crop; False: full 1080x1280 sensor.
NATIVE_FULL_FRAME = True         # True: native size; False: ISP scales the view to 480x640.
PREVIEW_ENABLED = True
PREVIEW_FPS = 30                 # Preview copies per second, independent of IMAGE_RECORD_FPS.
PREVIEW_OSD = True               # One status line on the preview; never drawn into stored JPEGs.
TEST_SECONDS = 0                 # 0: run until stopped in the IDE; N: stop after N seconds.

EXPOSURE_US = 300
ANALOG_GAIN = 1.0
FRAME_TIMEOUT_MS = 1000
AUTO_WHITE_BALANCE = False       # False: fixed gains from the active manual ISP scene.

IMAGE_RECORD_ENABLED = True
IMAGE_RECORD_FPS = 10            # Stored frames per second; slots are 1000 // FPS apart.
IMAGE_QUALITY = 85               # VENC JPEG quality, 1..99.
IMAGE_RECORD_DIR = "/data/app/records/sc132gs_frames"
IMAGE_RECORD_MAX_BYTES = 1000 * 1000 * 1000   # Stop storing at 1 GB; preview continues.
IMAGE_RECORD_MAX_FRAMES = 0      # 0: no frame cap; N: stop after N stored frames.
IMAGE_ENCODE_TIMEOUT_MS = 1000   # VENC send/get-stream timeout for one frame.

# H.264 recording through the same VENC hardware, written next to the JPEG frames.
VIDEO_RECORD_ENABLED = True
VIDEO_RECORD_SIZE = None         # None: 480x640 (640x480 in VGA mode). Width must be a multiple of 16.
VIDEO_RECORD_FPS = 30
VIDEO_RECORD_BITRATE_KBPS = 4000
VIDEO_RECORD_MAX_BYTES = 1000 * 1000 * 1000   # Stop recording at this size; 0: no cap.
VIDEO_RECORD_QUEUE_FRAMES = 6    # Bounded queue slots; includes the frame being written.
VIDEO_RECORD_FRAME_BYTES = 256 * 1024   # Slot capacity; larger H.264 frames are dropped.
VIDEO_RECORD_STOP_TIMEOUT_MS = 1000     # Bounded wait for the writer thread.

SETTLE_FRAMES = 5                # Frames dropped after start so exposure/gain settle.
STATS_INTERVAL_MS = 1000         # Console summary period.
MAX_RUN_INDEX = 9999             # Fail instead of reusing an existing run directory.

NATIVE_FULL_SIZE = (1080, 1280)
SCALED_FULL_SIZE = (480, 640)
VGA_SIZE = (640, 480)


def positive_number(value):
    return type(value) in (int, float) and math.isfinite(value) and value > 0


def output_size():
    if USE_VGA_MODE:
        return VGA_SIZE
    return NATIVE_FULL_SIZE if NATIVE_FULL_FRAME else SCALED_FULL_SIZE


def video_size():
    """Encoder-channel size: 16-wide-aligned, because VENC ignores the row pitch."""
    if VIDEO_RECORD_SIZE is not None:
        return tuple(VIDEO_RECORD_SIZE)
    return VGA_SIZE if USE_VGA_MODE else SCALED_FULL_SIZE


def white_balance_mode():
    return "AWB" if AUTO_WHITE_BALANCE else "fixed scene gains"


def validate_config():
    for name, value in (("USE_VGA_MODE", USE_VGA_MODE),
                        ("NATIVE_FULL_FRAME", NATIVE_FULL_FRAME),
                        ("PREVIEW_ENABLED", PREVIEW_ENABLED),
                        ("PREVIEW_OSD", PREVIEW_OSD),
                        ("AUTO_WHITE_BALANCE", AUTO_WHITE_BALANCE),
                        ("IMAGE_RECORD_ENABLED", IMAGE_RECORD_ENABLED)):
        if type(value) is not bool:
            raise ValueError("%s must be a bool" % name)
    for name, value in (("PREVIEW_FPS", PREVIEW_FPS),
                        ("IMAGE_RECORD_FPS", IMAGE_RECORD_FPS),
                        ("FRAME_TIMEOUT_MS", FRAME_TIMEOUT_MS),
                        ("IMAGE_ENCODE_TIMEOUT_MS", IMAGE_ENCODE_TIMEOUT_MS),
                        ("STATS_INTERVAL_MS", STATS_INTERVAL_MS),
                        ("MAX_RUN_INDEX", MAX_RUN_INDEX)):
        if type(value) is not int or value < 1:
            raise ValueError("%s must be a positive integer" % name)
    for name, value in (("IMAGE_RECORD_MAX_BYTES", IMAGE_RECORD_MAX_BYTES),
                        ("IMAGE_RECORD_MAX_FRAMES", IMAGE_RECORD_MAX_FRAMES),
                        ("SETTLE_FRAMES", SETTLE_FRAMES)):
        if type(value) is not int or value < 0:
            raise ValueError("%s must be a non-negative integer (0: no cap)" % name)
    if type(TEST_SECONDS) is not int or TEST_SECONDS < 0:
        raise ValueError("TEST_SECONDS must be a non-negative integer")
    if type(EXPOSURE_US) is not int or EXPOSURE_US < 1:
        raise ValueError("EXPOSURE_US must be a positive integer in microseconds")
    if not positive_number(ANALOG_GAIN):
        raise ValueError("ANALOG_GAIN must be a finite positive number")
    if type(IMAGE_QUALITY) is not int or not 1 <= IMAGE_QUALITY <= 99:
        raise ValueError("IMAGE_QUALITY must be an integer within 1..99")
    if IMAGE_RECORD_FPS > 1000:
        raise ValueError("IMAGE_RECORD_FPS must be at most 1000")
    if not isinstance(IMAGE_RECORD_DIR, str) or not IMAGE_RECORD_DIR.startswith("/"):
        raise ValueError("IMAGE_RECORD_DIR must be an absolute path")
    if IMAGE_RECORD_DIR.rstrip("/") == "":
        raise ValueError("IMAGE_RECORD_DIR must name a directory below /")
    if type(VIDEO_RECORD_ENABLED) is not bool:
        raise ValueError("VIDEO_RECORD_ENABLED must be a bool")
    if VIDEO_RECORD_SIZE is not None:
        if (not isinstance(VIDEO_RECORD_SIZE, (tuple, list)) or len(VIDEO_RECORD_SIZE) != 2
                or any(type(value) is not int or value <= 0 for value in VIDEO_RECORD_SIZE)):
            raise ValueError("VIDEO_RECORD_SIZE must be None or two positive integers")
        if VIDEO_RECORD_SIZE[0] % 16:
            # The SDK VENC derives the input stride from the width and ignores the
            # frame pitch, so a 1080-wide picture aborts or comes out sheared.
            raise ValueError("VIDEO_RECORD_SIZE width must be a multiple of 16 "
                             "(1080 is not; use 1088 or the 480x640 scaled view)")
    for name, value in (("VIDEO_RECORD_FPS", VIDEO_RECORD_FPS),
                        ("VIDEO_RECORD_BITRATE_KBPS", VIDEO_RECORD_BITRATE_KBPS),
                        ("VIDEO_RECORD_QUEUE_FRAMES", VIDEO_RECORD_QUEUE_FRAMES),
                        ("VIDEO_RECORD_STOP_TIMEOUT_MS", VIDEO_RECORD_STOP_TIMEOUT_MS)):
        if type(value) is not int or value < 1:
            raise ValueError("%s must be a positive integer" % name)
    if type(VIDEO_RECORD_MAX_BYTES) is not int or VIDEO_RECORD_MAX_BYTES < 0:
        raise ValueError("VIDEO_RECORD_MAX_BYTES must be a non-negative integer (0: no cap)")
    if not 1 <= VIDEO_RECORD_QUEUE_FRAMES <= 8:
        raise ValueError("VIDEO_RECORD_QUEUE_FRAMES must be within 1..8")
    if (type(VIDEO_RECORD_FRAME_BYTES) is not int
            or not 32768 <= VIDEO_RECORD_FRAME_BYTES <= 524288
            or VIDEO_RECORD_QUEUE_FRAMES * VIDEO_RECORD_FRAME_BYTES > 4 * 1024 * 1024):
        raise ValueError("VIDEO_RECORD_FRAME_BYTES must be within 32768..524288 and "
                         "the queue must stay within 4 MiB")
    if VIDEO_RECORD_STOP_TIMEOUT_MS > 5000:
        raise ValueError("VIDEO_RECORD_STOP_TIMEOUT_MS must be at most 5000")


def _exists(path):
    try:
        os.stat(path)
        return True
    except OSError as error:
        if error.args and error.args[0] == 2:          # 2 = ENOENT
            return False
        raise


def mkpath(path):
    """Create an absolute path component by component."""
    if not isinstance(path, str) or not path.startswith("/"):
        raise RuntimeError("目录必须是绝对路径: %r" % (path,))
    current = ""
    for part in path.split("/"):
        if not part:
            continue
        current += "/" + part
        if _exists(current):
            continue
        try:
            os.mkdir(current)
        except OSError as error:
            raise RuntimeError("无法创建目录 %s: %s" % (current, error))
    return path


def open_run_directory(root):
    """Create and return the next free ``run_NNNN`` directory below ``root``."""
    mkpath(root)
    for index in range(1, MAX_RUN_INDEX + 1):
        path = "%s/run_%04d" % (root, index)
        if _exists(path):
            continue
        try:
            os.mkdir(path)
        except OSError as error:
            raise RuntimeError("无法创建帧目录 %s: %s" % (path, error))
        return path
    raise RuntimeError("%s 下已有 %d 个 run_ 目录，先清理旧的帧目录" % (root, MAX_RUN_INDEX))


class Preview:
    """IDE preview through the virtual display; the stored JPEG is encoded first."""

    def __init__(self):
        from media.display import Display

        self.display = Display
        self.width, self.height = output_size()
        self.last_ms = None
        try:
            Display.init(Display.VIRT, width=self.width, height=self.height,
                         fps=PREVIEW_FPS, to_ide=True)
        except BaseException:
            Display.deinit()
            raise

    def show(self, frame, text):
        now = time.ticks_ms()
        if self.last_ms is not None and time.ticks_diff(now, self.last_ms) < 1000 // PREVIEW_FPS:
            return
        # Drawing must happen after encoding: the stored JPEG never carries the OSD.
        if PREVIEW_OSD and text:
            frame.draw_string_advanced(8, 8, 16, text, color=(255, 255, 255))
        self.display.show_image(frame)
        self.last_ms = now

    def deinit(self):
        self.display.deinit()


class FrameEncoder:
    """Single-frame JPEG encoder on the K230 VENC hardware encoder."""

    def __init__(self, quality):
        try:
            from media.mjpeg import MJPEGEncoder
        except ImportError as error:
            raise RuntimeError("固件缺少 media.mjpeg.MJPEGEncoder，无法硬件编码 JPEG: %s" % error)
        self.quality = quality
        self.encoder = MJPEGEncoder(quality=quality)
        self.encoded = 0

    def encode(self, frame, timeout_ms=IMAGE_ENCODE_TIMEOUT_MS):
        started = time.ticks_ms()
        data = self.encoder.encode(frame, timeout_ms=timeout_ms)
        elapsed = time.ticks_diff(time.ticks_ms(), started)
        if not isinstance(data, (bytes, bytearray)) or len(data) < 4:
            raise RuntimeError("VENC 返回的 JPEG 无效: %r" % (type(data),))
        if data[0] != 0xFF or data[1] != 0xD8:
            raise RuntimeError("VENC 返回的数据不是 JPEG（缺少 SOI 标记）")
        self.encoded += 1
        return data, elapsed

    def close(self):
        if self.encoder is not None:
            encoder = self.encoder
            self.encoder = None
            encoder.close()


class FrameStore:
    """Slot-scheduled JPEG writer with a bounded directory budget."""

    def __init__(self, root, interval_ms, max_bytes, max_frames,
                 quality=None, image_size=None, sensor_mode=None, image_enabled=True):
        self.root = root
        self.image_enabled = bool(image_enabled)
        self.interval_ms = interval_ms
        self.max_bytes = max_bytes
        self.max_frames = max_frames
        self.run_dir = open_run_directory(root)
        self.run_name = self.run_dir.rsplit("/", 1)[-1]
        self.events = open(self.run_dir + "/frames.jsonl", "w")
        self.pending_events = 0
        self.start_ms = time.ticks_ms()
        self.last_slot = -1
        self.last_ms = self.start_ms
        self.stored = 0
        self.missed = 0
        self.bytes = 0
        self.encode_ms = 0
        self.write_ms = 0
        self.stop_reason = None
        self.closed = False
        self.event({"event": "run_start", "version": 1, "sensor": "SC132GS",
                    "run": self.run_name, "dir": self.run_dir,
                    "started_ms": self.start_ms, "target_fps": 1000 // interval_ms,
                    "slot_ms": interval_ms, "jpeg_quality": quality,
                    "image_size": list(image_size) if image_size else None,
                    "sensor_mode": sensor_mode,
                    "max_bytes": max_bytes, "max_frames": max_frames,
                    "image_enabled": self.image_enabled,
                    "encoder": "VENC MJPEG"})

    @property
    def enabled(self):
        return self.image_enabled and self.stop_reason is None and not self.closed

    def begin(self, now=None):
        """Restart the slot clock; called once the stream has settled."""
        self.start_ms = time.ticks_ms() if now is None else now
        self.last_slot = -1
        self.last_ms = self.start_ms

    def elapsed_ms(self, now=None):
        if now is None:
            now = time.ticks_ms()
        return time.ticks_diff(now, self.start_ms)

    def event(self, value):
        """Append one JSON line; flushed every few events and on close."""
        self.events.write(json.dumps(value) + "\n")
        self.pending_events += 1
        if self.pending_events >= 10:
            self.events.flush()
            self.pending_events = 0

    def due(self, now):
        """True when the current slot still has to be stored, false otherwise."""
        if not self.enabled:
            return False
        slot = self.elapsed_ms(now) // self.interval_ms
        if slot <= self.last_slot:
            return False
        self.missed += slot - self.last_slot - 1
        self.last_slot = slot
        return True

    def stop(self, reason):
        if self.stop_reason is None:
            self.stop_reason = reason
            print("[RECORD] 停止存图: %s" % reason)

    def store(self, jpeg, encode_ms=0):
        """Write one encoded frame; returns its file name or None when capped."""
        if not self.enabled:
            return None
        if self.max_frames and self.stored >= self.max_frames:
            self.stop("frame_limit")
            return None
        if self.max_bytes and self.bytes + len(jpeg) > self.max_bytes:
            self.stop("size_limit")
            return None
        name = "frame_%06d.jpg" % self.stored
        path = self.run_dir + "/" + name
        started = time.ticks_ms()
        stream = open(path, "wb")
        try:
            stream.write(jpeg)
            stream.flush()
        finally:
            stream.close()
        write_ms = time.ticks_diff(time.ticks_ms(), started)
        self.stored += 1
        self.bytes += len(jpeg)
        self.encode_ms += encode_ms
        self.write_ms += write_ms
        now = time.ticks_ms()
        self.event({"event": "frame", "seq": self.stored - 1, "file": name,
                    "bytes": len(jpeg), "slot": self.last_slot,
                    "elapsed_ms": self.elapsed_ms(now), "encode_ms": encode_ms,
                    "write_ms": write_ms})
        self.last_ms = now
        return name

    def close(self, status, error=None, extras=None):
        if self.closed:
            return
        self.closed = True
        elapsed = max(1, self.elapsed_ms())
        seconds = elapsed / 1000.0
        summary = {"event": "run_end", "run": self.run_name, "status": status,
                   "stored": self.stored, "missed_slots": self.missed,
                   "bytes": self.bytes, "elapsed_ms": elapsed,
                   "achieved_fps": round(self.stored / seconds, 3),
                   "target_fps": 1000 // self.interval_ms,
                   "mean_encode_ms": round(self.encode_ms / self.stored, 2) if self.stored else None,
                   "mean_write_ms": round(self.write_ms / self.stored, 2) if self.stored else None,
                   "stop_reason": self.stop_reason,
                   "error": str(error) if error is not None else None}
        if extras:
            summary.update(extras)
        try:
            self.event(summary)
            self.events.flush()
        finally:
            self.events.close()
        return summary


# ---------------- H.264 recording ----------------
#
# The encoder stack mirrors the verified recorder in sc132gs_test.py: one
# bounded queue of copied access units between the capture loop and a single
# writer thread, so filesystem I/O never runs in the capture loop and memory
# does not grow with the recording length.

class VideoRecordingError(RuntimeError):
    pass


class VideoSlot:
    def __init__(self, capacity):
        self.data = bytearray(capacity)
        self.view = memoryview(self.data)
        self.size = self.header_size = self.pts = 0
        self.key = False


class VideoQueue:
    """Single producer / single consumer; publish after copying, retire after I/O.

    Each index has exactly one writer. Attribute publication relies on the
    interpreter GIL. The consumer keeps its slot occupied while file I/O
    releases the GIL, so the producer never overwrites a buffer still in use.
    """

    def __init__(self, count, capacity):
        self.slots = [VideoSlot(capacity) for _ in range(count)]
        self.produced = self.consumed = self.peak = 0

    @property
    def pending(self):
        return self.produced - self.consumed

    def reserve(self):
        if self.produced - self.consumed >= len(self.slots):
            return None
        return self.slots[self.produced % len(self.slots)]

    def publish(self):
        self.produced += 1
        self.peak = max(self.peak, self.produced - self.consumed)

    def front(self):
        if self.produced == self.consumed:
            return None
        return self.slots[self.consumed % len(self.slots)]

    def retire(self):
        self.consumed += 1


def h264_nals(data, size, offset=0):
    """Iterate Annex B NAL ranges without copying the frame or growing a list."""
    start = data.find(b"\x00\x00\x01", offset, size)
    count = 0
    while start >= 0:
        payload = start + 3
        following = data.find(b"\x00\x00\x01", payload, size)
        end = size if following < 0 else following
        while end > payload and data[end - 1] == 0:
            end -= 1
        if end > payload:
            count += 1
            if count > 64:
                raise VideoRecordingError("H.264 access unit exceeds 64 NALs")
            yield payload, end
        start = following


class FragmentedMp4:
    """Streaming AVC MP4: one bounded fragment per frame, no growing sample table.

    File methods are called only by the writer thread. No native MP4 binding is
    used: its firmware wrappers hold the GIL during disk I/O.
    """

    def __init__(self, file, width, height, fps, limit):
        import struct

        self.pack = struct.pack
        self.file = file
        self.width, self.height = width, height
        self.duration = 1000000 // fps
        self.limit = limit
        self.bytes = self.frames = 0
        self.first_pts = None

    def u32(self, value):
        return self.pack(">I", value)

    def box(self, kind, data):
        return self.u32(len(data) + 8) + kind + data

    def movie(self, slot):
        sps = pps = None
        for begin, end in h264_nals(slot.data, slot.header_size):
            kind = slot.data[begin] & 31
            if kind == 7:
                sps = bytes(slot.view[begin:end])
            elif kind == 8:
                pps = bytes(slot.view[begin:end])
        if sps is None or len(sps) < 4 or pps is None:
            raise VideoRecordingError("H.264 keyframe needs Annex B SPS and PPS headers")
        box, u32, pack = self.box, self.u32, self.pack
        matrix = pack(">9I", 0x10000, 0, 0, 0, 0x10000, 0, 0, 0, 0x40000000)
        avcc = (b"\x01" + sps[1:4] + b"\xff\xe1" + pack(">H", len(sps)) + sps
                + b"\x01" + pack(">H", len(pps)) + pps)
        avc1 = (b"\x00" * 6 + pack(">H", 1) + b"\x00" * 16
                + pack(">HHII", self.width, self.height, 0x480000, 0x480000)
                + u32(0) + pack(">H", 1) + b"\x00" * 32 + pack(">HH", 24, 0xffff)
                + box(b"avcC", avcc))
        stbl = box(b"stbl", box(b"stsd", u32(0) + u32(1) + box(b"avc1", avc1))
                   + box(b"stts", b"\x00" * 8) + box(b"stsc", b"\x00" * 8)
                   + box(b"stsz", b"\x00" * 12) + box(b"stco", b"\x00" * 8))
        dinf = box(b"dinf", box(b"dref", u32(0) + u32(1) + box(b"url ", u32(1))))
        minf = box(b"minf", box(b"vmhd", u32(1) + b"\x00" * 8) + dinf + stbl)
        mdhd = box(b"mdhd", b"\x00" * 12 + u32(1000000) + u32(0) + pack(">HH", 0x55c4, 0))
        hdlr = box(b"hdlr", b"\x00" * 8 + b"vide" + b"\x00" * 12 + b"Video\x00")
        mdia = box(b"mdia", mdhd + hdlr + minf)
        tkhd = box(b"tkhd", u32(7) + b"\x00" * 8 + u32(1) + b"\x00" * 24
                   + matrix + pack(">II", self.width << 16, self.height << 16))
        mvhd = box(b"mvhd", b"\x00" * 12 + u32(1000000) + u32(0) + u32(0x10000)
                   + pack(">H", 0x100) + b"\x00" * 10 + matrix + b"\x00" * 24 + u32(2))
        mvex = box(b"mvex", box(b"trex", pack(">6I", 0, 1, 1, self.duration, 0, 0)))
        return (box(b"ftyp", b"isom" + u32(0x200) + b"isomiso6avc1mp41")
                + box(b"moov", mvhd + box(b"trak", tkhd + mdia) + mvex))

    def fragment(self, pts, size, key, offset):
        box, pack = self.box, self.pack
        tfhd = box(b"tfhd", pack(">II", 0x20000, 1))
        tfdt = box(b"tfdt", pack(">IQ", 0x1000000, pts))
        flags = 0x02000000 if key else 0x01010000
        trun = box(b"trun", pack(">6I", 0x701, 1, offset, self.duration, size, flags))
        return box(b"moof", box(b"mfhd", pack(">II", 0, self.frames + 1))
                   + box(b"traf", tfhd + tfdt + trun))

    def write_all(self, data):
        view = memoryview(data)
        offset = 0
        while offset < len(view):
            count = self.file.write(view[offset:])
            if count is None or count <= 0 or count > len(view) - offset:
                raise VideoRecordingError("Video write made no progress")
            offset += count
            self.bytes += count

    def write(self, slot):
        if self.first_pts is None and not slot.key:
            raise VideoRecordingError("MP4 must start with an H.264 keyframe")
        payload_size = 0
        for begin, end in h264_nals(slot.data, slot.size, slot.header_size):
            payload_size += end - begin + 4
        if payload_size == 0:
            raise VideoRecordingError("H.264 frame contains no Annex B NALs")
        movie = self.movie(slot) if self.first_pts is None else b""
        first_pts = slot.pts if self.first_pts is None else self.first_pts
        pts = slot.pts - first_pts
        moof = self.fragment(pts, payload_size, slot.key, 0)
        moof = self.fragment(pts, payload_size, slot.key, len(moof) + 8)
        # Reserve the whole fragment INCLUDING its MP4 overhead before writing a
        # byte, so the directory budget is never exceeded by half a fragment.
        required = len(movie) + len(moof) + 8 + payload_size
        if self.limit is not None and self.bytes + required > self.limit:
            return False
        self.first_pts = first_pts
        self.write_all(movie)
        self.write_all(moof)
        self.write_all(self.u32(payload_size + 8) + b"mdat")
        for begin, end in h264_nals(slot.data, slot.size, slot.header_size):
            self.write_all(self.u32(end - begin))
            self.write_all(slot.view[begin:end])
        self.frames += 1
        return True


class Mp4Writer:
    """Own every MP4 filesystem operation, including flush and close."""

    def __init__(self, queue, path, width, height, fps, limit):
        self.queue = queue
        self.path = path
        self.width, self.height, self.fps = width, height, fps
        self.limit = limit
        self.stop = self.done = self.limit_reached = False
        self.error = None
        self.frames = self.bytes = 0

    def run(self):
        file = None
        try:
            muxer = None
            while not self.limit_reached:
                slot = self.queue.front()
                if slot is None:
                    if self.stop:
                        break
                    time.sleep_ms(2)
                    continue
                try:
                    if file is None:
                        file = open(self.path, "wb")
                        muxer = FragmentedMp4(file, self.width, self.height, self.fps, self.limit)
                    if not muxer.write(slot):
                        self.limit_reached = True
                    self.frames, self.bytes = muxer.frames, muxer.bytes
                finally:
                    if muxer is not None:
                        self.frames, self.bytes = muxer.frames, muxer.bytes
                    self.queue.retire()
        except BaseException as error:
            self.error = "Video writer: %s" % error
        finally:
            # CanMV POSIX file write/flush/close release the interpreter GIL.
            if file is not None:
                for action in (file.flush, file.close):
                    try:
                        action()
                    except BaseException as error:
                        if self.error is None:
                            self.error = "Video writer close: %s" % error
            self.done = True


class H264Recorder:
    """Bounded-memory H.264 recording; only the writer thread touches the file."""

    MAX_STREAMS_PER_POLL = 4
    MAX_HEADER_BYTES = 65536

    def __init__(self):
        self.encoder = None
        self.created = self.started = False
        self.link = self.writer = self.queue = None
        self.header_size = 0
        self.header_group = False
        self.last_pts = None
        self.last_stream_ms = None
        self.need_idr = True
        self.idr_requested = False
        self.enqueued = self.dropped = self.oversized = 0
        self.limit_reported = False
        self.summary = None

    @property
    def frames(self):
        return 0 if self.writer is None else self.writer.frames

    @property
    def path(self):
        return None if self.writer is None else self.writer.path

    def prepare(self, sensor, path):
        import _thread
        import uctypes
        from media.sensor import Sensor
        from media.vencoder import Encoder, ChnAttrStr, StreamData
        from media.media import MediaManager, CAM_CHN_ID_1, VIDEO_ENCODE_MOD_ID, VENC_DEV_ID

        self.uctypes = uctypes
        self.queue = VideoQueue(VIDEO_RECORD_QUEUE_FRAMES, VIDEO_RECORD_FRAME_BYTES)
        self.headers = bytearray(self.MAX_HEADER_BYTES)
        self.header_view = memoryview(self.headers)
        width, height = video_size()
        source_fps = sensor._dev_attr.sensor_info.fps
        if source_fps < VIDEO_RECORD_FPS:
            raise VideoRecordingError("VIDEO_RECORD_FPS 超过传感器标称帧率 %s" % source_fps)
        sensor.set_framesize(width=width, height=height, chn=CAM_CHN_ID_1,
                             alignment=12, crop=USE_VGA_MODE)
        sensor.set_pixformat(Sensor.YUV420SP, chn=CAM_CHN_ID_1)
        self.encoder = Encoder()
        self.stream = StreamData()
        self.encoder.SetOutBufs(self.MAX_STREAMS_PER_POLL, width, height)
        attr = ChnAttrStr(Encoder.PAYLOAD_TYPE_H264, Encoder.H264_PROFILE_MAIN, width, height,
                          bit_rate=VIDEO_RECORD_BITRATE_KBPS, gopLen=VIDEO_RECORD_FPS,
                          src_frame_rate=source_fps, dst_frame_rate=VIDEO_RECORD_FPS)
        self.encoder.Create(attr)
        self.created = True
        self.link = MediaManager.link(sensor.bind_info(chn=CAM_CHN_ID_1)["src"],
                                      (VIDEO_ENCODE_MOD_ID, VENC_DEV_ID, self.encoder.chn))
        self.encoder.Start()
        self.started = True
        writer = Mp4Writer(self.queue, path, width, height, VIDEO_RECORD_FPS,
                           VIDEO_RECORD_MAX_BYTES or None)
        _thread.start_new_thread(writer.run, ())
        self.writer = writer
        print("[RECORD] H.264 MP4 %dx%d 目标 %d fps, bitrate=%d kbps, 队列=%d x %d 字节, "
              "上限=%d 字节" %
              (width, height, VIDEO_RECORD_FPS, VIDEO_RECORD_BITRATE_KBPS,
               VIDEO_RECORD_QUEUE_FRAMES, VIDEO_RECORD_FRAME_BYTES, VIDEO_RECORD_MAX_BYTES))

    def drop(self, oversized=False):
        self.dropped += 1
        self.oversized += int(oversized)
        self.need_idr = True
        if not self.idr_requested:
            self.encoder.RequestIDR()
            self.idr_requested = True

    def copy_stream(self):
        if not 0 <= self.stream.pack_cnt <= len(self.stream.data):
            raise VideoRecordingError("Invalid H.264 stream pack count")
        for index in range(self.stream.pack_cnt):
            kind = self.stream.stream_type[index]
            address, size = self.stream.data[index], self.stream.data_size[index]
            if kind == self.encoder.STREAM_TYPE_HEADER:
                if not self.header_group:
                    self.header_size = 0
                    self.header_group = True
                if size < 0 or self.header_size + size > self.MAX_HEADER_BYTES:
                    raise VideoRecordingError("H.264 headers exceeded %d bytes" %
                                              self.MAX_HEADER_BYTES)
                self.header_view[self.header_size:self.header_size + size] = \
                    self.uctypes.bytearray_at(address, size)
                self.header_size += size
                continue
            self.header_group = False
            if kind not in (self.encoder.STREAM_TYPE_I, self.encoder.STREAM_TYPE_P):
                raise VideoRecordingError("Unexpected H.264 stream type %s" % kind)
            key = kind == self.encoder.STREAM_TYPE_I
            if key:
                self.idr_requested = False
            pts = self.stream.pts[index]
            if self.last_pts is not None and pts <= self.last_pts:
                raise VideoRecordingError("H.264 capture timestamps did not increase")
            self.last_pts = pts
            if self.need_idr and not key:
                self.dropped += 1
                continue
            if key and not self.header_size:
                raise VideoRecordingError("First H.264 I-frame has no SPS/PPS headers")
            header_size = self.header_size if key else 0
            if size <= 0 or size + header_size > VIDEO_RECORD_FRAME_BYTES:
                self.drop(oversized=True)
                continue
            slot = self.queue.reserve()
            if slot is None:
                self.drop()
                continue
            if header_size:
                slot.view[:header_size] = self.header_view[:header_size]
            slot.view[header_size:header_size + size] = \
                self.uctypes.bytearray_at(address, size)
            slot.size, slot.header_size = header_size + size, header_size
            slot.pts, slot.key = pts, key
            self.queue.publish()
            self.enqueued += 1
            self.need_idr = False

    def stop_encoder(self):
        actions = []
        if self.link is not None:
            actions.append(self.link.destroy)
            self.link = None
        if self.started:
            actions.append(self.encoder.Stop)
            self.started = False
        if self.created:
            actions.append(self.encoder.Destroy)
            self.created = False
        error = None
        for action in actions:
            try:
                action()
            except Exception as failure:
                if error is None:
                    error = failure
        if error is not None:
            raise VideoRecordingError("H.264 编码器清理失败: %s" % error)

    def check_writer(self):
        if self.writer is not None and self.writer.error is not None:
            raise VideoRecordingError(self.writer.error)

    def poll(self, check_timeout=True):
        self.check_writer()
        if self.writer is not None and self.writer.limit_reached:
            self.stop_encoder()
            if not self.limit_reported:
                print("[RECORD] H.264 达到目录上限，停止录像；采集和预览继续")
                self.limit_reported = True
            return
        if not self.started:
            return
        try:
            for _ in range(self.MAX_STREAMS_PER_POLL):
                result = self.encoder.GetStream(self.stream, timeout=0)
                now = time.ticks_ms()
                if self.last_stream_ms is None:
                    self.last_stream_ms = now
                if result != 0:
                    if check_timeout and time.ticks_diff(now, self.last_stream_ms) >= FRAME_TIMEOUT_MS:
                        raise VideoRecordingError("No H.264 stream for %d ms (GetStream returned %s)" %
                                                  (FRAME_TIMEOUT_MS, result))
                    break
                try:
                    self.copy_stream()
                finally:
                    self.encoder.ReleaseStream(self.stream)
                self.last_stream_ms = now
        except Exception as error:
            if isinstance(error, VideoRecordingError) or str(error) == "IDE interrupt":
                raise
            raise VideoRecordingError("H.264 录像: %s" % error)

    def check_output(self):
        self.check_writer()
        if self.enqueued == 0 and not (self.writer is not None and self.writer.limit_reached):
            raise VideoRecordingError("采集结束但没有录到任何 H.264 帧")

    def report(self):
        print("[RECORD] video_frames=%d queued=%d dropped=%d oversized=%d peak_pending=%d" %
              (self.frames, 0 if self.queue is None else self.queue.pending,
               self.dropped, self.oversized, 0 if self.queue is None else self.queue.peak))

    def close(self):
        error = None
        try:
            if self.started:
                self.poll(check_timeout=False)
        except Exception as failure:
            error = failure
        try:
            self.stop_encoder()
        except Exception as failure:
            if error is None:
                error = failure
        if self.writer is not None:
            self.writer.stop = True
            for _ in range((VIDEO_RECORD_STOP_TIMEOUT_MS + 9) // 10):
                if self.writer.done:
                    break
                time.sleep_ms(10)
            if not self.writer.done:
                error = error or VideoRecordingError(
                    "视频写入线程在 %d ms 内仍未结束；其缓冲归后台线程" %
                    VIDEO_RECORD_STOP_TIMEOUT_MS)
            elif self.writer.error is not None and error is None:
                error = VideoRecordingError(self.writer.error)
        self.summary = {"video_path": self.path,
                        "video_frames": self.frames,
                        "video_bytes": 0 if self.writer is None else self.writer.bytes,
                        "video_enqueued": self.enqueued,
                        "video_dropped": self.dropped,
                        "video_oversized": self.oversized,
                        "video_peak_pending": 0 if self.queue is None else self.queue.peak,
                        "video_limit_reached": bool(self.writer is not None
                                                    and self.writer.limit_reached)}
        if self.summary["video_path"] is not None:
            print("[RECORD] 视频写入结束: %s frames=%d bytes=%d dropped=%d peak_pending=%d" %
                  (self.summary["video_path"], self.summary["video_frames"],
                   self.summary["video_bytes"], self.summary["video_dropped"],
                   self.summary["video_peak_pending"]))
        if error is not None:
            raise error


def read_settings(sensor):
    exposure, raw_gain = sensor.exposure(), sensor.again()
    gain = raw_gain
    if hasattr(raw_gain, "gain"):
        try:
            gain = raw_gain.gain[0]
        except (IndexError, TypeError):
            gain = None
    if not positive_number(exposure) or not positive_number(gain):
        raise RuntimeError("曝光/增益回读无效: exposure()=%r, again()=%r" % (exposure, raw_gain))
    return {"exposure_us_readback": exposure, "analog_gain_readback": gain}


def configure_sensor(dart_board):
    """Same camera/ISP setup as sc132gs_test.py, without detection and recording."""
    from media.sensor import Sensor

    sensor = dart_board.camera_sensor(vga=USE_VGA_MODE)
    # The BIN database does not contain edits made to the scene JSON.
    sensor._database_parse_mode = Sensor.DATABASE_PARSE_XML_JSON
    sensor.reset()
    width, height = output_size()
    if USE_VGA_MODE:
        sensor.set_framesize(width=width, height=height, crop=True)
    else:
        sensor.set_framesize(width=width, height=height)
    sensor.set_pixformat(Sensor.RGB565)
    sensor.auto_exposure(False)
    # reset() restores these flags; run() submits them to the ISP. The
    # set_auto_whitebal()/set_auto_gain() wrappers are placeholders here.
    white_balance = 1 if AUTO_WHITE_BALANCE else 0
    try:
        bits = sensor._dev_attr.pipe_ctrl.bits
        bits.awb_enable = white_balance
        bits.wb_enable = white_balance
        bits.dnr3_enable = 0
        if bits.ae_enable != 0:
            raise RuntimeError("固件未能关闭自动曝光/增益")
    except AttributeError:
        raise RuntimeError("固件缺少 ISP AWB/WB/3DNR 控制位；请更新 Dart CanMV 固件")
    return sensor


def capture(sensor):
    os.exitpoint()
    frame = sensor.snapshot(timeout=FRAME_TIMEOUT_MS, auto_reboot=False)
    width, height = output_size()
    if frame is None or frame.width() != width or frame.height() != height:
        actual = "None" if frame is None else "%dx%d" % (frame.width(), frame.height())
        raise RuntimeError("期望 %dx%d 的 RGB565 帧，实际 %s" % (width, height, actual))
    return frame


def shutdown(sensor, preview, encoder, recorder, store, status, failure, readback):
    """Release everything in dependency order; the first error is kept.

    The camera stops first (it owns the VICAP channels), then the H.264
    recorder drains and closes its writer, then the run log records the summary.
    """
    def run(name, action):
        nonlocal failure
        if action is None:
            return
        try:
            action()
        except Exception as error:
            print("[FAIL] cleanup %s: %s" % (name, error))
            failure = failure or error

    run("sensor", sensor.stop if sensor is not None else None)
    run("video recording", recorder.close if recorder is not None else None)
    summary = None
    extras = dict(readback or {})
    if recorder is not None and recorder.summary:
        extras.update(recorder.summary)
    if store is not None:
        try:
            summary = store.close(status, failure, extras)
        except Exception as error:
            print("[FAIL] close store: %s" % error)
            failure = failure or error
    run("preview", preview.deinit if preview is not None else None)
    run("jpeg encoder", encoder.close if encoder is not None else None)
    run("IDE exit", lambda: os.exitpoint(os.EXITPOINT_ENABLE_SLEEP))
    run("release delay", lambda: time.sleep_ms(100))
    return summary, failure


def main():
    validate_config()
    sensor = preview = encoder = recorder = store = None
    status, failure = "failed", None
    width, height = output_size()
    try:
        import dart_board

        sensor = configure_sensor(dart_board)
        if PREVIEW_ENABLED:
            preview = Preview()
        if IMAGE_RECORD_ENABLED:
            encoder = FrameEncoder(IMAGE_QUALITY)
        if IMAGE_RECORD_ENABLED or VIDEO_RECORD_ENABLED:
            store = FrameStore(IMAGE_RECORD_DIR, 1000 // IMAGE_RECORD_FPS,
                               IMAGE_RECORD_MAX_BYTES, IMAGE_RECORD_MAX_FRAMES,
                               quality=IMAGE_QUALITY, image_size=(width, height),
                               sensor_mode="vga" if USE_VGA_MODE else "full",
                               image_enabled=IMAGE_RECORD_ENABLED)
        if VIDEO_RECORD_ENABLED:
            recorder = H264Recorder()
            recorder.prepare(sensor, store.run_dir + "/video.mp4")
        sensor.run()
        if sensor.again(ANALOG_GAIN) != 0:
            raise RuntimeError("设置模拟增益 %.6g 失败" % ANALOG_GAIN)
        if not sensor.exposure(EXPOSURE_US):
            raise RuntimeError("设置曝光 %d us 失败" % EXPOSURE_US)
        for _ in range(SETTLE_FRAMES):
            frame = capture(sensor)
            if preview is not None:
                preview.show(frame, "settling")
        if store is not None:
            store.begin()
        print("[RECORD] SC132GS %dx%d RGB565, exposure=%dus analog_gain=%.3f, WB=%s" %
              (width, height, EXPOSURE_US, ANALOG_GAIN, white_balance_mode()))
        if store is None:
            print("[RECORD] IMAGE_RECORD_ENABLED=False, VIDEO_RECORD_ENABLED=False: 只预览")
        else:
            print("[RECORD] 本轮目录 %s" % store.run_dir)
            if IMAGE_RECORD_ENABLED:
                print("[RECORD] JPEG %d fps（quality=%d，每槽 %d ms，上限 %d 字节）" %
                      (IMAGE_RECORD_FPS, IMAGE_QUALITY, store.interval_ms,
                       IMAGE_RECORD_MAX_BYTES))
            else:
                print("[RECORD] JPEG 存图关闭，只录 H.264")

        started = time.ticks_ms()
        last_stats = started
        received = 0
        limit_ms = TEST_SECONDS * 1000
        while limit_ms == 0 or time.ticks_diff(time.ticks_ms(), started) < limit_ms:
            if recorder is not None:
                recorder.poll()
            frame = capture(sensor)
            received += 1
            now = time.ticks_ms()
            if store is not None and store.due(now):
                jpeg, encode_ms = encoder.encode(frame)
                store.store(jpeg, encode_ms)
                jpeg = None
            if preview is not None:
                if store is not None:
                    text = "run %s jpeg=%d h264=%d received=%d" % (
                        store.run_name, store.stored,
                        recorder.frames if recorder is not None else 0, received)
                else:
                    text = "preview received=%d" % received
                preview.show(frame, text)
            if recorder is not None:
                recorder.poll()
            if time.ticks_diff(now, last_stats) >= STATS_INTERVAL_MS:
                last_stats = now
                elapsed = time.ticks_diff(now, started)
                parts = ["received=%d" % received, "elapsed=%.1fs" % (elapsed / 1000.0)]
                if store is not None:
                    if IMAGE_RECORD_ENABLED:
                        achieved = store.stored / max(elapsed / 1000.0, 0.001)
                        parts.append("jpeg=%d (%.2f fps)" % (store.stored, achieved))
                        parts.append("missed_slots=%d" % store.missed)
                        parts.append("jpeg_bytes=%d" % store.bytes)
                if recorder is not None:
                    parts.append("video_frames=%d" % recorder.frames)
                    parts.append("video_dropped=%d" % recorder.dropped)
                print("[RECORD] " + " ".join(parts))
        if recorder is not None:
            recorder.check_output()
        status = store.stop_reason if store is not None and store.stop_reason else "complete"
    except KeyboardInterrupt:
        status = "interrupted"
    except Exception as error:
        if str(error) == "IDE interrupt":
            status = "interrupted"
        else:
            failure = error
    finally:
        readback = None
        if sensor is not None and failure is None:
            try:
                readback = read_settings(sensor)
            except Exception as error:
                print("[FAIL] readback: %s" % error)
                failure = failure or error
        summary, failure = shutdown(sensor, preview, encoder, recorder, store,
                                    status, failure, readback)
    if failure is not None:
        print("[FAIL] frame dump: %s；已写入的帧和视频保留在盘上" % failure)
        raise failure
    if status == "interrupted":
        print("[STOP] 采集被中断；已写入的帧、视频和 frames.jsonl 保留")
    elif summary is not None:
        print("[PASS] %d 张 JPEG、%d 帧 H.264 写入 %s（%.3f fps）" %
              (summary["stored"], summary.get("video_frames", 0), store.run_dir,
               summary["achieved_fps"]))
    else:
        print("[PASS] 预览结束，未写图")


if __name__ == "__main__":
    main()
