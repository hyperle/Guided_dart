#!/usr/bin/env python3
"""Regression test for tools/h264_to_png.py using synthetic H.264 fixtures."""

from __future__ import annotations

import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
TOOL = REPO / "tools" / "h264_to_png.py"
WIDTH, HEIGHT = 64, 48


def ffmpeg(*args: str, check: bool = True) -> subprocess.CompletedProcess:
    return subprocess.run(
        ["ffmpeg", "-nostdin", "-v", "error", "-y", *args],
        text=True, capture_output=True, check=check,
    )


def make_still(path: Path, source: str, frames: int = 1) -> None:
    """写一个自包含 Annex-B H.264 文件（SPS + PPS + IDR），与板端存图同构。"""
    ffmpeg(
        "-f", "lavfi", "-i", f"{source}=size={WIDTH}x{HEIGHT}:rate=25",
        "-frames:v", str(frames), "-c:v", "libx264", "-g", "1", "-pix_fmt", "yuv420p",
        str(path),
    )


def raw_rgb(path: Path) -> bytes:
    """用 FFmpeg 把任何输入解成 RGB24 裸帧，供逐字节比对。"""
    result = subprocess.run(
        ["ffmpeg", "-nostdin", "-v", "error", "-i", str(path),
         "-vsync", "0", "-f", "rawvideo", "-pix_fmt", "rgb24", "-"],
        capture_output=True, check=True,
    )
    return result.stdout


def png_geometry(path: Path) -> tuple[int, int]:
    data = path.read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n", f"{path} is not a PNG"
    return struct.unpack(">II", data[16:24])


class H264ToPngTest(unittest.TestCase):
    def setUp(self) -> None:
        self._scratch = tempfile.TemporaryDirectory(prefix="dart-h264-clean-")
        self.root = Path(self._scratch.name)

    def tearDown(self) -> None:
        self._scratch.cleanup()

    def run_tool(self, *args: str) -> subprocess.CompletedProcess:
        return subprocess.run(
            [sys.executable, str(TOOL), *args],
            text=True, capture_output=True,
        )

    @unittest.skipUnless(shutil.which("ffmpeg"), "FFmpeg required")
    def test_directory_of_stills_matches_ffmpeg_decode(self) -> None:
        source = self.root / "round1"
        source.mkdir()
        make_still(source / "frame_000000.h264", "testsrc")
        make_still(source / "frame_000010.h264", "smptebars")
        output = self.root / "png"

        result = self.run_tool(str(source), "-o", str(output))
        self.assertEqual(result.returncode, 0, result.stderr)

        names = sorted(p.name for p in output.iterdir())
        self.assertEqual(names, ["frame_000000.png", "frame_000010.png"])
        for still in sorted(source.glob("*.h264")):
            png = output / f"{still.stem}.png"
            self.assertEqual(png_geometry(png), (WIDTH, HEIGHT))
            self.assertEqual(raw_rgb(png), raw_rgb(still), f"{png} pixels differ")
        # 临时目录必须清掉，输出目录里只留正式 PNG。
        self.assertEqual([p for p in output.iterdir() if p.is_dir()], [])

    @unittest.skipUnless(shutil.which("ffmpeg"), "FFmpeg required")
    def test_recursive_round_directories_are_mirrored(self) -> None:
        source = self.root / "records"
        (source / "sc132gs_0001").mkdir(parents=True)
        (source / "sc132gs_0002").mkdir()
        make_still(source / "sc132gs_0001" / "frame_000000.h264", "testsrc")
        make_still(source / "sc132gs_0002" / "frame_000000.h264", "smptebars")
        (source / "summary.json").write_text("{}")
        output = self.root / "png"

        result = self.run_tool(str(source), "-o", str(output))
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(
            sorted(p.relative_to(output).as_posix() for p in output.rglob("*.png")),
            ["sc132gs_0001/frame_000000.png", "sc132gs_0002/frame_000000.png"],
        )

    @unittest.skipUnless(shutil.which("ffmpeg"), "FFmpeg required")
    def test_existing_pngs_are_skipped_and_overwrite_rewrites(self) -> None:
        source = self.root / "still"
        source.mkdir()
        make_still(source / "frame_000000.h264", "testsrc")
        output = self.root / "png"
        first = self.run_tool(str(source / "frame_000000.h264"), "-o", str(output))
        self.assertEqual(first.returncode, 0, first.stderr)
        png = output / "frame_000000.png"
        stamp = png.stat().st_mtime_ns

        second = self.run_tool(str(source / "frame_000000.h264"), "-o", str(output))
        self.assertEqual(second.returncode, 0, second.stderr)
        self.assertIn("已存在跳过 1", second.stdout)
        self.assertEqual(png.stat().st_mtime_ns, stamp, "skipped PNG must not be rewritten")

        third = self.run_tool(
            str(source / "frame_000000.h264"), "-o", str(output), "--overwrite"
        )
        self.assertEqual(third.returncode, 0, third.stderr)
        self.assertIn("新写入 1", third.stdout)

    @unittest.skipUnless(shutil.which("ffmpeg"), "FFmpeg required")
    def test_multi_frame_container_yields_numbered_sequence(self) -> None:
        video = self.root / "video.mp4"
        ffmpeg(
            "-f", "lavfi", "-i", f"testsrc=size={WIDTH}x{HEIGHT}:rate=10:duration=1",
            "-c:v", "libx264", "-pix_fmt", "yuv420p", str(video),
        )
        output = self.root / "png"
        result = self.run_tool(str(video), "-o", str(output))
        self.assertEqual(result.returncode, 0, result.stderr)

        expected = len(raw_rgb(video)) // (WIDTH * HEIGHT * 3)
        names = sorted(p.name for p in output.iterdir())
        self.assertEqual(names, [f"video_{index:06d}.png" for index in range(expected)])
        # 帧顺序不能乱：第 0 帧和第 1 帧是不同的画面。
        self.assertNotEqual(raw_rgb(output / names[0]), raw_rgb(output / names[1]))

    @unittest.skipUnless(shutil.which("ffmpeg"), "FFmpeg required")
    def test_multi_frame_raw_stream_is_split(self) -> None:
        stream = self.root / "stream.h264"
        make_still(stream, "testsrc", frames=3)
        output = self.root / "png"
        result = self.run_tool(str(stream), "-o", str(output))
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(len(list(output.iterdir())), 3)

    @unittest.skipUnless(shutil.which("ffmpeg"), "FFmpeg required")
    def test_dry_run_writes_nothing(self) -> None:
        source = self.root / "round1"
        source.mkdir()
        make_still(source / "frame_000000.h264", "testsrc")
        output = self.root / "png"
        result = self.run_tool(str(source), "-o", str(output), "--dry-run")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("frame_000000.h264", result.stdout)
        self.assertFalse(output.exists())

    @unittest.skipUnless(shutil.which("ffmpeg"), "FFmpeg required")
    def test_corrupt_input_fails_without_writing_png(self) -> None:
        bad = self.root / "bad.h264"
        bad.write_bytes(b"not an h264 stream at all")
        output = self.root / "png"
        result = self.run_tool(str(bad), "-o", str(output))
        self.assertEqual(result.returncode, 1)
        self.assertIn("bad.h264", result.stderr)
        self.assertEqual(list(output.glob("*.png")), [])

    def test_missing_and_empty_inputs_are_usage_errors(self) -> None:
        missing = self.run_tool(str(self.root / "nope"))
        self.assertEqual(missing.returncode, 2)

        empty = self.root / "empty"
        empty.mkdir()
        (empty / "notes.txt").write_text("nothing here")
        self.assertEqual(self.run_tool(str(empty)).returncode, 2)


if __name__ == "__main__":
    unittest.main(verbosity=2)
