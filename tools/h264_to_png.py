#!/usr/bin/env python3
"""把录像里的 H.264 图像解码成 PNG。

板端录像有两种落盘形式，本脚本两种都吃：

1. 逐张图片目录（`sc132gs_test.py` 的 h264 存图 / `sc132gs_frame_dump.py`）：
   每帧一个自包含 Annex-B 文件（SPS + PPS + IDR），例如
   `records/round1/frame_000056.h264`。一个文件就是一张图。
2. 普通视频容器：`video.mp4`、`.mkv`、`.mov`，或可含多帧的裸 `.h264` 码流。
   每一帧各出一张 PNG（`video.mp4 -> video_000000.png`、`video_000001.png` …）。

解码交给 FFmpeg，Python 只负责枚举、命名、并发和结果统计；脚本不读像素。

输入输出目录、文件名后缀、并发数都在下面的「可维护配置」区，改那里即可，
命令行参数只是临时覆盖。相对路径按仓库根目录解析，所以在哪个目录下运行都指向
同一份录像。

用法：
    python3 tools/h264_to_png.py                       # 用文件顶部配置
    python3 tools/h264_to_png.py records/round2        # 换输入（输出仍取配置）
    python3 tools/h264_to_png.py records/round2 -o /tmp/png2
    python3 tools/h264_to_png.py records/round1/frame_000056.h264 -o /tmp/one
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

# ============================ 可维护配置 ============================
# 输入：录像目录，或单个 .h264 / .mp4 文件。
INPUT_PATH = Path("records/round1")

# 输出：PNG 落盘目录（不存在会自动创建）。目录输入时按相对路径镜像到此处。
OUTPUT_DIR = Path("records/round1_png")

# 目录输入时匹配哪些后缀（小写比较）。
INPUT_SUFFIXES = (".h264", ".264", ".h26x", ".mp4", ".mkv", ".mov")

# True：递归子目录（如 sc132gs_0001/、run_0002/）并在输出里保留同名层级。
# False：只扫第一层，所有 PNG 平铺在 OUTPUT_DIR 下。
RECURSIVE = True

# True：目标 PNG 已存在且非空就跳过，方便中断后重跑。False：一律重解重写。
SKIP_EXISTING = True

# 并发解码的文件数。FFmpeg 每个进程约占一个核，4～8 比较合适。
WORKERS = 4

# FFmpeg 可执行文件，PATH 里找不到时写绝对路径。
FFMPEG = "ffmpeg"

# 单个文件的解码超时（秒）。坏码流卡住时靠它收场。
FFMPEG_TIMEOUT_S = 120

# PNG 输出像素格式与压缩级别。rgb24 与常见的看图/取色流程一致；
# 压缩级别 0（快、大）～9（慢、小），3 兼顾速度与体积。
PNG_PIX_FMT = "rgb24"
PNG_COMPRESSION_LEVEL = 3
# ====================================================================

# 相对路径按仓库根目录解析，因此在任何目录下运行都指向同一份录像。
REPO_ROOT = Path(__file__).resolve().parents[1]
NUMBER_RE = re.compile(r"(\d+)")


def absolute(path: Path) -> Path:
    return path if path.is_absolute() else REPO_ROOT / path


def natural_key(relative: Path) -> list:
    """frame_2.h264 排在 frame_10.h264 前面；先按目录名分桶再按数字比较。"""
    key: list = []
    for part in relative.parts:
        for piece in NUMBER_RE.split(part):
            key.append((0, int(piece)) if piece.isdigit() else (1, piece))
    return key


def collect_sources(source: Path) -> tuple[list[tuple[Path, Path]], Path | None]:
    """返回 [(源文件, 相对根路径)] 和 输出用的根目录（单文件输入时为 None）。"""
    if source.is_file():
        return [(source, source.parent)], None
    if not source.is_dir():
        raise FileNotFoundError(f"输入不存在：{source}")

    files: list[Path] = []
    for path in source.rglob("*"):
        if not path.is_file() or path.suffix.lower() not in INPUT_SUFFIXES:
            continue
        if not RECURSIVE and path.parent != source:
            continue
        files.append(path)
    files.sort(key=lambda path: natural_key(path.relative_to(source)))
    return [(path, source) for path in files], source


def decode_to_pngs(src: Path, target_dir: Path, stem: str) -> tuple[int, int, str]:
    """用 FFmpeg 解一个源文件。

    返回 (PNG 数量, 其中新写入的数量, 错误信息)。先写进同目录的隐藏临时目录，
    再逐个 rename 成正式名字，中途失败不会留下半张 PNG 占坑。
    """
    target_dir.mkdir(parents=True, exist_ok=True)
    tmp_dir = Path(tempfile.mkdtemp(prefix=".h264_to_png_", dir=target_dir))
    try:
        pattern = tmp_dir / "f_%06d.png"
        command = [
            FFMPEG,
            "-nostdin",
            "-hide_banner",
            "-loglevel", "error",
            "-y",
            "-i", str(src),
            "-vsync", "0",                     # 有帧就出，不按容器帧率复制或丢帧
            "-f", "image2",
            "-pix_fmt", PNG_PIX_FMT,
            "-compression_level", str(PNG_COMPRESSION_LEVEL),
            "-start_number", "0",
            str(pattern),
        ]
        try:
            result = subprocess.run(
                command,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                timeout=FFMPEG_TIMEOUT_S,
            )
        except subprocess.TimeoutExpired:
            return 0, 0, f"FFmpeg 解码超时（>{FFMPEG_TIMEOUT_S}s）"
        except FileNotFoundError:
            return 0, 0, f"找不到 FFmpeg：{FFMPEG}（改脚本顶部 FFMPEG 配置）"

        produced = sorted(tmp_dir.glob("f_*.png"))
        if result.returncode != 0 or not produced:
            lines = result.stderr.decode("utf-8", "replace").strip().splitlines()
            tail = lines[-1] if lines else f"FFmpeg 退出码 {result.returncode}"
            return 0, 0, f"无可用帧：{tail}"

        multi = len(produced) > 1
        fresh = 0
        for index, tmp_png in enumerate(produced):
            name = f"{stem}_{index:06d}.png" if multi else f"{stem}.png"
            final = target_dir / name
            if SKIP_EXISTING and final.is_file() and final.stat().st_size > 0:
                continue
            os.replace(tmp_png, final)
            fresh += 1
        return len(produced), fresh, ""
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)


def plan_target(output: Path, relative_to: Path | None, src: Path) -> tuple[Path, str]:
    """决定一个源文件写到哪个目录、用什么名字。

    递归时镜像源目录层级，输出路径与源文件一一对应、不会互相覆盖；
    平铺时只扫第一层，同名文件同样不会出现。
    """
    if relative_to is None:
        return output, src.stem
    target_dir = output / src.parent.relative_to(relative_to) if RECURSIVE else output
    return target_dir, src.stem


def main() -> int:
    parser = argparse.ArgumentParser(
        description="把录像的 H.264 图像解码成 PNG（默认读脚本顶部的输入输出配置）",
    )
    parser.add_argument(
        "input", nargs="?", type=Path, default=None,
        help=f"输入目录或文件（默认取脚本顶部 INPUT_PATH={INPUT_PATH.as_posix()}）",
    )
    parser.add_argument(
        "-o", "--output", type=Path, default=None,
        help=f"输出目录（默认取脚本顶部 OUTPUT_DIR={OUTPUT_DIR.as_posix()}）",
    )
    parser.add_argument(
        "--overwrite", action="store_true",
        help="目标 PNG 已存在也重新解码（覆盖 SKIP_EXISTING）",
    )
    parser.add_argument(
        "--workers", type=int, default=None,
        help=f"并发解码数（默认取脚本顶部 WORKERS={WORKERS}）",
    )
    parser.add_argument(
        "--dry-run", action="store_true",
        help="只列出将要解码的文件，不调用 FFmpeg",
    )
    args = parser.parse_args()

    global SKIP_EXISTING
    if args.overwrite:
        SKIP_EXISTING = False

    source: Path = absolute(args.input if args.input is not None else INPUT_PATH)
    output: Path = absolute(args.output if args.output is not None else OUTPUT_DIR)
    workers: int = args.workers if args.workers is not None else WORKERS

    if workers < 1:
        print(f"非法 --workers：{workers}", file=sys.stderr)
        return 2
    if shutil.which(FFMPEG) is None:
        print(f"找不到 FFmpeg：{FFMPEG}", file=sys.stderr)
        return 2

    try:
        sources, relative_to = collect_sources(source)
    except FileNotFoundError as error:
        print(error, file=sys.stderr)
        return 2
    if not sources:
        print(f"{source} 下没有 {' '.join(INPUT_SUFFIXES)} 文件", file=sys.stderr)
        return 2

    print(f"输入 {source} -> 输出 {output}：{len(sources)} 个文件，{workers} 路并发")
    if args.dry_run:
        for src, root in sources:
            print(f"  {src.relative_to(root) if source.is_dir() else src.name}")
        return 0

    output.mkdir(parents=True, exist_ok=True)
    jobs = []
    for src, root in sources:
        target_dir, stem = plan_target(output, relative_to, src)
        jobs.append((src, target_dir, stem))

    totals = {"files": 0, "pngs": 0, "fresh": 0, "failed": 0}
    failures: list[tuple[Path, str]] = []

    def work(job: tuple[Path, Path, str]) -> tuple[Path, int, int, str]:
        src, target_dir, stem = job
        pngs, fresh, error = decode_to_pngs(src, target_dir, stem)
        return src, pngs, fresh, error

    with ThreadPoolExecutor(max_workers=workers) as pool:
        for src, pngs, fresh, error in pool.map(work, jobs):
            totals["files"] += 1
            if error:
                totals["failed"] += 1
                failures.append((src, error))
                print(f"[FAIL] {src}: {error}", file=sys.stderr)
                continue
            totals["pngs"] += pngs
            totals["fresh"] += fresh
            print(f"[{'ok' if fresh else 'skip'}] {src} -> {pngs} 张 PNG")

    print(
        f"完成：文件 {totals['files']}，PNG {totals['pngs']}"
        f"（新写入 {totals['fresh']}，已存在跳过 {totals['pngs'] - totals['fresh']}）"
        f"，失败 {totals['failed']}，输出 {output}"
    )
    if failures:
        print("失败文件：", file=sys.stderr)
        for src, error in failures:
            print(f"  {src}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
