"""Pull SC132GS frame-dump runs from the board over USB/MTP into a host folder.

The Dart firmware exposes exactly one USB device class pair: a CDC serial port
(The CanMV IDE/REPL owns it) and MTP.  There is no RNDIS/ECM network interface,
no second serial port and no ADB in this build, so the board cannot push files
to the host over USB by itself.  This tool therefore pulls: the board keeps
writing its run directory (``/data/app/records/sc132gs_frames`` by default) and
the host copies every finished run over MTP with ``gio``, verifying each file's
size before it is accepted -- and, with ``--delete-after``, only then removing
the board copy so the SD card does not fill up.

Board path -> MTP URI mapping (``gio mount -l`` shows the device):

    /data/app/records/sc132gs_frames
        gphoto2://<device>/store_ffff0002/app/records/sc132gs_frames
    /sdcard/app/...      (the other store, store_ffff0001)

A run is copied once it is finished: either ``frames.jsonl`` contains a
``run_end`` event (sc132gs_frame_dump.py) or the writer left ``summary.json``
(sc132gs_test.py).  ``--include-active`` also copies files from a run that is
still recording, but only files whose size did not change for
``--stable-seconds``; a growing ``video.mp4`` is left alone.

The tool never writes to the board except for removing files it verified, and
never deletes a run directory unless it is empty.  It is restart-safe: a file
already present locally with the same size is not copied again.
"""

import argparse
import json
import os
import shutil
import subprocess
import sys
import time


# Run directories written by sc132gs_frame_dump.py (run_NNNN) and sc132gs_test.py
# (sc132gs_NNNN). The second one has no per-frame log, only summary.json.
RUN_PREFIXES = ("run_", "sc132gs_")
LOG_NAME = "frames.jsonl"
SUMMARY_NAME = "summary.json"
DEFAULT_BOARD_STORE_PATH = "app/records/sc132gs_frames"
DEFAULT_STORE = "store_ffff0002"
DEFAULT_DEST = os.path.join("records", "sc132gs_frames")
DEFAULT_DEVICE_NAME = "Kendryte_CanMV"


class PullError(RuntimeError):
    pass


class Source:
    """One concrete place to read the board directory from."""

    kind = "?"

    def listdir(self, relative):
        raise NotImplementedError

    def size(self, relative):
        raise NotImplementedError

    def read(self, relative):
        raise NotImplementedError

    def copy(self, relative, local_path):
        raise NotImplementedError

    def remove(self, relative):
        raise NotImplementedError

    def remove_dir(self, relative):
        raise NotImplementedError


def _join(relative):
    return "" if not relative else relative.strip("/")


class LocalSource(Source):
    """A mounted partition (SD card in a reader) or any local directory."""

    kind = "local"

    def __init__(self, root):
        self.root = root
        if not os.path.isdir(root):
            raise PullError("板端目录不存在或未挂载：%s" % root)

    def path(self, relative):
        relative = _join(relative)
        return os.path.join(self.root, relative) if relative else self.root

    def listdir(self, relative):
        directory = self.path(relative)
        try:
            names = sorted(os.listdir(directory))
        except OSError as error:
            raise PullError("无法列出 %s：%s" % (directory, error))
        entries = []
        for name in names:
            full = os.path.join(directory, name)
            kind = "dir" if os.path.isdir(full) else "file"
            entries.append((name, kind))
        return entries

    def size(self, relative):
        try:
            return os.stat(self.path(relative)).st_size
        except OSError as error:
            raise PullError("无法读取大小 %s：%s" % (self.path(relative), error))

    def read(self, relative):
        try:
            with open(self.path(relative), "rb") as stream:
                return stream.read()
        except OSError as error:
            raise PullError("无法读取 %s：%s" % (self.path(relative), error))

    def copy(self, relative, local_path):
        try:
            shutil.copyfile(self.path(relative), local_path)
        except OSError as error:
            raise PullError("无法复制 %s：%s" % (self.path(relative), error))

    def remove(self, relative):
        try:
            os.remove(self.path(relative))
        except OSError as error:
            raise PullError("无法删除 %s：%s" % (self.path(relative), error))

    def remove_dir(self, relative):
        try:
            os.rmdir(self.path(relative))
        except OSError:
            pass


class GioSource(Source):
    """MTP/gvfs source driven by the ``gio`` command line tool."""

    kind = "gio"

    def __init__(self, uri, gio="gio", timeout=600):
        self.uri = uri.rstrip("/")
        self.gio = gio
        self.timeout = timeout

    def uri_of(self, relative):
        relative = _join(relative)
        return self.uri + "/" + relative if relative else self.uri

    def _run(self, args, check=True):
        command = [self.gio] + args
        try:
            result = subprocess.run(command, capture_output=True, text=True,
                                    timeout=self.timeout)
        except FileNotFoundError:
            raise PullError("找不到 %s，请安装 gvfs/gio" % self.gio)
        except subprocess.TimeoutExpired:
            raise PullError("gio 超时：%s" % " ".join(command))
        if check and result.returncode != 0:
            raise PullError("gio 失败：%s\n%s" % (" ".join(command), result.stderr.strip()))
        return result

    @staticmethod
    def _attribute(line, name):
        key, separator, value = line.strip().partition(": ")
        return value.strip() if separator and key == name else None

    def listdir(self, relative):
        result = self._run(["list", "-a", "standard::type,standard::size",
                            self.uri_of(relative)])
        entries = []
        for block in result.stdout.split("uri: ")[1:]:
            lines = block.splitlines()
            uri = lines[0].strip()
            kind = "file"
            for line in lines[1:]:
                value = self._attribute(line, "standard::type")
                if value is not None:
                    kind = "dir" if value in ("2", "directory") else "file"
            entries.append((uri.rstrip("/").rsplit("/", 1)[-1], kind))
        entries.sort()
        return entries

    def size(self, relative):
        result = self._run(["info", self.uri_of(relative)])
        for line in result.stdout.splitlines():
            value = self._attribute(line, "standard::size")
            if value is not None:
                try:
                    return int(value)
                except ValueError:
                    break
        raise PullError("无法取得文件大小：%s" % self.uri_of(relative))

    def read(self, relative):
        return self._run(["cat", self.uri_of(relative)]).stdout.encode()

    def copy(self, relative, local_path):
        if os.path.exists(local_path):
            os.remove(local_path)
        self._run(["copy", self.uri_of(relative), local_path])

    def remove(self, relative):
        self._run(["remove", self.uri_of(relative)])

    def remove_dir(self, relative):
        self._run(["remove", self.uri_of(relative)], check=False)


def _gio_info_exists(gio, uri):
    try:
        result = subprocess.run([gio, "info", uri], capture_output=True, text=True,
                                timeout=30)
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return False
    return result.returncode == 0


def detect_mtp_source(gio="gio"):
    """Find the board's /data store from ``gio mount -l``."""
    try:
        result = subprocess.run([gio, "mount", "-l"], capture_output=True, text=True,
                                timeout=30)
    except FileNotFoundError:
        raise PullError("找不到 %s，请安装 gvfs 与 gphoto2" % gio)
    except subprocess.TimeoutExpired:
        raise PullError("%s mount -l 超时" % gio)
    candidates = []
    for line in result.stdout.splitlines():
        line = line.strip()
        if line.startswith("gphoto2://") or line.startswith("mtp://"):
            line = line.rstrip("/")
            if line.endswith("/" + DEFAULT_STORE):
                candidates.append(line)
            elif _gio_info_exists(gio, line + "/" + DEFAULT_STORE):
                candidates.append(line + "/" + DEFAULT_STORE)
    candidates = sorted(set(candidates))
    if len(candidates) == 1:
        return candidates[0]
    if not candidates:
        raise PullError("没找到 %s 存储；请接好 USB、用 `gio mount gphoto2://%s` 挂载，"
                        "或用 --board-root 指定" % (DEFAULT_STORE, DEFAULT_DEVICE_NAME))
    raise PullError("找到多个 %s 存储：%s；请用 --board-root 指定"
                    % (DEFAULT_STORE, ", ".join(candidates)))


def make_source(board_root, gio="gio"):
    """Accept an MTP URI, a gvfs local path or a plain mounted directory."""
    if not board_root:
        return GioSource(detect_mtp_source(gio).rstrip("/") + "/" + DEFAULT_BOARD_STORE_PATH, gio)
    if board_root.startswith("file://"):
        board_root = board_root[len("file://"):]
    if "/gvfs/" in board_root:
        # gvfs FUSE paths expose MTP stores as plain directories.
        return LocalSource(board_root)
    if board_root.split("://")[0] in ("gphoto2", "mtp", "afc", "smb"):
        return GioSource(board_root, gio)
    return LocalSource(board_root)


def run_names(source):
    return [name for name, kind in source.listdir("")
            if kind == "dir" and name.startswith(RUN_PREFIXES)]


def run_finished(source, run):
    """A run is finished once its writer closed the files and left a marker."""
    try:
        if source.size(run + "/" + SUMMARY_NAME) > 0:
            return True
    except (PullError, OSError):
        pass
    try:
        text = source.read(run + "/" + LOG_NAME).decode("utf-8", "replace")
    except (PullError, OSError):
        return False
    for line in text.splitlines():
        try:
            event = json.loads(line)
        except ValueError:
            continue
        if event.get("event") == "run_end":
            return True
    return False


def plan_run(source, run, dest_root, include_active, stable_seconds, dry_run):
    """Return (pending, verified, sizes) for one run directory."""
    entries = [(name, kind) for name, kind in source.listdir(run) if kind == "file"]
    sizes = {name: source.size(run + "/" + name) for name, _ in entries}
    if include_active and stable_seconds > 0:
        time.sleep(stable_seconds)
        for name in list(sizes):
            try:
                current = source.size(run + "/" + name)
            except PullError:
                sizes.pop(name)
                continue
            if current != sizes[name]:
                print("  [skip] %s/%s 仍在增长（%d -> %d 字节）" %
                      (run, name, sizes[name], current))
                sizes.pop(name)
    dest_run = os.path.join(dest_root, run)
    pending, verified = [], []
    for name in sorted(sizes):
        local = os.path.join(dest_run, name)
        if os.path.exists(local):
            if os.path.getsize(local) == sizes[name]:
                print("  [have] %s/%s (%d 字节)" % (run, name, sizes[name]))
                verified.append(name)
                continue
            print("  [redo] %s/%s 大小不同（本地 %d，板上 %d）" %
                  (run, name, os.path.getsize(local), sizes[name]))
        if dry_run:
            print("  [plan] %s/%s (%d 字节)" % (run, name, sizes[name]))
        pending.append(name)
    return pending, verified, sizes


def copy_run_file(source, run, name, sizes, dest_root):
    """Copy one run file through a ``.part`` file and verify its size."""
    local = os.path.join(dest_root, run, name)
    part = local + ".part"
    if os.path.exists(part):
        os.remove(part)
    source.copy(run + "/" + name, part)
    produced = os.path.getsize(part)
    if produced != sizes[name]:
        os.remove(part)
        raise PullError("%s/%s 校验失败：本地 %d 字节，板上 %d 字节" %
                        (run, name, produced, sizes[name]))
    os.replace(part, local)
    return produced


def pull_once(source, dest_root, include_active=False, stable_seconds=2,
              delete_after=False, dry_run=False):
    """Copy every finished (optionally active) run; return a summary dict."""
    if not dry_run:
        os.makedirs(dest_root, exist_ok=True)
    summary = {"runs": 0, "files": 0, "bytes": 0, "skipped_runs": [], "removed": 0}
    for run in run_names(source):
        finished = run_finished(source, run)
        if not finished and not include_active:
            summary["skipped_runs"].append(run)
            print("[run] %s 未完成（frames.jsonl 还没有 run_end），跳过" % run)
            continue
        print("[run] %s 拉取（%s）" % (run, "已结束" if finished else "录制中"))
        pending, verified, sizes = plan_run(source, run, dest_root, include_active,
                                            stable_seconds, dry_run)
        if dry_run:
            continue
        if pending:
            os.makedirs(os.path.join(dest_root, run), exist_ok=True)
            for name in pending:
                copied = copy_run_file(source, run, name, sizes, dest_root)
                summary["files"] += 1
                summary["bytes"] += copied
                print("  [copy] %s/%s (%d 字节)" % (run, name, copied))
            summary["runs"] += 1
        if delete_after and finished:
            for name in sorted(set(pending) | set(verified)):
                local = os.path.join(dest_root, run, name)
                if os.path.getsize(local) != sizes[name]:
                    raise PullError("拒绝删除未校验的文件 %s/%s" % (run, name))
                source.remove(run + "/" + name)
                summary["removed"] += 1
                print("  [del] %s/%s" % (run, name))
            if not source.listdir(run):
                source.remove_dir(run)
                print("  [del] %s 已清空并删除" % run)
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="用 USB/MTP 把 SC132GS 帧目录（JPEG + H.264）拉到主机")
    parser.add_argument("--board-root", default=os.environ.get("DART_RECORDS_ROOT"),
                        help="板端帧目录：MTP URI、gvfs 路径或已挂载的本地目录；"
                             "默认自动查找 store_ffff0002 下的 %s" % DEFAULT_BOARD_STORE_PATH)
    parser.add_argument("--dest", default=os.environ.get("DART_RECORDS_DEST", DEFAULT_DEST),
                        help="主机目标目录（默认 %(default)s）")
    parser.add_argument("--once", action="store_true", help="只拉取一轮后退出（默认行为）")
    parser.add_argument("--watch", action="store_true", help="持续拉取，直到 Ctrl-C")
    parser.add_argument("--interval", type=float, default=2.0, help="--watch 的轮询间隔秒数")
    parser.add_argument("--include-active", action="store_true",
                        help="也拉取还没结束的运行，但只拷贝大小已稳定的文件")
    parser.add_argument("--stable-seconds", type=float, default=2.0,
                        help="--include-active 判定文件稳定的等待秒数（默认 %(default)s）")
    parser.add_argument("--delete-after", action="store_true",
                        help="校验通过后删除板上的副本（只删已拷贝并核对过大小的文件）")
    parser.add_argument("--dry-run", action="store_true", help="只打印计划，不复制")
    parser.add_argument("--gio", default="gio", help="gio 可执行文件（默认 %(default)s）")
    args = parser.parse_args(argv)

    try:
        source = make_source(args.board_root, args.gio)
    except PullError as error:
        print("[pull] %s" % error, file=sys.stderr)
        return 1
    print("[pull] 板端：%s（%s）" % (getattr(source, "uri", None) or source.root,
                                  "MTP" if source.kind == "gio" else "本地目录"))
    print("[pull] 主机：%s" % os.path.abspath(args.dest))
    if args.watch:
        print("[pull] 持续拉取，间隔 %.1f s；Ctrl-C 结束" % args.interval)
    summary = None
    try:
        while True:
            summary = pull_once(source, args.dest, include_active=args.include_active,
                                stable_seconds=args.stable_seconds,
                                delete_after=args.delete_after, dry_run=args.dry_run)
            print("[pull] %d 个运行、%d 个文件、%d 字节%s%s" %
                  (summary["runs"], summary["files"], summary["bytes"],
                   "，删除板上 %d 个" % summary["removed"] if args.delete_after else "",
                   "（dry-run）" if args.dry_run else ""))
            if not args.watch:
                break
            time.sleep(max(0.1, args.interval))
    except KeyboardInterrupt:
        print("[pull] 已停止")
        return 130
    except PullError as error:
        print("[pull] 失败：%s" % error, file=sys.stderr)
        return 1
    if summary is not None and summary["skipped_runs"]:
        print("[pull] 跳过的未完成运行：%s" % ", ".join(summary["skipped_runs"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
