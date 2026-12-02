/*
 * launcher —— K230 RT-Smart 开机跳板（v3：单 payload、零参数、零重启）
 *
 * 职责：读一行绝对路径 → fork/exec（不传任何参数）→ 捕获子进程 console →
 * 等它退出 → 记录退出状态 → 自己退出。它不认识相机、识别、录像，也不包含
 * 任何 K230 SDK 头文件。
 *
 * 【本版相对 v2 的唯一变化：清单不再能覆盖应用】
 * v2 的清单是“绝对路径 [参数...] [&]”，参数被原样转发给应用，于是清单成了
 * 应用的第二套命令行：--vision/--pwm/--servo-initial/--seconds 等都能从卡上覆盖
 * 编译期写定的值。现在应用侧的组件集合、接线和参数全部在编译期确定
 * （见 src/app/main.cpp 与各 Config 类型），清单一旦能写参数，编译期的值
 * 就不再是真值。所以本版把清单收窄为“只回答跑哪个 ELF”：
 *
 *   1) 语法：整个文件只允许一个有效行，且该行只有一个绝对路径 token。
 *      第二个 token、行尾 &/&!、相对路径、第二条有效行、行内空白 —— 全部报错退出。
 *   2) 传递：execv 只传 {path, NULL}，应用永远收不到 argv。
 *   3) 能力：没有后台项、没有 &! 自动重启、没有“完成即重启”。launcher 唯一
 *      的模式是起一个子进程并等它退出。重启等于带着未知状态再飞一次。
 *
 * 保留的能力（都是应用自己做不到的进程外观察/控制）：
 *   - 单实例锁 logs/launcher.pid：双 launcher 会拉起两份独占 VICAP 的进程。
 *     （注意：它只防 launcher 重复，防不住手跑 dart_app。）
 *   - 子进程 console 落到 <name>.console.log（每项一份，v1 全部混在一个文件里）。
 *   - 子进程 pid 写 <name>.pid，退出时删除。
 *   - 退出状态：waitpid 为主，kill(pid,0) 兜底，ECHILD/异常时如实记“状态未知”。
 *   - 清单 <list>.next 原子替换（FAT 覆盖已存在文件不可靠，见下）。
 *   - -t/--dry-run 上电前校验清单与路径。
 *
 * 与应用的契约（只有两条）：
 *   - 环境变量 DART_EXIT_MARKER=<log_dir>/<name>.done：应用正常收尾时写自己的 pid。
 *     这是 RT-Smart waitpid 不可靠（可能对仍在运行的子进程返回 0）时的兜底证据。
 *   - /sdcard/app/control/write.pause：存在即暂停写盘，launcher 与应用的日志都遵守。
 *
 * 自启链路（与 v1/v2 相同，靠固件把**一个用户程序**注册为开机命令）：
 *   make menuconfig -> RT-Smart Configuration ->
 *       "Rtsmart auto execute command string" = /sdcard/app/launcher
 *   之后 launcher 读清单 /sdcard/app/startup_final.list（可用 argv 覆盖）。
 *
 * 【不要】把自启命令写成 @preload / fastboot：快起跑的是烧在镜像固定位置的
 * rtapp 备份，根本不读文件系统，表现为“删了 /sdcard 下的 ELF 开机照跑、替换
 * 也不生效”。secure boot 下强制要求命令以 @preload 开头，此时本方案不可用。
 *
 * 清单语法（每行一条，严格）：
 *     /绝对路径                  <- 唯一有效形式
 *     # 注释 或 空行             <- 忽略
 *     其它任何形式               <- 解析失败，launcher 报错退出（不静默忽略）
 *   单行 <= 511 字符。
 *
 * 用法：
 *   launcher                       # 读默认清单 /sdcard/app/startup_final.list
 *   launcher /tmp/my.list          # 调试用自定义清单
 *   launcher -t                    # 只校验清单与路径，不启动任何进程
 *
 * 构建：bash .script/build-rtos launcher   ->  build-cross/launcher/launcher
 */
#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "system/write_pause.h"

#define DEFAULT_LIST    "/sdcard/app/startup_final.list"
#define DEFAULT_LOG_DIR "/data/app/logs"

#define MAX_LINE 512 /* 单行最大长度（绝对路径） */
#define MAX_PATH 512 /* 拼接出来的日志/pid 路径上限 */
#define MAX_CHILDREN 1 /* launcher 只起一个子进程（相机 VICAP 独占） */

struct options {
    const char* list_path;
    const char* log_dir;
    int dry_run;
    int force;
    int fg_timeout_s; /* 0 = 一直等子进程退出 */
    int poll_ms;      /* 等待/监督轮询间隔 */
    int heartbeat_s;  /* 存活心跳日志间隔，0 = 关闭 */
};

static struct options g_opt = {DEFAULT_LIST, DEFAULT_LOG_DIR, 0, 0, 0, 1000, 60};
static char g_log_path[MAX_PATH] = DEFAULT_LOG_DIR "/launcher.log";
static char g_pid_path[MAX_PATH] = DEFAULT_LOG_DIR "/launcher.pid";

struct console_item {
    int used;
    int fd;
    char path[MAX_PATH];
};
static struct console_item g_console[MAX_CHILDREN];
static void ensure_dir(const char* dir);

/* Children retain a pipe, never a log file. Keep consuming while paused so
 * console traffic cannot fill a pipe and stall application work. */
static int pump_consoles(void) {
    int active = 0;
    int paused = dart_writes_paused(dart_write_pause_path());
    for (unsigned i = 0; i < sizeof(g_console) / sizeof(g_console[0]); ++i) {
        struct console_item* item = &g_console[i];
        if (!item->used)
            continue;
        for (int budget = 0; budget < 64; ++budget) {
            char data[4096];
            ssize_t count = read(item->fd, data, sizeof(data));
            if (count > 0) {
                if (!paused) {
                    int fd = open(item->path, O_WRONLY | O_CREAT | O_APPEND, 0666);
                    if (fd < 0 && errno == ENOENT) {
                        ensure_dir(g_opt.log_dir);
                        fd = open(item->path, O_WRONLY | O_CREAT | O_APPEND, 0666);
                    }
                    if (fd >= 0) {
                        ssize_t offset = 0;
                        while (offset < count) {
                            ssize_t written = write(fd, data + offset, (size_t)(count - offset));
                            if (written < 0 && errno == EINTR)
                                continue;
                            if (written <= 0)
                                break;
                            offset += written;
                        }
                        close(fd);
                    }
                }
                continue;
            }
            if (count == 0 || (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
                close(item->fd);
                item->used = 0;
            }
            break;
        }
        active += item->used;
    }
    return active;
}

/* ------------------------------------------------------------------------- */
/* 日志：每行 打开->写->关闭。进程不长期持有日志 fd，板端 MTP/文件管理器
 * 才能随时读到；RT-Smart 上 printf 走控制台而不是文件。 */
/* ------------------------------------------------------------------------- */
static unsigned long long mono_ms(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        return 0;
    return (unsigned long long)ts.tv_sec * 1000ULL + (unsigned long long)(ts.tv_nsec / 1000000L);
}

static void sleep_ms(int ms) {
    struct timespec ts;
    while (ms > 0) {
        int step = ms > 20 ? 20 : ms;
        (void)pump_consoles();
        ts.tv_sec = 0;
        ts.tv_nsec = (long)step * 1000000L;
        while (nanosleep(&ts, &ts) != 0 && errno == EINTR) {}
        ms -= step;
    }
}

/* 开机那一刻文件系统可能还没就绪：/sdcard 与 /data 都在 init 阶段挂载，
 * 而自启命令由同一阶段的 msh_exec 执行，两者没有先后保证。这里对清单和
 * payload 做有限次重试，并在失败时把原因同时打到控制台，避免"开机什么都没发生"。 */
static int wait_readable(const char* path, int timeout_ms) {
    for (int waited = 0;; waited += 100) {
        if (access(path, R_OK) == 0)
            return 0;
        if (waited >= timeout_ms)
            return -1;
        sleep_ms(100);
    }
}

static void console_note(const char* fmt, ...) {
    char body[MAX_LINE];
    va_list ap;
    int n;

    va_start(ap, fmt);
    n = vsnprintf(body, sizeof(body), fmt, ap);
    va_end(ap);
    if (n <= 0)
        return;
    (void)!write(STDERR_FILENO, "[launcher] ", 11);
    (void)!write(STDERR_FILENO, body, strlen(body));
}

static void llog(const char* fmt, ...) {
    char body[MAX_LINE];
    char line[MAX_LINE + 64];
    va_list ap;
    int n;
    int fd;
    int total;

    va_start(ap, fmt);
    n = vsnprintf(body, sizeof(body), fmt, ap);
    va_end(ap);
    if (n < 0)
        return;

    total = snprintf(line, sizeof(line), "ts_ms=%llu %s", mono_ms(), body);
    if (total < 0)
        return;
    if ((size_t)total >= sizeof(line))
        total = (int)sizeof(line) - 1;

    /* write.pause 只用来停"落盘"，不该把开机过程变成黑盒：暂停时退到控制台。 */
    if (dart_writes_paused(dart_write_pause_path())) {
        (void)!write(STDERR_FILENO, line, (size_t)total);
        return;
    }
    fd = open(g_log_path, O_WRONLY | O_CREAT | O_APPEND, 0666);
    if (fd < 0 && errno == ENOENT) {
        ensure_dir(g_opt.log_dir);
        fd = open(g_log_path, O_WRONLY | O_CREAT | O_APPEND, 0666);
    }
    if (fd < 0) {
        /* 日志目录不可用（例如 /sdcard 未挂载）时退到 stderr，不影响启动流程。 */
        (void)!write(STDERR_FILENO, line, (size_t)total);
        return;
    }
    (void)!write(fd, line, (size_t)total);
    close(fd);
}

/* ------------------------------------------------------------------------- */
/* 路径与进程工具 */
/* ------------------------------------------------------------------------- */
static const char* path_base(const char* path) {
    const char* slash = strrchr(path, '/');
    if (slash == NULL)
        return path;
    return (slash[1] != '\0') ? slash + 1 : path;
}

/* 拼接 <dir>/<base><suffix>；成功返回 0，太长返回 -1。 */
static int item_path(char* out, size_t cap, const char* dir, const char* base, const char* suffix) {
    int n = snprintf(out, cap, "%s/%s%s", dir, base, suffix);
    if (n < 0 || (size_t)n >= cap) {
        if (cap > 0)
            out[cap - 1] = '\0';
        return -1;
    }
    return 0;
}

static int pid_alive(pid_t pid) {
    if (pid <= 0)
        return 0;
    if (kill(pid, 0) == 0)
        return 1;
    return errno != ESRCH; /* EPERM 等仍视为存活 */
}

static void pidfile_write(const char* path, pid_t pid) {
    char buf[32];
    int n = snprintf(buf, sizeof(buf), "%d\n", (int)pid);
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (fd < 0)
        return;
    (void)!write(fd, buf, (size_t)n);
    close(fd);
}

static pid_t pidfile_read(const char* path) {
    char buf[32];
    int fd = open(path, O_RDONLY);
    ssize_t n;
    if (fd < 0)
        return 0;
    n = read(fd, buf, sizeof(buf) - 1);
    close(fd);
    if (n <= 0)
        return 0;
    buf[n] = '\0';
    return (pid_t)strtol(buf, NULL, 10);
}

/* 等待子进程：返回 0=已退出（*status_out 有效）、1=超时仍存活、2=已消失但取不到状态 */
static int wait_foreground(pid_t pid, const char* exit_marker, int* status_out) {
    unsigned long long start = mono_ms();
    unsigned long long last_hb = start;

    for (;;) {
        int status = 0;
        if (pidfile_read(exit_marker) == pid) {
            llog("level=INFO module=launcher op=child pid=%d result=done_marker\n", (int)pid);
            return 2;
        }
        pid_t r = waitpid(pid, &status, WNOHANG);

        if (r == pid) {
            *status_out = status;
            return 0;
        }
        if (r < 0 && errno != EINTR && errno != ECHILD) {
            /* waitpid 行为异常不是致命错误：继续用 kill 探测。 */
            llog(
                "level=WARN module=launcher op=waitpid pid=%d err=%s\n", (int)pid, strerror(errno));
        }

        /* 不把 waitpid 当唯一判据：ECHILD 或持续返回 0 时用 kill(pid,0) 判定。 */
        if (!pid_alive(pid)) {
            llog(
                "level=WARN module=launcher op=child pid=%d result=gone "
                "status=unknown note=waitpid_unavailable\n",
                (int)pid);
            return 2;
        }

        if (g_opt.fg_timeout_s > 0 && (long)((mono_ms() - start) / 1000ULL) >= g_opt.fg_timeout_s) {
            llog(
                "level=WARN module=launcher op=child pid=%d result=timeout "
                "timeout_s=%d note=still_running action=detach\n",
                (int)pid, g_opt.fg_timeout_s);
            return 1;
        }
        if (g_opt.heartbeat_s > 0 && (long)((mono_ms() - last_hb) / 1000ULL) >= g_opt.heartbeat_s) {
            last_hb = mono_ms();
            llog(
                "level=INFO module=launcher op=child pid=%d result=running "
                "elapsed_ms=%llu\n",
                (int)pid, mono_ms() - start);
        }
        sleep_ms(g_opt.poll_ms);
    }
}

static void log_exit_status(const char* name, pid_t pid, int status) {
    if (WIFEXITED(status)) {
        llog(
            "level=INFO module=launcher op=child app=%s pid=%d result=exited "
            "code=%d\n",
            name, (int)pid, WEXITSTATUS(status));
    } else if (WIFSIGNALED(status)) {
        llog(
            "level=WARN module=launcher op=child app=%s pid=%d result=signaled "
            "signal=%d\n",
            name, (int)pid, WTERMSIG(status));
    } else {
        llog(
            "level=INFO module=launcher op=child app=%s pid=%d result=finished\n", name, (int)pid);
    }
}

/* ------------------------------------------------------------------------- */
/* 清单校验：整个文件只允许一个有效行，该行只有一个绝对路径 token。 */
/* ------------------------------------------------------------------------- */
/* 校验单行；通过返回 0 并把路径写入 out。 */
static int parse_item(const char* text, char* out, size_t cap, int lineno) {
    size_t length = strlen(text);

    while (length > 0 && (text[length - 1] == ' ' || text[length - 1] == '\t'))
        length--;
    if (length >= cap) {
        llog("level=ERROR module=launcher op=parse line=%d code=line_too_long\n", lineno);
        return -1;
    }
    for (size_t i = 0; i < length; ++i) {
        /* 不做引号/转义：路径一旦含空白或行尾 &，都是被收窄掉的旧语法。 */
        if (text[i] == ' ' || text[i] == '\t') {
            llog(
                "level=ERROR module=launcher op=parse line=%d code=extra_token "
                "detail=list_only_takes_a_path\n",
                lineno);
            return -1;
        }
    }
    if (length == 0 || text[0] != '/') {
        llog(
            "level=ERROR module=launcher op=parse line=%d code=not_absolute\n", lineno);
        return -1;
    }
    memcpy(out, text, length);
    out[length] = '\0';
    return 0;
}

/* ------------------------------------------------------------------------- */
/* 启动唯一的 payload：fork + execv（不传参数），父进程负责 console 与退出状态。 */
/* ------------------------------------------------------------------------- */
static int launch_one(const char* path, int lineno) {
    const char* name = path_base(path);
    char exit_marker[MAX_PATH];
    char pathbuf[MAX_PATH];
    struct stat st;
    pid_t pid;
    int console_pipe[2] = {-1, -1};
    int console_index = -1;

    /* 1) 文件存在性预检：在父进程报错比子进程 exec 失败更清晰 */
    if (wait_readable(path, 15000) != 0 || stat(path, &st) != 0) {
        llog(
            "level=ERROR module=launcher op=precheck line=%d code=stat_failed "
            "err=%s path=%s\n",
            lineno, strerror(errno), path);
        console_note("payload 15s 内不可读: %s\n", path);
        return -1;
    }

    /* gphoto2/MTP 上传不保留可执行位；上板后顺手修正。 */
    if (chmod(path, 0755) != 0) {
        llog(
            "level=WARN module=launcher op=precheck line=%d code=chmod_failed "
            "err=%s path=%s\n",
            lineno, strerror(errno), path);
    }

    if (g_opt.dry_run) {
        llog("level=INFO module=launcher op=dry_run line=%d path=%s\n", lineno, path);
        printf("%s\n", path);
        return 0;
    }

    if (item_path(exit_marker, sizeof(exit_marker), g_opt.log_dir, name, ".done") != 0) {
        llog("level=ERROR module=launcher op=precheck line=%d code=path_too_long\n", lineno);
        return -1;
    }
    if (unlink(exit_marker) != 0 && errno != ENOENT) {
        llog(
            "level=ERROR module=launcher op=precheck line=%d code=marker_unlink "
            "err=%s path=%s\n",
            lineno, strerror(errno), exit_marker);
        return -1;
    }

    (void)pump_consoles();
    for (unsigned i = 0; i < sizeof(g_console) / sizeof(g_console[0]); ++i) {
        if (!g_console[i].used) {
            console_index = (int)i;
            break;
        }
    }
    if (console_index >= 0 && pipe(console_pipe) == 0) {
        if (fcntl(console_pipe[0], F_SETFL, O_NONBLOCK) != 0
            || fcntl(console_pipe[0], F_SETFD, FD_CLOEXEC) != 0) {
            close(console_pipe[0]);
            close(console_pipe[1]);
            console_pipe[0] = console_pipe[1] = -1;
        }
    }

    /* 2) fork + execv：RT-Smart 中每个 ELF 就是独立进程（lwp） */
    pid = fork();
    if (pid < 0) {
        if (console_pipe[0] >= 0) {
            close(console_pipe[0]);
            close(console_pipe[1]);
        }
        llog(
            "level=ERROR module=launcher op=fork line=%d code=fork_failed err=%s "
            "path=%s\n",
            lineno, strerror(errno), path);
        return -1;
    }
    if (pid == 0) {
        if (setenv("DART_EXIT_MARKER", exit_marker, 1) != 0)
            _exit(127);
        for (unsigned i = 0; i < sizeof(g_console) / sizeof(g_console[0]); ++i) {
            if (g_console[i].used)
                close(g_console[i].fd);
        }
        if (console_pipe[0] >= 0)
            close(console_pipe[0]);
        int output = console_pipe[1] >= 0 ? console_pipe[1] : open("/dev/null", O_WRONLY);
        if (output >= 0) {
            (void)dup2(output, STDOUT_FILENO);
            (void)dup2(output, STDERR_FILENO);
            if (output > STDERR_FILENO)
                close(output);
        }
        /* 只传路径：应用侧参数一律来自编译期，不接受任何 argv。 */
        char* const child_argv[] = {(char*)path, NULL};
        execv(path, child_argv); /* 成功后不返回 */
        llog(
            "level=ERROR module=launcher op=exec line=%d code=exec_failed err=%s "
            "path=%s\n",
            lineno, strerror(errno), path);
        _exit(127);
    }

    /* 3) 父进程：登记 console 管道与子进程 pid，等待退出。 */
    if (console_pipe[1] >= 0) {
        close(console_pipe[1]);
        struct console_item* item = &g_console[console_index];
        if (item_path(item->path, sizeof(item->path), g_opt.log_dir, name, ".console.log") == 0) {
            item->fd = console_pipe[0];
            item->used = 1;
        } else {
            close(console_pipe[0]);
        }
    } else if (console_pipe[0] >= 0) {
        close(console_pipe[0]);
    }

    int have_pidfile = item_path(pathbuf, sizeof(pathbuf), g_opt.log_dir, name, ".pid") == 0;
    if (have_pidfile)
        pidfile_write(pathbuf, pid);
    llog("level=INFO module=launcher op=start line=%d app=%s pid=%d\n", lineno, name, (int)pid);

    int status = 0;
    int result = wait_foreground(pid, exit_marker, &status);
    if (result == 0)
        log_exit_status(name, pid, status);
    /* pid 文件只在监督期内有意义：超时脱离后 launcher 不再回收这个子进程，
     * 留着会让板端误以为它仍处于被监督状态。 */
    if (have_pidfile)
        unlink(pathbuf);
    return 0;
}

static void usage(const char* argv0) {
    printf("用法: %s [选项] [清单路径]\n", argv0);
    printf("  清单默认 %s\n\n", DEFAULT_LIST);
    printf("  清单只允许一行绝对路径，不接受参数、& 或第二条有效行。\n\n");
    printf("  -t, --dry-run         只校验清单与路径，不启动任何进程\n");
    printf("  -L, --log-dir DIR     日志与 pid 目录（默认 %s）\n", DEFAULT_LOG_DIR);
    printf("      --fg-timeout SEC  子进程最长等待秒数，0 = 一直等（默认 0）\n");
    printf("      --poll-ms MS      等待/监督轮询间隔（默认 1000）\n");
    printf("      --heartbeat SEC   存活心跳日志间隔，0 = 关闭（默认 60）\n");
    printf("      --force           忽略单实例锁，强制启动\n");
    printf("  -h, --help            显示本帮助\n");
}

static int parse_int(const char* text, int* out) {
    char* end = NULL;
    long value;
    errno = 0;
    value = strtol(text, &end, 10);
    if (errno != 0 || end == text || *end != '\0' || value < 0 || value > 1000000L)
        return -1;
    *out = (int)value;
    return 0;
}

/* 日志目录不存在则创建；父目录缺失时补建一层（例如首次上板 /sdcard/app
 * 还不存在）。失败只影响日志落地，不阻断启动流程。 */
static void ensure_dir(const char* dir) {
    char parent[MAX_PATH];
    const char* slash;

    if (dir == NULL || dir[0] == '\0')
        return;
    if (mkdir(dir, 0777) == 0 || errno == EEXIST)
        return;
    if (errno != ENOENT)
        return;
    slash = strrchr(dir, '/');
    if (slash == NULL || slash == dir)
        return;
    if ((size_t)(slash - dir) >= sizeof(parent))
        return;
    memcpy(parent, dir, (size_t)(slash - dir));
    parent[slash - dir] = '\0';
    (void)mkdir(parent, 0777);
    (void)mkdir(dir, 0777);
}

int main(int argc, char* argv[]) {
    FILE* fp;
    char* list_data;
    char next_path[MAX_PATH];
    long list_size;
    int lineno = 0;
    int i;
    int list_given = 0;
    int msh_bg = 0; /* 固件自启命令带了 msh 的后台标记 & */
    pid_t lock_pid;
    char item[MAX_LINE] = "";
    int item_lineno = 0;
    int items = 0;

    setvbuf(stdout, NULL, _IONBF, 0);
    setvbuf(stderr, NULL, _IONBF, 0);

    for (i = 1; i < argc; i++) {
        const char* a = argv[i];
        int handled = 0;
        int* target = NULL;

        if (strcmp(a, "-h") == 0 || strcmp(a, "--help") == 0) {
            usage(argv[0]);
            return 0;
        } else if (strcmp(a, "-t") == 0 || strcmp(a, "--dry-run") == 0) {
            g_opt.dry_run = 1;
            handled = 1;
        } else if (strcmp(a, "--force") == 0) {
            g_opt.force = 1;
            handled = 1;
        } else if (strcmp(a, "-L") == 0 || strcmp(a, "--log-dir") == 0) {
            if (++i >= argc) {
                fprintf(stderr, "%s: --log-dir 缺少参数\n", argv[0]);
                return 2;
            }
            g_opt.log_dir = argv[i];
            handled = 1;
        } else if (strcmp(a, "--fg-timeout") == 0) {
            target = &g_opt.fg_timeout_s;
        } else if (strcmp(a, "--poll-ms") == 0) {
            target = &g_opt.poll_ms;
        } else if (strcmp(a, "--heartbeat") == 0) {
            target = &g_opt.heartbeat_s;
        }

        if (handled)
            continue;
        if (target != NULL) {
            if (++i >= argc || parse_int(argv[i], target) != 0) {
                fprintf(stderr, "%s: %s 需要非负整数\n", argv[0], a);
                return 2;
            }
        } else if (a[0] == '-' && a[1] != '\0') {
            fprintf(stderr, "%s: 未知选项 %s（-h 查看用法）\n", argv[0], a);
            return 2;
        } else if (a[0] == '&' && a[1] == '\0') {
            /* 固件的开机自启命令写成 "/sdcard/app/launcher &" 时，msh 只把末尾
             * 的 & 当后台标志（msh.c:_msh_exec_lwp 里的 bg），**argv 里仍然带着
             * 它**。这个 & 属于 msh，不是本程序的清单路径：忽略它，否则开机时
             * list_path 会变成 "&"，清单打不开，自启链路静默失效。 */
            msh_bg = 1;
            continue;
        } else if (!list_given) {
            g_opt.list_path = a;
            list_given = 1;
        } else {
            fprintf(stderr, "%s: 多余的参数 %s\n", argv[0], a);
            return 2;
        }
    }

    if (g_opt.poll_ms <= 0)
        g_opt.poll_ms = 1000;

    /* 日志目录不存在则创建；失败只影响日志落地，不阻断启动流程。 */
    ensure_dir(g_opt.log_dir);

    snprintf(g_log_path, sizeof(g_log_path), "%s/launcher.log", g_opt.log_dir);
    snprintf(g_pid_path, sizeof(g_pid_path), "%s/launcher.pid", g_opt.log_dir);

    /* 开机自启时控制台是唯一"一定存在"的证据通道：先无条件留一行，
     * 这样"开机到底有没有跑 launcher"不再靠猜日志文件。 */
    console_note(
        "start pid=%d list=%s log_dir=%s dry_run=%d msh_bg=%d\n", (int)getpid(),
        g_opt.list_path, g_opt.log_dir, g_opt.dry_run, msh_bg);

    /* 单实例锁：双 launcher 会拉起两份独占 VICAP 的 payload。
     * RT-Smart 的第一个用户进程常拿到 PID 1。复位后旧 pid 文件中的
     * PID 可能仍是 1，而当前 launcher 也会是 1；同一 PID 不可能同时
     * 属于两个进程，因此这种情况是跨复位残留锁，不能误报 already_running。 */
    if (!g_opt.dry_run && !g_opt.force) {
        lock_pid = pidfile_read(g_pid_path);
        if (lock_pid > 0 && lock_pid != getpid() && pid_alive(lock_pid)) {
            llog(
                "level=ERROR module=launcher op=start code=already_running "
                "pid=%d pidfile=%s action=exit\n",
                (int)lock_pid, g_pid_path);
            fprintf(stderr, "launcher: 已在运行 (pid=%d)，--force 可强制启动\n", (int)lock_pid);
            return 1;
        }
    }

    llog(
        "level=INFO module=launcher op=start list=%s log_dir=%s dry_run=%d msh_bg=%d\n",
        g_opt.list_path, g_opt.log_dir, g_opt.dry_run, msh_bg);

    /* A running payload may keep the old FAT file read-locked.
     * Deployments can stage <list>.next; the next boot promotes it before
     * taking a snapshot. Dry runs never activate a pending update. */
    if (!g_opt.dry_run) {
        int n = snprintf(next_path, sizeof(next_path), "%s.next", g_opt.list_path);
        if (n >= 0 && (size_t)n < sizeof(next_path) && access(next_path, F_OK) == 0) {
            char previous[MAX_PATH];
            int p = snprintf(previous, sizeof(previous), "%s.previous", g_opt.list_path);
            if (p < 0 || (size_t)p >= sizeof(previous))
                return 1;
            /* FatFS does not replace an existing rename target. Preserve the
             * old list before promoting the fully uploaded replacement. */
            if (unlink(previous) != 0 && errno != ENOENT)
                return 1;
            int had_previous = access(g_opt.list_path, F_OK) == 0;
            if (had_previous && rename(g_opt.list_path, previous) != 0) {
                llog(
                    "level=ERROR module=launcher op=list_update err=%s path=%s\n", strerror(errno),
                    g_opt.list_path);
                return 1;
            }
            if (rename(next_path, g_opt.list_path) != 0) {
                int saved_errno = errno;
                if (had_previous)
                    (void)rename(previous, g_opt.list_path);
                llog(
                    "level=ERROR module=launcher op=list_update err=%s path=%s\n",
                    strerror(saved_errno), next_path);
                return 1;
            }
            llog("level=INFO module=launcher op=list_update result=applied\n");
        }
    }

    /* /sdcard 与 /data 在 init 阶段挂载，自启命令与挂载没有严格先后保证：
     * 清单在这里有限次等待，超时明确报错，不再静默退出。 */
    if (wait_readable(g_opt.list_path, 15000) != 0) {
        llog(
            "level=ERROR module=launcher op=list_open code=not_ready path=%s\n",
            g_opt.list_path);
        console_note("清单 15s 内不可读: %s\n", g_opt.list_path);
        return 1;
    }
    fp = fopen(g_opt.list_path, "r");
    if (fp == NULL) {
        llog(
            "level=ERROR module=launcher op=list_open code=open_failed err=%s "
            "path=%s\n",
            strerror(errno), g_opt.list_path);
        fprintf(stderr, "launcher: 无法打开清单 %s: %s\n", g_opt.list_path, strerror(errno));
        return 1;
    }

    /* Close the startup file before launching the payload. Neither the parent
     * nor the child may retain a FAT read lock. */
    if (fseek(fp, 0, SEEK_END) != 0 || (list_size = ftell(fp)) < 0 || list_size > 1024 * 1024
        || fseek(fp, 0, SEEK_SET) != 0) {
        fclose(fp);
        llog("level=ERROR module=launcher op=list_read code=invalid_size\n");
        return 1;
    }
    list_data = malloc((size_t)list_size + 1);
    if (list_data == NULL) {
        fclose(fp);
        return 1;
    }
    size_t bytes = fread(list_data, 1, (size_t)list_size, fp);
    int read_failed = ferror(fp) || bytes != (size_t)list_size;
    if (fclose(fp) != 0)
        read_failed = 1;
    if (read_failed) {
        free(list_data);
        llog("level=ERROR module=launcher op=list_read code=read_failed\n");
        return 1;
    }
    list_data[bytes] = '\0';

    /* 先整体校验，再启动：第二条有效行必须在任何进程被拉起之前失败。 */
    char* cursor = list_data;
    while (*cursor != '\0') {
        char line[MAX_LINE];
        char* end = strchr(cursor, '\n');
        size_t length = end != NULL ? (size_t)(end - cursor) : strlen(cursor);
        lineno++;
        if (length >= sizeof(line)) {
            llog("level=ERROR module=launcher op=parse line=%d code=line_too_long\n", lineno);
            cursor += length + (end != NULL);
            continue;
        }
        memcpy(line, cursor, length);
        line[length] = '\0';
        cursor += length + (end != NULL);
        char* s = line;
        char* nl;

        nl = strpbrk(line, "\r\n");
        if (nl != NULL)
            *nl = '\0';
        while (*s == ' ' || *s == '\t')
            s++;
        if (*s == '\0' || *s == '#')
            continue;

        if (items > 0) {
            llog(
                "level=ERROR module=launcher op=parse line=%d code=multiple_items "
                "detail=list_has_exactly_one_payload\n",
                lineno);
            free(list_data);
            return 1;
        }
        if (parse_item(s, item, sizeof(item), lineno) != 0) {
            free(list_data);
            return 1;
        }
        item_lineno = lineno;
        items = 1;
    }
    free(list_data);

    if (items == 0) {
        /* 只有注释的清单是合法的：用于上电验证自启命令指向是否正确。 */
        llog("level=WARN module=launcher op=start result=list_empty action=exit\n");
        return 0;
    }

    if (!g_opt.dry_run)
        pidfile_write(g_pid_path, getpid());

    if (launch_one(item, item_lineno) < 0)
        llog("level=WARN module=launcher op=start result=skipped line=%d\n", item_lineno);

    llog("level=INFO module=launcher op=exit result=done\n");
    unlink(g_pid_path);
    /* 超时脱离时子进程仍在跑：把 console 管道交给一个独立收集者，
     * 避免它写满管道后卡死。 */
    if (pump_consoles() > 0) {
        pid_t collector = fork();
        if (collector == 0) {
            while (pump_consoles() > 0)
                sleep_ms(20);
            _exit(0);
        }
        if (collector < 0) {
            while (pump_consoles() > 0)
                sleep_ms(20);
        }
    }
    return 0;
}
