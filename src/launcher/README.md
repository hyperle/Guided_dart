# launcher —— K230 RT-Smart 开机跳板（v3：单 payload、零参数）

RT-Smart 没有文件系统里的 rc 脚本：内核启动时执行 `CONFIG_RTT_AUTO_EXEC_CMD`
（menuconfig: *Rtsmart auto execute command string*）。本程序就是被它拉起的那**一个**
用户程序（`/sdcard/app/launcher`）。

它只做一件事：读清单里的一行绝对路径 → `fork/execv`（**不传任何参数**）→ 捕获子进程
console → 等它退出 → 记录退出状态 → 自己退出。平台无关，纯 POSIX C11，不含 K230/MPP
头文件，host 也能构建和运行。

## 为什么清单没有参数

v2 的清单是 `绝对路径 [参数...] [&|&!]`，参数被原样转发给应用，于是清单成了应用的
第二套命令行：`--vision/--pwm/--servo-initial/--seconds` 等都能从 SD 卡覆盖编译期
写定的值。v3 把应用的组件集合、接线和参数全部收归编译期（见 `src/app/main.cpp`
与各 `Config` 类型），清单收窄为只回答"跑哪个 ELF"：

- 语法：整个文件只允许**一行、一个绝对路径 token**；第二个 token、行尾 `&`/`&!`、
  相对路径、第二条有效行、行内空白全部报错退出（不静默忽略）。
- 传递：`execv(path, {path, NULL})`，应用永远收不到 argv。
- 能力：没有后台项、没有 `&!` 重启、没有"完成即重启"。

需要手动调参时在 msh 里直接跑 `dart_app`，不要写进清单；自启实例与手跑实例会抢
VICAP/VB，手跑前先确认自启实例已停。

## 保留的进程外能力

| 能力 | 说明 |
|---|---|
| 单实例锁 `logs/launcher.pid` | 双 launcher 会拉起两份独占 VICAP 的进程；`--force` 可覆盖。**只防 launcher 重复，防不住手跑 `dart_app`** |
| `<应用名>.console.log` | 子进程 stdout/stderr（每应用一份；暂停写盘时继续消费并丢弃，避免撑满管道） |
| `<应用名>.pid` | 子进程 pid；退出**或超时脱离**后删除（脱离的进程不再被视为被监督） |
| 退出状态 | `waitpid(WNOHANG)` 为主，`kill(pid,0)` 兜底；ECHILD/异常如实记 `result=gone status=unknown` |
| `-t/--dry-run` | 上电前校验清单与路径 |
| `<list>.next` 原子替换 | FAT 覆盖已存在文件不可靠；旧清单保留为 `<list>.previous` |

## 与应用的契约（只有两条）

1. 环境变量 `DART_EXIT_MARKER=<log_dir>/<name>.done`：应用正常收尾时写入自己的 pid。
   RT-Smart 的 `waitpid` 可能对仍在运行的子进程返回 0，这个标记是"干净走到结尾"的
   兜底证据（应用侧见 `system/launcher_exit.cpp`）。
2. `/sdcard/app/control/write.pause`：存在即暂停写盘；launcher 与应用的日志都遵守。

## 文件

| 文件 | 说明 |
|---|---|
| `main.c` | 跳板源码（读清单、fork/exec、console、退出状态、单实例锁） |
| `startup.list` | 清单**源码母版**，只有一行路径；板端改名为 `/sdcard/app/startup_final.list` |

目标在 `src/CMakeLists.txt` 声明，产物 `build-cross/launcher/launcher`。

## 命令行

```
launcher [选项] [清单路径]
  -t, --dry-run         只校验清单与路径，不启动任何进程
  -L, --log-dir DIR     日志与 pid 目录（默认 /data/app/logs）
      --fg-timeout SEC  子进程最长等待秒数，0 = 一直等（默认 0；超时后 launcher 退出并脱离）
      --poll-ms MS      等待轮询间隔（默认 1000）
      --heartbeat SEC   存活心跳日志间隔，0 = 关闭（默认 60）
      --force           忽略单实例锁，强制启动
  -h, --help
```

日志（都在 `--log-dir` 下）：`launcher.log`（结构化单行）、`<应用名>.console.log`、
`<应用名>.pid`、`launcher.pid`。

## 使用

```bash
bash .script/build-rtos launcher          # 交叉构建
bash .script/deploy-rtos launcher         # 部署到 /sdcard/app
msh> /sdcard/app/launcher -t              # 板端先校验清单
msh> /sdcard/app/launcher                 # 手动跑一次
```

确认能拉起程序后注册开机自启（**顺序不能反**）：

```bash
make menuconfig
# RT-Smart Configuration
#   Rtsmart auto execute command string = /sdcard/app/launcher &
make && 烧录固件
```

末尾的 `&` 属于 msh，不属于路径：固件开了 `MSH_WAIT_LWP_FINISH`，不带 `&` 时
`msh_exec` 会在 init 里一直等 lwp 结束（本 launcher 会一直等 payload，等于堵住开机），
所以推荐带上。`msh_split` 只按空格/制表符切词，**`&` 仍会作为 argv 交给本程序**；
launcher 把它当 msh 的标志忽略（`msh_bg=1` 会写进 `launcher.log` 和控制台），
绝不会当成清单路径。`&` 只能出现在固件的自启命令里，不能写进 `startup.list`。

自启命令写进固件才有意义：`make` 必须真的产出 `rtthread.bin` 与新镜像，
`include/generated/autoconf.h` 有值不等于镜像里有值。烧录前核对：

```bash
grep -c "/sdcard/app/launcher" \
  <SDK>/src/rtsmart/rtsmart/kernel/bsp/maix3/rtthread.bin   # 必须 >= 1
```

之后迭代只替换 `/sdcard/app/` 下文件，重启生效。

## 不要用 @preload / fastboot

`@preload` 跑的是 U-Boot 预载进 rtapp 分区的 ELF，**不读文件系统**——表现为"删了
/sdcard 下的 ELF 开机照跑、替换也不生效"。自启命令必须是文件系统绝对路径。
secure boot 强制 `@preload`，此时本方案不可用。

## 常见问题

- **开机没启动 launcher**：先看串口有没有 `[launcher] start ...`。
  完全没有 → 固件里 `CONFIG_RTT_AUTO_EXEC_CMD` 是空的，或命令是 `@preload`、固件是
  secure boot（空命令时 kernel 的 `if (cmd_length)` 直接跳过自启，SD 卡上放什么都没用）。
- **日志报 `op=list_open code=open_failed path=&`**：旧版 launcher 把 msh 的 `&`
  当成了清单路径。部署 v3 之后的 launcher 即可（本版本会忽略裸 `&`）。
- **清单报 `op=parse code=extra_token`**：清单里还带着参数（v2 遗留），改成只留路径。
- **报 `already_running`**：上一轮没退干净或残留 pid 文件；确认无在跑的 launcher/payload 后 `--force`。
- **启动失败**：看 `launcher.log` 的 `op=precheck code=stat_failed`（路径/文件缺失）或
  `op=exec code=exec_failed`（架构不符、动态链接）。
- **手跑撞 VICAP**：自启实例还在跑。launcher 的锁管不了手跑的 `dart_app`。

## 验证状态

- host（本机）：v3 清单校验（单路径通过；带参数/两行/相对路径报错退出）、真实
  fork/exec、console 落盘、`.pid` 生命周期、单实例锁拒绝、`--fg-timeout` 脱离。
- 交叉构建：产物为 RT-Smart 可加载静态 ELF（入口 `0x200000000`）。
- **待板端验证**：真实 `fork/execv/waitpid` 语义、`/sdcard` 挂载、开机自启注册。
