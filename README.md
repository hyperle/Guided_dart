# K230D / K230 RT-Smart 业务代码仓库

本仓库只做 RT-Smart **用户态业务**：不编译、不烧录固件；板上必须已支持
RT-Smart 用户态（lwp），交叉编译出的静态 ELF 才能直接运行。
`tools/` 下另有一些主机侧工具与供 CanMV MicroPython 固件使用的测试文件。

工作流（官方文档同款流程）：
编写业务代码 → 交叉编译出 ELF → scp/读卡器拷到板子 → 由开机自启的 `launcher` 拉起。

- 工程约束：[AGENTS.md](AGENTS.md)
- 分层与依赖方向：[docs/STRUCTURE_DESIGN.md](docs/STRUCTURE_DESIGN.md)
- 板端调试与排查顺序：[docs/DEBUG_GUIDE.md](docs/DEBUG_GUIDE.md)
- 应用装配与组件接线：[docs/APPLICATION.md](docs/APPLICATION.md)
- 录像/日志的暂停开关：`write-rtos off|on`，细节见 [docs/WRITE_CONTROL.md](docs/WRITE_CONTROL.md)

## 1. 目录与产物

| 路径 | 职责 | 构建目标 / 产物 |
|---|---|---|
| `src/app/` | 进程入口 `main.cpp`：编译期装配全部组件；`config.hpp` 是装配开关、路径、运行时长与板级接线的唯一真值；`recording_trigger`、`frame_router` 是它调用的方法类 | `dart_app` → `build-cross/dart_app/dart_app` |
| `src/launcher/` | 开机跳板：读一行路径、fork/exec、console 落盘、单实例锁、退出状态 | `launcher` → `build-cross/launcher/launcher` |
| `src/detector/` | 灯/装甲板检测与 ROI，只消费只读帧视图 | `dart_detection` |
| `src/control/` | 姿态预测与四路舵面输出 | `dart_control` |
| `src/recorder/` | 录像组件：有界队列、编码与文件输出 | `dart_recording` |
| `src/streaming/` | HTTP 灰度回传组件 | `dart_streaming_component` |
| `src/component.hpp` | 组件工厂声明（实现藏在各自 `.cpp`） | 头文件接口 |
| `include/firmware/src/` | 下层接口与实现库（相机、IMU/SPI、PWM、录像格式、日志、存储、推流、板级工厂、进程资源、跨组件契约） | 由 [`include/CMakeLists.txt`](include/CMakeLists.txt) 声明；具体模块以目录下文件为准 |
| `tools/` | Rust Wi-Fi 接收/视频编码、主机播放器、IMU 日志工具、探针（`imu_raw_probe`、`imu_init_probe`）与 MicroPython 测试文件 | 独立构建 |
| `.script/` | 交叉构建、部署、板端清理、写入控制与相机回归检查 | 见 [`.script/README.md`](.script/README.md) |

**硬件资源独占**：同一时刻只能有一个进程持有 VICAP/VB（相机 ACL 在 `create()`
里独占 `dart_media`），所以识别、录像、推流必须装在 `dart_app` 一个 ELF 里，
开机清单里也只能出现一个 payload。

### 编译期固定的事实

- 相机只有 SC132GS 一条路径：1080×1280@120 RAW10 → 在线 ISP → **1080×1280 RGB888**
  （VICAP 原生输出，不经 2D CSC）；型号、模式、几何、格式编译期固定，运行期不探测。
- 通道缓冲 6 块由驱动自建（`buffer_pool_id` 会被忽略，见
  [相机说明](include/firmware/src/camera/README.md)），用户态按帧物理地址惰性映射。
- 交付池 4 槽（识别双缓冲 2 + 录像 1 + 推流 1）；识别处理完按"录像优先、其次
  推流、都不接就归还"转交，全链路不拷贝整帧、不做 CPU 颜色转换。
- 板端实测（`k230d_rtos_dart_v1`，2026-11-30）：**采集交付 120 fps 无丢帧**
  （`frames == attempts`，裸 dump 上限 120.7 fps），检测器 2.1 ms/帧（帧周期的 25%），
  录像 30 fps 并行无丢写。颜色仍偏蓝（ISP 参数文件里的固定白平衡增益
  `CManualWb` 还是 SDK 出厂值，蓝通道 2.51×）、彩灯识别未命中真实目标，
  见相机说明的"白平衡与色彩"与"验证状态"。
- 组件的集合、接线与参数都在编译期确定：开关与路径在 `src/app/config.hpp`，
  组件参数在各自的 `Config` 类型（`camera::FrameOwnerConfig`、`recorder::Config`、
  `component::ServoConfig`、`detection::Detect::Config`、`imu::OwnerConfig`）。
  装配层只构造配置、不复制也不改写任何参数真值。
- `dart_app` 不接受任何 argv：开机自启不传参数（见 §4），手动运行也不传参数。

### C++ 源码组织

统一约束见 [AGENTS.md](AGENTS.md)：常规 `.hpp` / `.cpp` 与 `#include`，不要求
头文件与源文件一一配对；共享类型、接口和模板跟随所属功能；普通实现独立编译并
参与最终链接。C 数据面继续使用 `.c` / `.h`。

主机回归：

```bash
cmake --preset host
cmake --build --preset host
ctest --test-dir build --output-on-failure
python3 tests/check_cpp_structure.py
```

## 2. 工具链与 SDK（一次性）

```bash
# 工具链：riscv64-unknown-linux-musl-gcc。build-rtos 按以下顺序自动探测：
#   $K230_TOOLCHAIN_DIR
#   <仓库>/third_party/toolchain/riscv64-linux-musleabi_for_x86_64-pc-linux-gnu/bin
#   /opt/toolchains/riscv64-linux-musleabi_for_x86_64-pc-linux-gnu/bin
export K230_TOOLCHAIN_DIR=/path/to/riscv64-musl/bin     # 探测不到时显式指定
```

环境要求：`cmake >= 3.28`、C11 / C++23、`scp`（网络部署用）；预设使用 Ninja。
SDK 默认在 `/mnt/mydata/kRTOSSDK`，用 `K230_SDK_ROOT` 或 `-DK230_SDK_ROOT=...` 覆盖。

HAL 头文件和库只取 SDK `.config` 中 `CONFIG_BOARD_CONFIG_NAME` 对应的输出目录，
避免 SDK 保留多块板子的构建产物时误链旧板库；多板场景用
`-DK230_SDK_OUTPUT_DIR=/path/to/sdk/output/<board_defconfig>` 显式指定。

## 3. 编译

```bash
bash .script/build-rtos              # 全部板端目标
bash .script/build-rtos dart_app     # 只编业务应用
bash .script/build-rtos launcher     # 只编开机跳板
bash .script/build-rtos --host       # host 编译检查（不可上板）
```

产物：`build-cross/<目标名>/<目标名>`，riscv64 **静态链接** ELF（`-T link.lds`，
入口 `0x200000000`），可直接拷板运行。`build-cross/compile_commands.json` 供 clangd 使用。

> 板端 ELF 必须链 `k230_rtos_app`（提供链接脚本与 `-static`）；少了它就会链成
> 动态 ELF，RT-Smart 用户态加载不了。

## 4. 部署与开机自启

日常短命令在 `.script/`，先做一次 PATH 注册（之后不带 `./`）：

```bash
bash .script/install-rtos --both   # 一次性：追加到 ~/.bashrc 与 ~/.zshrc（-u 可撤销）
source ~/.bashrc                   # 当前终端生效

build-rtos            # 交叉编译（-r 清 build-cross 重编；<目标名> 只编一个；--host 编译检查）
deploy-rtos           # 上板 launcher + dart_app + startup_final.list -> /sdcard/app
clean-rtos            # 清空 /sdcard/app（目录本身保留；固件自带的 examples/ 不动）
clean-rtos-data       # 清除两个分区的日志与录像，--dry-run 可预览
```

`deploy-rtos` 默认通过 GIO/MTP 部署到当前 USB 板子的 `/sdcard/app`，无需环境变量；
其它地址或传输方式用环境变量或 `.script/board.env`：

```bash
export BOARD_IP=192.168.1.100     # ssh/scp（需免密），优先级最高
export SDCARD=/media/$USER/<卡>   # 读卡器：直接写已挂载的 SD 卡
export SDCARD='gphoto2://Kendryte_CanMV_001000000/store_ffff0001'   # USB 挂着（MTP）
```

`store_ffff0001` = 板端 `/sdcard`（程序与清单），`store_ffff0002` = `/data`（日志与录像）。
MTP 部署以分区根目录的 `revision.txt` 判断目标；缺少时须有已部署的 `launcher`
与 `startup_final.list`，否则拒绝写入。地址写进 `.script/board.env` 更省事
（`cp .script/board.env.example .script/board.env`，该文件已被 gitignore）。

板端 msh 里**先手动验证，再注册开机自启**：

```text
msh> /sdcard/app/launcher -t                            # 只校验清单，不启动进程
msh> /sdcard/app/dart_app                                # 手动跑：Ctrl-C 或改 kRunSeconds
```

```bash
k230 make menuconfig        # 固件仓库；也可以在 SDK 里 make menuconfig
# RT-Smart Configuration
#   Rtsmart auto execute command string = /sdcard/app/launcher &
k230 make && 烧录固件
```

末尾 `&` 是 msh 的后台标记（固件开了 `MSH_WAIT_LWP_FINISH`，不带它 init 会等 launcher
退出），`msh` 仍会把它作为 argv 传给程序，`launcher` 会忽略它而不是当清单路径。
**配置里有值 ≠ 镜像里有值**：改完要让 `k230 make` 真的重编出 `rtthread.bin` 与新镜像，
烧录前用 `grep -c "/sdcard/app/launcher" <SDK>/src/rtsmart/rtsmart/kernel/bsp/maix3/rtthread.bin`
核对（必须 ≥ 1）；只有 `include/generated/autoconf.h` 变了、`images/` 是空的，
说明编译没走完，开机不会有任何自启。

之后日常迭代只替换 `/sdcard/app/` 下的 ELF，重启即生效。

**自启路径上没有任何参数**：开机清单只有一行绝对路径，`launcher` 用
`execv(path, {path, NULL})` 拉起 payload，应用永远收不到 argv。清单写成
"路径 + 参数"会解析失败退出；应用本身也不读 argv。要改运行时长、组件参数或路径，
改 `src/app/config.hpp` / 对应 `Config` 后重编部署。清单语法、日志布局与
单实例锁见 [`src/launcher/README.md`](src/launcher/README.md)。

**不要**把自启命令写成 `@preload`（Fast Boot 跑镜像内的 rtapp 备份、不读文件
系统，替换 SD 卡不生效）；secure boot 固件强制 `@preload`，本方案不可用。

## 5. 日志

结构化日志带功能标签（`[app]`、`[vision]`、`[record]`、`[servo]`、`[imu]`、`[log]`、`[wifi]`），
固定字段 `ts_ms / level / module / op`，有界后台队列，满或锁竞争时丢新行并计数。
日志路径与是否镜像到 stderr 由 `src/app/config.hpp` 的 `kLogPath` / `kLogConsole` 决定（编译期）。
`launcher` 另把子进程 stdout/stderr 收到 `<app>.console.log`。

普通日志、录像、检测 CSV、IMU 日志与 launcher 日志都不显式 `fsync`；缓冲满与
关闭仍会写入，退出时等待后台排空，不保证异常断电持久性。复制录像/CSV 前先停止
写入并等待关闭。暂停/恢复用 `write-rtos off|on`（[写入控制](docs/WRITE_CONTROL.md)）。

## 6. VSCode + clangd

1. VSCode 打开仓库，安装推荐扩展：**clangd**、**CMake Tools**、**CMake**。
2. 先跑一次 `bash .script/build-rtos`（或 `--host`）生成 `build-cross/compile_commands.json`。
3. clangd 自动读取编译数据库；`include/CMakeLists.txt` 里的 `*_CLANGD_COMMANDS`
   目标为只在交叉构建下编译的 SDK 相关源码生成编译命令。
4. `Ctrl+Shift+B` 编译；"Tasks: Run Task" 可部署到板子。

## 7. 写业务代码时常用的 SDK 头文件（已加进 include 路径）

| 功能 | 头文件示例 | 路径来源 |
|---|---|---|
| 标准 C | `<stdio.h>` 等 | musl 工具链自带 |
| 外设 HAL | `<drv_gpio.h>` `<drv_i2c.h>` 等 | SDK `output/*/rtsmart/libs/rtsmart_hal/include` |
| 多媒体 MPP | `<vb.h>` `<sys/ioctl.h>` 等 | SDK `src/rtsmart/mpp/include` 等 |
| 板级配置宏 | `CONFIG_*`（autoconf.h 自动 include） | SDK `include/generated/autoconf.h` |

需要 MPP 库/OpenCV/nncase 等链接库时，参照官方 SDK `src/rtsmart/libs/mk/libmpp.mk` 补
`-L`/`-l` 参数。

## 8. 常见问题

- **找不到工具链**：`export K230_TOOLCHAIN_DIR=...`，或把工具链放到
  `<仓库>/third_party/toolchain/<工具链目录>/bin`。
- **SDK 路径不同**：`export K230_SDK_ROOT=/你的SDK路径` 后再 `build-rtos`。
- **`Cannot find source file`**：目录改名后没同步所属 `CMakeLists.txt`。
- **板端提示"已在运行"**：上一轮 launcher 未退干净，检查 `/data/app/logs/*.pid`。
- **清单报 `op=parse code=extra_token`**：清单里还带着参数（旧语法），改成只留路径。
- **手跑 `dart_app` 撞 VICAP**：自启实例还在跑。launcher 的锁只防 launcher 重复。
- **clangd 无补全**：确认 `build-cross/compile_commands.json` 存在（跑过一次 `build-rtos`）。
- **与固件的关系**：本仓库不编译、不烧录固件。
