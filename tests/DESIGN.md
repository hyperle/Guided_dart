# tests/ — 测试设计说明

本文件描述 **tests/ 的目标形态、边界判据和增量路线**。它服务于日常开发：
测试跟着"要改的东西"走，不要求为了目录整齐而一次补齐。

**这不是全量重构计划。** 没有触发条件的测试文件不动；`tools/` 下的工具不在
本轮范围内改造，也不为它们新建测试。而是重构的原则，agent应该依照这些原则，阅读代码获取最新的工作状态。

---

## 0. 先说清楚：本文件不是什么

- 不是"把 tests/ 全部重写一遍"的授权书；
- 不是"把 tools/ 里的东西搬进 tests/"的计划；
- 不是对 `include/`、`src/` 的再次重构——那一层已经作为基线固定；
- 不含数值门禁阈值（本轮只报数，见 §5.3）。

---

## 1. 现状：先不要相信 tests/ 里的旧文件

| 事实 | 证据 |
|---|---|
| tests/ 目前**无法 configure** | `cmake --preset host -DDART_BUILD_TESTS=ON` 在 `tests/CMakeLists.txt:129` 因 `runtime/imu/raw_probe.cpp` 不存在而失败 |
| 引用的 5 个库目标已不存在 | `dart_camera_core`、`dart_application`、`dart_board_arguments`、`dart_canmv_detector`、`dart_camera_k230_adapter` |
| 38 个 C/C++ 源里 18 个 include 了已删除的头 | `runtime/*`、`camera/c_api/*`、`camera/error_codes.h`、`camera/k230/camera.hpp`、`src/control/blackboard.hpp`、`src/control/servo.hpp`、`src/detector/roi.hpp` |
| Python 侧部分过期 | `test_canmv_tune.py`(24 红)、`test_rtos_scripts.py`(3 红)、`test_sc132gs_{test,recording}.py`(各 1~3 红)、`test_wifi_native_link.py`(0 收集) |

这些文件是**历史快照**：它们记录的断言多数对应已删除的子系统（C ABI 相机、
`dart_media` ACL、灰阶 RAW10、`runtime/` executor、`Tunner`、灰阶 `RoiDetector`）。
它们的编译状态不代表正确性——能编过的也可能断言的是旧行为。

---

## 2. 保留判据

**判据不是"能不能编译通过"，而是"这条断言在新基线里是否仍然为真"。**

| 分类 | 含义 | 处理 |
|---|---|---|
| 真约束 | 断言的对象和语义在 `include/` + `src/` 里依然存在 | 可移植：改 include、改夹具 |
| 约束已消失 | 被测对象已删除，或语义被有意改掉（灰阶→颜色、C ABI→C++ 类、executor→`wire::Component`） | 删除，不从旧文件"抢救" |
| 约束还在、实现换了 | 例如"帧所有权必须归还"仍在，但端口从 C ABI 变成 `FrameLease` | 按新契约重写，旧文件只作反向参考（旧断言里哪些坑值得保留） |

按此判据，**相机相关的 6 个旧测试一张都不能移植**：`camera_contract_test`、
`camera_adapter_test`、`camera_pool_test`、`binary_pipeline_test`、`camera_raw10_test`、
`camera_rgb_test` 断言的接口与行为在新基线中都不存在。

---

## 3. 分层与依赖方向

```
tests/
  component/    主机跑、无 SDK、无设备、可进 ctest
    support/    共用假实现（接口变了只改这里）
  hardware/     设备隔离测试
    mocks/      假 SDK 头 + 假实现（只覆盖被测 TU 用到的部分）
    camera/ streaming/      host 侧驱动逻辑
    board/       板端独立进程（交叉编译，不进 ctest）
```

| 层 | 允许依赖 | 禁止依赖 |
|---|---|---|
| `component/` | `include/**/interface.hpp`、`src/**`、`include/firmware/src` 中**不含厂商头**的部分（`wire/`、`logging/`、`storage/`、`recorder/encoding`、`streaming/jpeg.c|http.c`、`imu/estimator`、`imu/session`） | 任何 `k230/` 目录、`mpi_*` / `drv_*` / `hal_*` 头、`frame_owner.cpp` |
| `hardware/*`（host） | 上述基础上加 `tests/hardware/mocks/` 的假 SDK | 真实 SDK 头参与 host 编译 |
| `hardware/board/` | 真实 SDK、真实设备 | `dart_app`、开机清单 |

**tests/ 不为 `tools/` 建测试。** 工具的验证方式由工具自己承担（人工、或工具自带的自检）。

---

## 4. Component 层：以相机为例

关键认知：**component 层的相机测试里没有相机。**

`create_frame_owner()` 必然要 SDK，它属于硬件层。component 层测的是
**所有拿到帧租约的地方有没有按 `camera/interface.hpp` 的契约处理**。
用一个假 `FramePool`（`tests/component/support/fake_frame_pool.hpp`）生产租约并记录
`release/retire(index, generation)` 序列，被测对象是真实组件。

| 可执行 | 被测对象 | 断言 |
|---|---|---|
| `frame_contract_test` | `FrameView` / `FrameLease` / `FramePool` | `valid()` 拒绝 stride<row、块越界、空指针；移动后源 invalid；**析构 = retire 而非 release**；过期代际归还 → `DART_E_BUSY` 且槽不被二次释放 |
| `frame_router_test` | `app::FrameRouter` | 注册序即优先级：录像先接、拒了才给推流、都拒则 `released+1` 且租约归还；**`try_offer` 返回 false 时不得移动租约**；`attach` 超 `kMaxDownstream` 返回 false；全程无阻塞 |
| `detector_frame_ownership_test` | `component::Detector` | `on_frame` 只入队不识别，`pending_` 已占则返回 false；`on_step` 的**每条路径**都交还帧（成功、检测失败、`stop()` 时 `on_shutdown` 交还在手帧）；跑完 N 帧后假池 `outstanding()==0` |
| `frame_offer_ports_test` | `component::Recorder` / `component::Uploader` 的 `try_offer` | 录像队列满 → 返回 false 且不接管租约；推流接收即拷贝，不绕过 `session.cpp` 的 stale 判定；4 槽占满时假池返回 -1（采集侧 `exhausted++`） |
| `frame_pipeline_test` | 真 `FrameRouter` + 真 `Detector` + 真 Recorder 端口 + 假池 | `frames == routed + released`；录像优先；检测失败时帧仍回池；停止顺序不留租约 |

**component 层不测**：像素与色彩、几何与格式（编译期常量）、SDK 行为、
`source_pts` 语义（未标定）、真实帧率。

其他组件的测试按同一形状组织（一个可执行一个被测单元，下层用 `support/` 的假实现）；
写到哪个组件取决于当期在改什么，见 §6。

---

## 5. 硬件层：三层，每层"隔离"的含义不同

### 5.1 H-1 host + 假 SDK：单个硬件类自己的环节

`tests/hardware/mocks/` 提供假头（`mpi_vicap_api.h`、`mpi_vb_api.h`、
`mpi_sensor_api.h`、`mpi_nonai_2d_api.h`、`mpi_sys_api.h`、`k_vb_comm.h`、
`k_vicap_comm.h`、`k_nonai_2d_comm.h`）与对应 `kd_mpi_*` 假实现：记录调用序列与实参、
可注入错误码。注意 `vicap.hpp` 用 `#error` 依赖 `CONFIG_MPP_SENSOR_DEFAULT_CSI`，
假头必须定义，否则编不过——这条事实写进 mocks 自身。

按**方法边界**分阶段：

| 类 | 阶段 | 断言 |
|---|---|---|
| `Vicap` | create | 调用序 `vb_set_config→vb_init→sensor_adapt_get→set_dev_attr→set_chn_attr→init`；`acq_win=1080×1280`、`ONLINE`、`PIXEL_FORMAT_RGB_888`、`buffer_num=4`、`buffer_size=align4096(3264×1280)`、`alignment=12` |
| | probe | 几何/fps/RAW10/LINEAR/`csi_num+1` 任一不符 → `DART_E_UNSUPPORTED` |
| | 失败回滚 | vb_init、探测、set_chn_attr、init 每种失败后**无残留**，且第二次 create 仍能成功；重复 create → `DART_E_BUSY` |
| | dump/release | `BUF_EMPTY`/`NOTREADY` → `DART_E_TIMEOUT`；其他 → `DART_E_HARDWARE`+native；未 start → `DART_E_STATE` |
| | destroy | `deinit → vb_exit` 顺序；`stop()` 幂等 |
| `NonAi2d` | create | `request_chn→create_chn(CSC,RGB_565)→vb_create_pool(blk_size=align4096(1088×2×1280), blk_cnt=kFrameSlots, CACHED)→attach→4×handle↔phy↔mmap 往返→start`；任一步失败全回滚 |
| | convert | send 失败仍持原始帧；get 超时 → `open_=false` + `DART_E_TIMEOUT`（需 reset）；格式/几何/stride/`phys_addr` 不符 → 先释放该帧再报 `DART_E_HARDWARE`；mapping 偏移越出块必须拒绝 |
| `SensorSc132gs` | create/range | `fd<0` → `DART_E_ARGUMENT`；`one_line_exp_time<=0` 或 `max_integraion_line==0` → `DART_E_UNSUPPORTED` |
| | set | 回读偏差 > 半行 → `DART_E_HARDWARE` 且 **native = 实际生效行数**；`gain_milli` 越界 [1000,28546] → `DART_E_ARGUMENT`；`gain_milli==0` 时不动增益 |

价值：配置错位、少一次回滚、错误码映射错都能在主机秒级发现，且能进 ctest。

### 5.2 H-2 板端：一个进程、阶段串行、失败即停、退出码即结论

不用"每阶段一个小程序"：VB/VICAP 是进程级资源且相机独占，多进程串行启动等于
反复 init/deinit，会把"这次失败"和"上次没清干净"混在一起。但每阶段支持
`--only <stage>` 单独重跑。

```
probe → vb → vicap_dev → vicap_chn → init → start → first_frame
      → steady → convert → pool → exposure → teardown   [+ dump 可选]
```

| 阶段 | 判据 |
|---|---|
| `probe` | 打印 `kd_mpi_sensor_adapt_get` 实际返回值与编译期常量逐项对比 |
| `first_frame` | 首帧耗时——"相机通不通"的唯一证据 |
| `steady` | N 帧间隔 p50/p95/max、timeout 次数、pts 单调、stride 是否 1088 |
| `convert` | 每帧 send→get 耗时、输出 stride/格式/尺寸校验、抽样统计（不做 golden） |
| `pool` | 不取帧 → `exhausted` 增长、取回恢复；4 槽占满时 `dump` 不得被调用 |
| `exposure` | `request_exposure(N,G)` 下一帧生效回读；越界增益被拒 |
| `teardown` | `stop()→deinit→vb_exit`；有租约在外时 stop → `DART_E_BUSY` |

构建与部署沿用现有流程：`build-rtos <target>` + `deploy-rtos`，手动执行，不进 ctest。

### 5.3 H-3 只报数、不判分

像素正确性、色彩、白平衡、是否达到 120 fps：没有 golden、没有基线，**只报数**。
`dump` 阶段落的 PNG 拉回主机由人看，不自动判分。数值门禁等 `records/` 里有
三轮以上基线再定。

---

## 6. 增量路线（按开发需要触发，不按目录整齐触发）

| 触发条件 | 做哪件 |
|---|---|
| 需要一条可跑的回归入口 | 修 `tests/CMakeLists.txt`，host 段只声明当期确实有效的组件测试 |
| 要改 `camera/interface.hpp` 的使用方 | 补 `frame_contract_test` / `frame_router_test` / `detector_frame_ownership_test` |
| 排查相机不通、要判断坏在哪一环 | 先写板端 `first_frame`（最少的阶段），再逐步加 `steady`/`convert` |
| 要改 `Vicap` / `NonAi2d` / `SensorSc132gs` 的配置 | 补对应 H-1 阶段测试 |
| 要改 `radio.c` / `http.c` / Wi-Fi 时序 | 补 Wi-Fi 板端 `wifi_latency` + 可选计时结构体 |
| 要改 recorder / detector / servo / streaming 组件 | 补该组件的 component 测试 |
| 没有任何上述触发 | 不动 tests/ |

---

## 7. 本目录的约定（草案，随实践调整）

1. 一个可执行一个被测单元；文件名 `<subject>_test.cpp`；板端探针 `<device>_<aspect>.cpp`。
2. 零外部测试框架：保持 `assert` + `main` + 退出码。
3. `component/support/` 的假实现只实现 `interface.hpp` 的抽象类；接口变了才改它。
4. 假实现手法只有两种：接口级（实现抽象类）与符号级（少量 libc 的 `-Wl,--wrap=`，
   仅限 I/O 边界如 `fwrite/fsync/statvfs/write`）。
5. host 通过只证明主机逻辑；硬件行为与性能只能由板端证据支持。板端不达标时，
   不得用 host 绿灯反驳。
6. 板端探针自己判 PASS/FAIL，退出码即结论；JSONL 只是明细，主机侧不代替判定。
7. 延迟必须报 p50/p95/max + 样本数，不接受单次数字；跨时钟域的端到端延迟须注明误差来源。
8. 硬件层类（`Vicap` 等 header-only 类）**允许**在 host 下用假 SDK 单测——这是
   H-1 的前提，不是例外。
9. `mocks/` 只跟进被测 TU 实际用到的 SDK 字段；SDK 升级后，H-1 的绿灯必须由一次
   板端 `first_frame` 重新确认。
10. 源码组织检查是 lint 不是测试：`check_cpp_structure` 归 `.script/`，不进 ctest。

---

## 8. 尚未决定的三件事

| # | 问题 | 当前倾向 |
|---|---|---|
| A | "`try_offer` 拒绝时不得移动租约"这条接口注释，是否要实测 `recorder.cpp`/`frame_channel.hpp` 是否真的满足（可能测出真 bug） | 先按注释语义写测试，不符再改实现或注释 |
| B | H-1 假 SDK 的范围：三个类全做（8 个假头），还是先只做 `Vicap` | 先只做 `Vicap`，其余按 §6 的触发条件补 |
| C | 板端 `first_frame` / `steady` 是否设硬门禁阈值 | 本轮只报数 |
