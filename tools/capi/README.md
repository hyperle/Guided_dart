# tools/capi — 工具侧 C 封装

把 `include/firmware/src` 的业务实现翻译成 **C 可调用**的形状，供解释器侧脚本
（`sc132gs_color_scan.py`、`sc132gs_test.py`）使用同一套相机逻辑。

## 边界

- 业务 `include/`、`src/` **只被引用**：本目录不修改、不为工具需求扩充业务代码。
- 工具专用头文件放在本目录的 `include/`，与业务头文件分开。
- 业务工程不引用本目录；本工程独立配置、独立产物。
- 本处只做**翻译**：不做策略、不加等待、不复制相机/检测逻辑。

## 目录

```
tools/capi/
  include/dart_capi.h        工具侧 C ABI（相机）
  src/camera_port.cpp        实现：业务 camera::FrameSource → C ABI
  src/mpy_module.c           MicroPython 模块（dart）
  scripts/sc132gs_color_scan.py  曝光/增益扫描与颜色统计
  scripts/sc132gs_test.py        采集/预览/两点取色
  CMakeLists.txt             独立工程；只读引用业务目标
```

## 构建

需要板端相机后端，因此只支持交叉构建：

```bash
cmake -S tools/capi -B build-capi \
  -DCMAKE_TOOLCHAIN_FILE=$PWD/cmake/toolchain-riscv64-musl.cmake \
  -DK230_TOOLCHAIN_DIR=/path/to/riscv64-musl/bin \
  -DK230_SDK_ROOT=/mnt/mydata/kRTOSSDK \
  -DDART_CAMERA_K230=ON
cmake --build build-capi
```

产物：`libdart_capi.a`。换工作区时用 `-DDART_ROOT=<业务仓库根>` 覆盖。

## C ABI 概要

| 函数 | 说明 |
|---|---|
| `dart_capi_open(exposure_us, gain_milli, acquire_timeout_ms)` | 打开相机并应用初始曝光/增益；曝光单位**微秒**，`0` 保留驱动值 |
| `dart_capi_start()` / `dart_capi_stop()` | 采集线程启停；stop 前必须先归还借出的帧 |
| `dart_capi_acquire(&frame, timeout_ms)` | 取一帧（pull），`timeout_ms == 0` 不等待 |
| `dart_capi_release()` | 归还当前借出的帧（对应业务的租约析构） |
| `dart_capi_set_exposure(exposure_us, gain_milli)` | 写请求槽，下一帧生效；回读可能滞后一帧 |
| `dart_capi_exposure_us()` / `dart_capi_gain_milli()` | 回读当前生效值（微秒 / milli） |
| `dart_capi_stats_get(&stats)` | 业务的 `FrameStats` 原样映射 |
| `dart_capi_close()` | 释放相机与硬件，可重复调用 |
| `dart_capi_error_text(status)` / `dart_capi_last_native()` | 状态码词汇与厂商原生码 |

约定：

- 返回值 0 成功，非 0 是 `status.h` 的状态码；厂商原生码另经 `last_native()` 读取。
- 同一时刻只允许一帧在外；未归还时再次 `acquire` 返回 `DART_E_BUSY`。
- 帧的有效期到 `release()` 为止；`stride` 是真实行跨度（1080 宽为 1088 像素），
  不得假设等于 `width * 2`。

## push → pull

业务相机是 push 语义（采集线程调用 `FrameConsumer::on_frame`，只能入队）；
解释器侧是 pull 语义（脚本主动取一帧）。这层差异在 `src/camera_port.cpp` 的
`Mailbox` 里消化：保留最新一帧，覆盖旧帧时按业务代际规则归还池槽。

## MicroPython 侧用法

`src/mpy_module.c` 注册模块 `dart`，把借出的一帧包成**零拷贝** buffer：

```python
import dart, image
from media.display import Display

dart.open(exposure_us=2500, gain_milli=1000, acquire_timeout_ms=200)
dart.start()
try:
    w, h, stride, buf = dart.acquire(timeout_ms=1000)
    try:
        # image 没有 stride 字段：按 stride//2 传宽度（1080 可见 → 1088 列），
        # ALLOC_REF 表示"包装外部内存、不拷贝"。
        img = image.Image(stride // 2, h, image.RGB565,
                          alloc=image.ALLOC_REF, data=buf)
        print(img.get_statistics(roi=(272, 320, 544, 640)).l_mean())
        Display.init(Display.VIRT, width=stride // 2, height=h, fps=15, to_ide=True)
        Display.show_image(img)
    finally:
        dart.release()
finally:
    dart.stop()
    dart.close()
```

零拷贝的依据是固件 `omv/modules/py_image.c` 的 `ALLOC_REF` 分支：它把
`image->data` 直接指向传入 buffer 的地址（`image->data = bufinfo.buf`），
`data_obj && alloc_type != ALLOC_REF` 时才拷贝。

模块函数：`version / open / start / stop / close / acquire / release /
set_exposure / exposure_us / gain_milli / stats / last_native`。
失败抛 `OSError(负状态码)`，异常文本取自 C ABI 的状态词汇。

## 固件接入

本仓库不编译固件。把 `src/mpy_module.c` 加入固件的模块扫描目录即可（该目录的
`modules/*.c` 会被固件 Makefile 自动收进 `CANMV_SRC_C`），并让链接带上
`libdart_capi.a` 与业务静态库。模块名 `dart`，`MP_QSTR_dart` 等 qstr 由固件构建
自动生成。

## 当前进度

- [x] 相机 C ABI（取帧/归还/曝光/增益/统计/错误文本），交叉构建通过
- [x] MicroPython 模块 `dart`，用固件头文件独立语法检查通过
- [x] 预览/取色路线确定：`ALLOC_REF` 零拷贝包装，RGB565 + `stride//2` 宽度
- [x] `sc132gs_color_scan.py`：曝光/增益两组扫描 + Lab 统计 + CSV/JSONL
- [x] `sc132gs_test.py`：采集/预览/两点取色/ISP 输出监视
- [ ] 板端实测：帧率、预览拷贝开销、取色 ROI 与触摸坐标

### 两个脚本的取舍

两个脚本都是**自包含单文件**（与旧脚本一致，不引入同级模块依赖）。

| 能力 | 旧脚本 | 现在 |
|---|---|---|
| 相机来源 | CanMV `sensor` 模块 | `dart` C 封装（与 `dart_app` 同一套代码） |
| 曝光单位 | 微秒 + 线性增益 | **行数** + 增益 milli（1000 = 1.0x） |
| 预览 | `bind_layer(chn=2)` 零拷贝 | `Display.show_image`（每次预览整帧拷入 VO） |
| 图像宽度 | 480×640 或 1080 | 1088 画布，可见 1080，右侧 8 列遮黑 |
| 检测 | Python `find_blobs` | **不做**（按约定不进 C 封装） |
| RAW10 检查 | `VICAP_DUMP_RAW` | **不做**（相机是 ONLINE 模式，RAW 不落 DDR） |
| H.264 存图 | 第二路 YUV 通道 + VENC | **不做**（同因：没有第二路通道） |
| 芯片 ID / I2C 诊断 | 直接读寄存器 | **不做**（属固件侧能力） |
| 取色 | 两点点击 + 30 帧 Lab 统计 | 保留，输出 JSON v2（含行数/milli 回读） |
