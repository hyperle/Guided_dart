# tools/capi — 工具侧 C 封装

把 `include/firmware/src` 的业务实现翻译成 **C 可调用**的形状，供解释器侧脚本
（`sc132gs_color_scan.py`、`sc132gs_test.py`、`sc132gs_wb_calibrate.py`、
`sc132gs_wb_apply.py`）使用同一套相机逻辑。

## 边界

- 业务 `include/`、`src/` **只被引用**：本目录不修改、不为工具需求扩充业务代码。
- 工具专用头文件放在本目录的 `include/`，与业务头文件分开。
- 业务工程不引用本目录；本工程独立配置、独立产物。
- 本处只做**翻译**：不做策略、不加等待、不复制相机/检测逻辑。

### ISP 场景在板端是只读的（2026-12-01 实测）

`/bin/sc132gs-*.json` 在运行期**只能新建文件、不能覆盖或删除**：覆盖返回 `EPERM`，
`os.remove` / `os.rename` 返回 `EBUSY`。所以：

- `sc132gs_wb_apply.py` 与 `sc132gs_bls_apply.py` 在板子上**只能算、不能写**——
  设 `CHECK_ONLY = True` 拿数值，或改用下面的路径；
- 场景真正落地的方式是**改 SDK 源**
  （`src/rtsmart/mpp/userapps/src/sensor/config/sc132gs-*.json`）→ `k230 make` → 烧录；
- 由此带来的流程含义：每轮参数调整都要烧录一次，所以应当**把一次测量的黑场与白场
  结果一起算完**（`Bls` + `CManualWb` 同时写进源），而不是一个参数烧一次。

早先文档里"替换板端 /bin 同名文件后重启"的做法在这版固件上不成立。

## 目录

```
tools/capi/
  include/dart_capi.h        工具侧 C ABI（相机）
  src/camera_port.cpp        实现：业务 camera::FrameSource → C ABI
  src/mpy_module.c           MicroPython 模块（dart）
  scripts/sc132gs_color_scan.py  曝光/增益扫描与颜色统计
  scripts/sc132gs_test.py        采集/预览/两点取色
  scripts/sc132gs_wb_calibrate.py 黑白电平标定（黑场 + 白场 → 增益修正比）
  scripts/sc132gs_wb_apply.py     把修正比写进 ISP 场景的 CManualWb
  scripts/sc132gs_bls_apply.py    按实测黑电平修 ISP 场景的 Bls（黑电平扣除）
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

### 两条后端（脚本自动选择）

脚本用 `CAMERA_BACKEND = "auto"` 选后端，也可以强制 `"dart"` 或 `"sensor"`：

| 后端 | 何时可用 | 取帧 | 几何 |
|---|---|---|---|
| `dart` | 固件编进了 `src/mpy_module.c`（见下节） | `dart.acquire()` 零拷贝 stride 视图 | 画布 1088，可见 1080，右侧 8 列遮黑 |
| `sensor` | 固件只有 CanMV `media.sensor`（**2026-11-16 那版固件就是这样**） | `sensor.snapshot()` 直接返回 `image.Image`，送显前摆进 1088 画布 | 采集帧 1080 宽、行距压紧（stride 2160）；画布 1088，可见 1080，右侧 8 列遮黑 |

`sensor` 后端 2026-12-01 板端实测：`set_framesize(width=1080, height=1280)` 保留 1080 宽
（`ALIGN_UP(1080,16)=1088` 超过采集宽度，固件直接保留请求值），
`vb_mgmt_pack_vicap_frame()` 把 ISP 的 1088 行距压成 1080 密排行——相邻行亮度梯度比
约 1.10（错行时会远大于 1），`get_statistics()` 正常。整循环约 47 fps
（1080×1280 + 预览 + OSD、关闭每帧全屏统计；开 `OUTPUT_MONITOR_ENABLED` 时约 8.5 fps）。

### 预览必须走硬件绑定（不是整帧拷贝）

sensor 后端的预览**不能**用 `Display.show_image(frame)` 把采集帧拷进 VO：1080 宽的帧
送进去，屏上是雪花/错行（`py_display_show_image_to_buffer()` 直接把图像宽高和
`w*bpp` 当层宽与行距，每调用一次还要重新申请一块 VB 缓冲，大尺寸下会把 VO/VB 拖崩）。

这块板验证过的做法是让 ISP 的第二路直接喂 VO，Python 只画透明 OSD：

```python
sensor.set_framesize(width=1080, height=1280, chn=2)
sensor.set_pixformat(Sensor.YUV420SP, chn=2)
Display.init(Display.VIRT, width=1088, height=1280, fps=PREVIEW_FPS, to_ide=PREVIEW_TO_IDE)
info = sensor.bind_info(chn=2)
info["rect"] = (0, 0, 1088, 1280)      # VO 按层宽推导行距，必须报 16 像素对齐的 pitch
Display.bind_layer(**info, layer=Display.LAYER_VIDEO1)
Display.show_image(overlay, layer=Display.LAYER_OSD0)   # 每帧只重画 OSD
```

两条硬性约束：

1. **`Display.init()` 必须在 `sensor.run()` 之前**。反过来（先跑采集再初始化显示）
   在板端会直接把 VO/VB 搞崩、板子复位。脚本因此把相机拆成 `open()`（只配置，
   不启动）与 `start()`（`sensor.run()` 后才下发曝光/增益）。
2. **`to_ide=True` 只有在 IDE 真的在取帧时才安全**。它启用 VO writeback + VENC JPEG，
   没人消费时编码器的 VB 池会被填满并把板子拖复位。串口/HDMI 调试用
   `PREVIEW_TO_IDE = False`。

采集、统计与 ROI 仍走 chn0 的 RGB565 帧，坐标不变；绑定预览不占 CPU，
1080×1280 + OSD 的整循环约 55 fps（覆盖 `chn0` 采集 + 每帧 OSD 刷新）。

单位仍是微秒与 milli：`sensor.exposure()` 收微秒、`sensor.again()` 收倍数（`milli/1000`）。
模拟增益由驱动量化（请求 4.0x 回读 3.965x），扫描脚本把这类差异记成 `point_mismatch`
事件而不是报错。只有 `snapshot(dump_frame=True)` 才需要按 `ALIGN_UP(width,16)` 自己算行距，
这些脚本不走那条路。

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
- [x] `sc132gs_wb_calibrate.py` + `sc132gs_wb_apply.py`：黑白电平标定与写入
      （主机侧数学、拒绝条件、写入/回读已验；板端电平整机待实测）
- [x] 板端实测（2026-12-01，`sensor` 后端）：1080×1280 RGB565 取帧无行错位、Lab 统计、
      预览 + OSD、曝光/增益下发与回读、`stop()` 收尾，两个脚本都跑到 `[PASS]`
- [ ] 板端实测（`dart` 后端）：要先按上节把 `mpy_module.c` 编进固件
- [ ] 触摸两点取色在 IDE 下的实际坐标（本次只用 `COLOR_ROI` 固定选区验证）
- [ ] 黑白电平量值（`sc132gs_wb_calibrate.py` 的板端整机验证）

### 各个脚本的取舍

四个脚本都是**自包含单文件**（与旧脚本一致，不引入同级模块依赖）。

| 能力 | 旧脚本 | 现在 |
|---|---|---|
| 相机来源 | CanMV `sensor` 模块 | `dart` C 封装优先（与 `dart_app` 同一套代码）；固件没编进 `dart` 时退回 `media.sensor` |
| 曝光单位 | 微秒 + 线性增益 | 微秒（C ABI v2 起由行改为微秒）+ 增益 milli（1000 = 1.0x） |
| 预览 | `bind_layer(chn=2)` 零拷贝 | `Display.show_image`（每次预览整帧拷入 VO） |
| 图像宽度 | 480×640 或 1080 | 1088 画布，可见 1080，右侧 8 列遮黑 |
| 检测 | Python `find_blobs` | **不做**（按约定不进 C 封装） |
| RAW10 检查 | `VICAP_DUMP_RAW` | **不做**（相机是 ONLINE 模式，RAW 不落 DDR） |
| H.264 存图 | 第二路 YUV 通道 + VENC | **不做**（同因：没有第二路通道） |
| 芯片 ID / I2C 诊断 | 直接读寄存器 | **不做**（属固件侧能力） |
| 取色 | 两点点击 + 30 帧 Lab 统计 | 保留，输出 JSON v2（含微秒/milli 回读） |
| 白平衡标定 | RAW10 四相位 + 绝对 `manual_gain` | 见下节：ISP 之后 RGB565 的黑白电平 + **相对**修正比 |

## 黑白电平标定与写入（`sc132gs_wb_calibrate.py` / `sc132gs_wb_apply.py`）

标定分两步，读的是**同一曝光、同一增益、同一光路**下的三个通道电平：

1. **黑场**：完全遮住镜头，测每通道黑电平（传感器黑电平偏移 + ISP 黑电平扣除 + 噪声底）；
2. **白场**：白卡或 18% 灰卡填满中央 70% 视野，测每通道白电平。

白场只需要"**均匀、中性、不饱和的亮目标**"，不要求是标准反射板（这里量的是黑电平之上的
信号比例，不是反射率）。所以手机/显示器放纯白图也能顶，但要注意：屏幕要**满屏纯白**、
最高亮度、关掉 True Tone / 原彩 / 护眼与夜览（它们会改白点）、别让屏幕反光、别让像素栅格
产生摩尔纹（薄雾面贴膜或轻微离焦），并确认帧间 cv 仍在 3% 以内（PWM 调光会频闪）。
代价是**标定锚点变成那块屏的白色**（通常是 D65），不等于赛场灯光下的白——部署在什么
光源下，最好就用那张光源下的白纸/灰卡标定；换参考物之后用另一种白目标复查 `a`、`b`。

增益只看**扣掉黑电平之后的白电平比例**，而且**扣黑电平在线性域做**：

```
L(code)       = (code / 255) ** GAMMA                 # GAMMA = 2.2 近似 ISP gamma
signal        = L(white) - L(black)                   # 按 [R, G, B]，线性域
relative_gain = [G'/R', 1.0, 1.0, G'/B']              # 顺序 [R, Gr, Gb, B]
```

为什么不在码值域相减：ISP 的 WB 增益是**线性**乘子，输出码值却过了一遍 gamma。
在码值域相减会把黑电平的相对权重算大，黑电平越大错得越多——板上实测（黑电平占量程
30%、B 的黑电平比 B 的白场信号还大）时，码值域与线性域的 B 通道修正**方向相反**。
所以脚本默认在线性域算，并把码值域（`gamma=1.0`）当对照一起打印：

```
[WB] 相对修正比（线性域，gamma=2.20）[R,Gr,Gb,B] = [0.758509, 1.000000, 1.000000, 0.814158]
[WB] 对照：码值域（gamma=1.0）[R,Gr,Gb,B] = [0.916667, 1.000000, 1.000000, 1.164706]  ← 方向与线性域相反
[WB] 写入后白卡预期码值 R/G/B = [158.7, 157.0, 171.2]（复查时对照这一组）
```

`GAMMA = 2.2` 是近似值（真实 LUT 未知），所以两域对照不是装饰：**方向不一致就说明
结论取决于 gamma 假设，这种结果不该照写**。`sc132gs_wb_apply.py` 也读这条信息，
默认警告，`REFUSE_UNROBUST = True` 时直接拒绝写入。

`sc132gs_wb_apply.py` 再把 `relative_gain` 乘上场景里**现有的** `CManualWb.gain`
（`/bin/sc132gs-1080x1280_manual.json`），`enable` 置 True，写前备份、写后回读校验。

取帧后端与 `sc132gs_test.py` 一致：`CAMERA_BACKEND = "auto"` 时有 `dart` 模块就用它，
固件没把 `tools/capi/src/mpy_module.c` 编进去时退回 CanMV `media.sensor`。两条后端
对黑/白电平的测量等价（都要 ISP 之后的 RGB565 码值），但**黑场与白场必须走同一条**：
两条后端的行对齐与 ISP 参数来源不同，混着采会让黑白电平之比带上驱动差异。

### 与旧 RAW10 脚本的差别（不是口味，是能力边界）

现固件是 `VICAP_WORK_ONLINE_MODE`：RAW10 直接进 ISP、**不落 DDR**，C ABI 只交付
ISP 之后的 RGB565。所以：

| | 旧 `sc132gs_wb_calibrate.py` | 现在 |
|---|---|---|
| 测量对象 | ISP 前 RAW10 四相位 `[B,G1,G2,R]` | ISP 后 RGB565 三通道 `[R,G,B]` |
| 码值量程 | 10 bit（1023） | 8 bit（255） |
| 产物 | 绝对 `CManualWb.gain` | **相对**修正比（乘法） |
| 出厂增益依赖 | 硬编码 `CURRENT_PROFILE_GAIN`，场景被手改过就失真 | 乘场景现有增益，不依赖任何常量 |
| 采集接口 | `mpp.vicap` + `VICAP_DUMP_RAW` | `dart` 模块（与 `dart_app` 同源），没有时退回 `media.sensor` |

代价与限制要写在明处：

- 测量落在 CCM 与 gamma **之后**，而 ISP 增益是线性乘子，所以修正只是**一次线性近似**。
  写完必须用白卡复查 `a`、`b` 是否接近 0，不接近就重跑标定迭代一次。
- 相对修正是**乘法**：`relative_gain` 连写两次会把修正乘两遍。`sc132gs_wb_apply.py`
  会把写入值记在 `/sdcard/sc132gs_wb_applied.json`，再次执行时若场景增益正是上次写入值
  就告警，并提示用 `.before-wb-calibrated` 备份恢复。
- 固定增益只中和**标定时那个光源**：换灯、换曝光/增益、换白卡之后要重标；
  重标后还要按新画面重测 `src/detector/color.hpp` 的 Lab 阈值。

### 拒绝条件（都写在脚本里，不靠人自觉）

黑场：接近饱和的采样 > `MAX_CLIP_FRACTION`（镜头没遮住/遮光透光）、均值高于
`BLACK_WARN_CODE`（漏光，只告警）。白场：扣黑后信号低于量程 `MIN_SIGNAL_FRACTION`
（曝光不足）、饱和采样超过上限、帧间亮度变化超过 `MAX_FRAME_CV`（频闪）、修正比
超出 `MIN_GAIN_FACTOR..MAX_GAIN_FACTOR`。白场还会核对黑场文件里的曝光/增益/通道顺序/
位深，不一致直接拒绝，不"凑合扣一下"。

**逐通道还要单独过线**（`MIN_CHANNEL_SIGNAL_FRACTION` / `MIN_SIGNAL_SNR`）：平均信号
够不代表每个通道都够。板上实测过一次三通道平均 19%（看着能用）而 B 通道扣黑后只剩
5.49 码、黑场 stdev 却有 3.85 码（信噪比 1.4）的工况——那样算出的 3.96 倍 B 增益是
纯噪声，写进场景只会把画面推向更离谱的蓝色。现在这种数据会被直接拒绝且不落盘：

```
[REFUSED] 白场在该通道上不可信：B 通道扣黑后只剩 5.49 码（占该通道剩余量程 4.0%，下限 5%）；
          这个通道的增益会是噪声。提高曝光/照明让白卡更亮，或先把黑电平修小（Bls）再重测
```

采样是均匀网格 + 固定种子的伪随机抖动：步长按采样数上限自动放大（默认 3000 点/帧），
抖动取 LCG 高位。规则网格与画面里的周期性结构同相时（摩尔纹、灯条、卡纸纹理），
整组采样点会一直落在同一相位，均值带上系统性偏置——直接进增益计算。

### 输出与自检

- `/sdcard/sc132gs_wb_black.json`：黑场参考（曝光/增益/几何/统计）。
- `/sdcard/sc132gs_wb_calibration.json`：白场结果（`version: 3`）+ `relative_gain`
  （唯一被写入脚本消费的字段）+ `calibration` 里的 `gamma`、`relative_gain_code_domain`、
  `directions_agree`、`predicted_white_code`（诊断用）。
- `CALIBRATION_STAGE = "black" / "white" / "both"`：可分两次跑；`"white"` 读回黑场文件，
  换白卡要重启脚本时用。**改过 `Bls.bls`、改过曝光/增益、换过遮光之后，旧的黑场文件
  就作废**：它只记录曝光与增益，不记录当时的 `Bls`，`"white"` 会拿旧黑电平算出错误的
  增益。这类改动之后一律跑 `"both"`（或先删 `/sdcard/sc132gs_wb_black.json`）。
- `GAMMA = 2.2`：近似 ISP gamma 指数；`1.0` 即退回码值域（旧行为，仅作对照）。
- `MAX_PEDESTAL_SIGNAL = 0.5`：黑电平/信号超过它就告警——这种工况下扣黑电平不可靠。
- `PREVIEW_TO_IDE`：IDE 真在取帧才设 True；串口/HDMI 调试设 False（见"预览"一节）。
- `SELF_CHECK = True`：只跑标定数学与拒绝条件的自检，不开相机，主机上也能跑
  （`python3 -c` 直接调用 `run_self_check()`）。`sc132gs_wb_apply.py` 的
  `SELF_CHECK` 同理，只在内存里改字典，不碰任何场景文件。
- `CHECK_ONLY = True`（仅 apply）：只打印将要写入的值并保留备份策略，不改文件。
- `REFUSE_UNROBUST = True`（仅 apply）：两域方向不一致时直接拒绝写入，而不是只警告。

## 黑电平扣除（`sc132gs_bls_apply.py`）——修源头，不是修增益

暗部偏色的根在 `Bls.bls`：ISP 先把黑电平从 RAW 里减掉，再乘 `CManualWb` 增益、过
`CCcm` 矩阵、过 `CGamma64` 曲线。少扣几十码，后面三步会把它放大成可见色偏。板上实测
（遮镜头，曝光 2500 µs / 增益 1.0）：ISP 输出 `[R,G,B] = [57.0, 56.1, 117.8]`——B 比
R/G 高出一倍，**换增益治不好**（增益同时缩放黑电平和信号，暗部仍被偏置顶着）。

本脚本由"遮住镜头时测到的码值"反推还差多少，再改 `Bls.bls`。模型参数**全部读自场景
文件本身**（增益、CCM、gamma 曲线、现有 bls），不硬编码：

```
code8 = Gamma64( CCcm( gain × (raw - bls) ) )        # 反推：码值 → gamma → CCM⁻¹ → ÷gain
sensor_black = bls_measured + residual               # 传感器黑电平是硬件属性
bls_new      = bls_old + STEP × (sensor_black - bls_old)
```

三个必须知道的事实：

1. **一次只走一步（`STEP = 0.75`～0.9）**：模型对 CCM/gamma 的假设、遮光时的漏光都会
   带来误差；扣多了会把真实暗部压成 0，三个通道压得不一样时**又**会出现色偏。流程是
   改 `Bls` → 重启 → 重跑 `sc132gs_wb_calibrate.py` 的 `"black"` 阶段 → 再跑本脚本。
2. **黑电平最低只能到 gamma 曲线的下限**：本 SDK 的 `CGamma64` 是标准曲线（首点
   154/1023），输入 0 也输出约 **38 码**。所以修好之后遮挡镜头仍会读到 38–45 码，
   那是色调曲线的设计值，不是没扣干净。要更低只能改 gamma，而它会整体改变识别阈值。
3. `Bls.bls` 是**四通道** `[R, Gr, Gb, B]`，两个绿通道共用一个绿通道估计值。

踩过的两个坑，脚本里都有对应判据：

- 把 B 通道的增益取成了第 3 项（`Gb=1.0`）而不是第 4 项（`B=2.51`），B 的残留被高估
  2.5 倍（184 而不是 92 码）。现在 `CHANNEL_SLOTS = (0, 1, 3)` 显式映射，自检里有
  正/反向模型往返用例。
- 拿 `1080x1280` 的黑场码值直接套 VGA 场景（`CManualWb` 是 `1:1:1`）反推，把增益差异
  当成了黑电平差异。现在只从 `MEASURED_SCENE` 反推一次，其余场景共用"传感器黑电平"，
  自检里有"同黑电平、不同增益必须得到同一个 bls"的用例。

`MEASURED_BLS`：测量时生效的 `Bls`。默认 `None` 表示"就是场景现值"——只有"测完立刻
跑本脚本"时才成立；改过 `Bls` 却没重新测量又跑一遍，会把我们自己的改动当成残留。

