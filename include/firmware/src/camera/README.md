# Camera

本模块是 K230 上的**相机硬件层**：独占 VICAP 与 NONAI_2D，向上只交付一种帧
（1080×1280 RGB565）。识别、录像、推流都在 `src/`，通过下面三个值类型通信，
不链接本模块的硬件实现。

## 文件

| 文件 | 职责 |
|---|---|
| `interface.hpp` | 契约：编译期几何常量、`Status`、`FrameConsumer` / `FrameReleasePort` / `FrameOfferPort`、`FrameSource` 与 `create_frame_owner()` |
| `frame_view.hpp` | 值类型：只读帧视图，带**真实**行跨度（含硬件对齐填充）、格式、身份与时间戳 |
| `frame_lease.hpp` | 值类型：帧所有权（析构即归还，只能移动）与它依赖的 `FramePool` 端口 |
| `frame_owner.cpp` | 组件：唯一采集线程 + 交付池，类就地定义、不配头文件 |
| `k230/vicap.hpp` | 方法类：**唯一**调用 `kd_mpi_vicap_*` 的地方；dev/chn 配置、启停、dump/release |
| `k230/nonai_2d.hpp` | 方法类：**唯一**调用 `kd_mpi_nonai_2d_*` 的地方；RGB888 → RGB565 硬件 CSC |
| `k230/sensor_sc132gs.hpp` | 方法类：只走 MPI sensor；模式区间、曝光行数、模拟增益 |

前三个是契约（被 `src/` 包含）；`frame_owner.cpp` 是组件，不配头文件，对外只经由
`interface.hpp` 的 `FrameSource` 与工厂函数；`k230/` 下三个是只有组件使用的方法类。

`kd_mpi_vicap_*` 只出现在 `vicap.cpp`，`kd_mpi_nonai_2d_*` 只出现在 `nonai_2d.cpp`。
这是"一个对象独占、一个线程调用、一个文件实现"的具体形式，新增代码不得绕过。

## 数据面

```
VICAP（4 块 RGB888，ISP 在线模式，不缩放不裁剪）
      ↓ dump
NONAI_2D CSC（硬件换格式，CPU 不参与）
      ↓ 写
交付池：4 槽，全是 1080×1280 RGB565
      ↓ 租约（移动）
   detector —— 必经环节，帧的阈值与几何只有它关心
      ↓ 处理完交还（FrameReleasePort）
   router（src/frames/）—— recorder 优先，其次 wifi
      ↓ 谁都不接
   归还池槽（只在采集线程上执行）
```

* 槽位预算：**4 = detector 双缓冲 2 + recorder 1 + wifi 1**。据此 detector 从拿到帧
  到交还必须在一个帧周期内完成（约 8.3 ms @120fps），否则吃满 4 槽开始丢帧。
* 池空时不碰硬件：不 dump、不送 2D，帧留在驱动里被回收，计一次 `exhausted`。
* 一帧只能被一个下游持有（要么 recorder，要么 wifi），所以租约是移而非共享，
  不需要引用计数。
* 跨线程归还只入队；**池槽始终只在采集线程上归还原通道**，VICAP/2D 因此只有一个线程在调用。
* `stride` 是硬件写入的真实行跨度（ISP 按 16 像素对齐，1080 → 1088）。消费者不得假设密集存储。

## 编译期固定的东西

型号、模式、几何、格式全部在编译期决定，运行期不再探测、不再纠正：

| 项 | 值 |
|---|---|
| 传感器 | SC132GS，`sc132gs_csi`，CSI 口来自 `CONFIG_MPP_SENSOR_DEFAULT_CSI` |
| 模式 | 1080×1280 @120fps，`VICAP_LINERA_MODE`，RAW10 over CSI |
| 输出 | 1080×1280 RGB565，`pixel_aspect = 1` |
| 通道 | 单通道，`scale_enable`/`crop_enable` 均关闭，输出即原生几何 |

运行期只保留两类检查：SDK 返回值，以及"这一帧和我配的一致吗"（格式/几何/池归属）。
配置校验、跨字段组合校验、"0 表示自动"的隐藏语义都不存在——非法状态表达不出来。

ISP 各处理块在 `vicap.cpp` 中逐位显式赋值（不再 `0xffffffff` 再关几位），
所以"在用哪些块"可审阅。三处沿用旧值、**待板端复核**：`compress` 与 `expand`
同时使能、`wdr`、`pdaf`/`rgbir`/`lut3d`/`roi`。`awb`/`wb` 目前关闭，
这是 `git log` 里 "sc132gs still in grey mode" 的疑似根因，未验证。

## 曝光与增益

`FrameOwner::request_exposure(lines, gain_milli)` 任意线程可调，只写一个请求槽；
采集线程在下一帧 `dump` 之前应用。因此：

* 请求方（detector）天然知道自己请求了什么曝光，也就能选中对应阈值，帧上不需要再带一份副本；
* I2C 往返不占调用方线程，也不与采集线程并发访问同一个 sensor fd。

回读与实际申请值不一致时**不再**把相机判为故障（那会让逐帧改曝光的用法一碰就停流），
只把实际生效值报给调用方。SC132GS 走 `intg_time`，不改帧长，所以改曝光不改变帧率。

## 生命周期

`FrameOwner::create` → `start` → `stop`。`stop()` 在仍有租约在外时返回 `DART_E_BUSY`：
消费者必须先停止并交还帧。析构顺序是消费者 → 采集线程 → 相机对象。

## 验证状态

本轮只落代码：交叉构建通过（`dart_app`、`launcher` 链接成功），**未做板端验证**。
板端待验清单：

1. NONAI_2D 通道能否建起来，RGB565 输出的真实 stride 与 `kFrameSlots=4` 的内存是否够；
2. 1080×1280 RGB565 @120fps 的实际帧率与丢帧分布（`exhausted` / `timeout` 计数）；
3. `pipe_ctrl` 那三处存疑位对画质的影响，以及 `awb`/`wb` 是否为灰图根因；
4. 曝光/增益请求的生效延迟与回读误差；
5. 停流-重启循环，以及 4 槽全占满时的丢帧计数是否与预期一致。
