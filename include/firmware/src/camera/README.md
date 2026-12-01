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
VICAP（驱动自建通道池，6 块 1080×1280 RGB888，ISP 在线模式，不缩放不裁剪）
      ↓ dump（帧的物理地址）
惰性映射：首次见到的块物理地址 mmap 一次，之后复用；每帧 dcache 失效
      ↓
交付池：4 槽，全是 1080×1280 RGB888
      ↓ 租约（移动）
   detector —— 必经环节，帧的阈值与几何只有它关心
      ↓ 处理完交还（FrameReleasePort）
   router（src/app/frame_router.hpp）—— recorder 优先，其次 wifi
      ↓ 谁都不接
   归还池槽（只在采集线程上执行）→ 同时把 VICAP 帧 release 回驱动
```

* 槽位预算：**4 = detector 双缓冲 2 + recorder 1 + wifi 1**。
* 池空时不碰硬件：不 dump、不送 2D，帧留在驱动里被回收，计一次 `exhausted`。
* 一帧只能被一个下游持有（要么 recorder，要么 wifi），所以租约是移而非共享，
  不需要引用计数。
* 跨线程归还只入队；**池槽始终只在采集线程上归还原通道**，VICAP 因此只有一个线程在调用。
* `stride` 是硬件写入的真实行跨度（ISP 按 16 像素对齐，1080 → 1088，RGB888 每行 3264 字节）。
  消费者不得假设密集存储。
* **相机块是稀缺资源**：通道只有 `kChannelBuffers` 块，任何下游多占一块、占久了，
  驱动就没有可写的块，采集会掉到远低于 120 fps（板上实测过 41 fps 的形态）。
  因此下游必须在读完整帧后**立刻**归还租约，而不是把编码/落盘做完再还。

## 通道缓冲与映射：板上实测的四个事实（2026-11-30）

| 事实 | 证据 |
|---|---|
| `chn.buffer_pool_id` 被驱动忽略：传外部池时驱动仍自建一个同尺寸的池（两份 32640 KB），帧全部落在驱动池里，外部池白占 32.6 MB，MMZ（本板 69 MB）因此不足，VENC 的 `stream_pool` 直接分配失败 | `board_pool_probe`（外建池 / `--kernel-pool` 两条路径对比 MMZ 用量） |
| 通道块**可以**被用户态 mmap 读取，按帧物理地址惰性映射即可，不需要持有池 | `board_pool_probe --kernel-pool`：8 个块的 `lazy_map` 全部成功 |
| 帧必须**每帧失效数据缓存**：映射是 cached 的，DMA 写进来的像素不进 CPU 缓存，不失效就读到旧内容（"画面灰住/不更新"） | `kd_mpi_sys_mmz_invalidate_cache(phys, va, 块字节数)`；实测约 0.7 ms/帧 |
| 块数直接决定交付帧率：4 块时相机交付 90 fps（识别线程平均占住一块 7.4 ms），6 块回到 119 fps | `dart_app` 状态行的 `frames=3563 attempts=3563 timeouts=0`（29.7 s ≈ 120 fps） |

MMZ 与用户页池在这个板上都是硬约束：一块 = 4.18 MB（内核池），映射后同样吃用户页池
（本板页池 ≈ 45.9 MB）。当前取 6 块，剩下给录像与识别工作区。

## 编译期固定的东西

型号、模式、几何、格式全部在编译期决定，运行期不再探测、不再纠正：

| 项 | 值 |
|---|---|
| 传感器 | SC132GS，`sc132gs_csi`，CSI 口来自 `CONFIG_MPP_SENSOR_DEFAULT_CSI` |
| 模式 | 1080×1280 @120fps，`VICAP_LINERA_MODE`，RAW10 over CSI |
| 输出 | 1080×1280 **RGB888**（VICAP 原生输出，不经 2D CSC），`pixel_aspect = 1` |
| 通道 | 单通道，`scale_enable`/`crop_enable` 均关闭，输出即原生几何 |
| 通道缓冲 | 6 块，驱动自建池（`VB_INVALID_POOLID`） |

运行期只保留两类检查：SDK 返回值，以及"这一帧和我配的一致吗"（格式/几何/池归属）。
配置校验、跨字段组合校验、"0 表示自动"的隐藏语义都不存在——非法状态表达不出来。

ISP 各处理块在 `configure_pipe()` 里"整字写 1 再清位"，所以"在用哪些块"可审阅。
`ae`（曝光由应用固定下发）、`af`、`ahdr`、`dnr3` 关闭；**`wb` 与 `awb` 也关闭**：
这两位一旦打开，ISP 改按 `_auto.json` 的自适应参数运行，`manual.json` 里标定好的
固定增益 `CManualWb` 就被覆盖（K230 ISP 初始化配置指南："当模块自适应功能使能时，
ISP 将按该模块自适应功能的设置进行运行"）。其余块沿用 SDK 样例的值，未单独复核。

> 11-30 曾把 `wb`/`awb` 打开过，当时画面确实回到中性；但同一次实验也证明打开自适应
> 就等于放弃 `CManualWb`。当时关掉后测到的整帧 `B≈113 / R≈58 / G≈54`（B/G≈2.1）
> 与现在这组出厂增益（B×2.51、raw≈0.96）对得上——偏蓝来自**增益**，不是来自
> "关掉 WB 块"这件事。现在统一走固定增益：白平衡只有一处真值，请不要把这两位再打开。

## 白平衡与色彩（唯一真值：ISP 参数文件的 `CManualWb`）

ISP 没有给应用留下运行期可用的增益接口，三条路都不通：

| 途径 | 结论 |
|---|---|
| `kd_mpi_sensor_wb_set` | SC132GS 驱动没有 `sensor_set_wb`（`sc132gs_isp_status` 里 `use_sensor_awb = K_FALSE`），ioctl 直接返回 "sensor_set_wb is null" |
| `kd_mpi_isp_set_dev_attr` / `set_chn_attr` | `k_isp_dev_attr.module_cfg` 只有 enable/mode，没有增益字段；API 注释也写着 "Will not be effective" |
| `pipe_ctrl.bits.awb_enable` | 打开后逐帧均值不变（本板没有注册 3A 库），AWB 不会收敛；而且会顶掉 `CManualWb`，等于放弃标定 |

所以白平衡只有一处真值：SDK 源
`src/rtsmart/mpp/userapps/src/sensor/config/sc132gs-1080x1280_manual.json` 的
`CManualWb.gain`（`gen_isp_config_bin` 打进 `images/bin`，板端读 `/bin/sc132gs-1080x1280_manual.json`）。
它**只在开机时解析**：改完必须重新 `k230 make` 并烧录（或替换板端 `/bin` 同名文件后重启）。

当前值仍是 SDK 出厂值，也是画面偏蓝的原因：

```
CManualWb.gain = [1.1227, 1.0, 1.0, 2.5118]   # [R, Gr, Gb, B]；蓝通道被乘 2.51 倍
板端实测画面通道比 R/G = 1.105、B/G = 2.403
反推 raw：1.105/1.1227 = 0.98、2.403/2.5118 = 0.96 —— 原始画面本来就接近中性
```

即偏蓝是这组增益造成的，不是传感器。黑白电平与色彩矩阵目前**不是**色偏来源，
标定 WB 时不要一起动：

```
Bls.bls       = [32, 32, 32, 32]                        # 四通道相等，不引入色偏
CCcm.ccmatrix 三行各自求和 = R 1.0000 / G 1.0000 / B 1.0000  # 灰进灰出
```

标定步骤：

1. 目标光源下把灰卡/白纸放进画面；
2. 用 `tools/capi/scripts/sc132gs_test.py`（CanMV IDE，自带两点取色与 Lab 统计）
   读灰区均值 `R̄ / Ḡ / B̄`；
3. `gain_new = [gain_old_r × Ḡ/R̄, 1, 1, gain_old_b × Ḡ/B̄]` 写进 `CManualWb.gain`
   （先试 `[1.0, 1.0, 1.0, 1.0]`，对当前这组出厂值往往就已经中性）；
4. `k230 make` + 烧录 + 重启；
5. 按新画面重测 `src/detector/color.hpp` 的 Lab 阈值——换镜头、换光源、改曝光同理，
   否则色域阈值会整体偏移。

## 识别侧增益（`camera::WhiteBalance`，默认中性）

`camera::WhiteBalance`（`interface.hpp`）只做"不改固件也能临时纠偏"：
`detection::ColorTable::Prepare()` 建表时把桶中心 RGB 缩放到等效中性再换算 Lab
（4096 项表只建一次，成本为零）。**默认必须是 1:1:1**——ISP 已经做过固定增益，
这里再乘一次就是重复校正；只有要绕开重新烧录时才填实测比例。
代价是仅识别侧生效：2D CSC 是纯矩阵、没有增益，录像画面仍保留 ISP 原始色偏。

## 曝光与增益

`FrameOwner::request_exposure(exposure_us, gain_milli)` 任意线程可调，只写一个请求槽；
采集线程在下一帧 `dump` 之前应用。**曝光单位是微秒**：驱动按行量化（本板
1 行 = 6.1728 µs、增量 1/16 行 ≈ 0.386 µs），这层换算只在
`sensor_sc132gs.hpp` 里，接口和标定脚本看到的都是物理量。因此：

* 请求方（detector）天然知道自己请求了什么曝光，也就能选中对应阈值，帧上不需要再带一份副本；
* I2C 往返不占调用方线程，也不与采集线程并发访问同一个 sensor fd。

回读与实际申请值不一致时**不再**把相机判为故障（那会让逐帧改曝光的用法一碰就停流），
只把实际生效值报给调用方（同样以微秒回报）。SC132GS 走 `intg_time`，不改帧长，
所以改曝光不改变帧率；120 fps 下上限约 8333 µs（1350 行）。

## 生命周期

`FrameOwner::create` → `start` → `stop`。`stop()` 在仍有租约在外时返回 `DART_E_BUSY`：
消费者必须先停止并交还帧。析构顺序是消费者 → 采集线程 → 相机对象。

## 验证状态（2026-11-30，`k230d_rtos_dart_v1`）

已通过：

1. 采集交付 **120 fps 无丢帧**：29.7 s 跑出 `frames=3563 attempts=3563`，
   `timeouts=0 exhausted=0 dropped=0 errors=0`（`dart_app` 状态行）。
   裸 dump 上限由 `board_dump_rate` 实测 120.7 fps，所以这已经是传感器满帧率；
2. 识别与录像同时跑：检测器 **2.1 ms/帧**（帧周期 8.33 ms 的 25%；
   当时用帧级打点量的，该打点已移除），录像 30 fps、`written` 跟得上 `accepted`；
3. 停流-重启循环：多次试跑 `stop_stream rc=0`，无残留 VB。

识别侧的关键取舍（都在板端量过，不是估算）：

| 做法 | 单帧全图扫描 | 说明 |
|---|---|---|
| 1080×1280 RGB888，step=2 每帧扫一半行 | 8.6 ms | 超帧周期，交付掉到 ~99 fps |
| 同上，step=3 + 相位逐帧轮换（当前） | **2.1 ms** | 每帧只读 1/3 的行，连续 3 帧覆盖全画面（120 fps 下 25 ms），交付 120 fps |

降采样只影响"种子落在哪一帧"，连通域填充仍是逐像素，所以候选形状不受影响；
≥3×3 像素的灯在任意相位下都会被打中，小于这个尺寸的目标本就低于 `min_area`。

未通过 / 待办：

1. 画面颜色（见上文"白平衡与色彩"）：`CManualWb` 还是 SDK 出厂值，画面偏蓝，
   彩灯识别目前无法命中真实目标；
2. 曝光/增益请求的生效延迟与回读误差未单独测量；
3. `kChannelBuffers` 从 6 再往上加会撞用户页池（每块多 4.18 MB 映射）。
