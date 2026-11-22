# 功能组件

`src/` 按功能组织组件、配置和计算方法。进程入口与装配在 `app/`；
通用组件执行接口在 `include/firmware/src/wire/`；设备、文件系统和厂商适配
实现放在 `include/firmware/src/`。

| 路径 | 职责 | 构建目标 |
|---|---|---|
| `detector/` | Detector 唯一取帧，调用 Detect/Track，向 Blackboard 发布像素坐标 | `dart_detection` |
| `control/` | 控制组件读取 Blackboard，计算四路舵面并写 PWM | `dart_control` |
| `recorder/` | Recorder 消费帧通道，独立组织编码和文件输出 | `dart_recording` |
| `app/` | 进程入口 `main.cpp` 是执行终端；`config.hpp` 是装配开关/路径/运行时长/板级接线的唯一真值，`recording_trigger`、`frame_router` 是它调用的方法类 | `dart_app` |

每个功能的执行终端实现在所属 `.cpp`，方法类与配置按消费者需要放在 `.hpp`。
检测计算借用只读帧视图；Armor 优先，无目标坐标为 `(-1, -1)`。
控制的目标修正按配置限幅，滚转补偿在限幅之后叠加，保持不限幅。
帧按链路顺序流转：采集线程交付给 detector，detector 处理完交给 `app/frame_router.hpp` 的转交策略，
录像/推流忙时拒收即跳过，全都不接就归还池槽。识别不等待录像。

`src/CMakeLists.txt` 声明各功能库与业务目标，所属源文件独立编译并参与真实应用链接。
应用入口、接线、调度和退出顺序见 [`main.cpp`](app/main.cpp) 文件头与
[`docs/APPLICATION.md`](../docs/APPLICATION.md)。
