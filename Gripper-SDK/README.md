# Gripper SDK

面向当前 M2006/C610、CAN ID 1 夹爪的控制 SDK，提供回零、位置控制、闭合、半开、张开、速度试验和反馈读取

项目包含独立的 Linux C++17 与 MCU C99 实现，两者不互相包含或链接，可分别接入应用或固件

MCU 将 `components/device` 与 `product/service` 的源码加入现有固件工程，使用工程自己的编译、HAL 和任务调度；`product/assemble` 仅供理解装配关系和查阅参数，不要直接用于项目

## 构建

以下命令在仓库根目录执行

Linux SDK 需要 Linux、CMake 3.16 及以上版本和 C++17 编译器，`gripper_linux_cpp` 提供夹爪控制、`CanTransport` 和 SocketCAN，`gripper_damiao_usb2can` 提供达妙串口传输，链接它时会同时链接 `gripper_linux_cpp`

```bash
# 配置 Linux SDK 的 CMake 构建目录
cmake -S Gripper-SDK/linux-cpp -B build/linux
# 生成 SocketCAN 控制库和达妙传输库
cmake --build build/linux
```

MCU 使用固件工程已有的 C99 编译环境，将以下文件加入工程

| 类型 | 路径 |
| --- | --- |
| 电机驱动源码 | `mcu/src/components/device/dji_motor.c` |
| 夹爪服务源码 | `mcu/src/product/service/gripper.c` |
| 头文件搜索目录 | `mcu/src/components/device`、`mcu/src/product/service` |

由固件工程提供 CAN 发送、接收队列、单调毫秒时钟和控制任务，数学函数使用该工具链的标准数学库，GCC 链接时按需添加 `-lm`

`mcu/src/product/assemble/` 是参考装配，不加入上述源码清单；项目自行组织电机与夹爪实例、配置、反馈交付和错误处理，接入顺序见 [MCU 固件接入](../examples/mcu/README.md)

应用可通过 CMake 的 `add_subdirectory()` 引入 SDK，然后链接所需库目标，构建与运行方式见 [Linux 夹爪示例](../examples/linux/README.md)

## 默认配置与参数

Linux 默认配置与 MCU 工程配置参考值面向当前 M2006/C610、CAN ID 1 夹爪，机械碰停零点为 `0 rad`，闭合工作位为 `10 rad`，半开工作位为 `35 rad`，张开工作位为 `60 rad`

位置和速度均使用减速箱输出轴的 `rad`、`rad/s`，`opening_direction=-1` 表示电机原始负方向为张开，回零沿原始正方向运动

| 参数 | 默认值 | 含义 |
| --- | ---: | --- |
| `model` | M2006/C610 | 电机与电调型号 |
| `can_id` | 1 | 物理 CAN ID |
| `current_limit_a` | 10 | 速度环输出电流上限，A |
| `speed_kp` / `speed_ki` / `speed_kd` | 1 / 0 / 0 | 速度环 PID |
| `opening_direction` | -1 | 原始电机坐标中的张开方向 |
| `min_position_rad` / `max_position_rad` | 0 / 100 | 位置目标软限位 |
| `closed_position_rad` | 10 | 闭合工作位 |
| `open_position_rad` | 60 | 张开工作位 |
| 半开位置 | 35 | `(closed + open) / 2`，随配置计算 |
| `position_kp` | 20 | 位置比例系数，1/s |
| `position_tolerance_rad` | 0.005 | 到位容差 |
| `position_speed_rad_s` | 100 | 位置环速度幅值上限 |
| `home_speed_rad_s` | 10 | 回零速度幅值 |
| `stall_speed_rad_s` | 2 | 碰停低速阈值 |
| `home_current_raw` | 2000 | 碰停电流反馈原始值幅值阈值 |
| `home_confirm_ms` | 200 | 连续碰停确认时间 |
| `home_timeout_ms` | 15000 | 等待反馈、寻找零点与退开的总超时 |
| `feedback_timeout_ms` | 100 | 反馈有效期 |
| `backoff_position_rad` | 10 | 回零后退开开度 |
| `backoff_speed_rad_s` | 10 | 退开速度幅值 |

`home_current_raw` 使用电调回传的转矩电流原始值，单位不是 N·m，阈值与电流上限需配合实际机构设置

回零判定同时要求电流幅值达到阈值、速度幅值不高于 `stall_speed_rad_s`，并持续 `home_confirm_ms`，其中低速阈值必须小于回零速度，退开距离必须大于到位容差

位置环采用 `clamp(position_kp × 位置误差, ±position_speed_rad_s)`，速度上限与位置比例共同影响运动速度，当前没有显式梯形加速度规划，实际速度从反馈读取

### 修改参数的位置

| 位置 | 修改方式 |
| --- | --- |
| Linux 源码默认值 | [`linux-cpp/include/gripper/gripper.hpp`](linux-cpp/include/gripper/gripper.hpp) 中的 `gripper::Config` |
| MCU 工程配置 | 在固件自己的初始化模块中定义 `DjiMotorConfig` 与 `GripperConfig`，按本节参数表填写参数；[`assemble/gripper_sdk.c`](mcu/src/product/assemble/gripper_sdk.c) 仅供查阅参考值 |
| Linux 运行时 | `get_config()` 按值取得副本，修改字段，`stop()` 后调用 `apply_config()` |
| MCU 运动配置 | `gripper_get_config()` 取得副本，修改字段，`gripper_stop()` 后调用 `gripper_apply_config()` |
| MCU 电机配置 | 由固件管理 `DjiMotorConfig`，变更型号、ID、电流或速度 PID 后，停止输出并重新初始化电机与夹爪，再执行回零 |
| 达妙终端启动配置 | [`../tools/gripper-tuner/config/m2006-id1.conf`](../tools/gripper-tuner/config/m2006-id1.conf) |
| 达妙终端运行时 | 流程页修改待用参数并应用，会话保存保留已用与待用配置，确认后可更新终端启动配置 |

修改 Linux 默认值后重新构建 Linux SDK，修改 MCU 工程配置后重新编译固件；终端启动配置单独维护，应用待用配置时覆盖当前 Linux SDK 实例，确认调参结果后更新该文件供下次会话预载

Linux `apply_config()` 与 MCU `gripper_apply_config()` 会先校验配置，失败保留原配置；Linux 的型号、ID 或方向变化会使零位失效，MCU 运动配置的方向变化同样需要重新回零，其它运动参数修改保留本次零位

## API

所有 API 在同一控制任务或线程中串行调用，Linux 数据类型位于 `<gripper/gripper.hpp>`，MCU 电机驱动接口位于 `dji_motor.h`，夹爪控制接口位于 `gripper.h`

### Linux C++

夹爪接口与 `CanTransport` 抽象位于 `<gripper/gripper.hpp>`

| API | 作用与返回语义 |
| --- | --- |
| `Gripper(can_interface, config)` | 打开已配置的 SocketCAN 接口，配置或连接失败时抛出异常 |
| `open_damiao_usb2can(serial_port, uart_baud = 921600)` | 打开达妙串口并返回 `unique_ptr<CanTransport>`，声明位于 `<gripper/transport/damiao_usb2can.hpp>` |
| `Gripper(unique_ptr<CanTransport>, config)` | 持有调用方提供的 CAN 传输实现 |
| `~Gripper()` | 已开始输出时尝试停止，释放传输资源 |
| `home_enable(done)` | 接受回零请求，`poll()` 推进，完成回调交付一次结果 |
| `set_position(rad)` | 接受软限位内的位置目标，需要已回零与有效反馈 |
| `close()` | 请求 `closed_position_rad` |
| `half_open()` | 请求闭合与张开工作位的中点，默认 35 rad |
| `open()` | 请求 `open_position_rad` |
| `set_motor_velocity(signed_rad_s)` | 请求原始电机坐标中的有符号速度，未回零也可使用 |
| `stop()` | 清除 PID、撤销目标并提交零电流 |
| `apply_config(config)` | 仅 idle/fault 时原子应用配置，成功进入 idle |
| `get_config()` | 按值返回当前配置 |
| `get_state()` | 按值返回模式、回零阶段、homed、到位状态、目标与最近错误 |
| `get_position()` | 按值返回累计电机位置、夹爪开度和有效标志 |
| `get_feedback()` | 按值返回速度、电流 raw、接收时间、反馈年龄与有效标志 |
| `poll()` | 非阻塞接收可用 CAN 帧并执行一次控制周期 |
| `to_string(Status/Mode/HomePhase)` | 返回状态、模式或回零阶段的文本名称 |

`Gripper` 不可复制，SDK 不创建控制线程，调用方负责持续驱动 `poll()`

### MCU C99

固件直接使用电机驱动和夹爪服务接口，`Gripper`、`DjiMotor` 初始化后保持地址固定，速度控制接口保存电机实例地址

| API | 作用与返回语义 |
| --- | --- |
| `dji_motor_init(motor, config, port)` | 初始化 DJI CAN 电机驱动，不发送 CAN |
| `dji_motor_velocity_interface(motor)` | 取得供夹爪服务使用的速度控制接口 |
| `dji_motor_receive(motor, id, data, size, received_ms, out)` | 解码本电机反馈，成功返回 true，并写入 `VelocityMotorFeedback` |
| `gripper_init(gripper, config, motor_interface)` | 初始化夹爪服务，绑定项目提供的速度电机接口 |
| `gripper_on_feedback(gripper, feedback)` | 交付一份新反馈，不执行 I/O |
| `gripper_home_enable(gripper, done, context)` | 请求回零，控制周期交付一次完成回调 |
| `gripper_set_position(gripper, rad)` | 请求软限位内的位置目标 |
| `gripper_close(gripper)` | 请求闭合工作位，当前配置为 10 rad |
| `gripper_half_open(gripper)` | 请求工作位中点，当前配置为 35 rad |
| `gripper_open(gripper)` | 请求张开工作位，当前配置为 60 rad |
| `gripper_set_motor_velocity(gripper, signed_rad_s)` | 请求原始电机坐标中的有符号速度 |
| `gripper_stop(gripper)` | 清除 PID、撤销目标并提交零电流 |
| `gripper_apply_config(gripper, config)` | 校验并应用运动配置，仅 idle/fault 可用 |
| `gripper_get_config(gripper)` | 按值返回运动配置 |
| `gripper_get_state(gripper, now_ms)` | 按值返回运行状态 |
| `gripper_get_position(gripper, now_ms)` | 按值返回位置与有效标志 |
| `gripper_get_feedback(gripper, now_ms)` | 按值返回反馈与有效标志 |
| `gripper_process(gripper, now_ms)` | 执行一次控制周期，可能发帧和调用完成回调 |
| `gripper_transport_error(gripper)` | 上报通信失败并尝试卸流，结束正在进行的回零 |

### assemble 参考接口

`mcu/src/product/assemble/` 仅演示上述两层的连接方式，不要把它直接纳入项目或作为板级入口，实际项目按自身 HAL、接收队列和任务调度实现装配

| 参考接口 | 演示内容 |
| --- | --- |
| `gripper_sdk_default_config()` | 当前机构的电机与运动参数参考值 |
| `gripper_sdk_init()` | 电机驱动与夹爪服务的初始化顺序 |
| `gripper_sdk_receive()` | 将电机解码反馈交给夹爪服务 |
| `gripper_sdk_apply_config()` | 组合配置校验与状态保留的示例 |
| `gripper_sdk_get_config/get_state/get_position/get_feedback()` | 组合实例的按值读取示例 |

### 周期、状态与停止

- 命令返回 OK 表示目标已接受，位置完成查看 `at_target`，回零完成查看回调结果
- 回零状态依次为等待反馈、寻找、确认碰停、退开，退开结束后才设置 homed 并回调成功
- `get_*` 返回副本，不发帧，读取 `opening_rad` 前检查 `opening_valid`
- `motor_position_rad` 是从本次首帧开始积分的位置，夹爪开度为 `opening_direction × (motor_position - zero)`
- `stop()` / `gripper_stop()` 撤销旧目标并卸流，电机可能继续滑行，正常停止保留本次零位
- 回零中停止会取消该次回零，完成回调收到 `cancelled` / `GRIPPER_CANCELLED`
- 零速度目标仍运行速度环，与卸流停止不同，机械零位目标 0 到位后卸流，非零工作位到位后仍运行速度环
- 运动中或已回零时反馈超时、回零总超时或传输失败进入 fault，停止输出并清除 homed，排除故障后重新回零
- 连接重建或进程重启后重新回零，配置文件不恢复运行零点

两套 SDK 的状态码对应 `ok`、`invalid_argument`、`not_ready`、`busy`、`out_of_range`、`home_timeout`、`feedback_timeout`、`port_error`、`cancelled`，MCU 使用同名 `GRIPPER_` 枚举

## CAN 传输接入

SDK 使用经典 CAN 标准数据帧，数据长度为 8，ID 1–4 使用电流命令 `0x200`，ID 5–8 使用 `0x1FF`，反馈 ID 为 `0x200 + can_id`

单电机 SDK 发送完整四槽电流帧，其它三个槽写零，需要独占该命令组的发送权，默认 ID 1 使用 RX `0x201`、TX `0x200` 第一槽

Linux 可直接使用内置 SocketCAN 构造；应用接入其它传输时继承 `gripper::CanTransport`，通过持有 `unique_ptr<CanTransport>` 的构造函数注入

| 方法 | 契约 |
| --- | --- |
| `send(frame)` | 返回前复制或提交帧，成功返回 true |
| `receive(frame)` | 非阻塞，返回 `frame`、`empty` 或 `error` |
| `now_ms()` | 返回单调毫秒时间 |

`CanFrame.received_ms` 保留传输层读取帧时的时间，与 `now_ms()` 同源，不能在消费旧帧时用当前时间覆盖

MCU 通过 `DjiMotorPortOps.send_standard` 接入 HAL 发送，控制任务按接收顺序调用 `dji_motor_receive()`，解码成功后调用 `gripper_on_feedback()`，再周期调用 `gripper_process()`；CAN 中断负责入队，发送回调需在返回前复制数据或完成发送

达妙串口协议适配器由 Linux SDK 打开，USB 串口波特率与 CAN 侧速率各自配置，运行时使用 `Gripper(open_damiao_usb2can(serial_port), config)`

其他 USB2CAN 及原生 CAN 如已由 Linux 提供 CAN 网络接口，可直接使用 `Gripper(can_interface, config)`，例如 `Gripper("can0", config)`，部署时按 C610 要求配置经典 CAN 1 Mbit/s，只提供私有驱动接口的设备，可通过项目自己的 `CanTransport` 接入
