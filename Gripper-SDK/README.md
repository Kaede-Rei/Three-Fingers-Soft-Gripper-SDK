# Gripper SDK

面向当前 M2006/C610、CAN ID 1 夹爪的控制 SDK，提供回零、位置控制、闭合、半开、张开、速度试验和反馈读取

项目包含独立的 Linux C++17 与 MCU C99 实现，两者不互相包含或链接，可分别接入应用或固件

MCU 将 `components/device` 与 `product/service` 的源码加入现有固件工程，使用工程自己的编译、HAL 和任务调度；`product/assemble` 仅供理解装配关系和查阅参数，不要直接用于项目

## 目录

```text
Gripper-Repos/
├── Gripper-SDK/
│   ├── linux-cpp/             Linux C++17 SDK，控制逻辑、传输抽象与 SocketCAN
│   │   ├── include/gripper/   公共 API 与默认配置
│   │   └── src/               CAN 协议与控制实现
│   └── mcu/                   MCU C99 SDK
│       ├── src/components/device/  DJI 电机协议与速度环
│       ├── src/product/service/    夹爪控制与状态
│       └── src/product/assemble/   装配与参数示例，仅供参考
└── gripper-tuner/             Linux 达妙 USB2CAN 调参终端
```

## 构建

以下命令在仓库根目录执行

Linux SDK 需要 Linux、CMake 3.16 及以上版本、C++17 编译器和系统 SocketCAN 接口，构建目标为 `gripper_linux_cpp`；SDK 包含夹爪控制、`CanTransport` 抽象与 SocketCAN 实现

```bash
cmake -S Gripper-SDK/linux-cpp -B build/linux
cmake --build build/linux
```

MCU 使用固件工程已有的 C99 编译环境，将以下文件加入工程

| 类型 | 路径 |
| --- | --- |
| 电机驱动源码 | `mcu/src/components/device/dji_motor.c` |
| 夹爪服务源码 | `mcu/src/product/service/gripper.c` |
| 头文件搜索目录 | `mcu/src/components/device`、`mcu/src/product/service` |

由固件工程提供 CAN 发送、接收队列、单调毫秒时钟和控制任务，数学函数使用该工具链的标准数学库，GCC 链接时按需添加 `-lm`

`mcu/src/product/assemble/` 是参考装配，不加入上述源码清单；项目自行组织电机与夹爪实例、配置、反馈交付和错误处理，接入顺序见下方 MCU Quick Start

达妙传输由调参终端自行实现，通过自定义 `CanTransport` 注入本仓库的 Linux SDK，启动与菜单操作见 [调参终端 README](../gripper-tuner/README.md)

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
| MCU 工程配置 | 在固件自己的初始化模块中定义 `DjiMotorConfig` 与 `GripperConfig`，按本节参数表和 Quick Start 填写参数；[`assemble/gripper_sdk.c`](mcu/src/product/assemble/gripper_sdk.c) 仅供查阅参考值 |
| Linux 运行时 | `get_config()` 按值取得副本，修改字段，`stop()` 后调用 `apply_config()` |
| MCU 运动配置 | `gripper_get_config()` 取得副本，修改字段，`gripper_stop()` 后调用 `gripper_apply_config()` |
| MCU 电机配置 | 由固件管理 `DjiMotorConfig`，变更型号、ID、电流或速度 PID 后，停止输出并重新初始化电机与夹爪，再执行回零 |
| 达妙终端启动配置 | [`../gripper-tuner/config/m2006-id1.conf`](../gripper-tuner/config/m2006-id1.conf) |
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

## API Quick Start

### Linux：SocketCAN

先在系统中配置并启用 CAN 接口，保存下面代码为 `linux_quick_start.cpp`，构建时链接本仓库的 Linux SDK

示例持续调用 `poll()`，回零成功后依次到闭合 10、半开 35、张开 60，读取状态和反馈，最后卸流退出，Ctrl-C 也会经过停止流程

```cpp
#include <gripper/gripper.hpp>
#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>

namespace {
volatile std::sig_atomic_t interrupted = 0;
void request_stop(int) { interrupted = 1; }
}

int main(int argc, char **argv) {
    using gripper::Status;
    using Clock = std::chrono::steady_clock;
    std::signal(SIGINT, request_stop);
    try {
        gripper::Config cfg;
        gripper::Gripper jaws(argc > 1 ? argv[1] : "can0", cfg);
        auto finish = [&](int code) {
            const auto result = jaws.stop();
            if (result != Status::ok) {
                std::cerr << "stop: " << gripper::to_string(result) << '\n';
                return 1;
            }
            return code;
        };
        auto accepted = [](Status result, const char *operation) {
            if (result == Status::ok) return true;
            std::cerr << operation << ": " << gripper::to_string(result) << '\n';
            return false;
        };
        const auto applied = jaws.get_config();
        std::cout << "closed=" << applied.closed_position_rad
                  << " half=" << (applied.closed_position_rad + applied.open_position_rad) / 2
                  << " open=" << applied.open_position_rad << '\n';

        bool home_done = false;
        Status home_result = Status::not_ready;
        if (!accepted(jaws.home_enable([&](Status result) {
                home_result = result;
                home_done = true;
            }), "home_enable")) return finish(1);

        enum class Step { homing, closing, half_opening, opening };
        Step step = Step::homing;
        auto next = Clock::now();
        auto next_print = next;
        while (!interrupted) {
            const auto result = jaws.poll();
            if (!accepted(result, "poll")) return finish(1);
            const auto state = jaws.get_state();
            const auto position = jaws.get_position();
            const auto feedback = jaws.get_feedback();
            if (Clock::now() >= next_print) {
                std::cout << "mode=" << gripper::to_string(state.mode)
                          << " raw=" << feedback.current_raw
                          << " velocity=" << feedback.velocity_rad_s
                          << " valid=" << feedback.valid;
                if (position.opening_valid) std::cout << " opening=" << position.opening_rad;
                std::cout << '\n';
                next_print = Clock::now() + std::chrono::milliseconds(100);
            }
            if (step == Step::homing && home_done) {
                if (!accepted(home_result, "home callback")) return finish(1);
                if (!accepted(jaws.close(), "close")) return finish(1);
                step = Step::closing;
            } else if (step == Step::closing && state.at_target) {
                if (!accepted(jaws.half_open(), "half_open")) return finish(1);
                step = Step::half_opening;
            } else if (step == Step::half_opening && state.at_target) {
                if (!accepted(jaws.open(), "open")) return finish(1);
                step = Step::opening;
            } else if (step == Step::opening && state.at_target) {
                return finish(0);
            }
            next += std::chrono::milliseconds(1);
            if (next < Clock::now()) next = Clock::now();
            std::this_thread::sleep_until(next);
        }
        return finish(0);
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
```

```bash
c++ -std=c++17 linux_quick_start.cpp \
  -IGripper-SDK/linux-cpp/include build/linux/libgripper_linux_cpp.a \
  -o build/linux_quick_start
```

连接夹爪并确认运动路径后执行 `./build/linux_quick_start can0` 会运行上述运动序列

### MCU：加入现有固件工程

`assemble/` 仅供参考，不要直接使用；下面的接入示例由固件自行持有 `DjiMotor` 与 `Gripper`，直接调用驱动和服务接口

保存为 `mcu_quick_start.c`，按板卡实现声明的 `board_*` 钩子，再由控制任务调用 `gripper_example_run()`，工程中只需加入前述两个源码文件和头文件目录

CAN 中断将标准帧与实际到达时间写入队列，`board_can_pop()` 保证按到达顺序交付；`received_ms` 与 `board_now_ms()` 使用同一单调毫秒时钟，`board_wait_control_tick()` 调度下一次控制周期，示例可采用 1 ms 周期

```c
#include "dji_motor.h"
#include "gripper.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

typedef struct {
    uint16_t id;
    uint8_t data[8];
    size_t size;
    uint32_t received_ms;
} BoardCanRx;

extern bool board_can_send_standard(uint16_t id, const uint8_t data[8]);
extern bool board_can_pop(BoardCanRx *frame);
extern bool board_can_error(void);
extern uint32_t board_now_ms(void);
extern bool board_control_running(void);
extern void board_wait_control_tick(void);

static DjiMotor motor;
static Gripper jaws;
static bool home_done;
static GripperStatus home_result;

static bool send_can(void *context, uint16_t id, const uint8_t data[8]) {
    (void)context;
    return board_can_send_standard(id, data);
}
static void on_home(GripperStatus result, void *context) {
    (void)context;
    home_result = result;
    home_done = true;
}
static int finish(int code) {
    const GripperStatus result = gripper_stop(&jaws);
    if (result != GRIPPER_OK) {
        printf("stop error=%d\n", (int)result);
        return 1;
    }
    return code;
}
static bool accepted(GripperStatus result, const char *operation) {
    if (result == GRIPPER_OK) return true;
    printf("%s error=%d\n", operation, (int)result);
    return false;
}

int gripper_example_run(void) {
    const DjiMotorConfig motor_config = {
        .model = DJI_MOTOR_M2006_C610, .can_id = 1u,
        .current_limit_a = 10.0f,
        .speed_kp = 1.0f, .speed_ki = 0.0f, .speed_kd = 0.0f,
    };
    const GripperConfig motion_config = {
        .opening_direction = -1,
        .min_position_rad = 0.0f, .max_position_rad = 100.0f,
        .closed_position_rad = 10.0f, .open_position_rad = 60.0f,
        .position_kp = 20.0f, .position_tolerance_rad = 0.005f,
        .position_speed_rad_s = 100.0f,
        .home_speed_rad_s = 10.0f, .stall_speed_rad_s = 2.0f,
        .home_current_raw = 2000u, .home_confirm_ms = 200u,
        .home_timeout_ms = 15000u, .feedback_timeout_ms = 100u,
        .backoff_position_rad = 10.0f, .backoff_speed_rad_s = 10.0f,
    };
    const DjiMotorPortOps port = {NULL, send_can};
    if (!dji_motor_init(&motor, &motor_config, port)) return 1;
    if (!accepted(gripper_init(&jaws, &motion_config,
                               dji_motor_velocity_interface(&motor)), "init")) return 1;
    const GripperConfig applied = gripper_get_config(&jaws);
    printf("closed=%g half=%g open=%g\n", applied.closed_position_rad,
           (applied.closed_position_rad + applied.open_position_rad) / 2,
           applied.open_position_rad);
    home_done = false;
    home_result = GRIPPER_NOT_READY;
    if (!accepted(gripper_home_enable(&jaws, on_home, NULL), "home_enable")) return finish(1);

    enum { HOMING, CLOSING, HALF_OPENING, OPENING } step = HOMING;
    uint32_t last_print = board_now_ms();
    while (board_control_running()) {
        if (board_can_error()) {
            const GripperStatus result = gripper_transport_error(&jaws);
            printf("CAN error=%d\n", (int)result);
            return finish(1);
        }
        BoardCanRx frame;
        while (board_can_pop(&frame)) {
            VelocityMotorFeedback feedback;
            if (dji_motor_receive(&motor, frame.id, frame.data, frame.size,
                                  frame.received_ms, &feedback)) {
                gripper_on_feedback(&jaws, &feedback);
            }
        }
        const uint32_t now = board_now_ms();
        if (!accepted(gripper_process(&jaws, now), "process")) return finish(1);
        const GripperStateInfo state = gripper_get_state(&jaws, now);
        const GripperPositionInfo position = gripper_get_position(&jaws, now);
        const GripperFeedback feedback = gripper_get_feedback(&jaws, now);
        if ((uint32_t)(now - last_print) >= 100u) {
            printf("mode=%d raw=%d velocity=%g valid=%d", (int)state.mode,
                   (int)feedback.current_raw, feedback.velocity_rad_s, (int)feedback.valid);
            if (position.opening_valid) printf(" opening=%g", position.opening_rad);
            printf("\n");
            last_print = now;
        }
        if (step == HOMING && home_done) {
            if (!accepted(home_result, "home callback")) return finish(1);
            if (!accepted(gripper_close(&jaws), "close")) return finish(1);
            step = CLOSING;
        } else if (step == CLOSING && state.at_target) {
            if (!accepted(gripper_half_open(&jaws), "half_open")) return finish(1);
            step = HALF_OPENING;
        } else if (step == HALF_OPENING && state.at_target) {
            if (!accepted(gripper_open(&jaws), "open")) return finish(1);
            step = OPENING;
        } else if (step == OPENING && state.at_target) {
            return finish(0);
        }
        board_wait_control_tick();
    }
    return finish(0);
}
```

固件用自身工具链编译这些源码并实现 `board_*`，`printf` 可接入板卡日志输出；接收顺序为 `dji_motor_receive()` 解码、`gripper_on_feedback()` 交付、`gripper_process()` 推进控制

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

调参终端在自己的 [`transport/`](../gripper-tuner/transport/) 目录实现达妙 USB2CAN，通过自定义 `CanTransport` 接入 SDK；厂商串口实现属于终端内部，使用方式见 [调参终端 README](../gripper-tuner/README.md)
