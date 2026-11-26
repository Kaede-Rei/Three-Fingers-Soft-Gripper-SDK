# Gripper Repo

M2006/C610 单电机夹爪的控制 SDK 与 Linux 调参终端

| 目录 | 用途 |
| --- | --- |
| [`Gripper-SDK/`](Gripper-SDK/README.md) | 独立的 Linux C++17 与 MCU C99 SDK，提供回零、位置、闭合、半开、张开与反馈读取 |
| [`gripper-tuner/`](gripper-tuner/README.md) | 通过达妙 USB2CAN 调整速度环、回零、位置和工作位参数，保存会话与可复用配置 |

Linux SDK 提供夹爪控制、`CanTransport` 抽象与 SocketCAN，使用 Linux、CMake 3.16 及以上版本、C++17 编译器和系统 SocketCAN 接口

调参终端在自己的 `transport/` 目录实现达妙 USB2CAN 串口传输，通过 `CanTransport` 接入 SDK，另使用系统 Threads/POSIX 接口；全部源码随本仓库提供

MCU 使用现有固件工程的构建系统，直接添加电机驱动和夹爪服务源码；`mcu/src/product/assemble/` 仅供参考，不要直接用于项目，接入顺序与 API 见 [SDK README](Gripper-SDK/README.md)

## Quick Start

在仓库根目录启动调参终端

```bash
./gripper-tuner/run.sh
```

终端预载默认配置，选择设备连接后按七步流程操作；应用参数与启动运动分别确认

首次使用先阅读 [调参终端使用说明](gripper-tuner/README.md)，接入应用或固件时使用 [SDK API 与 Quick Start](Gripper-SDK/README.md)

只查看帮助或枚举串口时使用

```bash
./gripper-tuner/run.sh --help
./gripper-tuner/run.sh --list-ports
```
