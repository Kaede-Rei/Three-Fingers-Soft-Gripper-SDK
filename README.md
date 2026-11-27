# Three-Fingers Soft Gripper SDK

M2006/C610 单电机三指夹爪的 Linux 与 MCU 控制接口

| 目录 | 用途 |
| --- | --- |
| [Gripper-SDK](Gripper-SDK/README.md) | Linux C++17 与 MCU C99 SDK，提供回零、位置、工作位与反馈接口 |
| [examples/linux](examples/linux/README.md) | 独立构建的 Linux 示例，覆盖达妙 USB2CAN 串口与 SocketCAN |
| [examples/mcu](examples/mcu/README.md) | 将 MCU SDK 接入现有固件和 XT30(2+2) 转接板 |
| [tools/gripper-tuner](tools/gripper-tuner/README.md) | 使用 SDK 的调参终端，用于整定速度环、回零、工作位与保存会话 |

Linux 应用可通过 SDK 打开达妙串口，或直接打开 Linux 已配置的 SocketCAN 接口，两种连接方式使用同一套夹爪控制 API

从仓库根目录启动调参终端

```bash
# 构建并启动调参终端
./tools/gripper-tuner/run.sh
```
