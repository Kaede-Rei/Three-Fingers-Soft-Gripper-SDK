# Linux 夹爪示例

需要 Linux、CMake 3.16 及以上版本和 C++17 编译器，从仓库根目录构建

```bash
# 配置独立示例及其 SDK 依赖
cmake -S examples/linux -B build/gripper-example
# 编译共用的夹爪示例程序
cmake --build build/gripper-example
```

## 达妙 USB2CAN 串口

用 USB 数据线连接达妙 USB2CAN，适配器 CAN 侧连接 C610，电调使用独立电源，适配器的 CAN 侧需事先匹配经典 CAN 1 Mbit/s，USB 串口默认 921600 bit/s，请替换成目标机器上的实际设备路径，例如 `/dev/ttyUSB0` 或对应的 `/dev/serial/by-id/…`

```bash
# 用达妙串口连接 C610 并依次运行回零和工作位动作
./build/gripper-example/gripper_example --damiao /dev/ttyUSB0
```

## SocketCAN

使用能在 Linux 上提供 CAN 网络接口的 USB2CAN 或原生 CAN，确认实际接口名并配置经典 CAN 1 Mbit/s，下例假设 `can0` 初始为关闭状态

```bash
# 配置并启动 1 Mbit/s 的经典 CAN 接口
sudo ip link set can0 up type can bitrate 1000000
# 通过已启用的 SocketCAN 接口运行同一套动作
./build/gripper-example/gripper_example --socketcan can0
```

## 动作与输出

运行后，示例持续调用 `poll()`，回零成功后依次到闭合、半开、张开工作位，默认开度为 10、35、60 rad，控制台显示反馈有效性、速度、电流与有效开度，启动前确认机构行程及默认参数与当前夹爪匹配

每个位置动作最多等待 15 秒，动作结束、超时或收到 Ctrl-C 时请求零电流，运行时若电调 ID 1 已在其他程序的 `0x200` 电流组内，安排同一时刻由一个控制端发送该组命令

应用集成入口见 [SDK 公共接口](../../Gripper-SDK/README.md#linux-c)
