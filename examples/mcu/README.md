# MCU 固件接入

将 XT30(2+2) 转 GH1.25 + XT30 接法用于 MCU 板的 CAN 总线，按手上的转接板和目标板资料确认插接方向、电源来源，以及 CAN_H、CAN_L、V+、GND 的实际针脚，C610 侧 GH1.25 连接 CAN，XT30 连接额定 24 V 电源，总线两端按拓扑设置终端电阻

## 编译与初始化

1. 将 [dji_motor.c](../../Gripper-SDK/mcu/src/components/device/dji_motor.c) 和 [gripper.c](../../Gripper-SDK/mcu/src/product/service/gripper.c) 加入现有 C99 固件工程，头文件搜索路径加入对应的 `components/device` 和 `product/service` 目录
2. 在目标板初始化经典 CAN 1 Mbit/s 和收发器，当前夹爪使用 M2006/C610、物理 ID 1、标准数据帧 DLC 8，命令为 `0x200` 第一槽，反馈为 `0x201`
3. 在固定地址初始化 `DjiMotor`，通过 `DjiMotorPortOps.send_standard` 注入板级 CAN 发送函数，回调返回前完成提交或复制全部 8 个数据字节，调用 `dji_motor_velocity_interface()` 获得电机接口并传给 `gripper_init()`，配置字段与初始值见 [SDK 默认配置](../../Gripper-SDK/README.md#默认配置与参数)

## 控制任务

1. 在 CAN 接收中断或驱动回调中，按到达顺序将标准数据帧和实际接收时刻入队，同一单调毫秒时钟同时供接收时间戳与控制任务使用
2. 在控制任务中先取出反馈，调用 `dji_motor_receive()` 解码，返回 `true` 后调用 `gripper_on_feedback()`，再用当前时间推进 `gripper_process()`，可从约 1 ms 的控制周期开始
3. 有效反馈到达后请求 `gripper_home_enable()`，通过完成回调判断回零结果，随后调用 `gripper_close()`、`gripper_half_open()` 或 `gripper_open()`，从 `gripper_get_state()` 的 `at_target` 判断到位，停止时调用 `gripper_stop()`，板级通信失败时调用 `gripper_transport_error()`

默认发送实现填写完整的 `0x200` 电流帧，其余三槽为零，若目标板已经用这个组帧控制其他电机，由固件统一安排组帧发送，避免两个控制端覆盖同组电流

现有 [MCU API](../../Gripper-SDK/README.md#mcu-c99) 包含调用约定和返回值
