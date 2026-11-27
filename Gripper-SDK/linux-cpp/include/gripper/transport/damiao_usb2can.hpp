/** @file
 * @brief 达妙串口 USB2CAN 的公共创建接口
 */

#pragma once

#include <gripper/gripper.hpp>

namespace gripper {

/**
 * @brief 打开使用达妙串口协议的 USB2CAN 适配器
 * @param[in] serial_port Linux 串口路径，例如 /dev/ttyUSB0
 * @param[in] uart_baud USB 串口波特率，单位 bit/s，默认 921600
 * @return 持有串口和接收线程的传输对象，可移交给 Gripper
 * @throws std::runtime_error 波特率不支持或串口无法打开、独占或配置
 * @throws std::system_error 接收线程无法创建
 * @note 使用 raw 8N1 且关闭流控，CAN 侧速率由适配器配置
 * @note 收发采用经典 CAN 标准数据帧，接收时间戳与传输的 now_ms 同源
 */
std::unique_ptr<CanTransport> open_damiao_usb2can(
    const std::string& serial_port, std::uint32_t uart_baud = 921600);

} // namespace gripper
