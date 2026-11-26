#pragma once

#include <gripper/gripper.hpp>

#include <cstdint>
#include <memory>
#include <string>

namespace gripper_tuner {

/**
 * @brief 整定工具使用的达妙 USB2CAN 标准数据帧传输
 * @note 独立线程接收串口字节，控制线程串行调用 send、receive 和 now_ms
 * @note 接收时间记录首字节被宿主读取的时刻，与 now_ms 使用同一 steady_clock
 */
class DamiaoUsb2CanTransport final : public gripper::CanTransport {
public:
    /**
     * @brief 独占打开串口并启动达妙协议接收线程
     * @param[in] serial_port Linux 串口完整路径，例如 /dev/ttyACM0
     * @param[in] baudrate UART 波特率，单位 bit/s，默认 921600
     * @throws std::runtime_error 波特率不支持，串口打开、独占、配置或接收线程创建失败
     * @note 串口使用 raw 8N1、无软硬件流控，打开时清空收发缓存，不设置适配器 CAN 侧速率
     */
    explicit DamiaoUsb2CanTransport(const std::string& serial_port,
        std::uint32_t baudrate = 921600);
    /** @brief 停止并 join 接收线程，然后解除串口独占并关闭描述符 */
    ~DamiaoUsb2CanTransport() override;
    /** @brief 禁止复制串口所有权、接收线程和缓存 */
    DamiaoUsb2CanTransport(const DamiaoUsb2CanTransport&) = delete;
    /** @brief 禁止通过复制赋值共享串口和接收状态 */
    DamiaoUsb2CanTransport& operator=(const DamiaoUsb2CanTransport&) = delete;

    /**
     * @brief 将标准 CAN 数据帧编码为 30 字节达妙报文并直接写入串口
     * @param[in] frame 标准 ID 不大于 0x7ff、DLC 不大于 8 的 CAN 帧
     * @return 完整写入 30 字节返回 true，参数无效、传输失败或超时返回 false
     * @note 无延迟发送队列，部分写入的等待期限为 100 ms，发送成功表示宿主串口写入完成
     */
    bool send(const gripper::CanFrame& frame) override;
    /**
     * @brief 非阻塞取出下一帧已解析数据，保留入队前的宿主接收时间
     * @param[out] frame 返回 frame 时写入帧，empty 或 error 时保持原内容
     * @return frame 表示成功出队，empty 表示暂时无帧，error 表示传输已失败
     * @note 断连、接收异常或 1024 帧队列溢出后持续返回 error，需重新构造传输
     */
    gripper::ReceiveResult receive(gripper::CanFrame& frame) override;
    /**
     * @brief 读取接收时间戳所使用的单调时钟
     * @return 单位为 ms 的 32 位时刻，按 2³² 自然回绕
     */
    std::uint32_t now_ms() const override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace gripper_tuner
