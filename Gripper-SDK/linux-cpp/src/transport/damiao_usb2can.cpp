/** @file
 * @brief 达妙串口报文收发与反馈时间戳实现
 */

#include <gripper/transport/damiao_usb2can.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <deque>
#include <mutex>
#include <stdexcept>
#include <thread>

#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace gripper {
namespace {
/** @brief 接收时间戳和发送期限共用的单调时钟 */
using Clock = std::chrono::steady_clock;
/** @brief 一份达妙接收报文的固定长度，单位字节 */
constexpr std::size_t rx_packet_size = 16;
/** @brief 尚未交付给 SDK 的完整帧数量上限 */
constexpr std::size_t queue_limit = 1024;

/**
 * @brief 读取达妙接收与 SDK 反馈新鲜度共用的单调时钟
 * @return 按 32 位回绕的宿主毫秒值
 */
std::uint32_t clock_ms() {
    return static_cast<std::uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
        Clock::now().time_since_epoch()).count());
}

/**
 * @brief 用当前 errno 构造串口操作异常
 * @param[in] operation 失败操作及其设备上下文
 * @throws std::runtime_error 始终抛出包含操作与系统错误文本的异常
 */
[[noreturn]] void serial_error(const std::string& operation) {
    const int saved = errno;
    throw std::runtime_error(operation + ": " + std::strerror(saved));
}

/**
 * @brief 将 UART 波特率转换为当前平台支持的 termios 常量
 * @param[in] baudrate UART 波特率，单位 bit/s
 * @return 可传给 cfsetispeed 和 cfsetospeed 的速率常量
 * @throws std::runtime_error 当前平台未提供该波特率
 */
speed_t serial_speed(std::uint32_t baudrate) {
    switch(baudrate) {
    case 50: return B50;
    case 75: return B75;
    case 110: return B110;
    case 134: return B134;
    case 150: return B150;
    case 200: return B200;
    case 300: return B300;
    case 600: return B600;
    case 1200: return B1200;
    case 1800: return B1800;
    case 2400: return B2400;
    case 4800: return B4800;
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
#ifdef B57600
    case 57600: return B57600;
#endif
#ifdef B115200
    case 115200: return B115200;
#endif
#ifdef B230400
    case 230400: return B230400;
#endif
#ifdef B460800
    case 460800: return B460800;
#endif
#ifdef B500000
    case 500000: return B500000;
#endif
#ifdef B576000
    case 576000: return B576000;
#endif
#ifdef B921600
    case 921600: return B921600;
#endif
#ifdef B1000000
    case 1000000: return B1000000;
#endif
#ifdef B1152000
    case 1152000: return B1152000;
#endif
#ifdef B1500000
    case 1500000: return B1500000;
#endif
#ifdef B2000000
    case 2000000: return B2000000;
#endif
#ifdef B2500000
    case 2500000: return B2500000;
#endif
#ifdef B3000000
    case 3000000: return B3000000;
#endif
#ifdef B3500000
    case 3500000: return B3500000;
#endif
#ifdef B4000000
    case 4000000: return B4000000;
#endif
    default: throw std::runtime_error("Unsupported serial baudrate: " + std::to_string(baudrate));
    }
}

/**
 * @brief 解除本对象已取得的串口独占并关闭描述符
 * @param[in] fd 本对象拥有的串口描述符，负值时不处理
 */
void close_serial(int fd) noexcept {
    if(fd < 0) return;
    (void)::ioctl(fd, TIOCNXCL);
    (void)::close(fd);
}

/**
 * @brief 非阻塞独占打开串口，配置 raw 8N1 并清空收发缓存
 * @param[in] path 串口设备完整路径
 * @param[in] baudrate UART 波特率，单位 bit/s
 * @return 已配置且归调用方所有的串口描述符
 * @throws std::runtime_error 速率不支持或任一打开、独占、配置操作失败
 * @note 失败清理只解除本次已成功取得的独占，不更改其他持有者的独占状态
 */
int open_serial(const std::string& path, std::uint32_t baudrate) {
    const auto speed = serial_speed(baudrate);
    const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if(fd < 0) serial_error("open(" + path + ")");
    bool acquired_exclusive = false;
    try {
        if(::flock(fd, LOCK_EX | LOCK_NB) < 0) serial_error("flock(" + path + ")");
        if(::ioctl(fd, TIOCEXCL) < 0) serial_error("TIOCEXCL(" + path + ")");
        acquired_exclusive = true;
        termios settings{};
        if(::tcgetattr(fd, &settings) < 0) serial_error("tcgetattr(" + path + ")");
        ::cfmakeraw(&settings);
        settings.c_cflag &= static_cast<tcflag_t>(~(CSIZE | PARENB | PARODD | CSTOPB | CRTSCTS));
        settings.c_cflag |= static_cast<tcflag_t>(CS8 | CLOCAL | CREAD);
        settings.c_iflag &= static_cast<tcflag_t>(~(IXON | IXOFF | IXANY));
        settings.c_cc[VMIN] = 0;
        settings.c_cc[VTIME] = 0;
        if(::cfsetispeed(&settings, speed) < 0 || ::cfsetospeed(&settings, speed) < 0)
            serial_error("cfsetspeed(" + path + ")");
        if(::tcsetattr(fd, TCSANOW, &settings) < 0) serial_error("tcsetattr(" + path + ")");
        if(::tcflush(fd, TCIOFLUSH) < 0) serial_error("tcflush(" + path + ")");
    } catch(...) {
        if(acquired_exclusive) (void)::ioctl(fd, TIOCNXCL);
        (void)::close(fd);
        throw;
    }
    return fd;
}

/**
 * @brief 从协议字节流解码小端 32 位整数
 * @param[in] value 至少包含四个字节的输入区
 * @return 解码后的无符号整数
 */
std::uint32_t read_le32(const std::uint8_t* value) {
    return static_cast<std::uint32_t>(value[0]) |
        static_cast<std::uint32_t>(value[1]) << 8 |
        static_cast<std::uint32_t>(value[2]) << 16 |
        static_cast<std::uint32_t>(value[3]) << 24;
}

/**
 * @brief 将 32 位整数按小端顺序写入协议报文
 * @param[out] output 至少可写入四个字节的输出区
 * @param[in] value 待编码的无符号整数
 */
void write_le32(std::uint8_t* output, std::uint32_t value) {
    for(unsigned i = 0; i < 4; ++i) output[i] = static_cast<std::uint8_t>(value >> (8 * i));
}
/**
 * @brief 达妙 USB2CAN 标准数据帧传输
 * @note 独立线程接收串口字节，控制线程串行调用 send、receive 和 now_ms
 * @note 接收时间记录首字节被宿主读取的时刻，与 now_ms 使用同一 steady_clock
 */
class DamiaoUsb2CanTransport final : public gripper::CanTransport {
public:
    /**
     * @brief 独占打开串口并启动达妙协议接收线程
     * @param[in] serial_port Linux 串口完整路径，例如 /dev/ttyACM0
     * @param[in] baudrate UART 波特率，单位 bit/s
     * @throws std::runtime_error 波特率不支持或串口无法打开、独占或配置
     * @throws std::system_error 接收线程无法创建
     * @note 串口使用 raw 8N1、无软硬件流控，打开时清空收发缓存，不设置适配器 CAN 侧速率
     */
    explicit DamiaoUsb2CanTransport(const std::string& serial_port,
        std::uint32_t baudrate);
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
    /** @brief 串口和后台接收线程持有的状态 */
    struct Impl;
    std::unique_ptr<Impl> impl_; ///< 串口和接收缓冲的独占状态
};

/** @brief 管理串口所有权、报文分片和跨线程反馈队列 */
struct DamiaoUsb2CanTransport::Impl {
    /** @brief 附有宿主读取时间的单个串口字节 */
    struct Byte {
        std::uint8_t value; ///< 串口字节值
        std::uint32_t received_ms; ///< 读取该字节的单调毫秒时刻
    };
    int fd = -1; ///< 独占打开的串口描述符
    std::atomic<bool> stopping{false}; ///< 通知接收线程退出
    std::atomic<bool> failed{false}; ///< 传输失败后保持置位
    std::thread reader; ///< 读取并解析串口反馈的后台线程
    std::mutex queue_mutex; ///< 保护完整帧队列
    std::deque<CanFrame> frames; ///< 按接收顺序等待控制线程取出的完整帧
    std::deque<Byte> pending; ///< 由接收线程持有的原始报文分片

    /**
     * @brief 独占打开串口并创建协议接收线程
     * @param[in] path 串口设备完整路径
     * @param[in] baudrate UART 波特率，单位 bit/s
     * @throws std::runtime_error 串口初始化失败
     * @throws std::system_error 接收线程无法创建
     */
    Impl(const std::string& path, std::uint32_t baudrate) : fd(open_serial(path, baudrate)) {
        try { reader = std::thread(/** @brief 在后台持续读取并解析达妙反馈 */[this] { read_loop(); }); }
        catch(...) { close_serial(fd); fd = -1; throw; }
    }
    /** @brief 通知接收线程退出，等待其结束后释放串口 */
    ~Impl() {
        stopping = true;
        if(reader.joinable()) reader.join();
        close_serial(fd);
    }

    /**
     * @brief 从分片缓存提取 16 字节标准数据帧并送入有界队列
     * @note 无效候选逐字节丢弃以重新同步，完整帧保留首字节的宿主读取时间
     * @note 队列满时锁定传输错误，避免丢失反馈后继续累计位置
     */
    void parse() {
        while(pending.size() >= rx_packet_size) {
            std::array<std::uint8_t, rx_packet_size> packet{};
            for(std::size_t i = 0; i < packet.size(); ++i) packet[i] = pending[i].value;
            const auto id = read_le32(packet.data() + 3);
            if(packet[0] != 0xaa || packet[1] != 0x11 || (packet[2] & 0xc0) != 0 ||
                packet[2] > 8 || id > 0x7ff || packet[15] != 0x55) {
                pending.pop_front();
                continue;
            }
            CanFrame frame{};
            frame.id = static_cast<std::uint16_t>(id);
            frame.size = packet[2];
            frame.received_ms = pending.front().received_ms;
            std::copy_n(packet.begin() + 7, frame.data.size(), frame.data.begin());
            for(std::size_t i = 0; i < rx_packet_size; ++i) pending.pop_front();
            std::lock_guard<std::mutex> lock(queue_mutex);
            // 丢失编码器反馈后不能继续信任累计位置
            if(frames.size() >= queue_limit) { failed = true; return; }
            frames.push_back(frame);
        }
    }

    /**
     * @brief 以约 2 ms 的 poll 等待收取串口字节并推进分片解析
     * @note 每批正数读取完成时记录宿主时间，断连、系统错误或内部异常会锁定传输失败
     */
    void read_loop() noexcept {
        try {
            while(!stopping && !failed) {
                pollfd descriptor{fd, POLLIN, 0};
                const int ready = ::poll(&descriptor, 1, 2);
                if(ready < 0) {
                    if(errno == EINTR) continue;
                    failed = true; break;
                }
                if(descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) { failed = true; break; }
                if(ready == 0 || !(descriptor.revents & POLLIN)) continue;
                while(!stopping && !failed) {
                    std::array<std::uint8_t, 512> buffer{};
                    const auto count = ::read(fd, buffer.data(), buffer.size());
                    if(count > 0) {
                        const auto received_ms = clock_ms();
                        for(ssize_t i = 0; i < count; ++i)
                            pending.push_back({buffer[static_cast<std::size_t>(i)], received_ms});
                        parse();
                    } else if(count == 0 || errno == EAGAIN || errno == EWOULDBLOCK) break;
                    else if(errno != EINTR) { failed = true; break; }
                }
            }
        } catch(...) { failed = true; }
    }

    /**
     * @brief 编码固定 30 字节发送包并在 100 ms 写入期限内处理部分写入
     * @param[in] frame 标准 CAN 数据帧，ID 不大于 0x7ff、DLC 不大于 8
     * @return 全包写入时返回 true，其余情况返回 false
     * @note 参数无效直接拒绝，写入错误或超时会锁定传输失败
     */
    bool write_frame(const CanFrame& frame) {
        if(failed || stopping || frame.id > 0x7ff || frame.size > 8) return false;
        std::array<std::uint8_t, 30> packet{};
        packet[0] = 0x55; packet[1] = 0xaa; packet[2] = 0x1e; packet[3] = 0x03;
        write_le32(packet.data() + 4, 1);
        write_le32(packet.data() + 8, 10);
        write_le32(packet.data() + 13, frame.id);
        packet[18] = frame.size;
        std::copy(frame.data.begin(), frame.data.end(), packet.begin() + 21);
        const auto deadline = Clock::now() + std::chrono::milliseconds(100);
        std::size_t written = 0;
        while(written < packet.size() && !failed && !stopping) {
            if(Clock::now() >= deadline) break;
            const auto count = ::write(fd, packet.data() + written, packet.size() - written);
            if(count > 0) { written += static_cast<std::size_t>(count); continue; }
            if(count < 0 && errno == EINTR) continue;
            if(count < 0 && errno != EAGAIN && errno != EWOULDBLOCK) break;
            const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
            if(remaining <= 0) break;
            pollfd descriptor{fd, POLLOUT, 0};
            const int ready = ::poll(&descriptor, 1, static_cast<int>(remaining));
            if(ready < 0 && errno == EINTR) continue;
            if(ready <= 0 || (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL))) break;
        }
        if(written == packet.size()) return true;
        failed = true;
        return false;
    }
};

/** @brief 创建拥有串口、接收线程与反馈队列的达妙传输状态 */
DamiaoUsb2CanTransport::DamiaoUsb2CanTransport(const std::string& serial_port, std::uint32_t baudrate)
    : impl_(std::make_unique<Impl>(serial_port, baudrate)) {}

/** @brief 释放内部状态并等待接收线程关闭串口 */
DamiaoUsb2CanTransport::~DamiaoUsb2CanTransport() = default;

/** @brief 直接编码并写入一帧达妙 CAN 发送报文 */
bool DamiaoUsb2CanTransport::send(const CanFrame& frame) {
    return impl_->write_frame(frame);
}

/** @brief 优先报告传输错误，否则非阻塞取出队首反馈 */
ReceiveResult DamiaoUsb2CanTransport::receive(CanFrame& frame) {
    if(impl_->failed) return ReceiveResult::error;
    std::lock_guard<std::mutex> lock(impl_->queue_mutex);
    if(impl_->failed) return ReceiveResult::error;
    if(impl_->frames.empty()) return ReceiveResult::empty;
    frame = impl_->frames.front();
    impl_->frames.pop_front();
    return ReceiveResult::frame;
}

/** @brief 返回与接收字节时间戳同源的单调毫秒值 */
std::uint32_t DamiaoUsb2CanTransport::now_ms() const {
    return clock_ms();
}

} // namespace

/** @brief 创建并返回达妙串口传输实例 */
std::unique_ptr<CanTransport> open_damiao_usb2can(
    const std::string& serial_port, std::uint32_t uart_baud) {
    return std::make_unique<DamiaoUsb2CanTransport>(serial_port, uart_baud);
}

} // namespace gripper
