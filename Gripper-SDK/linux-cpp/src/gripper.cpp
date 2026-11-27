/** @file
 * @brief Linux 夹爪控制器与 SocketCAN 传输
 */

#include <gripper/gripper.hpp>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <system_error>
#include <utility>

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

namespace gripper {
namespace {
/** @brief 一整圈的弧度数 */
constexpr double tau = 6.2831853071795864769;
/** @brief 32 位时钟回绕比较的半范围边界 */
constexpr std::uint32_t half_time = 0x80000000u;
/** @brief 控制与反馈有效期使用的单调时钟 */
using Clock = std::chrono::steady_clock;
/** @brief Linux 内核接收时间戳对应的系统时钟 */
using WallClock = std::chrono::system_clock;

/**
 * @brief 将单调时刻压缩为控制器使用的 32 位毫秒计数
 * @param[in] now 待转换时刻，默认读取当前 steady_clock
 * @return 按 2³² 回绕的毫秒值
 */
std::uint32_t clock_ms(Clock::time_point now = Clock::now()) {
    return static_cast<std::uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count());
}

/**
 * @brief 校验电机、电流、位置和回零参数的数值与相互约束
 * @param[in] c 待校验配置
 * @return 全部约束满足时返回 true
 */
bool valid_config(const Config& c) {
    const bool model_ok = c.model == MotorModel::m2006_c610 || c.model == MotorModel::m3508_c620;
    const float max_current = c.model == MotorModel::m2006_c610 ? 10.0f : 20.0f;
    const float fields[] = { c.current_limit_a, c.speed_kp, c.speed_ki, c.speed_kd,
        c.min_position_rad, c.max_position_rad, c.closed_position_rad, c.open_position_rad,
        c.position_kp, c.position_tolerance_rad, c.position_speed_rad_s, c.home_speed_rad_s,
        c.stall_speed_rad_s, c.backoff_position_rad, c.backoff_speed_rad_s };
    for(float value : fields) if(!std::isfinite(value)) return false;
    if(!model_ok || c.can_id < 1 || c.can_id > 8 || c.current_limit_a <= 0 ||
        c.current_limit_a > max_current || c.speed_kp <= 0 || c.speed_ki < 0 || c.speed_kd < 0 ||
        c.opening_direction < -1 || c.opening_direction > 1 || c.min_position_rad < 0 ||
        c.max_position_rad < 0 || c.closed_position_rad < c.min_position_rad ||
        c.open_position_rad < 0 || c.position_kp <= 0 || c.position_tolerance_rad <= 0 ||
        c.position_speed_rad_s <= 0 || c.home_speed_rad_s <= 0 || c.stall_speed_rad_s < 0 ||
        c.stall_speed_rad_s >= c.home_speed_rad_s || c.home_current_raw > 32768 ||
        c.home_confirm_ms == 0 || c.home_timeout_ms <= c.home_confirm_ms ||
        c.home_timeout_ms >= half_time || c.feedback_timeout_ms == 0 ||
        c.feedback_timeout_ms >= c.home_timeout_ms ||
        c.backoff_position_rad <= c.position_tolerance_rad || c.backoff_speed_rad_s <= 0) return false;
    if(c.max_position_rad == 0) {
        return c.min_position_rad == 0 && c.closed_position_rad == 0 && c.open_position_rad == 0;
    }
    return c.max_position_rad > c.min_position_rad && c.closed_position_rad <= c.max_position_rad &&
        (c.open_position_rad == 0 || (c.open_position_rad > c.closed_position_rad &&
            c.open_position_rad <= c.max_position_rad));
}

/**
 * @brief 解码 DJI 反馈中的大端有符号 16 位数值
 * @param[in] p 至少包含两个字节的输入缓冲区
 * @return 解码后的有符号整数
 */
std::int16_t read_s16(const std::uint8_t* p) {
    const int value = static_cast<int>(p[0]) * 256 + p[1];
    return static_cast<std::int16_t>(value >= 32768 ? value - 65536 : value);
}

/** @brief 使用 Linux CAN 网络接口收发标准帧 */
class SocketCan final : public CanTransport {
public:
    /**
     * @brief 打开 SocketCAN 并启用 DJI 标准反馈过滤和内核时间戳
     * @param[in] interface 已配置的 CAN 网络接口名
     * @throws std::system_error 接口查询、套接字创建、过滤器配置或绑定失败
     */
    explicit SocketCan(const std::string& interface) {
        const unsigned int index = ::if_nametoindex(interface.c_str());
        if(!index) throw std::system_error(errno, std::generic_category(), "if_nametoindex");
        fd_ = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
        if(fd_ < 0) throw std::system_error(errno, std::generic_category(), "SocketCAN socket");
        const can_filter filter{ 0x200u, 0x7f0u | CAN_EFF_FLAG | CAN_RTR_FLAG };
        const int timestamps = 1;
        sockaddr_can address{ };
        address.can_family = AF_CAN;
        address.can_ifindex = static_cast<int>(index);
        if(::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) < 0 ||
            ::setsockopt(fd_, SOL_SOCKET, SO_TIMESTAMPNS, &timestamps, sizeof(timestamps)) < 0 ||
            ::bind(fd_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) < 0) {
            const int saved = errno;
            ::close(fd_);
            fd_ = -1;
            throw std::system_error(saved, std::generic_category(), "SocketCAN configure/bind");
        }
    }
    /** @brief 关闭本对象拥有的 CAN 套接字 */
    ~SocketCan() override { if(fd_ >= 0) ::close(fd_); }
    /**
     * @brief 同步提交一帧标准 CAN 数据，系统调用被中断时重试
     * @param[in] value 载荷不超过 8 字节的 CAN 帧
     * @return 写入完整 can_frame 时返回 true
     */
    bool send(const CanFrame& value) override {
        can_frame frame{ };
        frame.can_id = value.id;
        frame.len = value.size;
        std::memcpy(frame.data, value.data.data(), value.size);
        ssize_t count;
        do { count = ::write(fd_, &frame, sizeof(frame)); }
        while(count < 0 && errno == EINTR);
        return count == static_cast<ssize_t>(sizeof(frame));
    }
    /**
     * @brief 非阻塞取出有效的 8 字节标准反馈并转换内核接收时间
     * @param[out] value 成功时写入帧和同源 steady_clock 毫秒时间戳
     * @return frame、empty 或 error，缺少内核时间戳也视为 error
     * @note 扩展帧、远程帧、错误帧和长度不符的帧在内部跳过
     */
    ReceiveResult receive(CanFrame& value) override {
        for(;;) {
            can_frame frame{ };
            alignas(cmsghdr) char control[CMSG_SPACE(sizeof(timespec))]{ };
            iovec io{ &frame, sizeof(frame) };
            msghdr message{ };
            message.msg_iov = &io;
            message.msg_iovlen = 1;
            message.msg_control = control;
            message.msg_controllen = sizeof(control);
            const auto count = ::recvmsg(fd_, &message, MSG_DONTWAIT);
            if(count < 0) {
                if(errno == EINTR) continue;
                return (errno == EAGAIN || errno == EWOULDBLOCK) ? ReceiveResult::empty : ReceiveResult::error;
            }
            if(count != static_cast<ssize_t>(sizeof(frame)) || frame.len != 8 ||
                (frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG))) continue;
            bool timestamp_found = false;
            timespec timestamp{ };
            for(auto* header = CMSG_FIRSTHDR(&message); header; header = CMSG_NXTHDR(&message, header)) {
                if(header->cmsg_level == SOL_SOCKET && header->cmsg_type == SCM_TIMESTAMPNS &&
                    header->cmsg_len >= CMSG_LEN(sizeof(timestamp))) {
                    std::memcpy(&timestamp, CMSG_DATA(header), sizeof(timestamp));
                    timestamp_found = true;
                    break;
                }
            }
            if(!timestamp_found) return ReceiveResult::error;
            const auto wall_now = WallClock::now();
            const auto steady_now = Clock::now();
            const std::chrono::time_point<WallClock, std::chrono::nanoseconds> wall_stamp{
                std::chrono::seconds{timestamp.tv_sec} + std::chrono::nanoseconds{timestamp.tv_nsec}
            };
            const auto received = steady_now + std::chrono::duration_cast<Clock::duration>(wall_stamp - wall_now);
            value.id = static_cast<std::uint16_t>(frame.can_id);
            value.size = 8;
            std::memcpy(value.data.data(), frame.data, 8);
            value.received_ms = clock_ms(std::min(received, steady_now));
            return ReceiveResult::frame;
        }
    }
    /**
     * @brief 读取 SocketCAN 接收时间所对应的控制时钟
     * @return 当前单调毫秒值，按 32 位回绕
     */
    std::uint32_t now_ms() const override { return clock_ms(); }
private:
    int fd_ = -1; ///< 已绑定 Linux CAN 接口的套接字
};

/**
 * @brief 校验配置后创建独占的 SocketCAN 传输对象
 * @param[in] name CAN 网络接口名
 * @param[in] config 待构造夹爪使用的配置
 * @return 新建传输的独占所有权
 * @throws std::invalid_argument 配置无效
 * @throws std::system_error SocketCAN 初始化失败
 */
std::unique_ptr<CanTransport> socket_transport(const std::string& name, const Config& config) {
    if(!valid_config(config)) throw std::invalid_argument("invalid gripper configuration");
    return std::make_unique<SocketCan>(name);
}

} // namespace

/** @brief 将状态码映射为英文标识，未识别值返回 unknown */
const char* to_string(Status value) noexcept {
    switch(value) {
        case Status::ok: return "ok";
        case Status::invalid_argument: return "invalid_argument";
        case Status::not_ready: return "not_ready";
        case Status::busy: return "busy";
        case Status::out_of_range: return "out_of_range";
        case Status::home_timeout: return "home_timeout";
        case Status::feedback_timeout: return "feedback_timeout";
        case Status::port_error: return "port_error";
        case Status::cancelled: return "cancelled";
    }
    return "unknown";
}
/** @brief 将运行模式映射为英文标识，未识别值返回 unknown */
const char* to_string(Mode value) noexcept {
    switch(value) {
        case Mode::idle: return "idle";
        case Mode::velocity: return "velocity";
        case Mode::homing: return "homing";
        case Mode::position: return "position";
        case Mode::fault: return "fault";
    }
    return "unknown";
}
/** @brief 将回零阶段映射为英文标识，未识别值返回 unknown */
const char* to_string(HomePhase value) noexcept {
    switch(value) {
        case HomePhase::none: return "none";
        case HomePhase::waiting_feedback: return "waiting_feedback";
        case HomePhase::seeking: return "seeking";
        case HomePhase::confirming: return "confirming";
        case HomePhase::backoff: return "backoff";
    }
    return "unknown";
}

/** @brief 保存传输、反馈、回零和闭环控制的运行状态 */
struct Gripper::Impl {
    std::unique_ptr<CanTransport> transport; ///< 控制器独占的 CAN 传输实例
    Config config; ///< 当前生效的参数
    StateInfo state; ///< 业务状态与目标
    Feedback feedback; ///< 最近接受的电机反馈
    HomeDone home_done; ///< 尚未交付结果的回零回调
    bool has_angle = false; ///< 是否已收到初始编码器角度
    std::uint16_t last_angle = 0; ///< 上一反馈的单圈编码器值
    std::int64_t ticks = 0; ///< 自首帧起累计的编码器刻度
    double zero_position = 0; ///< 机械零位在原生电机坐标中的位置，rad
    bool has_feedback = false; ///< 是否曾接受有效反馈
    bool has_tick = false; ///< 是否有上一次控制周期时刻
    std::uint32_t last_tick = 0; ///< 上一次控制周期的单调时刻，ms
    std::uint32_t home_started = 0; ///< 回零计时起点，ms
    std::uint32_t seek_started = 0; ///< 开始寻找机械零点的时刻，ms
    std::uint32_t confirm_started = 0; ///< 碰停条件连续确认的起点，ms
    bool stop_detected = false; ///< 是否确认碰停并记录机械零点
    bool output_started = false; ///< 析构时是否需要尝试卸流
    double integral = 0; ///< 速度环积分输出，A
    double previous_error = 0; ///< 上一次速度误差，rad/s
    bool pid_started = false; ///< 是否已有可用的速度环历史样本

    /**
     * @brief 接管传输并保存经校验的初始配置
     * @param[in] port 独占传输所有权
     * @param[in] c 初始配置
     * @throws std::invalid_argument 传输为空或配置无效
     */
    Impl(std::unique_ptr<CanTransport> port, const Config& c) : transport(std::move(port)), config(c) {
        if(!transport || !valid_config(c)) throw std::invalid_argument("invalid gripper configuration/transport");
    }
    /**
     * @brief 获取所选型号的转子至输出轴减速比
     * @return 转子角度除以输出轴角度的比值
     */
    double reduction() const { return config.model == MotorModel::m2006_c610 ? 36.0 : 3591.0 / 187.0; }
    /**
     * @brief 获取电流指令的编码倍率
     * @return 每 A 对应的 CAN 指令整数刻度
     */
    float command_per_a() const { return config.model == MotorModel::m2006_c610 ? 1000.0f : 16384.0f / 20.0f; }
    /**
     * @brief 将累计编码器刻度换算为输出轴角度
     * @return 相对首个有效编码器样本的累计角度，单位 rad
     */
    double motor_position() const { return ticks * tau / 8192.0 / reduction(); }
    /**
     * @brief 按机械零点和张开方向计算开度
     * @return 输出轴开度，单位 rad，有效性另由回零与反馈状态判定
     */
    float opening() const { return static_cast<float>(config.opening_direction * (motor_position() - zero_position)); }
    /**
     * @brief 判断最近已接受反馈在指定时刻是否仍可用
     * @param[in] now 与接收时间同源的当前毫秒值
     * @return 已有反馈且帧龄小于反馈超时时返回 true
     */
    bool fresh(std::uint32_t now) const {
        return has_feedback && static_cast<std::uint32_t>(now - feedback.received_ms) < config.feedback_timeout_ms;
    }
    /**
     * @brief 判断当前模式是否需要持续输出控制
     * @return 速度、回零或位置模式下返回 true
     */
    bool active() const { return state.mode == Mode::velocity || state.mode == Mode::homing || state.mode == Mode::position; }
    /** @brief 清除速度 PID 的积分、历史误差和起始标志 */
    void reset_pid() { integral = 0; previous_error = 0; pid_started = false; }
    /**
     * @brief 将指定电流写入该电机对应的 CAN 电流指令槽
     * @param[in] amps 待编码电流，单位 A，幅值由调用方限制
     * @return 传输接受本次完整 CAN 帧时返回 true
     * @note 同组其他电机的指令槽保持为零
     */
    bool current(float amps) {
        const auto index = config.can_id - 1;
        const auto slot = static_cast<unsigned>(index % 4) * 2;
        const auto raw = static_cast<std::uint16_t>(static_cast<std::int16_t>(std::lround(amps * command_per_a())));
        CanFrame frame;
        frame.id = index < 4 ? 0x200 : 0x1ff;
        frame.size = 8;
        frame.data[slot] = static_cast<std::uint8_t>(raw >> 8);
        frame.data[slot + 1] = static_cast<std::uint8_t>(raw);
        output_started = true;
        return transport->send(frame);
    }
    /**
     * @brief 清除 PID 历史并发送零电流
     * @return 发送成功时返回 true
     */
    bool zero_current() { reset_pid(); return current(0); }
    /**
     * @brief 取走并调用本次回零的完成回调
     * @param[in] result 交给回调的最终状态
     * @note 调用前先清空已存回调，同一次请求只在此处完成一次通知
     */
    void complete(Status result) {
        auto done = std::move(home_done);
        home_done = { };
        if(done) done(result);
    }
    /**
     * @brief 尝试卸流后进入故障并清除回零有效性
     * @param[in] result 本次故障原因
     * @return 最终故障码，卸流失败时改为 port_error
     * @note 若存在回零回调，在当前调用栈中通知该故障
     */
    Status fail(Status result) {
        if(!zero_current()) result = Status::port_error;
        state.mode = Mode::fault;
        state.home_phase = HomePhase::none;
        state.homed = false;
        state.at_target = false;
        state.target_motor_velocity_rad_s = 0;
        state.last_error = result;
        complete(result);
        return result;
    }
    /**
     * @brief 用速度 PID 计算受限电流并立即提交输出
     * @param[in] target 原生电机方向下的输出轴速度目标，单位 rad/s
     * @param[in] dt 距上次控制处理的时长，单位 s
     * @return 输出成功返回 ok，传输失败进入故障并返回 port_error
     */
    Status drive(float target, float dt) {
        state.target_motor_velocity_rad_s = target;
        const double error = static_cast<double>(target) - feedback.velocity_rad_s;
        const double limit = config.current_limit_a;
        const double next_integral = std::clamp(integral + config.speed_ki * error * dt, -limit, limit);
        const double derivative = pid_started && dt > 0 ? (error - previous_error) / dt : 0;
        const double demand = config.speed_kp * error + next_integral + config.speed_kd * derivative;
        if(!current(static_cast<float>(std::clamp(demand, -limit, limit)))) return fail(Status::port_error);
        if(std::abs(demand) <= limit || error * demand <= 0) integral = next_integral;
        previous_error = error;
        pid_started = true;
        return Status::ok;
    }
    /**
     * @brief 接受本电机的新鲜反馈，累计角度并更新回零碰停判定
     * @param[in] frame 保留宿主接收时间的 CAN 帧
     * @param[in] now 当前传输时钟，单位 ms
     * @return 正常或忽略无效帧时返回 ok，运动或已回零后的反馈间断返回故障
     * @note 其他 ID、错误长度、编码器越界、过期或时间倒退的帧不更新反馈
     */
    Status receive(const CanFrame& frame, std::uint32_t now) {
        if(frame.id != 0x200u + config.can_id || frame.size != 8) return Status::ok;
        const unsigned angle = static_cast<unsigned>(frame.data[0]) * 256 + frame.data[1];
        if(angle >= 8192) return Status::ok;
        const auto age = static_cast<std::uint32_t>(now - frame.received_ms);
        if(age >= config.feedback_timeout_ms) return Status::ok;
        if(has_feedback) {
            const auto gap = static_cast<std::uint32_t>(frame.received_ms - feedback.received_ms);
            if(gap >= half_time) return Status::ok;
            const bool moving = state.mode == Mode::velocity || state.mode == Mode::position ||
                (state.mode == Mode::homing && state.home_phase != HomePhase::waiting_feedback);
            if(gap >= config.feedback_timeout_ms && (moving || state.homed)) return fail(Status::feedback_timeout);
        }
        if(has_angle) {
            int delta = static_cast<int>(angle) - last_angle;
            if(delta > 4096) delta -= 8192;
            else if(delta < -4096) delta += 8192;
            ticks += delta;
        }
        has_angle = true;
        last_angle = static_cast<std::uint16_t>(angle);
        feedback.velocity_rad_s = static_cast<float>(read_s16(frame.data.data() + 2) * tau / 60.0 / reduction());
        feedback.current_raw = read_s16(frame.data.data() + 4);
        feedback.received_ms = frame.received_ms;
        has_feedback = true;
        if(state.mode != Mode::homing || stop_detected ||
            (state.home_phase != HomePhase::seeking && state.home_phase != HomePhase::confirming) ||
            static_cast<std::uint32_t>(frame.received_ms - seek_started) >= half_time) return Status::ok;
        const auto magnitude = std::abs(static_cast<int>(feedback.current_raw));
        if(magnitude < config.home_current_raw || std::abs(feedback.velocity_rad_s) > config.stall_speed_rad_s) {
            state.home_phase = HomePhase::seeking;
            return Status::ok;
        }
        if(state.home_phase != HomePhase::confirming) {
            state.home_phase = HomePhase::confirming;
            confirm_started = frame.received_ms;
        }
        if(static_cast<std::uint32_t>(frame.received_ms - confirm_started) >= config.home_confirm_ms) {
            zero_position = motor_position();
            stop_detected = true;
        }
        return Status::ok;
    }
    /**
     * @brief 推进等待反馈、寻找零点、确认碰停与退开状态
     * @param[in] now 当前传输时钟，单位 ms
     * @param[in] dt 本轮控制间隔，单位 s
     * @return 本轮处理状态，完成或故障时在当前调用栈触发回零回调
     */
    Status process_home(std::uint32_t now, float dt) {
        if(static_cast<std::uint32_t>(now - home_started) >= config.home_timeout_ms) return fail(Status::home_timeout);
        if(state.home_phase == HomePhase::waiting_feedback) {
            if(!fresh(now)) return Status::ok;
            state.home_phase = HomePhase::seeking;
            seek_started = now;
            return drive(-config.opening_direction * config.home_speed_rad_s, 0);
        }
        if(!fresh(now)) return fail(Status::feedback_timeout);
        if(state.home_phase != HomePhase::backoff) {
            if(!stop_detected) return drive(-config.opening_direction * config.home_speed_rad_s, dt);
            if(!zero_current()) return fail(Status::port_error);
            state.target_motor_velocity_rad_s = 0;
            state.home_phase = HomePhase::backoff;
            return Status::ok;
        }
        if(opening() < config.backoff_position_rad) {
            return drive(config.opening_direction * config.backoff_speed_rad_s, dt);
        }
        if(!zero_current()) return fail(Status::port_error);
        state.mode = Mode::idle;
        state.home_phase = HomePhase::none;
        state.homed = true;
        state.at_target = false;
        state.target_position_rad = opening();
        state.target_motor_velocity_rad_s = 0;
        state.last_error = Status::ok;
        complete(Status::ok);
        return Status::ok;
    }
    /**
     * @brief 将位置误差转换为限速目标并执行速度闭环
     * @param[in] dt 本轮控制间隔，单位 s
     * @return 电流输出结果或传输故障
     * @note 到位后目标为 0 时卸流，非零目标继续使用零速度闭环
     */
    Status process_position(float dt) {
        const float error = state.target_position_rad - opening();
        state.at_target = std::abs(error) <= config.position_tolerance_rad;
        if(state.at_target) {
            if(state.target_position_rad == 0) {
                state.target_motor_velocity_rad_s = 0;
                return zero_current() ? Status::ok : fail(Status::port_error);
            }
            return drive(0, dt);
        }
        const double speed = std::clamp(static_cast<double>(config.position_kp) * error,
            -static_cast<double>(config.position_speed_rad_s), static_cast<double>(config.position_speed_rad_s));
        return drive(static_cast<float>(config.opening_direction * speed), dt);
    }
};

/** @brief 校验配置并通过 SocketCAN 创建夹爪控制器 */
Gripper::Gripper(const std::string& can_interface, const Config& config)
    : Gripper(socket_transport(can_interface, config), config) {}
/** @brief 接管自定义 CAN 传输并创建夹爪内部状态 */
Gripper::Gripper(std::unique_ptr<CanTransport> transport, const Config& config)
    : impl_(std::make_unique<Impl>(std::move(transport), config)) {}
/** @brief 在曾输出电流时尝试卸流，再释放内部状态与传输 */
Gripper::~Gripper() {
    if(impl_ && impl_->output_started) {
        try { stop(); }
        catch(...) { }
    }
}
/** @brief 保存完成回调并启动等待反馈的异步回零状态 */
Status Gripper::home_enable(HomeDone done) {
    auto& s = *impl_;
    if(!done) return Status::invalid_argument;
    if(s.state.mode == Mode::homing) return Status::busy;
    if(!s.config.opening_direction || !s.config.home_current_raw) return Status::not_ready;
    s.state = { };
    s.state.mode = Mode::homing;
    s.state.home_phase = HomePhase::waiting_feedback;
    s.home_started = s.transport->now_ms();
    s.stop_detected = false;
    s.home_done = std::move(done);
    if(!s.zero_current()) return s.fail(Status::port_error);
    return Status::ok;
}
/** @brief 校验回零、反馈和范围后设置异步开度目标 */
Status Gripper::set_position(float position_rad) {
    auto& s = *impl_;
    if(!std::isfinite(position_rad)) return Status::invalid_argument;
    if(s.state.mode == Mode::homing) return Status::busy;
    if(!s.state.homed || !s.fresh(s.transport->now_ms()) || s.config.max_position_rad <= s.config.min_position_rad) return Status::not_ready;
    if(position_rad < s.config.min_position_rad || position_rad > s.config.max_position_rad) return Status::out_of_range;
    if(s.state.mode != Mode::position) s.reset_pid();
    s.state.mode = Mode::position;
    s.state.target_position_rad = position_rad;
    s.state.at_target = std::abs(position_rad - s.opening()) <= s.config.position_tolerance_rad;
    s.state.last_error = Status::ok;
    return Status::ok;
}
/** @brief 将已配置的闭合工作位交给位置接口 */
Status Gripper::close() { return set_position(impl_->config.closed_position_rad); }
/** @brief 确认张开位有效后将其交给位置接口 */
Status Gripper::open() {
    if(impl_->config.open_position_rad <= impl_->config.closed_position_rad) return Status::not_ready;
    return set_position(impl_->config.open_position_rad);
}
/** @brief 将已配置闭合位与张开位的中点交给位置接口 */
Status Gripper::half_open() {
    const auto& config = impl_->config;
    if(config.open_position_rad <= config.closed_position_rad) return Status::not_ready;
    return set_position(config.closed_position_rad +
        (config.open_position_rad - config.closed_position_rad) * 0.5f);
}
/** @brief 在反馈新鲜且非回零或故障时设置有符号速度目标 */
Status Gripper::set_motor_velocity(float signed_rad_s) {
    auto& s = *impl_;
    if(!std::isfinite(signed_rad_s)) return Status::invalid_argument;
    if(s.state.mode == Mode::homing) return Status::busy;
    if(s.state.mode == Mode::fault || !s.fresh(s.transport->now_ms())) return Status::not_ready;
    if(s.state.mode != Mode::velocity) s.reset_pid();
    s.state.mode = Mode::velocity;
    s.state.at_target = false;
    s.state.target_motor_velocity_rad_s = signed_rad_s;
    s.state.last_error = Status::ok;
    return Status::ok;
}
/** @brief 发送零电流并退出运动，回零中停止时通知取消 */
Status Gripper::stop() {
    auto& s = *impl_;
    const bool homing = s.state.mode == Mode::homing;
    if(!s.zero_current()) return s.fail(Status::port_error);
    s.state.mode = Mode::idle;
    s.state.home_phase = HomePhase::none;
    if(homing) s.state.homed = false;
    s.state.at_target = false;
    s.state.target_motor_velocity_rad_s = 0;
    s.state.last_error = Status::ok;
    if(homing) s.complete(Status::cancelled);
    return Status::ok;
}
/** @brief 在空闲或故障状态替换配置并按坐标变化清除相关状态 */
Status Gripper::apply_config(const Config& config) {
    auto& s = *impl_;
    if(s.state.mode != Mode::idle && s.state.mode != Mode::fault) return Status::busy;
    if(!valid_config(config)) return Status::invalid_argument;
    const bool identity = config.model != s.config.model || config.can_id != s.config.can_id;
    const bool coordinate = identity || config.opening_direction != s.config.opening_direction;
    s.config = config;
    s.reset_pid();
    if(coordinate) {
        s.state.homed = false;
        s.zero_position = 0;
    }
    if(identity) {
        s.has_angle = false;
        s.has_feedback = false;
        s.feedback = { };
        s.ticks = 0;
    }
    s.state.mode = Mode::idle;
    s.state.home_phase = HomePhase::none;
    s.state.at_target = false;
    s.state.target_motor_velocity_rad_s = 0;
    s.state.last_error = Status::ok;
    return Status::ok;
}
/** @brief 返回当前已应用配置的独立副本 */
Config Gripper::get_config() const { return impl_->config; }
/** @brief 复制运行状态并按当前传输时钟更新反馈有效标志 */
StateInfo Gripper::get_state() const {
    auto state = impl_->state;
    state.feedback_valid = impl_->fresh(impl_->transport->now_ms());
    return state;
}
/** @brief 计算累计输出轴位置、机械开度及各自有效标志 */
PositionInfo Gripper::get_position() const {
    const auto& s = *impl_;
    PositionInfo result;
    result.motor_position_rad = static_cast<float>(s.motor_position());
    result.opening_rad = s.opening();
    result.motor_valid = s.has_angle && s.fresh(s.transport->now_ms());
    result.opening_valid = result.motor_valid && s.state.homed;
    return result;
}
/** @brief 复制最近反馈并更新当前帧龄与有效标志 */
Feedback Gripper::get_feedback() const {
    auto feedback = impl_->feedback;
    feedback.age_ms = impl_->has_feedback ? static_cast<std::uint32_t>(impl_->transport->now_ms() - feedback.received_ms) : 0;
    feedback.valid = impl_->fresh(impl_->transport->now_ms());
    return feedback;
}
/** @brief 处理全部已到达反馈并推进一次回零、速度或位置控制 */
Status Gripper::poll() {
    auto& s = *impl_;
    for(;;) {
        CanFrame frame;
        const auto result = s.transport->receive(frame);
        if(result == ReceiveResult::empty) break;
        if(result == ReceiveResult::error) return s.fail(Status::port_error);
        const auto status = s.receive(frame, s.transport->now_ms());
        if(status != Status::ok) return status;
    }
    const auto now = s.transport->now_ms();
    const float dt = s.has_tick ? static_cast<std::uint32_t>(now - s.last_tick) * 0.001f : 0;
    s.last_tick = now;
    s.has_tick = true;
    if(s.state.mode == Mode::homing) return s.process_home(now, dt);
    if((s.active() || s.state.homed) && !s.fresh(now)) return s.fail(Status::feedback_timeout);
    if(s.state.mode == Mode::velocity) return s.drive(s.state.target_motor_velocity_rad_s, dt);
    if(s.state.mode == Mode::position) return s.process_position(dt);
    return s.state.mode == Mode::fault ? s.state.last_error : Status::ok;
}

} // namespace gripper
