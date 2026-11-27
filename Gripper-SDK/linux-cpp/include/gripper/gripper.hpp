/** @file
 * @brief Linux 夹爪控制器的公共类型和传输契约
 */

#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace gripper {

/** @brief SDK 支持的电机与电调组合 */
enum class MotorModel {
    m2006_c610, ///< M2006 电机与 C610 电调
    m3508_c620 ///< M3508 电机与 C620 电调
};
/** @brief 夹爪控制接口的结果与故障码 */
enum class Status {
    ok, ///< 调用成功
    invalid_argument, ///< 参数不满足接口约束
    not_ready, ///< 当前配置、零位或反馈尚不足以接受请求
    busy, ///< 当前模式不允许接受本次请求
    out_of_range, ///< 目标超出位置范围
    home_timeout, ///< 回零过程超时
    feedback_timeout, ///< 反馈超时
    port_error, ///< CAN 收发失败
    cancelled ///< 异步回零已取消
};
/** @brief 夹爪当前执行的运动或故障模式 */
enum class Mode {
    idle, ///< 等待运动请求
    velocity, ///< 运行速度环
    homing, ///< 执行机械回零
    position, ///< 跟踪位置目标
    fault ///< 已进入故障状态
};
/** @brief 回零状态机当前所处的阶段 */
enum class HomePhase {
    none, ///< 当前未执行回零
    waiting_feedback, ///< 等待可用的电调反馈
    seeking, ///< 向闭合机械零点运动
    confirming, ///< 确认低速和碰停电流条件
    backoff ///< 从机械零点退开
};

/**
 * @brief 电机、控制器、工作位与回零参数
 * @note 默认值对应当前 M2006/C610 ID1 夹爪，位置和速度均按减速后的输出轴计量
 */
struct Config {
    MotorModel model = MotorModel::m2006_c610; ///< 电机与电调组合，决定减速比和电流换算
    std::uint8_t can_id = 1; ///< 物理电机 CAN ID，范围 1–8
    float current_limit_a = 10.0f; ///< 速度环输出电流幅值上限，单位 A
    float speed_kp = 1.0f; ///< 速度环比例增益，单位 A/(rad/s)
    float speed_ki = 0.0f; ///< 速度环积分增益，单位 A/rad
    float speed_kd = 0.0f; ///< 速度环微分增益，单位 A/(rad/s²)
    int opening_direction = -1; ///< 张开时原生电机方向，+1 或 -1，0 表示尚未确认
    float min_position_rad = 0.0f; ///< 允许的最小开度，单位 rad
    float max_position_rad = 100.0f; ///< 允许的最大开度，单位 rad，0 表示位置范围未设
    float closed_position_rad = 10.0f; ///< 闭合工作位，单位 rad，可与机械回零点 0 不同
    float open_position_rad = 60.0f; ///< 张开工作位，单位 rad，0 表示尚未确认
    float position_kp = 20.0f; ///< 位置误差到速度目标的比例增益，单位 1/s
    float position_tolerance_rad = 0.005f; ///< 判定位置到达的误差幅值，单位 rad
    float position_speed_rad_s = 100.0f; ///< 位置模式输出的速度目标幅值上限，单位 rad/s
    float home_speed_rad_s = 10.0f; ///< 寻找闭合机械零点时的速度幅值，单位 rad/s
    float stall_speed_rad_s = 2.0f; ///< 碰停判定的速度幅值上限，单位 rad/s，须小于回零速度
    std::uint16_t home_current_raw = 2000; ///< 碰停判定的电调转矩电流原始幅值阈值，0 表示未设
    std::uint32_t home_confirm_ms = 200; ///< 电流与低速条件持续满足的确认时长，单位 ms
    std::uint32_t home_timeout_ms = 15000; ///< 回零全过程的总超时，单位 ms，须小于 2³¹
    std::uint32_t feedback_timeout_ms = 100; ///< 反馈可用的最大帧龄边界，单位 ms，达到边界即失效
    float backoff_position_rad = 10.0f; ///< 碰停设零后向张开方向退开的开度，单位 rad
    float backoff_speed_rad_s = 10.0f; ///< 回零退开阶段的速度幅值，单位 rad/s
};

/** @brief 传输层交付的标准 CAN 数据帧及宿主接收时刻 */
struct CanFrame {
    std::uint16_t id = 0; ///< 标准 CAN ID
    std::array<std::uint8_t, 8> data{ }; ///< CAN 数据区，前 size 个字节有效
    std::uint8_t size = 0; ///< 有效载荷字节数
    std::uint32_t received_ms = 0; ///< 与 CanTransport::now_ms 同源的宿主接收时间，单位 ms
};
/** @brief 非阻塞接收操作的帧、空队列或错误结果 */
enum class ReceiveResult {
    frame, ///< 已交付一帧
    empty, ///< 当前没有可取出的帧
    error ///< 传输失败
};

/**
 * @brief SDK 拥有的 CAN 传输接口
 * @note SDK 从调用方线程串行调用此接口，接收实现应保留入队时刻而非出队时刻
 */
class CanTransport {
public:
    /** @brief 释放派生传输对象持有的资源 */
    virtual ~CanTransport() = default;
    /**
     * @brief 提交一帧 CAN 数据并报告本次发送结果
     * @param[in] frame 待发送帧，引用只在本次调用期间有效
     * @return true 表示传输实现完成本次提交，false 表示失败
     * @note 实现须在返回前消费或复制帧内容，返回成功不表示电机已执行目标
     */
    virtual bool send(const CanFrame& frame) = 0;
    /**
     * @brief 非阻塞取出下一帧已接收数据
     * @param[out] frame 返回 frame 时写入数据及原始宿主接收时间戳
     * @return frame 表示取到一帧，empty 表示当前无帧，error 表示传输失败
     */
    virtual ReceiveResult receive(CanFrame& frame) = 0;
    /**
     * @brief 读取反馈帧和控制计时共同使用的单调时钟
     * @return 以 ms 计的无符号 32 位时刻，按 2³² 自然回绕
     * @note 时间基准必须与 CanFrame::received_ms 一致
     */
    virtual std::uint32_t now_ms() const = 0;
};

/** @brief 按值返回的位置快照，位置单位均为输出轴 rad */
struct PositionInfo {
    float motor_position_rad = 0.0f; ///< 从首个有效编码器样本起累计的输出轴角度
    float opening_rad = 0.0f; ///< 机械零点与张开方向换算后的开度
    bool motor_valid = false; ///< 已有编码器样本且反馈未超时
    bool opening_valid = false; ///< 累计位置有效且已完成本次回零
};
/** @brief 按值返回的速度、电流与反馈新鲜度快照 */
struct Feedback {
    float velocity_rad_s = 0.0f; ///< 原生电机方向下的输出轴速度，单位 rad/s
    std::int16_t current_raw = 0; ///< 电调转矩电流原始值，不是 N·m
    std::uint32_t received_ms = 0; ///< 最近接受帧的宿主接收时间，单位 ms
    std::uint32_t age_ms = 0; ///< 最近接受帧至读取快照时的时长，单位 ms
    bool valid = false; ///< 已接受过反馈且帧龄小于反馈超时
};
/** @brief 按值返回的运行模式、异步进度、目标和错误状态 */
struct StateInfo {
    Mode mode = Mode::idle; ///< 当前控制模式
    HomePhase home_phase = HomePhase::none; ///< 当前回零阶段
    bool homed = false; ///< 本次机械零位是否已建立
    bool feedback_valid = false; ///< 最近反馈是否仍处于有效期
    bool at_target = false; ///< 位置误差是否落入到位容差
    Status last_error = Status::ok; ///< 最近记录的控制错误
    float target_position_rad = 0.0f; ///< 位置模式的开度目标，单位 rad
    float target_motor_velocity_rad_s = 0.0f; ///< 原生电机方向下的输出轴速度目标，单位 rad/s
};

/**
 * @brief 将状态码转为稳定的英文标识
 * @param[in] value 待转换的状态码
 * @return 静态字符串，未识别值返回 unknown
 */
const char* to_string(Status value) noexcept;
/**
 * @brief 将运行模式转为英文标识
 * @param[in] value 待转换的运行模式
 * @return 静态字符串，未识别值返回 unknown
 */
const char* to_string(Mode value) noexcept;
/**
 * @brief 将回零阶段转为英文标识
 * @param[in] value 待转换的回零阶段
 * @return 静态字符串，未识别值返回 unknown
 */
const char* to_string(HomePhase value) noexcept;

/**
 * @brief 由调用方周期驱动的单电机夹爪控制器
 * @note 构造、控制、读取、poll 和析构应由同一调用线程串行执行
 * @note SDK 不创建控制线程，接受运动目标后须持续调用 poll 推进控制与异步状态
 */
class Gripper final {
public:
    /** @brief 回零完成、取消或失败时接收最终状态的回调类型 */
    using HomeDone = std::function<void(Status)>;
    /**
     * @brief 使用 Linux SocketCAN 接口创建夹爪
     * @param[in] can_interface 已由系统配置好的 CAN 网络接口名，例如 can0
     * @param[in] config 电机、控制与工作位配置，构造时复制
     * @throws std::invalid_argument 配置不满足约束
     * @throws std::system_error SocketCAN 接口查询、创建或配置失败
     * @note 构造只打开传输并初始化状态，不启动运动
     */
    Gripper(const std::string& can_interface, const Config& config);
    /**
     * @brief 接管调用方提供的 CAN 传输并创建夹爪
     * @param[in] transport 独占传输所有权，传入后交由夹爪释放
     * @param[in] config 电机、控制与工作位配置，构造时复制
     * @throws std::invalid_argument 传输为空或配置不满足约束
     * @note 传输须满足非阻塞接收和统一接收时钟约定
     */
    Gripper(std::unique_ptr<CanTransport> transport, const Config& config);
    /**
     * @brief 释放控制器与传输，曾发送过输出时先尝试卸流
     * @note 析构中的卸流异常被捕获，运行中的回零可能收到取消回调
     */
    ~Gripper();
    /** @brief 禁止复制控制器及其独占传输 */
    Gripper(const Gripper&) = delete;
    /** @brief 禁止用复制赋值转移控制状态 */
    Gripper& operator=(const Gripper&) = delete;

    /**
     * @brief 接受一次异步回零请求并先发送零电流
     * @param[in] done 非空完成回调，接收成功、取消或故障的最终状态
     * @return ok 表示请求已接受，尚未完成回零；其他值表示参数、就绪、忙碌或传输错误
     * @note 方向和电流阈值须已设置，随后持续 poll 才能完成寻找、确认碰停和退开
     * @note 回调在触发完成、故障或取消的 SDK 调用栈中执行，卸流失败时可在本函数返回前执行
     */
    Status home_enable(HomeDone done);
    /**
     * @brief 接受软限位范围内的异步开度目标
     * @param[in] position_rad 以机械零点为基准的输出轴开度，单位 rad
     * @return ok 表示目标已接受；invalid_argument、busy、not_ready 或 out_of_range 表示请求未接受
     * @note 要求已回零、反馈新鲜且位置范围有效，后续 poll 执行控制，get_state().at_target 表示到位
     * @note 到位后仍处于位置模式，目标为 0 时卸流，非零目标使用零速度闭环
     */
    Status set_position(float position_rad);
    /**
     * @brief 以闭合工作位调用位置接口
     * @return 与 set_position 的接受状态一致
     * @note 默认目标为 10 rad，闭合工作位与机械零点 0 独立
     */
    Status close();
    /**
     * @brief 以张开工作位调用位置接口
     * @return 张开位未大于闭合位时返回 not_ready，否则返回 set_position 的接受状态
     * @note 默认目标为 60 rad，完成状态通过后续 poll 和 get_state 读取
     */
    Status open();
    /**
     * @brief 以闭合与张开工作位的中点调用位置接口
     * @return 张开位未大于闭合位时返回 not_ready，否则返回 set_position 的接受状态
     * @note 目标为 closed + (open - closed) / 2，默认 35 rad
     */
    Status half_open();
    /**
     * @brief 接受原生电机方向下的输出轴速度目标
     * @param[in] signed_rad_s 有符号速度，单位 rad/s，正负对应电机原生转向
     * @return ok 表示已接受；非有限数值返回 invalid_argument，回零中返回 busy，故障或反馈失效返回 not_ready
     * @note 后续 poll 运行带电流限幅的速度 PID，此接口不按开度软限位限制运动
     */
    Status set_motor_velocity(float signed_rad_s);
    /**
     * @brief 立即尝试发送零电流并退出运动模式
     * @return ok 表示卸流成功，port_error 表示传输失败并进入故障
     * @note 卸流不提供机械制动，机构可能滑行；回零中调用会取消回零并回调 cancelled
     * @note 非回零期间成功停止会保留已完成的机械零点
     */
    Status stop();
    /**
     * @brief 在空闲或故障状态校验并替换配置
     * @param[in] config 待应用的完整配置，成功后复制到控制器
     * @return ok 表示已应用，运动中返回 busy，配置无效返回 invalid_argument
     * @note 本函数不自动停止，运动中先调用 stop
     * @note 更改型号、CAN ID 或张开方向会清除回零；型号或 ID 改变还会清除累计角度与反馈
     */
    Status apply_config(const Config& config);
    /**
     * @brief 按值读取当前已应用配置
     * @return 独立配置副本，修改副本不会更改控制器
     */
    Config get_config() const;
    /**
     * @brief 按值读取模式、回零进度、到位标志、目标与最近错误
     * @return 当前状态副本，feedback_valid 按读取时刻重新计算
     * @note 状态推进依赖持续 poll，运动接口返回 ok 只表示目标已接受
     */
    StateInfo get_state() const;
    /**
     * @brief 按值读取输出轴累计角度与机械开度
     * @return 位置副本，单位 rad，使用前分别检查 motor_valid 和 opening_valid
     */
    PositionInfo get_position() const;
    /**
     * @brief 按值读取速度、转矩电流原始值和帧龄
     * @return 反馈副本，速度单位 rad/s，时间单位 ms，valid 按读取时刻重新计算
     * @note current_raw 是电调原始反馈，不是机械转矩 N·m
     */
    Feedback get_feedback() const;
    /**
     * @brief 排空已到达反馈并执行一次控制与状态推进
     * @return ok 表示本轮处理成功，其他状态表示反馈、回零或传输故障
     * @note 由调用方以稳定周期持续调用，周期应满足反馈更新与 feedback_timeout_ms 配置
     * @note 接收层须非阻塞，反馈时间戳须与传输时钟一致，回零完成回调可在本次调用内执行
     */
    Status poll();

private:
    /** @brief 夹爪控制器的传输、状态机与工作数据 */
    struct Impl;
    std::unique_ptr<Impl> impl_; ///< 控制器独占的内部状态
};

} // namespace gripper
