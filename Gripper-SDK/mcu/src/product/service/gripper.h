/** @file
 * @brief 夹爪服务的公共类型、状态与控制接口
 */

#ifndef _gripper_h_
#define _gripper_h_

#include "velocity_motor.h"

#ifdef __cplusplus
extern "C" {
#endif

// ! ========================= 接 口 变 量 / Typedef 声 明 ========================= ! //

/** @brief 夹爪接口的受理结果和运行故障 */
typedef enum {
    GRIPPER_OK, /**< 调用成功 */
    GRIPPER_INVALID_ARGUMENT, /**< 参数不满足接口约束 */
    GRIPPER_NOT_READY, /**< 配置、零位或反馈尚未就绪 */
    GRIPPER_BUSY, /**< 当前模式无法接受操作 */
    GRIPPER_OUT_OF_RANGE, /**< 目标超出允许范围 */
    GRIPPER_HOME_TIMEOUT, /**< 回零过程超时 */
    GRIPPER_FEEDBACK_TIMEOUT, /**< 电机反馈超时 */
    GRIPPER_PORT_ERROR, /**< CAN 收发端口失败 */
    GRIPPER_CANCELLED, /**< 已接受的回零请求被取消 */
} GripperStatus;

/** @brief 夹爪当前的控制模式 */
typedef enum {
    GRIPPER_MODE_IDLE, /**< 等待运动请求 */
    GRIPPER_MODE_VELOCITY, /**< 运行速度控制 */
    GRIPPER_MODE_HOMING, /**< 执行回零 */
    GRIPPER_MODE_POSITION, /**< 跟踪开度目标 */
    GRIPPER_MODE_FAULT, /**< 处于故障状态 */
} GripperMode;

/** @brief 状态快照对调用方报告的回零阶段 */
typedef enum {
    GRIPPER_HOME_PHASE_NONE, /**< 当前未执行回零 */
    GRIPPER_HOME_PHASE_WAITING_FEEDBACK, /**< 等待有效反馈 */
    GRIPPER_HOME_PHASE_SEEKING, /**< 寻找闭合机械零点 */
    GRIPPER_HOME_PHASE_CONFIRMING, /**< 连续确认碰停条件 */
    GRIPPER_HOME_PHASE_BACKOFF, /**< 从机械零点退开 */
} GripperHomePhase;

/** @brief 夹爪服务维护的内部回零状态 */
typedef enum {
    GRIPPER_UNHOMED, /**< 尚未建立机械零点 */
    GRIPPER_HOME_START, /**< 准备卸流并启动回零计时 */
    GRIPPER_HOME_WAIT_FEEDBACK, /**< 等待可用反馈 */
    GRIPPER_HOME_SEEK, /**< 寻找并确认机械零点 */
    GRIPPER_HOME_BACKOFF, /**< 从零点退开至目标开度 */
    GRIPPER_READY, /**< 已完成本次回零 */
} GripperState;

/** @brief 夹爪开度、位置环和回零过程的参数 */
typedef struct {
    int opening_direction;         /**< 电机坐标朝张开为 +1 或 -1，0 表示待确认 */
    float min_position_rad;        /**< 允许下发的最小开度，rad */
    float max_position_rad;        /**< 允许下发的最大开度，rad；0 表示范围待确认 */
    float closed_position_rad;     /**< 闭合工作位，rad */
    float open_position_rad;       /**< 张开工作位，rad；0 表示待确认 */
    float position_kp;             /**< 位置外环比例系数，1/s */
    float position_tolerance_rad;  /**< 位置死区，rad */
    float position_speed_rad_s;    /**< 位置外环速度限幅，rad/s */
    float home_speed_rad_s;        /**< 朝闭合方向找零时的速度幅值，rad/s */
    float stall_speed_rad_s;       /**< 碰停判定速度幅值上限，rad/s */
    uint16_t home_current_raw;     /**< 实测转矩电流原始值幅值阈值，0 表示待确认 */
    uint32_t home_confirm_ms;      /**< 连续命中碰停条件的时长，ms */
    uint32_t home_timeout_ms;      /**< 等待反馈、找零和退开的总时限，ms */
    uint32_t feedback_timeout_ms;  /**< 电机反馈的有效期，ms */
    float backoff_position_rad;    /**< 碰停后朝张开方向退开的距离，rad */
    float backoff_speed_rad_s;     /**< 退开速度幅值，rad/s */
} GripperConfig;

/** @brief 减速箱输出轴位置及回零后开度的按值快照 */
typedef struct {
    float motor_position_rad;      /**< 自本次首帧开始积分的输出轴位置 */
    float opening_rad;             /**< 回零后开度；opening_valid 为 true 时有效 */
    bool motor_valid; /**< 输出轴位置有可用反馈 */
    bool opening_valid; /**< 已回零且反馈有效时开度可用 */
} GripperPositionInfo;

/** @brief 速度、电流、接收时间和有效性的按值快照 */
typedef struct {
    float velocity_rad_s; /**< 原始电机坐标下的输出轴速度，rad/s */
    int16_t current_raw;           /**< 转矩电流反馈原始值，不是 N.m */
    uint32_t received_ms; /**< 最近一次接收的单调时刻，ms */
    uint32_t age_ms; /**< 读取快照时的帧龄，ms */
    bool valid; /**< 反馈存在且帧龄低于有效期 */
} GripperFeedback;

/** @brief 模式、回零进度、运动目标和故障的按值快照 */
typedef struct {
    GripperMode mode; /**< 当前控制模式 */
    GripperHomePhase home_phase; /**< 对外报告的回零阶段 */
    bool homed; /**< 本次机械零位是否建立 */
    bool feedback_valid; /**< 最近反馈是否处于有效期 */
    bool at_target; /**< 位置模式下是否达到目标容差 */
    GripperStatus last_error; /**< 最近记录的控制故障 */
    float target_position_rad; /**< 位置模式的开度目标，rad */
    float target_motor_velocity_rad_s; /**< 速度模式的有符号输出轴目标，rad/s */
} GripperStateInfo;

/**
 * @brief 接收一次已接受回零请求的完成、取消或故障结果
 * @param[in] result 回零成功为 GRIPPER_OK，取消为 GRIPPER_CANCELLED，故障为对应错误
 * @param[in,out] context 发起回零时提供的上下文，由调用方保持有效至结果交付
 * @note 回调由 gripper_process、gripper_stop 或错误处理在当前控制任务内同步调用
 */
typedef void (*GripperHomeDone)(GripperStatus result, void *context);

/** @brief 调用方提供存储，运行状态由服务维护 */
typedef struct {
    GripperConfig config; /**< 当前运动参数副本 */
    VelocityMotorInterface motor; /**< 绑定的速度控制与卸流接口 */
    GripperState state; /**< 内部回零状态 */
    GripperMode mode; /**< 当前控制模式 */
    bool homed; /**< 是否有本次运行的有效零位 */
    GripperStatus last_error; /**< 最近记录的控制故障 */
    VelocityMotorFeedback feedback; /**< 最近一次电机反馈 */
    bool has_feedback; /**< 是否已收到反馈 */
    bool has_tick; /**< 是否存在上一次控制时刻 */
    uint32_t last_tick_ms; /**< 上一次控制周期的单调时刻，ms */
    uint32_t home_started_ms; /**< 回零计时起点，ms */
    uint32_t seek_started_ms; /**< 进入找零阶段的单调时刻，ms */
    bool feedback_interrupted; /**< 反馈交付过程中发现超时断档 */
    bool confirming; /**< 碰停条件正在连续确认 */
    uint32_t confirm_started_ms; /**< 本次连续碰停确认的开始时刻，ms */
    bool stop_detected; /**< 已确认碰停条件并记录机械零点 */
    float zero_position_rad; /**< 机械零位在原始电机坐标中的输出轴位置，rad */
    float target_position_rad; /**< 当前请求的开度目标，rad */
    float target_motor_velocity_rad_s; /**< 当前请求的原始坐标速度目标，rad/s */
    GripperHomeDone home_done; /**< 待交付的回零完成回调 */
    void *home_context; /**< 随回零结果原样传给回调的上下文 */
} Gripper;

// ! ========================= 接 口 函 数 声 明 ========================= ! //

/**
 * @brief 校验运动配置并绑定速度电机接口，初始化为未回零的 idle 模式
 * @param[out] gripper 调用方提供的服务存储，成功时覆盖原状态
 * @param[in] config 调用期间可读的运动配置，成功时按值保存
 * @param[in] motor 已适配的速度与停止接口，context 所指驱动须在服务使用期间保持有效
 * @return 成功返回 GRIPPER_OK，空指针、无效接口或非法配置返回 GRIPPER_INVALID_ARGUMENT
 * @note 初始化不执行 I/O，方向、碰停阈值、位置范围与张开位可为 0 表示未配置，其余控制参数仍需合法
 */
GripperStatus gripper_init(Gripper *gripper, const GripperConfig *config, VelocityMotorInterface motor);

/**
 * @brief 接受空爪回零请求，由后续控制周期执行寻找与退开
 * @param[in,out] gripper 已初始化且非空的服务，调用后旧零位失效并进入 homing
 * @param[in] done 非空的完成回调，完成、取消或故障时交付一次结果
 * @param[in,out] context 回调上下文，可为 NULL，所指对象须存活至结果交付
 * @return 接受返回 GRIPPER_OK，缺少回调返回 GRIPPER_INVALID_ARGUMENT，正在回零返回 GRIPPER_BUSY，回零参数未配置返回 GRIPPER_NOT_READY
 * @note 首次 gripper_process 清电流并开始总超时计时，回零不依赖已知张开位或位置范围
 */
GripperStatus gripper_home_enable(Gripper *gripper, GripperHomeDone done, void *context);

/**
 * @brief 接受软限位内的夹爪开度目标并切换到位置模式
 * @param[in,out] gripper 已初始化且非空的服务，须已回零且具有有效反馈和位置范围
 * @param[in] position_rad 夹爪开度目标，单位为减速箱输出轴 rad
 * @return 接受返回 GRIPPER_OK，非有限目标返回 GRIPPER_INVALID_ARGUMENT，回零中返回 GRIPPER_BUSY，条件不足返回 GRIPPER_NOT_READY，越限返回 GRIPPER_OUT_OF_RANGE
 * @note 请求本身不发帧，到位由位置快照中的 at_target 判断，拒绝目标时保留先前目标
 */
GripperStatus gripper_set_position(Gripper *gripper, float position_rad);

/**
 * @brief 请求配置中的闭合工作位
 * @param[in,out] gripper 已初始化且非空的服务
 * @return 转交 gripper_set_position 的目标接受或错误状态
 * @note 工作位为 closed_position_rad，单位 rad，不必等于机械零点
 */
GripperStatus gripper_close(Gripper *gripper);

/**
 * @brief 请求配置中的张开工作位
 * @param[in,out] gripper 已初始化且非空的服务
 * @return 回零中返回 GRIPPER_BUSY，张开位为 0 返回 GRIPPER_NOT_READY，其余情况返回 gripper_set_position 的状态
 * @note 目标取 open_position_rad，单位 rad
 */
GripperStatus gripper_open(Gripper *gripper);

/**
 * @brief 请求闭合与张开工作位的中点
 * @param[in,out] gripper 已初始化且非空的服务
 * @return 张开位为 0 返回 GRIPPER_NOT_READY，其余情况返回 gripper_set_position 的状态
 * @note 中点按 closed 加张开与闭合差值的一半计算，单位 rad，沿用现有位置控制曲线
 */
GripperStatus gripper_half_open(Gripper *gripper);

/**
 * @brief 接受原始电机坐标中的有符号输出轴速度目标
 * @param[in,out] gripper 已初始化且非空的服务，未回零时也可使用
 * @param[in] signed_rad_s 有符号目标速度，单位 rad/s，0 仍运行速度环
 * @return 接受返回 GRIPPER_OK，非有限值返回 GRIPPER_INVALID_ARGUMENT，回零中返回 GRIPPER_BUSY，fault 或反馈条件不足返回 GRIPPER_NOT_READY
 * @note 目标不乘 opening_direction 且不使用开度软限位，后续 gripper_process 驱动速度环
 */
GripperStatus gripper_set_motor_velocity(Gripper *gripper, float signed_rad_s);

/**
 * @brief 立即请求电机卸流，清除控制目标并进入 idle
 * @param[in,out] gripper 已初始化且非空的服务，其停止接口须仍可调用
 * @return 零输出被接受返回 GRIPPER_OK，提交失败进入 fault 并返回 GRIPPER_PORT_ERROR
 * @note 正常停止保留本次零位，回零中停止使该次零位失效并同步回调 GRIPPER_CANCELLED
 * @note stop 的成功表示零输出提交成功，电机可能继续滑行
 */
GripperStatus gripper_stop(Gripper *gripper);

/**
 * @brief 在 idle 或 fault 中校验并替换运动配置
 * @param[in,out] gripper 已初始化且非空的服务
 * @param[in] config 调用期间可读的运动配置，成功时按值复制
 * @return 成功返回 GRIPPER_OK，非 idle/fault 返回 GRIPPER_BUSY，空指针或非法配置返回 GRIPPER_INVALID_ARGUMENT
 * @note 失败保留原配置，成功进入 idle 并清错误与目标，方向改变使零位失效，其余参数保留零位
 * @note 本接口不发帧，也不修改电机驱动的型号、电流上限或速度 PID
 */
GripperStatus gripper_apply_config(Gripper *gripper, const GripperConfig *config);

/**
 * @brief 按值读取当前运动配置
 * @param[in] gripper 已初始化且非空的服务
 * @return 运动配置副本，修改副本不影响服务
 * @note 不执行 I/O，不包含电机驱动配置
 */
GripperConfig gripper_get_config(const Gripper *gripper);
/**
 * @brief 按值读取控制模式、回零阶段、目标与错误状态
 * @param[in] gripper 已初始化且非空的服务
 * @param[in] now_ms 与反馈同源的当前单调毫秒时间，允许 uint32_t 回绕
 * @return 状态副本，homed 和 at_target 同时要求反馈有效，at_target 仅在位置模式成立
 * @note 位置目标单位 rad，原始电机目标速度单位 rad/s，本接口不发帧
 */
GripperStateInfo gripper_get_state(const Gripper *gripper, uint32_t now_ms);
/**
 * @brief 按值读取累计电机位置与回零后的夹爪开度
 * @param[in] gripper 已初始化且非空的服务
 * @param[in] now_ms 与反馈同源的当前单调毫秒时间，允许 uint32_t 回绕
 * @return 单位为输出轴 rad 的位置副本，分别通过 motor_valid 与 opening_valid 判断有效性
 * @note 未回零时 opening_rad 为 0 且无效，接口不改变状态或发送帧
 */
GripperPositionInfo gripper_get_position(const Gripper *gripper, uint32_t now_ms);
/**
 * @brief 按值读取最新速度、电流原始值与反馈年龄
 * @param[in] gripper 已初始化且非空的服务
 * @param[in] now_ms 与反馈同源的当前单调毫秒时间，允许 uint32_t 回绕
 * @return 速度单位 rad/s，电流为 raw，时间与年龄单位 ms，通过 valid 判断反馈是否仍有效
 * @note current_raw 不是 N·m，本接口不更新反馈或发送帧
 */
GripperFeedback gripper_get_feedback(const Gripper *gripper, uint32_t now_ms);

/**
 * @brief 复制一份新反馈并更新碰停确认与反馈间断状态
 * @param[in,out] gripper 已初始化且非空的服务
 * @param[in] feedback 调用期间有效且非空的输出轴反馈，位置 rad、速度 rad/s、电流 raw、时间 ms
 * @note 按实际接收顺序交付，时间戳与控制周期同源，旧时间戳反馈被忽略
 * @note 数据在调用内复制，不保存 feedback 指针，不执行 I/O，交付本周期新反馈后调用 gripper_process
 */
void gripper_on_feedback(Gripper *gripper, const VelocityMotorFeedback *feedback);

/**
 * @brief 推进一个控制周期，更新反馈故障、回零或运动输出
 * @param[in,out] gripper 已初始化且非空的服务，电机接口及回调上下文须保持有效
 * @param[in] now_ms 与反馈同源的单调毫秒时间，控制周期使用 uint32_t 差值计算并支持回绕
 * @return 本周期正常推进返回 GRIPPER_OK，回零超时、反馈失效或传输失败返回对应错误，fault 中返回保存的错误
 * @pre 同一控制任务串行执行命令、反馈交付和周期处理，持续周期调用本接口
 * @note 可提交电流帧并同步交付回零完成回调，回零成功后进入 idle 并保留有效零位
 */
GripperStatus gripper_process(Gripper *gripper, uint32_t now_ms);

/**
 * @brief 上报传输失败，尝试卸流并使本次零位失效
 * @param[in,out] gripper 已初始化且非空的服务
 * @return GRIPPER_PORT_ERROR，并将服务置为 fault
 * @note 正在回零时同步交付一次错误回调，不负责重建底层连接
 */
GripperStatus gripper_transport_error(Gripper *gripper);

#ifdef __cplusplus
}
#endif
#endif
