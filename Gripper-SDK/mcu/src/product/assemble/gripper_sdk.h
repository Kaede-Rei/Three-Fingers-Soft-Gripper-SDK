/** @file
 * @brief MCU 参考装配的类型和接口
 */

/*
 * 仅供理解驱动、夹爪服务的装配关系与默认参数参考
 * 请勿将本文件直接纳入项目构建或直接使用其装配入口
 * 实际项目自行适配 HAL、控制调度与错误处理
 */

#ifndef _gripper_sdk_h_
#define _gripper_sdk_h_

#include "dji_motor.h"
#include "gripper.h"

#ifdef __cplusplus
extern "C" {
#endif

// ! ========================= 接 口 变 量 / Typedef 声 明 ========================= ! //

/** @brief 单个 DJI 夹爪的装配实例，初始化后地址须保持固定 */
typedef struct {
    DjiMotor motor; /**< 参考装配持有的电机驱动实例 */
    Gripper gripper;  /**< 业务接口使用 &sdk.gripper */
} GripperSdk;

/** @brief 参考装配使用的电机参数和夹爪运动参数 */
typedef struct {
    DjiMotorConfig motor; /**< 传给 DJI 电机驱动的配置 */
    GripperConfig motion; /**< 传给夹爪服务的运动配置 */
} GripperSdkConfig;

// ! ========================= 接 口 函 数 声 明 ========================= ! //

/**
 * @brief 按值返回本机构电机与运动参数的参考组合
 * @return 由 motor 与 motion 组成的配置副本，不包含 homed 或运行零点
 * @note 此函数属于 assemble 参考代码，实际工程在自身初始化模块管理配置
 */
GripperSdkConfig gripper_sdk_default_config(void);

/**
 * @brief 演示先初始化电机驱动再绑定夹爪服务的装配顺序
 * @param[out] sdk 参考实例存储，初始化后地址须在使用期间固定
 * @param[in] motor 调用期间可读的电机配置，成功初始化驱动时按值保存
 * @param[in] gripper 调用期间可读的运动配置，服务初始化时按值保存
 * @param[in] port CAN 发送接口，其上下文由项目持有并保持有效
 * @return 两层初始化成功返回 GRIPPER_OK，空实例或非法配置返回 GRIPPER_INVALID_ARGUMENT
 * @note 无外部 I/O，电机初始化成功后运动配置仍可能校验失败，本函数不保证失败时保留旧实例
 */
GripperStatus gripper_sdk_init(GripperSdk *sdk, const DjiMotorConfig *motor,
                               const GripperConfig *gripper, DjiMotorPortOps port);

/**
 * @brief 演示将匹配 CAN 反馈解码并交付给夹爪服务
 * @param[in,out] sdk 已成功初始化且非空的参考实例
 * @param[in] id 标准 CAN 标识符
 * @param[in] data 本次调用有效的帧数据，函数不保留指针
 * @param[in] size 帧数据字节数，匹配反馈必须为 8
 * @param[in] received_ms 实际到达时的单调毫秒时间，与 gripper_process 时钟同源
 * @return 本电机反馈匹配且解码成功返回 true，无关、无效或旧时间戳帧返回 false
 * @note 同一控制任务按接收顺序调用，旧时间戳在编码器积分前拒绝，本函数不发帧
 */
bool gripper_sdk_receive(GripperSdk *sdk, uint16_t id, const uint8_t *data, size_t size,
                         uint32_t received_ms);

/**
 * @brief 按值读取参考实例的完整电机与运动配置
 * @param[in] sdk 已成功初始化且非空的参考实例
 * @return 由 motor 与 motion 组成的配置副本，不执行 I/O
 */
GripperSdkConfig gripper_sdk_get_config(const GripperSdk *sdk);
/**
 * @brief 按值读取参考实例的夹爪状态
 * @param[in] sdk 已成功初始化且非空的参考实例
 * @param[in] now_ms 与反馈同源的当前单调毫秒时间，允许 uint32_t 回绕
 * @return gripper_get_state 生成的模式、阶段、目标和错误副本
 * @note 不发帧，不恢复已失效的零位
 */
GripperStateInfo gripper_sdk_get_state(const GripperSdk *sdk, uint32_t now_ms);
/**
 * @brief 按值读取参考实例的原始累计位置与夹爪开度
 * @param[in] sdk 已成功初始化且非空的参考实例
 * @param[in] now_ms 与反馈同源的当前单调毫秒时间，允许 uint32_t 回绕
 * @return 输出轴 rad 位置副本，使用 motor_valid 与 opening_valid 判断有效性
 * @note 不执行 I/O
 */
GripperPositionInfo gripper_sdk_get_position(const GripperSdk *sdk, uint32_t now_ms);
/**
 * @brief 按值读取参考实例的最新速度、电流与时间信息
 * @param[in] sdk 已成功初始化且非空的参考实例
 * @param[in] now_ms 与反馈同源的当前单调毫秒时间，允许 uint32_t 回绕
 * @return 速度 rad/s、电流 raw、时间和年龄 ms 及有效标志的副本
 * @note 电流原始值不是 N·m，本函数不执行 I/O
 */
GripperFeedback gripper_sdk_get_feedback(const GripperSdk *sdk, uint32_t now_ms);

/**
 * @brief 演示在 idle 或 fault 中校验并组合应用电机与运动配置
 * @param[in,out] sdk 已成功初始化且非空的参考实例
 * @param[in] config 调用期间可读的完整配置，全部校验通过后按值替换
 * @return 成功返回 GRIPPER_OK，非 idle/fault 返回 GRIPPER_BUSY，空配置或非法参数返回 GRIPPER_INVALID_ARGUMENT
 * @note 失败保留原配置，成功清 PID 并进入 idle，型号或 ID 改变清编码器与反馈，方向改变使零位失效
 * @note 其它参数修改保留连续编码器与零位，本函数不执行 I/O，实际工程需自行适配装配层
 */
GripperStatus gripper_sdk_apply_config(GripperSdk *sdk, const GripperSdkConfig *config);

#ifdef __cplusplus
}
#endif
#endif
