#ifndef _dji_motor_h_
#define _dji_motor_h_

#include <stddef.h>

#include "velocity_motor.h"

#ifdef __cplusplus
extern "C" {
#endif

// ! ========================= 接 口 变 量 / Typedef 声 明 ========================= ! //

typedef enum {
    DJI_MOTOR_M2006_C610,
    DJI_MOTOR_M3508_C620,
} DjiMotorModel;

typedef struct {
    DjiMotorModel model;
    uint8_t can_id;           /**< 物理 ID，1–8 */
    float current_limit_a;    /**< 转矩电流限幅，A */
    float speed_kp;           /**< A / (rad/s) */
    float speed_ki;           /**< A / rad */
    float speed_kd;           /**< A / (rad/s²) */
} DjiMotorConfig;

typedef struct {
    void *context;

    /**
     * @brief 向底层提交一帧 8 字节经典 CAN 标准数据帧
     * @param[in,out] context 调用方提供的发送上下文，所指资源须在驱动使用期间有效
     * @param[in] id 标准 CAN 标识符
     * @param[in] data 本次调用有效的 8 字节数据，返回前须完成复制或发送
     * @return 底层接受该帧时返回 true，提交失败返回 false
     */
    bool (*send_standard)(void *context, uint16_t id, const uint8_t data[8]);
} DjiMotorPortOps;

/** @brief 调用方提供存储，运行状态由驱动维护 */
typedef struct {
    DjiMotorConfig config;
    DjiMotorPortOps port;
    float reduction;
    float command_per_a;
    bool has_angle;
    uint16_t last_angle;
    int64_t position_ticks;
    float velocity_rad_s;
    float integral_a;
    float previous_error;
    bool pid_started;
} DjiMotor;

// ! ========================= 接 口 函 数 声 明 ========================= ! //

/**
 * @brief 校验配置并初始化 DJI 电机驱动，清除编码器累计与速度环状态
 * @param[out] motor 驱动存储，成功时覆盖其状态，使用期间地址须保持固定
 * @param[in] config 调用期间可读的型号、物理 ID、电流上限和速度 PID 配置，成功时按值复制
 * @param[in] port CAN 发送接口，发送函数须有效，context 所指资源由调用方管理
 * @return 配置与发送接口合法时返回 true，空指针、非法型号、ID 或控制参数返回 false
 * @note 初始化不发帧，电流上限单位为 A，速度 PID 使用减速箱输出轴 rad/s 计算误差
 */
bool dji_motor_init(DjiMotor *motor, const DjiMotorConfig *config, DjiMotorPortOps port);

/**
 * @brief 按值取得该驱动的速度控制与卸流接口
 * @param[in] motor 已初始化且非空的驱动，返回接口在使用期间引用此固定地址
 * @return context 指向 motor 的 VelocityMotorInterface
 * @note set_velocity 接收原始输出轴 rad/s 与周期秒数，stop 清 PID 并提交零电流
 */
VelocityMotorInterface dji_motor_velocity_interface(DjiMotor *motor);

/**
 * @brief 解码匹配该电机的 8 字节标准反馈并更新多圈输出轴位置
 * @param[in,out] motor 已初始化且非空的驱动，累计角度与最新速度在成功解码时更新
 * @param[in] id 标准 CAN 标识符，需等于 0x200 加物理电机 ID
 * @param[in] data 调用期间可读的反馈字节，函数不保存此指针
 * @param[in] size 数据字节数，必须为 8
 * @param[in] received_ms 实际到达时的单调毫秒时间，与服务控制时钟同源
 * @param[out] out 解码结果，成功时写入输出轴 rad、rad/s、电流 raw 与原始时间戳
 * @return 匹配且解码成功返回 true，无关 ID、长度错误、无效指针或编码器值返回 false
 * @pre 反馈按实际到达顺序交付，相邻真实电机轴转角小于半圈，以便展开编码器增量
 * @note 首帧建立角度基准而不累加绝对编码器值，函数不发帧
 */
bool dji_motor_receive(DjiMotor *motor, uint16_t id, const uint8_t *data, size_t size,
                       uint32_t received_ms, VelocityMotorFeedback *out);

#ifdef __cplusplus
}
#endif
#endif
