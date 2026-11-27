/** @file
 * @brief DJI 编码器反馈解码、CAN 电流命令和速度控制实现
 */

#include "dji_motor.h"

#include <math.h>

// ! ========================= 变 量 声 明 ========================= ! //

/** @brief 一整圈的弧度数 */
#define DJI_TAU 6.2831853071795864769
/** @brief DJI 转子编码器每圈的刻度数 */
#define DJI_ENCODER_TICKS 8192
/** @brief 用于展开相邻角度的半圈刻度数 */
#define DJI_ENCODER_HALF 4096

// ! ========================= 私 有 函 数 声 明 ========================= ! //

/**
 * @brief 将两个大端字节解码为带符号 16 位值
 * @param[in] bytes 至少两个可读字节的起始地址
 * @return 以 int32_t 保存的 -32768 到 32767 范围数值
 */
static int32_t read_s16(const uint8_t *bytes);
/**
 * @brief 将标量限制在对称上下限内
 * @param[in] value 待限幅数值
 * @param[in] limit 非负的幅值上限，与 value 使用相同单位
 * @return 位于负 limit 到正 limit 之间的数值
 */
static float clamp_symmetric(float value, float limit);
/**
 * @brief 将电流换算为命令原始值并提交所属四电机分组帧
 * @param[in] motor 已初始化的驱动，提供电流比例、ID 与发送回调
 * @param[in] current_a 已由调用方限幅的有符号电流，单位 A
 * @return 发送回调对该帧的接受结果
 * @note 仅填写本电机电流槽，其余三个槽写零，数据仅在发送回调期间有效
 */
static bool send_current(const DjiMotor *motor, float current_a);
/**
 * @brief 执行输出轴速度 PID，并在发送成功后保存本周期环路状态
 * @param[in,out] context 指向已初始化且地址固定的 DjiMotor
 * @param[in] target_rad_s 原始输出轴目标速度，单位 rad/s
 * @param[in] elapsed_s 控制周期间隔秒数，首次或无有效间隔时为 0
 * @return 限流后的电流命令提交成功返回 true，提交失败返回 false
 */
static bool set_velocity(void *context, float target_rad_s, float elapsed_s);
/**
 * @brief 清除驱动积分与微分历史并提交零电流
 * @param[in,out] context 指向有效 DjiMotor 的上下文
 * @return 零电流命令的提交结果
 * @note 发送失败时 PID 历史也已清除，返回成功表示帧已被接受
 */
static bool stop(void *context);

// ! ========================= 接 口 函 数 实 现 ========================= ! //

/** @brief 校验配置并初始化 DJI 电机驱动，清除编码器累计与速度环状态 */
bool dji_motor_init(DjiMotor *motor, const DjiMotorConfig *config, DjiMotorPortOps port) {
    if (motor == NULL || config == NULL || port.send_standard == NULL ||
        config->can_id < 1u || config->can_id > 8u ||
        (config->model != DJI_MOTOR_M2006_C610 && config->model != DJI_MOTOR_M3508_C620)) {
        return false;
    }

    const bool is_m2006 = config->model == DJI_MOTOR_M2006_C610;
    const float max_current = is_m2006 ? 10.0f : 20.0f;
    if (!isfinite(config->current_limit_a) || config->current_limit_a <= 0.0f ||
        config->current_limit_a > max_current ||
        !isfinite(config->speed_kp) || config->speed_kp <= 0.0f ||
        !isfinite(config->speed_ki) || config->speed_ki < 0.0f ||
        !isfinite(config->speed_kd) || config->speed_kd < 0.0f) {
        return false;
    }

    *motor = (DjiMotor){
        .config = *config,
        .port = port,
        .reduction = is_m2006 ? 36.0f : 3591.0f / 187.0f,
        .command_per_a = is_m2006 ? 1000.0f : 16384.0f / 20.0f,
    };
    return true;
}

/** @brief 按值取得该驱动的速度控制与卸流接口 */
VelocityMotorInterface dji_motor_velocity_interface(DjiMotor *motor) {
    return (VelocityMotorInterface){ .context = motor, .set_velocity = set_velocity, .stop = stop };
}

/** @brief 解码匹配该电机的 8 字节标准反馈并更新多圈输出轴位置 */
bool dji_motor_receive(DjiMotor *motor, uint16_t id, const uint8_t *data, size_t size,
                       uint32_t received_ms, VelocityMotorFeedback *out) {
    if (id != 0x200u + motor->config.can_id || size != 8u || data == NULL || out == NULL) {
        return false;
    }

    const uint16_t angle = (uint16_t)((uint16_t)data[0] << 8 | data[1]);
    if (angle >= DJI_ENCODER_TICKS) {
        return false;
    }

    if (motor->has_angle) {
        int32_t delta = (int32_t)angle - (int32_t)motor->last_angle;
        if (delta > DJI_ENCODER_HALF) {
            delta -= DJI_ENCODER_TICKS;
        } else if (delta < -DJI_ENCODER_HALF) {
            delta += DJI_ENCODER_TICKS;
        }
        motor->position_ticks += delta;
    }
    motor->has_angle = true;
    motor->last_angle = angle;
    motor->velocity_rad_s = (float)(read_s16(data + 2) * DJI_TAU / 60.0 / motor->reduction);

    *out = (VelocityMotorFeedback){
        .position_rad = (float)(motor->position_ticks * DJI_TAU / DJI_ENCODER_TICKS / motor->reduction),
        .velocity_rad_s = motor->velocity_rad_s,
        .current_raw = (int16_t)read_s16(data + 4),
        .received_ms = received_ms,
    };
    return true;
}

// ! ========================= 私 有 函 数 实 现 ========================= ! //

/**
 * @brief 将两个大端字节解码为带符号 16 位值
 * @param[in] bytes 至少两个可读字节的起始地址
 * @return 以 int32_t 保存的 -32768 到 32767 范围数值
 */
static int32_t read_s16(const uint8_t *bytes) {
    const int32_t raw = (int32_t)bytes[0] * 256 + bytes[1];
    return raw >= 32768 ? raw - 65536 : raw;
}

/**
 * @brief 将标量限制在对称上下限内
 * @param[in] value 待限幅数值
 * @param[in] limit 非负的幅值上限，与 value 使用相同单位
 * @return 位于负 limit 到正 limit 之间的数值
 */
static float clamp_symmetric(float value, float limit) {
    return fmaxf(-limit, fminf(limit, value));
}

/**
 * @brief 将电流换算为命令原始值并提交所属四电机分组帧
 * @param[in] motor 已初始化的驱动，提供电流比例、ID 与发送回调
 * @param[in] current_a 已由调用方限幅的有符号电流，单位 A
 * @return 发送回调对该帧的接受结果
 * @note 仅填写本电机电流槽，其余三个槽写零，数据仅在发送回调期间有效
 */
static bool send_current(const DjiMotor *motor, float current_a) {
    const uint8_t index = motor->config.can_id - 1u;
    const size_t slot = (index % 4u) * 2u;
    const uint16_t raw = (uint16_t)(int16_t)lroundf(current_a * motor->command_per_a);
    uint8_t data[8] = {0};
    data[slot] = (uint8_t)(raw >> 8);
    data[slot + 1u] = (uint8_t)raw;
    return motor->port.send_standard(motor->port.context, index < 4u ? 0x200u : 0x1FFu, data);
}

/**
 * @brief 执行输出轴速度 PID，并在发送成功后保存本周期环路状态
 * @param[in,out] context 指向已初始化且地址固定的 DjiMotor
 * @param[in] target_rad_s 原始输出轴目标速度，单位 rad/s
 * @param[in] elapsed_s 控制周期间隔秒数，首次或无有效间隔时为 0
 * @return 限流后的电流命令提交成功返回 true，提交失败返回 false
 */
static bool set_velocity(void *context, float target_rad_s, float elapsed_s) {
    DjiMotor *motor = context;
    const DjiMotorConfig *config = &motor->config;
    const float error = target_rad_s - motor->velocity_rad_s;
    const float limit = config->current_limit_a;
    const float integral = clamp_symmetric(motor->integral_a + config->speed_ki * error * elapsed_s, limit);
    const float derivative = motor->pid_started && elapsed_s > 0.0f
                                 ? (error - motor->previous_error) / elapsed_s
                                 : 0.0f;
    const float demand = config->speed_kp * error + integral + config->speed_kd * derivative;

    if (!send_current(motor, clamp_symmetric(demand, limit))) {
        return false;
    }

    if (fabsf(demand) <= limit || error * demand <= 0.0f) {
        motor->integral_a = integral;
    }
    motor->previous_error = error;
    motor->pid_started = true;
    return true;
}

/**
 * @brief 清除驱动积分与微分历史并提交零电流
 * @param[in,out] context 指向有效 DjiMotor 的上下文
 * @return 零电流命令的提交结果
 * @note 发送失败时 PID 历史也已清除，返回成功表示帧已被接受
 */
static bool stop(void *context) {
    DjiMotor *motor = context;
    motor->integral_a = 0.0f;
    motor->previous_error = 0.0f;
    motor->pid_started = false;
    return send_current(motor, 0.0f);
}
