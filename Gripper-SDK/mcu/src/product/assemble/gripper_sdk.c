/** @file
 * @brief MCU 电机驱动与夹爪服务的参考装配实现
 */

/*
 * 仅供理解驱动、夹爪服务的装配关系与默认参数参考
 * 请勿将本文件直接纳入项目构建或直接使用其装配入口
 * 实际项目自行适配 HAL、控制调度与错误处理
 */

#include "gripper_sdk.h"

#include <stddef.h>

// ! ========================= 变 量 声 明 ========================= ! //

// ! ========================= 私 有 函 数 声 明 ========================= ! //

// ! ========================= 接 口 函 数 实 现 ========================= ! //

/** @brief 按值返回本机构电机与运动参数的参考组合 */
GripperSdkConfig gripper_sdk_default_config(void) {
    return (GripperSdkConfig){
        .motor = {
            .model = DJI_MOTOR_M2006_C610,
            .can_id = 1u,
            .current_limit_a = 10.0f,
            .speed_kp = 1.0f,
            .speed_ki = 0.0f,
            .speed_kd = 0.0f,
        },
        .motion = {
            .opening_direction = -1,
            .min_position_rad = 0.0f,
            .max_position_rad = 100.0f,
            .closed_position_rad = 10.0f,
            .open_position_rad = 60.0f,
            .position_kp = 20.0f,
            .position_tolerance_rad = 0.005f,
            .position_speed_rad_s = 100.0f,
            .home_speed_rad_s = 10.0f,
            .stall_speed_rad_s = 2.0f,
            .home_current_raw = 2000u,
            .home_confirm_ms = 200u,
            .home_timeout_ms = 15000u,
            .feedback_timeout_ms = 100u,
            .backoff_position_rad = 10.0f,
            .backoff_speed_rad_s = 10.0f,
        },
    };
}

/** @brief 演示先初始化电机驱动再绑定夹爪服务的装配顺序 */
GripperStatus gripper_sdk_init(GripperSdk *sdk, const DjiMotorConfig *motor,
                               const GripperConfig *gripper, DjiMotorPortOps port) {
    if (sdk == NULL || !dji_motor_init(&sdk->motor, motor, port)) {
        return GRIPPER_INVALID_ARGUMENT;
    }

    const VelocityMotorInterface interface = dji_motor_velocity_interface(&sdk->motor);
    return gripper_init(&sdk->gripper, gripper, interface);
}

/** @brief 演示将匹配 CAN 反馈解码并交付给夹爪服务 */
bool gripper_sdk_receive(GripperSdk *sdk, uint16_t id, const uint8_t *data, size_t size,
                         uint32_t received_ms) {
    /* Reject old frames before they can change the motor's multi-turn decoder. */
    if (sdk->gripper.has_feedback &&
        (uint32_t)(received_ms - sdk->gripper.feedback.received_ms) >= UINT32_C(0x80000000)) {
        return false;
    }
    VelocityMotorFeedback feedback;
    if (!dji_motor_receive(&sdk->motor, id, data, size, received_ms, &feedback)) {
        return false;
    }

    gripper_on_feedback(&sdk->gripper, &feedback);
    return true;
}

/** @brief 按值读取参考实例的完整电机与运动配置 */
GripperSdkConfig gripper_sdk_get_config(const GripperSdk *sdk) {
    return (GripperSdkConfig){ .motor = sdk->motor.config, .motion = sdk->gripper.config };
}

/** @brief 按值读取参考实例的夹爪状态 */
GripperStateInfo gripper_sdk_get_state(const GripperSdk *sdk, uint32_t now_ms) {
    return gripper_get_state(&sdk->gripper, now_ms);
}

/** @brief 按值读取参考实例的原始累计位置与夹爪开度 */
GripperPositionInfo gripper_sdk_get_position(const GripperSdk *sdk, uint32_t now_ms) {
    return gripper_get_position(&sdk->gripper, now_ms);
}

/** @brief 按值读取参考实例的最新速度、电流与时间信息 */
GripperFeedback gripper_sdk_get_feedback(const GripperSdk *sdk, uint32_t now_ms) {
    return gripper_get_feedback(&sdk->gripper, now_ms);
}

/** @brief 演示在 idle 或 fault 中校验并组合应用电机与运动配置 */
GripperStatus gripper_sdk_apply_config(GripperSdk *sdk, const GripperSdkConfig *config) {
    if (config == NULL) {
        return GRIPPER_INVALID_ARGUMENT;
    }
    if (sdk->gripper.mode != GRIPPER_MODE_IDLE && sdk->gripper.mode != GRIPPER_MODE_FAULT) {
        return GRIPPER_BUSY;
    }
    DjiMotor next_motor;
    if (!dji_motor_init(&next_motor, &config->motor, sdk->motor.port)) {
        return GRIPPER_INVALID_ARGUMENT;
    }
    Gripper next_gripper = sdk->gripper;
    const GripperStatus result = gripper_apply_config(&next_gripper, &config->motion);
    if (result != GRIPPER_OK) {
        return result;
    }
    const bool identity_changed = sdk->motor.config.model != config->motor.model ||
                                  sdk->motor.config.can_id != config->motor.can_id;
    if (identity_changed) {
        next_gripper.homed = false;
        next_gripper.state = GRIPPER_UNHOMED;
        next_gripper.has_feedback = false;
        next_gripper.feedback = (VelocityMotorFeedback){0};
        next_gripper.feedback_interrupted = false;
        next_gripper.zero_position_rad = 0.0f;
    } else {
        next_motor.has_angle = sdk->motor.has_angle;
        next_motor.last_angle = sdk->motor.last_angle;
        next_motor.position_ticks = sdk->motor.position_ticks;
        next_motor.velocity_rad_s = sdk->motor.velocity_rad_s;
    }
    /* The motor storage address stays fixed, so the service's context remains valid. */
    sdk->motor = next_motor;
    sdk->gripper = next_gripper;
    return GRIPPER_OK;
}

// ! ========================= 私 有 函 数 实 现 ========================= ! //
