/** @file
 * @brief 夹爪回零、位置与速度控制实现
 */

#include "gripper.h"

#include <math.h>
#include <stddef.h>

/**
 * @brief 校验运动配置的有限值、取值范围与字段约束
 * @param[in] c 非空的待校验配置
 * @return 基础控制参数合法返回 true，允许方向、碰停阈值或未设置位置范围为 0
 */
static bool valid_config(const GripperConfig *c) {
    const bool finite_values = isfinite(c->min_position_rad) && isfinite(c->max_position_rad) &&
        isfinite(c->closed_position_rad) && isfinite(c->open_position_rad) &&
        isfinite(c->position_kp) && isfinite(c->position_tolerance_rad) &&
        isfinite(c->position_speed_rad_s) && isfinite(c->home_speed_rad_s) &&
        isfinite(c->stall_speed_rad_s) && isfinite(c->backoff_position_rad) &&
        isfinite(c->backoff_speed_rad_s);
    if (!finite_values || c->opening_direction < -1 || c->opening_direction > 1 ||
        c->min_position_rad < 0.0f || c->max_position_rad < 0.0f ||
        c->closed_position_rad < c->min_position_rad || c->open_position_rad < 0.0f ||
        c->position_kp <= 0.0f || c->position_tolerance_rad <= 0.0f ||
        c->position_speed_rad_s <= 0.0f || c->home_speed_rad_s <= 0.0f ||
        c->stall_speed_rad_s < 0.0f || c->stall_speed_rad_s >= c->home_speed_rad_s ||
        c->backoff_position_rad <= c->position_tolerance_rad ||
        c->backoff_speed_rad_s <= 0.0f || c->home_current_raw > 32768u ||
        c->home_confirm_ms == 0u || c->home_timeout_ms <= c->home_confirm_ms ||
        c->home_timeout_ms >= UINT32_C(0x80000000) || c->feedback_timeout_ms == 0u ||
        c->feedback_timeout_ms >= c->home_timeout_ms) {
        return false;
    }
    /* A zero range/open target is intentionally allowed during commissioning. */
    if (c->max_position_rad == 0.0f) {
        return c->min_position_rad == 0.0f && c->closed_position_rad == 0.0f &&
               c->open_position_rad == 0.0f;
    }
    return c->max_position_rad > c->min_position_rad &&
        c->closed_position_rad <= c->max_position_rad &&
        (c->open_position_rad == 0.0f || (c->open_position_rad > c->closed_position_rad &&
                                       c->open_position_rad <= c->max_position_rad));
}

/**
 * @brief 检查已校验配置是否具备启动回零的方向与碰停条件
 * @param[in] c 非空的运动配置
 * @return 回零方向、速度、阈值、时限与退开参数满足条件返回 true
 * @note 不要求已配置张开位或位置软限位
 */
static bool home_configured(const GripperConfig *c) {
    return c->opening_direction != 0 && c->home_speed_rad_s > 0.0f &&
        c->stall_speed_rad_s < c->home_speed_rad_s && c->home_current_raw > 0u &&
        c->home_confirm_ms > 0u && c->home_timeout_ms > c->home_confirm_ms &&
        c->feedback_timeout_ms < c->home_timeout_ms &&
        c->backoff_position_rad > 0.0f && c->backoff_speed_rad_s > 0.0f;
}

/**
 * @brief 检查位置控制所需方向与软限位是否已配置
 * @param[in] c 已通过基础校验的非空配置
 * @return 方向非零且最大位置大于最小位置时返回 true
 */
static bool position_configured(const GripperConfig *c) {
    return c->opening_direction != 0 && c->max_position_rad > c->min_position_rad;
}

/**
 * @brief 判断最近反馈是否仍在配置的有效期内
 * @param[in] g 已初始化且非空的服务
 * @param[in] now_ms 与反馈同源的当前单调毫秒时间
 * @return 已有反馈且无符号时间差小于有效期时返回 true
 */
static bool has_fresh_feedback(const Gripper *g, uint32_t now_ms) {
    return g->has_feedback &&
        (uint32_t)(now_ms - g->feedback.received_ms) < g->config.feedback_timeout_ms;
}

/* A command can follow a receive before the next process tick. */
/**
 * @brief 为命令有效性检查选择最近已知的反馈或控制时刻
 * @param[in] g 已初始化且非空的服务
 * @return 用于检查反馈年龄的毫秒时间，不读取外部时钟
 * @note 允许一次接收发生在上次 process 之后且下一次 process 之前
 */
static uint32_t command_time(const Gripper *g) {
    if (!g->has_tick || (g->has_feedback &&
        (uint32_t)(g->feedback.received_ms - g->last_tick_ms) < UINT32_C(0x80000000))) {
        return g->feedback.received_ms;
    }
    return g->last_tick_ms;
}

/**
 * @brief 将原始电机输出轴位置换算为以碰停零点为基准的开度
 * @param[in] g 保存原始反馈与零点的非空服务
 * @return opening_direction 乘反馈位置与零点之差，单位 rad
 */
static float position_rad(const Gripper *g) {
    return g->config.opening_direction * (g->feedback.position_rad - g->zero_position_rad);
}

/**
 * @brief 将位置与原始电机速度目标同时清零
 * @param[in,out] g 非空的服务
 * @note 只清运行目标，不自行切换模式或提交停止帧
 */
static void clear_target(Gripper *g) {
    g->target_position_rad = 0.0f;
    g->target_motor_velocity_rad_s = 0.0f;
}

/**
 * @brief 标记本次零位失效并更新非回零模式的兼容状态
 * @param[in,out] g 非空的服务
 * @note 回零中的子阶段保持不变，历史零点数值不在此函数中重置
 */
static void invalidate_home(Gripper *g) {
    g->homed = false;
    if (g->mode != GRIPPER_MODE_HOMING) {
        g->state = GRIPPER_UNHOMED;
    }
}

/**
 * @brief 取走并同步交付当前回零完成回调
 * @param[in,out] g 保存回调及其上下文的服务
 * @param[in] result 本次回零结果
 * @return 原样返回 result
 * @note 调用回调前清除已保存的回调指针，后续完成处理不会重复交付该回调
 */
static GripperStatus complete_home(Gripper *g, GripperStatus result) {
    const GripperHomeDone done = g->home_done;
    void *context = g->home_context;
    g->home_done = NULL;
    g->home_context = NULL;
    if (done != NULL) {
        done(result, context);
    }
    return result;
}

/**
 * @brief 记录故障、清除零位有效性与目标并交付回零错误结果
 * @param[in,out] g 非空的服务
 * @param[in] result 需要记录并返回的故障状态
 * @return 保存后的 result
 * @note 本函数不再提交停止帧，调用方负责前面的停止请求
 */
static GripperStatus enter_fault(Gripper *g, GripperStatus result) {
    g->mode = GRIPPER_MODE_FAULT;
    invalidate_home(g);
    g->confirming = false;
    g->feedback_interrupted = false;
    g->last_error = result;
    clear_target(g);
    return complete_home(g, result);
}

/**
 * @brief 尝试停止输出后进入故障模式
 * @param[in,out] g 已绑定有效电机停止接口的服务
 * @param[in] result 原始故障状态
 * @return 停止提交失败时返回 GRIPPER_PORT_ERROR，否则返回原始故障
 * @note 清除本次零位，并结束正在执行的回零回调
 */
static GripperStatus fail(Gripper *g, GripperStatus result) {
    if (!g->motor.stop(g->motor.context)) {
        result = GRIPPER_PORT_ERROR;
    }
    return enter_fault(g, result);
}

/**
 * @brief 记录原始速度目标并执行一次电机速度控制
 * @param[in,out] g 已绑定有效速度接口的服务
 * @param[in] velocity_rad_s 原始电机输出轴有符号速度，单位 rad/s
 * @param[in] elapsed_s 控制周期经过的秒数，首次可为 0
 * @return 输出被接受返回 GRIPPER_OK，失败时尝试停止并返回 GRIPPER_PORT_ERROR
 */
static GripperStatus drive_motor(Gripper *g, float velocity_rad_s, float elapsed_s) {
    g->target_motor_velocity_rad_s = velocity_rad_s;
    if (!g->motor.set_velocity(g->motor.context, velocity_rad_s, elapsed_s)) {
        return fail(g, GRIPPER_PORT_ERROR);
    }
    return GRIPPER_OK;
}

/** @brief 校验运动配置并绑定速度电机接口，初始化为未回零的 idle 模式 */
GripperStatus gripper_init(Gripper *g, const GripperConfig *config, VelocityMotorInterface motor) {
    if (g == NULL || config == NULL || motor.set_velocity == NULL || motor.stop == NULL ||
        !valid_config(config)) {
        return GRIPPER_INVALID_ARGUMENT;
    }
    *g = (Gripper){ .config = *config, .motor = motor, .state = GRIPPER_UNHOMED,
                    .mode = GRIPPER_MODE_IDLE, .last_error = GRIPPER_OK };
    return GRIPPER_OK;
}

/** @brief 接受空爪回零请求，由后续控制周期执行寻找与退开 */
GripperStatus gripper_home_enable(Gripper *g, GripperHomeDone done, void *context) {
    if (done == NULL) {
        return GRIPPER_INVALID_ARGUMENT;
    }
    if (g->mode == GRIPPER_MODE_HOMING) {
        return GRIPPER_BUSY;
    }
    if (!home_configured(&g->config)) {
        return GRIPPER_NOT_READY;
    }
    g->home_done = done;
    g->home_context = context;
    g->confirming = false;
    g->feedback_interrupted = false;
    g->stop_detected = false;
    g->homed = false;
    g->state = GRIPPER_HOME_START;
    g->mode = GRIPPER_MODE_HOMING;
    g->last_error = GRIPPER_OK;
    clear_target(g);
    return GRIPPER_OK;
}

/** @brief 接受软限位内的夹爪开度目标并切换到位置模式 */
GripperStatus gripper_set_position(Gripper *g, float target_rad) {
    if (!isfinite(target_rad)) {
        return GRIPPER_INVALID_ARGUMENT;
    }
    if (g->mode == GRIPPER_MODE_HOMING) {
        return GRIPPER_BUSY;
    }
    if (!g->homed || !position_configured(&g->config) ||
        !has_fresh_feedback(g, command_time(g))) {
        return GRIPPER_NOT_READY;
    }
    if (target_rad < g->config.min_position_rad || target_rad > g->config.max_position_rad) {
        return GRIPPER_OUT_OF_RANGE;
    }
    g->target_position_rad = target_rad;
    g->target_motor_velocity_rad_s = 0.0f;
    g->mode = GRIPPER_MODE_POSITION;
    g->last_error = GRIPPER_OK;
    return GRIPPER_OK;
}

/** @brief 请求配置中的闭合工作位 */
GripperStatus gripper_close(Gripper *g) {
    return gripper_set_position(g, g->config.closed_position_rad);
}

/** @brief 请求配置中的张开工作位 */
GripperStatus gripper_open(Gripper *g) {
    if (g->mode == GRIPPER_MODE_HOMING) {
        return GRIPPER_BUSY;
    }
    if (g->config.open_position_rad == 0.0f) {
        return GRIPPER_NOT_READY;
    }
    return gripper_set_position(g, g->config.open_position_rad);
}

/** @brief 请求闭合与张开工作位的中点 */
GripperStatus gripper_half_open(Gripper *g) {
    if (g->config.open_position_rad == 0.0f) {
        return GRIPPER_NOT_READY;
    }
    const float midpoint = g->config.closed_position_rad +
        (g->config.open_position_rad - g->config.closed_position_rad) * 0.5f;
    return gripper_set_position(g, midpoint);
}

/** @brief 接受原始电机坐标中的有符号输出轴速度目标 */
GripperStatus gripper_set_motor_velocity(Gripper *g, float velocity_rad_s) {
    if (!isfinite(velocity_rad_s)) {
        return GRIPPER_INVALID_ARGUMENT;
    }
    if (g->mode == GRIPPER_MODE_HOMING) {
        return GRIPPER_BUSY;
    }
    if (g->mode == GRIPPER_MODE_FAULT || !has_fresh_feedback(g, command_time(g)) ||
        g->feedback_interrupted) {
        return GRIPPER_NOT_READY;
    }
    g->target_motor_velocity_rad_s = velocity_rad_s;
    g->target_position_rad = 0.0f;
    g->mode = GRIPPER_MODE_VELOCITY;
    g->last_error = GRIPPER_OK;
    return GRIPPER_OK;
}

/** @brief 立即请求电机卸流，清除控制目标并进入 idle */
GripperStatus gripper_stop(Gripper *g) {
    if (!g->motor.stop(g->motor.context)) {
        return enter_fault(g, GRIPPER_PORT_ERROR);
    }
    const bool cancelled = g->mode == GRIPPER_MODE_HOMING;
    if (cancelled) {
        g->homed = false;
    }
    g->mode = GRIPPER_MODE_IDLE;
    g->state = g->homed ? GRIPPER_READY : GRIPPER_UNHOMED;
    g->confirming = false;
    g->feedback_interrupted = false;
    g->last_error = GRIPPER_OK;
    clear_target(g);
    if (cancelled) {
        complete_home(g, GRIPPER_CANCELLED);
    }
    return GRIPPER_OK;
}

/** @brief 在 idle 或 fault 中校验并替换运动配置 */
GripperStatus gripper_apply_config(Gripper *g, const GripperConfig *config) {
    if (g->mode != GRIPPER_MODE_IDLE && g->mode != GRIPPER_MODE_FAULT) {
        return GRIPPER_BUSY;
    }
    if (config == NULL || !valid_config(config)) {
        return GRIPPER_INVALID_ARGUMENT;
    }
    if (g->config.opening_direction != config->opening_direction) {
        invalidate_home(g);
        g->zero_position_rad = 0.0f;
    }
    g->config = *config;
    g->mode = GRIPPER_MODE_IDLE;
    g->state = g->homed ? GRIPPER_READY : GRIPPER_UNHOMED;
    g->last_error = GRIPPER_OK;
    g->confirming = false;
    g->feedback_interrupted = false;
    clear_target(g);
    return GRIPPER_OK;
}

/** @brief 按值读取当前运动配置 */
GripperConfig gripper_get_config(const Gripper *g) {
    return g->config;
}

/** @brief 按值读取最新速度、电流原始值与反馈年龄 */
GripperFeedback gripper_get_feedback(const Gripper *g, uint32_t now_ms) {
    return (GripperFeedback){ .velocity_rad_s = g->feedback.velocity_rad_s,
        .current_raw = g->feedback.current_raw, .received_ms = g->feedback.received_ms,
        .age_ms = g->has_feedback ? (uint32_t)(now_ms - g->feedback.received_ms) : 0u,
        .valid = has_fresh_feedback(g, now_ms) };
}

/** @brief 按值读取累计电机位置与回零后的夹爪开度 */
GripperPositionInfo gripper_get_position(const Gripper *g, uint32_t now_ms) {
    const bool valid = has_fresh_feedback(g, now_ms);
    return (GripperPositionInfo){ .motor_position_rad = g->feedback.position_rad,
        .opening_rad = g->homed ? position_rad(g) : 0.0f,
        .motor_valid = valid, .opening_valid = valid && g->homed };
}

/** @brief 按值读取控制模式、回零阶段、目标与错误状态 */
GripperStateInfo gripper_get_state(const Gripper *g, uint32_t now_ms) {
    GripperHomePhase phase = GRIPPER_HOME_PHASE_NONE;
    if (g->mode == GRIPPER_MODE_HOMING) {
        if (g->state == GRIPPER_HOME_START || g->state == GRIPPER_HOME_WAIT_FEEDBACK) {
            phase = GRIPPER_HOME_PHASE_WAITING_FEEDBACK;
        } else if (g->state == GRIPPER_HOME_SEEK) {
            phase = g->confirming ? GRIPPER_HOME_PHASE_CONFIRMING : GRIPPER_HOME_PHASE_SEEKING;
        } else if (g->state == GRIPPER_HOME_BACKOFF) {
            phase = GRIPPER_HOME_PHASE_BACKOFF;
        }
    }
    const bool valid = has_fresh_feedback(g, now_ms);
    return (GripperStateInfo){ .mode = g->mode, .home_phase = phase,
        .homed = g->homed && valid, .feedback_valid = valid,
        .at_target = g->mode == GRIPPER_MODE_POSITION && g->homed && valid &&
            fabsf(g->target_position_rad - position_rad(g)) <= g->config.position_tolerance_rad,
        .last_error = g->last_error, .target_position_rad = g->target_position_rad,
        .target_motor_velocity_rad_s = g->target_motor_velocity_rad_s };
}

/** @brief 复制一份新反馈并更新碰停确认与反馈间断状态 */
void gripper_on_feedback(Gripper *g, const VelocityMotorFeedback *feedback) {
    if (g->has_feedback &&
        (uint32_t)(feedback->received_ms - g->feedback.received_ms) >= UINT32_C(0x80000000)) {
        return;
    }
    if (g->has_feedback &&
        (uint32_t)(feedback->received_ms - g->feedback.received_ms) >= g->config.feedback_timeout_ms) {
        const bool was_homed = g->homed;
        g->confirming = false;
        invalidate_home(g);
        if (was_homed || g->mode == GRIPPER_MODE_VELOCITY || g->mode == GRIPPER_MODE_POSITION ||
            (g->mode == GRIPPER_MODE_HOMING && g->state != GRIPPER_HOME_START &&
             g->state != GRIPPER_HOME_WAIT_FEEDBACK)) {
            g->feedback_interrupted = true;
        }
    }
    g->feedback = *feedback;
    g->has_feedback = true;
    if (g->mode != GRIPPER_MODE_HOMING || g->state != GRIPPER_HOME_SEEK || g->stop_detected ||
        (uint32_t)(feedback->received_ms - g->seek_started_ms) >= UINT32_C(0x80000000)) {
        return;
    }
    int32_t current = feedback->current_raw;
    if (current < 0) {
        current = -current;
    }
    if (current < g->config.home_current_raw || fabsf(feedback->velocity_rad_s) > g->config.stall_speed_rad_s) {
        g->confirming = false;
        return;
    }
    if (!g->confirming) {
        g->confirm_started_ms = feedback->received_ms;
        g->confirming = true;
    }
    if ((uint32_t)(feedback->received_ms - g->confirm_started_ms) >= g->config.home_confirm_ms) {
        g->zero_position_rad = feedback->position_rad;
        g->stop_detected = true;
    }
}

/**
 * @brief 推进等待反馈、闭合寻找、确认后的卸流与退开阶段
 * @param[in,out] g 处于 homing 且配置合法的服务
 * @param[in] now_ms 与反馈同源的当前单调毫秒时间
 * @param[in] elapsed_s 本次控制周期经过的秒数
 * @return 正常推进或完成返回 GRIPPER_OK，超时、反馈失效或提交失败返回对应故障
 * @note 成功退开后卸流、设置有效零位并同步回调成功，等待首帧也计入总超时
 */
static GripperStatus process_home(Gripper *g, uint32_t now_ms, float elapsed_s) {
    const GripperConfig *c = &g->config;
    if (g->state == GRIPPER_HOME_START) {
        g->home_started_ms = now_ms;
        if (!g->motor.stop(g->motor.context)) {
            return enter_fault(g, GRIPPER_PORT_ERROR);
        }
        g->state = GRIPPER_HOME_WAIT_FEEDBACK;
    }
    if ((uint32_t)(now_ms - g->home_started_ms) >= c->home_timeout_ms) {
        return fail(g, GRIPPER_HOME_TIMEOUT);
    }
    if (g->state == GRIPPER_HOME_WAIT_FEEDBACK) {
        if (!has_fresh_feedback(g, now_ms)) {
            return GRIPPER_OK;
        }
        g->seek_started_ms = now_ms;
        g->state = GRIPPER_HOME_SEEK;
        return drive_motor(g, -c->opening_direction * c->home_speed_rad_s, 0.0f);
    }
    if (!has_fresh_feedback(g, now_ms)) {
        return fail(g, GRIPPER_FEEDBACK_TIMEOUT);
    }
    if (g->state == GRIPPER_HOME_SEEK) {
        if (!g->stop_detected) {
            return drive_motor(g, -c->opening_direction * c->home_speed_rad_s, elapsed_s);
        }
        if (!g->motor.stop(g->motor.context)) {
            return enter_fault(g, GRIPPER_PORT_ERROR);
        }
        g->state = GRIPPER_HOME_BACKOFF;
        g->confirming = false;
        g->target_motor_velocity_rad_s = 0.0f;
        return GRIPPER_OK;
    }
    if (position_rad(g) < c->backoff_position_rad) {
        return drive_motor(g, c->opening_direction * c->backoff_speed_rad_s, elapsed_s);
    }
    if (!g->motor.stop(g->motor.context)) {
        return enter_fault(g, GRIPPER_PORT_ERROR);
    }
    g->homed = true;
    g->state = GRIPPER_READY;
    g->mode = GRIPPER_MODE_IDLE;
    g->last_error = GRIPPER_OK;
    clear_target(g);
    return complete_home(g, GRIPPER_OK);
}

/** @brief 推进一个控制周期，更新反馈故障、回零或运动输出 */
GripperStatus gripper_process(Gripper *g, uint32_t now_ms) {
    const float elapsed_s = g->has_tick ? (float)(uint32_t)(now_ms - g->last_tick_ms) * 0.001f : 0.0f;
    g->last_tick_ms = now_ms;
    g->has_tick = true;
    if (g->feedback_interrupted) {
        return fail(g, GRIPPER_FEEDBACK_TIMEOUT);
    }
    if (!has_fresh_feedback(g, now_ms)) {
        const bool was_homed = g->homed;
        invalidate_home(g);
        if (was_homed || g->mode == GRIPPER_MODE_VELOCITY || g->mode == GRIPPER_MODE_POSITION) {
            return fail(g, GRIPPER_FEEDBACK_TIMEOUT);
        }
    }
    if (g->mode == GRIPPER_MODE_HOMING) {
        return process_home(g, now_ms, elapsed_s);
    }
    if (g->mode == GRIPPER_MODE_VELOCITY) {
        return drive_motor(g, g->target_motor_velocity_rad_s, elapsed_s);
    }
    if (g->mode == GRIPPER_MODE_POSITION) {
        const float error = g->target_position_rad - position_rad(g);
        if (fabsf(error) <= g->config.position_tolerance_rad) {
            if (g->target_position_rad == 0.0f) {
                g->target_motor_velocity_rad_s = 0.0f;
                return g->motor.stop(g->motor.context) ? GRIPPER_OK : enter_fault(g, GRIPPER_PORT_ERROR);
            }
            return drive_motor(g, 0.0f, elapsed_s);
        }
        const float limit = g->config.position_speed_rad_s;
        const float velocity = fmaxf(-limit, fminf(limit, g->config.position_kp * error));
        return drive_motor(g, g->config.opening_direction * velocity, elapsed_s);
    }
    return g->mode == GRIPPER_MODE_FAULT ? g->last_error : GRIPPER_OK;
}

/** @brief 上报传输失败，尝试卸流并使本次零位失效 */
GripperStatus gripper_transport_error(Gripper *g) {
    return fail(g, GRIPPER_PORT_ERROR);
}
