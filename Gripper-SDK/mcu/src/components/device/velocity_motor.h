/** @file
 * @brief 速度电机的反馈类型和控制接口
 */

#ifndef _velocity_motor_h_
#define _velocity_motor_h_

#include <stdbool.h>
#include <stdint.h>

// ! ========================= 接 口 变 量 / Typedef 声 明 ========================= ! //

/** @brief 速度电机最新一帧反馈的输出轴位置、速度、电流及接收时间 */
typedef struct {
    float position_rad;       /**< 减速箱输出轴多圈位置，rad */
    float velocity_rad_s;     /**< 减速箱输出轴速度，rad/s */
    int16_t current_raw;      /**< 电调回传的转矩电流原始值 */
    uint32_t received_ms;     /**< 与控制周期同源的单调时钟，ms */
} VelocityMotorFeedback;

/** @brief 夹爪服务使用的速度控制和卸流接口 */
typedef struct {
    void *context; /**< 传给速度和停止回调的驱动上下文 */

    /**
     * @brief 按当前反馈运行一次速度环并提交控制输出
     * @param[in,out] context 具体电机驱动的上下文，驱动存储须在接口使用期间保持有效
     * @param[in] target_rad_s 原始电机坐标中的减速箱输出轴有符号目标速度，单位 rad/s
     * @param[in] elapsed_s 距上次控制周期经过的秒数，首次调用可为 0
     * @return 本次输出被底层接受时返回 true，控制或提交失败返回 false
     */
    bool (*set_velocity)(void *context, float target_rad_s, float elapsed_s);

    /**
     * @brief 清除速度环历史状态并提交零输出
     * @param[in,out] context 与 set_velocity 相同的有效驱动上下文
     * @return 零输出被底层接受时返回 true，提交失败返回 false
     * @note 此接口用于卸流，零速度目标仍应交给 set_velocity 运行速度环
     */
    bool (*stop)(void *context);
} VelocityMotorInterface;

// ! ========================= 接 口 函 数 声 明 ========================= ! //

#endif
