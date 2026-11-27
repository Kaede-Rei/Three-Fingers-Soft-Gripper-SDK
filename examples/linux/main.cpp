/** @file
 * @brief 使用达妙串口或 SocketCAN 运行同一套夹爪动作的示例
 */

#include <gripper/gripper.hpp>
#include <gripper/transport/damiao_usb2can.hpp>

#include <chrono>
#include <csignal>
#include <exception>
#include <iostream>
#include <memory>
#include <optional>
#include <string_view>
#include <thread>

namespace {

/** @brief 用于控制循环节拍与动作超时的单调时钟 */
using Clock = std::chrono::steady_clock;

/** @brief 由信号处理函数设置的中断标志 */
volatile std::sig_atomic_t interrupted = 0;

/** @brief 位置动作允许等待到位的最长时间 */
constexpr auto position_timeout = std::chrono::seconds(15);

/** @brief 示例依次运行的回零及工作位阶段 */
enum class Step {
    homing, ///< 建立机械零点并退开
    closing, ///< 前往闭合工作位
    half_opening, ///< 前往半开工作位
    opening ///< 前往张开工作位
};

/**
 * @brief 记录停止请求，由控制循环调用 SDK 停止
 * @param[in] signal_number 触发处理函数的信号编号
 */
void request_stop(int signal_number) {
    if (signal_number == SIGINT || signal_number == SIGTERM) {
        interrupted = 1;
    }
}

/** @brief 输出两种连接方式及对应的设备参数 */
void print_usage() {
    std::cout << "Usage: gripper_example --damiao SERIAL_PORT | --socketcan CAN_INTERFACE\n";
}

/**
 * @brief 输出失败动作及 SDK 返回的状态
 * @param[in] result SDK 返回值
 * @param[in] operation 动作名称
 * @return 调用成功时返回 true
 */
bool accepted(gripper::Status result, const char* operation) {
    if (result == gripper::Status::ok) {
        return true;
    }
    std::cerr << operation << ": " << gripper::to_string(result) << '\n';
    return false;
}

/**
 * @brief 提交零电流后给出示例退出码
 * @param[in,out] jaws 正在控制的夹爪实例
 * @param[in] exit_code 停止成功时保留的退出码
 * @return 停止成功时返回 exit_code，失败时返回 1
 */
int finish(gripper::Gripper& jaws, int exit_code) {
    return accepted(jaws.stop(), "stop") ? exit_code : 1;
}

/**
 * @brief 打开指定传输并运行公共的回零与工作位动作流程
 * @param[in] use_damiao 是否用达妙串口方式打开设备
 * @param[in] device 串口路径或 SocketCAN 接口名
 * @return 运动完成或收到停止请求且卸流成功时返回 0，失败时返回 1
 * @throws std::exception 打开传输、初始化实例或运行示例失败
 */
int run(bool use_damiao, const char* device) {
    std::optional<gripper::Status> home_result;
    const gripper::Config config;
    auto jaws = use_damiao
        ? std::make_unique<gripper::Gripper>(gripper::open_damiao_usb2can(device), config)
        : std::make_unique<gripper::Gripper>(device, config);

    if (interrupted) {
        return 0;
    }

    // 保存回零完成、取消或故障的最终结果
    const auto on_home = [&home_result](gripper::Status result) { home_result = result; };
    if (!accepted(jaws->home_enable(on_home), "home_enable")) {
        return finish(*jaws, 1);
    }

    auto step = Step::homing;
    auto next_tick = Clock::now();
    auto next_print = next_tick;
    auto position_deadline = Clock::time_point::max();
    while (!interrupted) {
        if (!accepted(jaws->poll(), "poll")) {
            return finish(*jaws, 1);
        }

        const auto now = Clock::now();
        const auto state = jaws->get_state();
        if (now >= next_print) {
            const auto position = jaws->get_position();
            const auto feedback = jaws->get_feedback();
            std::cout << "mode=" << gripper::to_string(state.mode)
                      << " feedback_valid=" << feedback.valid
                      << " velocity_rad_s=" << feedback.velocity_rad_s
                      << " current_raw=" << feedback.current_raw;
            if (position.opening_valid) {
                std::cout << " opening_rad=" << position.opening_rad;
            }
            std::cout << '\n';
            next_print = now + std::chrono::milliseconds(100);
        }

        if (step == Step::homing && home_result) {
            if (!accepted(*home_result, "home") || !accepted(jaws->close(), "close")) {
                return finish(*jaws, 1);
            }
            step = Step::closing;
            position_deadline = now + position_timeout;
        } else if (step != Step::homing && state.at_target) {
            if (step == Step::opening) {
                return finish(*jaws, 0);
            }
            if (step == Step::closing) {
                if (!accepted(jaws->half_open(), "half_open")) {
                    return finish(*jaws, 1);
                }
                step = Step::half_opening;
            } else {
                if (!accepted(jaws->open(), "open")) {
                    return finish(*jaws, 1);
                }
                step = Step::opening;
            }
            position_deadline = now + position_timeout;
        } else if (now >= position_deadline) {
            std::cerr << "Position target timed out\n";
            return finish(*jaws, 1);
        }

        next_tick += std::chrono::milliseconds(1);
        if (next_tick < now) {
            next_tick = now;
        }
        std::this_thread::sleep_until(next_tick);
    }
    return finish(*jaws, 0);
}

} // namespace

/**
 * @brief 解析设备参数并启动夹爪示例
 * @param[in] argc 命令行参数数量
 * @param[in] argv 命令行参数数组
 * @return 成功时返回 0，执行失败时返回 1，参数错误时返回 2
 */
int main(int argc, char** argv) {
    if (argc == 2 && (std::string_view(argv[1]) == "--help" || std::string_view(argv[1]) == "-h")) {
        print_usage();
        return 0;
    }
    if (argc != 3 || (std::string_view(argv[1]) != "--damiao" && std::string_view(argv[1]) != "--socketcan")) {
        print_usage();
        return 2;
    }

    std::signal(SIGINT, request_stop);
    std::signal(SIGTERM, request_stop);
    try {
        return run(std::string_view(argv[1]) == "--damiao", argv[2]);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
