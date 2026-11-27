/** @file
 * @brief 夹爪调参终端、控制线程和会话记录
 */

#include <gripper/gripper.hpp>
#include <gripper/transport/damiao_usb2can.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

/** @brief 调参会话与串口枚举使用的文件系统命名空间别名 */
namespace fs = std::filesystem;
/** @brief 控制节拍和会话时间使用的单调时钟 */
using Clock = std::chrono::steady_clock;
/** @brief 调参终端所编辑和应用的 SDK 配置类型 */
using Config = gripper::Config;
/** @brief 退出信号处理函数写入的中断标记 */
volatile std::sig_atomic_t interrupted = 0;
/**
 * @brief 接收退出信号并设置中断标记
 * @note 信号处理函数只修改 sig_atomic_t 标记，退出由主线程与控制线程处理
 */
void signal_stop(int) { interrupted = 1; }
/**
 * @brief 读取 steady_clock 的单调毫秒计数
 * @return 自该时钟起点累计的毫秒数
 */
std::uint64_t monotonic_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now().time_since_epoch()).count();
}
/**
 * @brief 去除文本两端的空格、制表符与换行符
 * @param[in] s 待处理文本副本
 * @return 去除首尾空白后的文本，全为空白时返回空串
 */
std::string trim(std::string s) {
    const auto a = s.find_first_not_of(" \t\r\n");
    return a == std::string::npos ? "" : s.substr(a, s.find_last_not_of(" \t\r\n") - a + 1);
}
/**
 * @brief 将文本编码为带双引号的 CSV 字段
 * @param[in] s 字段原文，其中的双引号成对转义
 * @return 可直接写入 CSV 记录的字段
 */
std::string csv(std::string s) {
    std::string out = "\"";
    for (char c : s) { if (c == '"') out += '"'; out += c; }
    return out + '"';
}
/**
 * @brief 将完整字符串解析为有限浮点数
 * @param[in] s 数值文本
 * @return 解析后的数值，单位由调用方指定
 * @throws std::invalid_argument 文本没有可解析的数值
 * @throws std::out_of_range 数值超出 double 的解析范围
 * @throws std::runtime_error 存在未解析字符或结果不是有限数
 */
double number(const std::string &s) {
    std::size_t n = 0;
    const double v = std::stod(s, &n);
    if (n != s.size() || !std::isfinite(v)) throw std::runtime_error("数值无效: " + s);
    return v;
}
/**
 * @brief 检查目标类型范围后赋值，整数类型同时要求数值无小数部分
 * @tparam T 配置字段的数值类型
 * @param[out] out 转换成功后写入的字段
 * @param[in] value 调用方已解析的有限数值
 * @throws std::runtime_error 数值超出目标类型范围或无法精确表示为整数
 */
template<class T> void assign_number(T &out, double value) {
    if (value < std::numeric_limits<T>::lowest() || value > std::numeric_limits<T>::max() ||
        (std::numeric_limits<T>::is_integer && std::trunc(value) != value))
        throw std::runtime_error("数值超出类型范围");
    out = static_cast<T>(value);
}
/**
 * @def READ_CONFIG_FIELD(name)
 * @brief 将匹配的配置键解析为相应 SDK 数值字段
 * @param name 用作配置键和目标成员的字段名
 */

/**
 * @brief 按字段名解析并更新一项 SDK 配置
 * @param[in,out] c 待更新配置，字段单位沿用 gripper::Config
 * @param[in] key 配置字段名，closing_direction 会转换为相反的张开方向
 * @param[in] text 数值文本
 * @throws std::runtime_error 字段未知、方向无效、CAN ID 不为 1 或类型转换失败
 * @note 文本解析异常由 number 传递，关联字段校验由调用方完成
 */
void set_config(Config &c, const std::string &key, const std::string &text) {
    const double value = number(text);
    if (key == "closing_direction") {
        if (value != -1 && value != 1) throw std::runtime_error("闭合方向只接受 -1 或 +1");
        c.opening_direction = -static_cast<int>(value); return;
    }
    if (key == "can_id") { if (value != 1) throw std::runtime_error("本次固定物理 CAN ID 1"); return; }
#define READ_CONFIG_FIELD(name) if (key == #name) { assign_number(c.name, value); return; }
    READ_CONFIG_FIELD(current_limit_a) READ_CONFIG_FIELD(speed_kp) READ_CONFIG_FIELD(speed_ki) READ_CONFIG_FIELD(speed_kd)
    READ_CONFIG_FIELD(opening_direction) READ_CONFIG_FIELD(min_position_rad) READ_CONFIG_FIELD(max_position_rad)
    READ_CONFIG_FIELD(closed_position_rad) READ_CONFIG_FIELD(open_position_rad)
    READ_CONFIG_FIELD(position_kp) READ_CONFIG_FIELD(position_tolerance_rad) READ_CONFIG_FIELD(position_speed_rad_s)
    READ_CONFIG_FIELD(home_speed_rad_s) READ_CONFIG_FIELD(stall_speed_rad_s) READ_CONFIG_FIELD(home_current_raw)
    READ_CONFIG_FIELD(home_confirm_ms) READ_CONFIG_FIELD(home_timeout_ms) READ_CONFIG_FIELD(feedback_timeout_ms)
    READ_CONFIG_FIELD(backoff_position_rad) READ_CONFIG_FIELD(backoff_speed_rad_s)
#undef READ_CONFIG_FIELD
    throw std::runtime_error("未知参数: " + key);
}
/**
 * @def WRITE_CONFIG_FIELD(name)
 * @brief 将一个 SDK 数值字段写入配置流
 * @param name 用作配置键和数据来源的字段名
 */

/**
 * @brief 将完整 SDK 配置写为逐行键值文本
 * @param[in,out] out 调用方持有的输出流
 * @param[in] c 要保存的配置
 * @param[in] prefix 直接拼接在模型与参数字段名前的文本
 * @note 文件创建、刷新与关闭由调用方负责，浮点数保留往返读取所需精度
 */
void write_config(std::ostream &out, const Config &c, const std::string &prefix) {
    out << std::setprecision(std::numeric_limits<float>::max_digits10);
    out << prefix << "model=m2006_c610\n";
#define WRITE_CONFIG_FIELD(name) out << prefix << #name << '=' << +c.name << '\n';
    WRITE_CONFIG_FIELD(can_id) WRITE_CONFIG_FIELD(current_limit_a) WRITE_CONFIG_FIELD(speed_kp) WRITE_CONFIG_FIELD(speed_ki) WRITE_CONFIG_FIELD(speed_kd)
    WRITE_CONFIG_FIELD(opening_direction) WRITE_CONFIG_FIELD(min_position_rad) WRITE_CONFIG_FIELD(max_position_rad)
    WRITE_CONFIG_FIELD(closed_position_rad) WRITE_CONFIG_FIELD(open_position_rad) WRITE_CONFIG_FIELD(position_kp)
    WRITE_CONFIG_FIELD(position_tolerance_rad) WRITE_CONFIG_FIELD(position_speed_rad_s) WRITE_CONFIG_FIELD(home_speed_rad_s)
    WRITE_CONFIG_FIELD(stall_speed_rad_s) WRITE_CONFIG_FIELD(home_current_raw) WRITE_CONFIG_FIELD(home_confirm_ms)
    WRITE_CONFIG_FIELD(home_timeout_ms) WRITE_CONFIG_FIELD(feedback_timeout_ms) WRITE_CONFIG_FIELD(backoff_position_rad) WRITE_CONFIG_FIELD(backoff_speed_rad_s)
#undef WRITE_CONFIG_FIELD
}
/**
 * @brief 将数值格式化为六位有效数字的菜单文本
 */
std::string decimal(double value);
/**
 * @brief 检查指定配置字段及其关联约束，生成编辑提示
 * @param[in] c 包含本次修改的候选配置
 * @param[in] key 正在检查的字段名
 * @return 首项错误的中文说明，通过本函数检查时返回空串
 * @note SDK 在实际应用配置时执行自身的完整校验
 */
std::string field_issue(const Config &c, const std::string &key) {
    if (key=="home_speed_rad_s" || key=="stall_speed_rad_s") {
        if(c.home_speed_rad_s<=0)return "回零速度必须大于 0 rad/s";
        if(c.stall_speed_rad_s<0)return "碰停低速阈值不能小于 0 rad/s";
        if(c.stall_speed_rad_s>=c.home_speed_rad_s)return "低速阈值 "+decimal(c.stall_speed_rad_s)+" 必须小于回零速度 "+decimal(c.home_speed_rad_s)+" rad/s";
    }
    if(key=="backoff_position_rad"||key=="position_tolerance_rad"){
        if(c.position_tolerance_rad<=0)return "到位容差必须大于 0 rad";
        if(c.backoff_position_rad<=c.position_tolerance_rad)return "退开距离 "+decimal(c.backoff_position_rad)+" 必须大于到位容差 "+decimal(c.position_tolerance_rad)+" rad";
    }
    if(key=="current_limit_a"&&(c.current_limit_a<=0||c.current_limit_a>10))return "电流上限 "+decimal(c.current_limit_a)+" A 超出 (0,10] A";
    if(key=="home_current_raw"&&c.home_current_raw>32768)return "零位电流阈值超出 0–32768 raw";
    if(key=="opening_direction"||key=="closing_direction")if(c.opening_direction<-1||c.opening_direction>1)return "闭合方向只接受正转或反转";
    if(key=="position_speed_rad_s"&&(c.position_speed_rad_s<=0||c.position_speed_rad_s>100))return "位置速度 "+decimal(c.position_speed_rad_s)+" rad/s 超出 (0,100]";
    if(key=="position_kp"&&c.position_kp<=0)return "位置比例必须大于 0 1/s";
    if(key=="speed_kp"&&c.speed_kp<=0)return "速度比例必须大于 0";
    if((key=="speed_ki"&&c.speed_ki<0)||(key=="speed_kd"&&c.speed_kd<0))return "速度积分和微分不能小于 0";
    if(key=="backoff_speed_rad_s"&&c.backoff_speed_rad_s<=0)return "退开速度必须大于 0 rad/s";
    if(key=="home_confirm_ms"||key=="home_timeout_ms"){
        if(c.home_confirm_ms==0)return "碰停确认时间必须大于 0 ms";
        if(c.home_timeout_ms<=c.home_confirm_ms||c.home_timeout_ms>=0x80000000u)return "回零总超时必须大于确认时间且小于 2147483648 ms";
    }
    if(key=="feedback_timeout_ms"&&(c.feedback_timeout_ms==0||c.feedback_timeout_ms>=c.home_timeout_ms))return "反馈超时必须大于 0 且小于回零总超时";
    if(key=="min_position_rad"||key=="max_position_rad"||key=="closed_position_rad"||key=="open_position_rad"){
        if(c.min_position_rad<0||c.max_position_rad<0||c.closed_position_rad<c.min_position_rad||c.open_position_rad<0)
            return "位置须满足 0 ≤ 最小位置 ≤ 闭合位，张开位不能小于 0";
        if(c.max_position_rad==0){
            if(c.min_position_rad!=0||c.closed_position_rad!=0||c.open_position_rad!=0)return "范围未设时最小、闭合、张开位置须均为 0";
        }else if(c.max_position_rad<=c.min_position_rad||c.closed_position_rad>c.max_position_rad||
                 (c.open_position_rad!=0&&(c.open_position_rad<=c.closed_position_rad||c.open_position_rad>c.max_position_rad)))
            return "须满足 最小位置 ≤ 闭合位 < 张开位 ≤ 最大位置；张开位 0 表示未设";
    }
    return "";
}
/**
 * @brief 汇总整定配置的字段提示，并按需检查回零必填项
 * @param[in] c 待检查的候选配置
 * @param[in] require_home 为 true 时要求闭合方向和堵转阈值已设置
 * @return 首项错误说明，通过时返回空串
 */
std::string config_issue(const Config &c,bool require_home=false){
    const std::vector<std::string> keys{"current_limit_a","closing_direction","home_speed_rad_s","home_current_raw","home_confirm_ms","feedback_timeout_ms","backoff_position_rad","backoff_speed_rad_s","speed_kp","speed_ki","speed_kd","position_kp","position_speed_rad_s","max_position_rad"};
    for(const auto &key:keys){const auto issue=field_issue(c,key);if(!issue.empty())return issue;}
    if(require_home&&c.opening_direction==0)return "闭合方向尚未设置";
    if(require_home&&c.home_current_raw==0)return "零位电流阈值尚未设置";
    return "";
}
/**
 * @def CHECK(key, label)
 * @brief 回零相关字段有待用修改时返回对应标签
 * @param key 要比较的 SDK 配置成员
 * @param label 检测到差异时返回的中文字段名
 */

/**
 * @brief 找出尚未应用的首项回零相关参数
 * @param[in] a 当前已用配置
 * @param[in] d 当前待用配置
 * @return 首项差异的中文字段名，所检查字段一致时返回空串
 */
std::string home_pending(const Config &a,const Config &d){
#define CHECK(key,label) if(a.key!=d.key)return label;
    CHECK(opening_direction,"闭合方向") CHECK(home_speed_rad_s,"回零速度") CHECK(home_current_raw,"零位电流阈值")
    CHECK(home_confirm_ms,"确认时间") CHECK(stall_speed_rad_s,"低速阈值") CHECK(backoff_position_rad,"退开距离")
    CHECK(backoff_speed_rad_s,"退开速度") CHECK(current_limit_a,"电流上限") CHECK(home_timeout_ms,"回零总超时")
    CHECK(feedback_timeout_ms,"反馈超时")
#undef CHECK
    return "";
}
/** @brief 速度试验、位置步进与采样的工具参数 */
struct TuningSettings {
    double speed_rad_s=0.1; ///< 速度试验的目标幅值，rad/s
    double duration_s=2; ///< 速度试验持续时间，s
    double step_rad=0.01; ///< 手动位置调整的步长，rad
    std::string sample_type="free"; ///< 当前选择的空转或碰停采样类型
};
/**
 * @brief 检查速度试验、持续时间、位置步长和采样类型
 * @param[in] t 速度单位 rad/s，持续时间单位 s，步长单位 rad
 * @return 首项错误说明，全部通过时返回空串
 */
std::string tuning_issue(const TuningSettings &t){
    if(!std::isfinite(t.speed_rad_s)||t.speed_rad_s<=0||t.speed_rad_s>100)return "试验速度须在 (0,100] rad/s 内";
    if(!std::isfinite(t.duration_s)||t.duration_s<=0||t.duration_s>3600)return "试验时长须在 (0,3600] s 内";
    if(!std::isfinite(t.step_rad)||t.step_rad<=0||t.step_rad>100)return "试探步长须在 (0,100] rad 内";
    if(t.sample_type!="free"&&t.sample_type!="stall")return "采样类型须为 free 或 stall";
    return "";
}
/**
 * @brief 修改一项工具整定参数并检查整组参数
 * @param[in,out] t 待修改的整定参数，调用方使用副本完成提交
 * @param[in] key speed_rad_s、duration_s、step_rad 或 sample_type
 * @param[in] value 数值文本或 free、stall 采样类型
 * @throws std::runtime_error 字段未知或修改后的整定参数无效
 * @note 数值字段的解析异常由 number 传递
 */
void set_tuning(TuningSettings &t,const std::string &key,const std::string &value){
    if(key=="speed_rad_s")t.speed_rad_s=number(value);
    else if(key=="duration_s")t.duration_s=number(value);
    else if(key=="step_rad")t.step_rad=number(value);
    else if(key=="sample_type")t.sample_type=value;
    else throw std::runtime_error("未知整定参数："+key);
    const auto issue=tuning_issue(t);if(!issue.empty())throw std::runtime_error(issue);
}
/**
 * @brief 将工具整定参数写为可重新加载的键值文本
 * @param[in,out] out 调用方持有的输出流
 * @param[in] t 速度试验、持续时间、位置步长与采样类型
 * @param[in] prefix 直接拼接在工具参数字段名前的文本
 * @note 本函数借用输出流，文件生命周期由调用方管理
 */
void write_tuning(std::ostream &out,const TuningSettings &t,const std::string &prefix){
    out<<std::setprecision(17)<<prefix<<"speed_rad_s="<<t.speed_rad_s<<'\n'
       <<prefix<<"duration_s="<<t.duration_s<<'\n'<<prefix<<"step_rad="<<t.step_rad<<'\n'
       <<prefix<<"sample_type="<<t.sample_type<<'\n';
}
/** @brief 配置文件加载的 SDK 参数、工具参数与来源 */
struct Profile {
    Config config; ///< 从文件读入的 SDK 参数
    TuningSettings tuning; ///< 从文件读入的调参工具参数
    std::string source; ///< 配置文件的来源路径
};
/**
 * @brief 从配置文件读取 SDK 草稿、工具整定参数与来源路径
 * @param[in] path 配置文件路径
 * @return 读取的参数与绝对来源路径，缺省字段沿用对应结构的初值
 * @throws std::runtime_error 文件打不开、格式或型号无效、字段未知或没有可用参数
 * @note 读取 draft. 和无前缀字段，忽略 applied. 与 runtime. 字段
 * @note 字段解析异常由底层转换函数传递，输入文件在本次调用结束时关闭
 */
Profile load_profile(const fs::path &path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("无法读取配置: " + path.string());
    Profile profile;profile.source=fs::absolute(path).string();
    bool saw = false;
    std::string line;
    while (std::getline(in, line)) {
        line = trim(line);
        if (line.empty() || line[0] == '#') continue;
        const auto pos = line.find('=');
        if (pos == std::string::npos) throw std::runtime_error("配置行缺少 =");
        auto key = trim(line.substr(0, pos));
        const auto val = trim(line.substr(pos + 1));
        if (key.rfind("applied.", 0) == 0 || key.rfind("runtime.", 0) == 0) continue;
        if (key.rfind("draft.", 0) == 0) key = key.substr(6);
        if(key.rfind("tuning.",0)==0)set_tuning(profile.tuning,key.substr(7),val);
        else if (key == "model") { if (val != "m2006_c610") throw std::runtime_error("本次仅 M2006/C610"); }
        else set_config(profile.config, key, val);
        saw = true;
    }
    if (!in.eof()) throw std::runtime_error("读取配置失败");
    if (!saw) throw std::runtime_error("文件中没有 draft 配置");
    return profile;
}

/** @brief 供操作者选择的串口入口及其实际设备路径 */
struct Port {
    std::string path; ///< 提供给用户打开的设备路径
    std::string target; ///< 路径指向的实际串口设备
};
/**
 * @brief 枚举 by-id、ttyACM 与 ttyUSB 串口入口并按路径排序
 * @return 可枚举到的入口路径与符号链接解析结果
 */
std::vector<Port> scan_ports() {
    std::vector<Port> ports;
    std::error_code ec;
    for (const auto &dir : {fs::path("/dev/serial/by-id"), fs::path("/dev")}) {
        fs::directory_iterator it(dir, ec), end;
        if (ec) { ec.clear(); continue; }
        for (; it != end; it.increment(ec)) {
            if (ec) { ec.clear(); break; }
            const auto name = it->path().filename().string();
            if (dir == "/dev" && name.rfind("ttyACM", 0) != 0 && name.rfind("ttyUSB", 0) != 0) continue;
            auto resolved = fs::canonical(it->path(), ec);
            if (ec) { ec.clear(); resolved = it->path(); }
            ports.push_back({it->path().string(), resolved.string()});
        }
    }
    std::sort(ports.begin(), ports.end(),
        /** @brief 按串口入口路径排列候选项 */
        [](const Port &a, const Port &b) { return a.path < b.path; });
    return ports;
}
/**
 * @brief 向标准输出显示串口编号、入口与解析后的设备路径
 * @param[in] ports 待显示的串口列表，空列表时提示可手输路径
 */
void list_ports(const std::vector<Port> &ports) {
    if (ports.empty()) std::cout << "未发现串口；可手输 /dev/... 路径\n";
    for (std::size_t i = 0; i < ports.size(); ++i) {
        std::cout << i + 1 << ") " << ports[i].path;
        if (ports[i].path != ports[i].target) std::cout << " -> " << ports[i].target;
        std::cout << '\n';
    }
}
/**
 * @brief 从标准输入读取串口编号或完整路径
 * @return 选中的串口入口，读到输入结束或 q 时返回空串
 * @throws std::runtime_error 编号越界或不是整数
 * @note 编号解析异常由 number 传递，返回的路径由后续连接流程打开
 */
std::string select_port() {
    const auto ports = scan_ports(); list_ports(ports);
    std::cout << "选择串口编号或输入完整路径（q 退出）: " << std::flush;
    std::string answer;
    if (!std::getline(std::cin, answer) || answer == "q") return "";
    answer = trim(answer);
    if (!answer.empty() && answer[0] == '/') return answer;
    const auto n = number(answer);
    if (n < 1 || n > ports.size() || std::trunc(n) != n) throw std::runtime_error("串口编号无效");
    return ports[static_cast<std::size_t>(n) - 1].path;
}

/** @brief 本次采样段内的电流幅值统计 */
struct Segment {
    std::string label = "off"; ///< 当前采样段名称
    std::uint64_t count = 0; ///< 累计反馈样本数
    double sum = 0; ///< 电流幅值的累计和
    double sum_sq = 0; ///< 电流幅值平方的累计和，用于计算 RMS
    int min = 0; ///< 已采样的最小电流幅值
    int max = 0; ///< 已采样的最大电流幅值
    /**
     * @brief 累计一份转矩电流反馈的绝对值统计
     * @param[in] raw 电调反馈的有符号原始电流值，单位 raw
     */
    void add(int raw) {
        raw = std::abs(raw);
        if (count++ == 0) min = max = raw;
        else { min = std::min(min, raw); max = std::max(max, raw); }
        sum += raw; sum_sq += static_cast<double>(raw) * raw;
    }
    /**
     * @brief 生成当前采样段的数量与电流幅值统计
     * @return 采样标签、数量，以及有样本时的最小值、均值、最大值和 RMS
     */
    std::string summary() const {
        std::ostringstream s;
        s << label << " n=" << count;
        if (count) s << " |raw| min/avg/max=" << min << '/' << sum / count << '/' << max
                     << " RMS=" << std::sqrt(sum_sq / count);
        return s.str();
    }
};
/** @brief 控制线程发布给界面与会话的状态副本 */
struct Snapshot {
    Config applied; ///< 控制器正在使用的参数
    Config draft; ///< 已编辑待应用的参数
    gripper::StateInfo state; ///< 当前夹爪状态和运行目标
    gripper::PositionInfo position; ///< 当前输出轴位置和夹爪开度
    gripper::Feedback feedback; ///< 当前速度、电流及反馈有效性
    std::string segment; ///< 当前采样段名称
    bool connected = false; ///< 串口是否已打开
    std::string apply_error; ///< 最近一次应用参数的错误说明
    std::uint64_t apply_receipt = 0; ///< 应用参数的累计回执编号
    TuningSettings tuning_applied; ///< 生效的调参工具参数
    TuningSettings tuning_draft; ///< 待应用的调参工具参数
    std::string port; ///< 当前串口路径
    std::string config_source; ///< 草稿配置的加载来源
    std::string startup_config; ///< 启动配置的写入路径
    int baud=921600; ///< USB 串口波特率，bit/s
    std::map<std::string,std::string> api; ///< 各个 SDK 操作的最近结果
    std::map<std::string,std::string> samples; ///< 各已结束采样段的统计摘要
    /** @brief 本次位置动作的目标、阶段和测量结果 */
    struct Trial {
        bool active=false; ///< 位置动作是否正在测量
        bool finished=false; ///< 测量是否已结束并保留结果
        double target_rad=0; ///< 位置试验的目标开度，rad
        double peak_rad_s=0; ///< 试验期间的最高速度幅值，rad/s
        double elapsed_s=0; ///< 试验已耗时，s
        double average_rad_s=0; ///< 开度净变化的幅值除以耗时，rad/s
        double error_rad=0; ///< 目标开度减实际开度，rad
        std::string phase="未开始"; ///< 显示给操作者的试验阶段
    } trial; ///< 当前或最近一次位置试验的快照
    bool promote=false; ///< 本快照是否要求写入启动配置
};
/**
 * @def COPY(key)
 * @brief 将当前页面的一个待用字段合并到结果副本
 * @param key 待合并的 SDK 配置成员
 */

/**
 * @brief 将指定页面的 SDK 草稿字段合并到已用配置副本
 * @param[in] result 当前已用配置的副本
 * @param[in] draft 待用配置
 * @param[in] page connection、speed、home、position、work 或 all
 * @return 仅合入指定页面字段后的候选配置
 * @throws std::runtime_error 页面名称未知
 */
Config page_config(Config result,const Config &draft,const std::string &page){
    if(page=="all")return draft;
#define COPY(key) result.key=draft.key;
    if(page=="connection"){COPY(feedback_timeout_ms)}
    else if(page=="speed"){COPY(current_limit_a) COPY(opening_direction)}
    else if(page=="home"){
        COPY(opening_direction) COPY(home_speed_rad_s) COPY(stall_speed_rad_s) COPY(home_current_raw)
        COPY(home_confirm_ms) COPY(home_timeout_ms) COPY(feedback_timeout_ms)
        COPY(backoff_position_rad) COPY(backoff_speed_rad_s) COPY(current_limit_a)
    }else if(page=="position"){
        COPY(position_kp) COPY(position_tolerance_rad) COPY(position_speed_rad_s) COPY(current_limit_a)
        COPY(speed_kp) COPY(speed_ki) COPY(speed_kd)
    }else if(page=="work"){
        COPY(min_position_rad) COPY(max_position_rad) COPY(closed_position_rad) COPY(open_position_rad)
    }else throw std::runtime_error("未知流程页面："+page);
#undef COPY
    return result;
}
/**
 * @brief 按页面合并工具整定参数，保持其它页面的已用值
 * @param[in] result 当前已用整定参数的副本
 * @param[in] draft 待用整定参数
 * @param[in] page speed 合入速度、时长与类型，position 合入步长，all 合入全部
 * @return 合并后的候选参数，其它页面名称保持输入副本
 */
TuningSettings page_tuning(TuningSettings result,const TuningSettings &draft,const std::string &page){
    if(page=="all")return draft;
    if(page=="speed"){result.speed_rad_s=draft.speed_rad_s;result.duration_s=draft.duration_s;result.sample_type=draft.sample_type;}
    if(page=="position")result.step_rad=draft.step_rad;
    return result;
}
/**
 * @brief 比较本页候选值与已用值，判断是否存在待应用修改
 * @param[in] s 含 SDK 与工具参数的界面快照
 * @param[in] page 要比较的页面名称
 * @return 本页应用会改变已用参数时返回 true
 * @throws std::runtime_error SDK 参数页面名称未知
 */
bool page_pending(const Snapshot &s,const std::string &page){
    std::ostringstream applied,proposed;
    write_config(applied,s.applied,"");write_tuning(applied,s.tuning_applied,"tuning.");
    write_config(proposed,page_config(s.applied,s.draft,page),"");
    write_tuning(proposed,page_tuning(s.tuning_applied,s.tuning_draft,page),"tuning.");
    return applied.str()!=proposed.str();
}
/** @brief 控制线程待执行的文本指令与可选配置 */
struct Command {
    std::string line; ///< 输入指令原文
    bool has_config = false; ///< 是否随指令携带已解析的配置
    Config config; ///< 随指令载入的 SDK 参数
    TuningSettings tuning{}; ///< 随指令载入的工具参数
    std::string source{}; ///< 随指令载入的配置来源
};
/** @brief 待写入会话的一条遥测、帧或事件记录 */
struct Record {
    char kind; ///< 记录类型，T 为遥测，F 为帧，E 为事件
    std::string line; ///< 待写入对应 CSV 的记录正文
};
/** @brief 界面线程与控制线程共享的状态、命令和日志队列 */
struct Shared {
    std::mutex mutex; ///< 保护共享队列和界面快照
    std::deque<Command> commands; ///< 待控制线程处理的命令
    std::deque<Record> records; ///< 待主线程写出的日志记录
    std::deque<Snapshot> saves; ///< 待主线程保存的会话快照
    Snapshot snapshot; ///< 已发布给界面的最新快照
    std::atomic<bool> stop{false}; ///< 界面请求撤销动作并卸流
    std::atomic<bool> quit{false}; ///< 界面请求退出控制线程
    std::atomic<bool> done{false}; ///< 控制线程已经结束
    std::atomic<int> exit_code{0}; ///< 控制线程记录的进程退出状态
    std::atomic<bool> save_requested{false}; ///< 请求保存当前会话
    std::atomic<bool> promote_requested{false}; ///< 请求更新启动配置
    /**
     * @brief 在线程锁内追加一条待写日志
     * @param[in] kind T 为遥测，F 为 CAN 帧，E 为事件
     * @param[in] s 已编码的 CSV 记录正文
     * @note 可由界面或控制线程调用，落盘由主线程消费队列
     */
    void log(char kind, const std::string &s) { std::lock_guard<std::mutex> l(mutex); records.push_back({kind, s}); }
    /**
     * @brief 为事件文本添加单调时间戳并送入日志队列
     * @param[in] s 需要按 CSV 转义的事件原文
     */
    void event(const std::string &s) { log('E', std::to_string(monotonic_ms()) + ',' + csv(s)); }
    /**
     * @brief 将一条用户命令移入控制线程的待执行队列
     * @param[in] c 包含文本和可选配置快照的命令值
     */
    void command(Command c) { std::lock_guard<std::mutex> l(mutex); commands.push_back(std::move(c)); }
    /**
     * @brief 在线程锁内复制最新控制快照
     * @return 调用方独立持有的界面快照
     */
    Snapshot get() { std::lock_guard<std::mutex> l(mutex); return snapshot; }
};

/** @brief 记录底层 CAN 传输的收发帧并保留原始反馈时间戳 */
class LoggedCanTransport final : public gripper::CanTransport {
    std::unique_ptr<gripper::CanTransport> transport_; ///< 被包装的 SDK 传输
    Shared &shared_; ///< 用于写帧日志的共享队列
    std::string &segment_; ///< 每条帧日志引用的当前采样段
    /**
     * @brief 将一帧收发结果编码为日志记录并入队
     * @param[in] direction RX 或 TX
     * @param[in] f 标准 CAN 帧及原始接收毫秒时间戳
     * @param[in] success 传输调用是否成功
     * @note 由控制线程调用，记录归 Shared 队列持有
     */
    void frame_log(const char *direction, const gripper::CanFrame &f, bool success) {
        std::ostringstream s;
        s << monotonic_ms() << ',' << direction << ',' << f.received_ms << ',' << f.id << ','
          << +f.size << ',' << success << ',' << csv(segment_) << ',';
        for (auto b : f.data) s << std::hex << std::setw(2) << std::setfill('0') << +b;
        shared_.log('F', s.str());
    }
public:
    /**
     * @brief 接管底层传输并关联会话日志上下文
     * @param[in] transport 已打开的 CAN 传输对象
     * @param[in,out] shared 收发记录的共享队列
     * @param[in] segment 当前采样段名称的借用引用
     * @note 实例由控制线程持有，shared 和 segment 必须覆盖实例的有效期
     */
    LoggedCanTransport(std::unique_ptr<gripper::CanTransport> transport, Shared &shared,
                       std::string &segment)
        : transport_(std::move(transport)), shared_(shared), segment_(segment) {}
    /**
     * @brief 发送标准 CAN 帧并记录发送结果
     * @param[in] f 调用期间借用的待发帧
     * @return 本地串口完整写入协议帧时返回 true
     */
    bool send(const gripper::CanFrame &f) override {
        const bool result = transport_->send(f);
        frame_log("TX", f, result); return result;
    }
    /**
     * @brief 非阻塞取出后台接收帧，并记录成功取出的帧
     * @param[out] f 有帧时写入帧内容及后台采集的时间戳
     * @return 帧、暂时无帧或传输错误
     */
    gripper::ReceiveResult receive(gripper::CanFrame &f) override {
        const auto result = transport_->receive(f);
        if (result == gripper::ReceiveResult::frame) frame_log("RX", f, true);
        return result;
    }
    /**
     * @brief 读取底层传输使用的单调毫秒时钟
     * @return 与 received_ms 相同时间基准的 uint32_t 计数
     */
    std::uint32_t now_ms() const override { return transport_->now_ms(); }
};

/**
 * @brief 将逗号替换为空格后拆分脚本命令参数
 * @param[in] line 命令文本副本
 * @return 按逗号与空白分隔的非空参数
 */
std::vector<std::string> tokens(std::string line) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream in(line);
    std::vector<std::string> v;
    for (std::string s; in >> s;) v.push_back(s);
    return v;
}
/**
 * @brief 识别停止操作需要从队列中清除的运动命令
 * @param[in] command 待判断的命令值
 * @return 速度、回零或位置运动命令返回 true，配置加载和空命令返回 false
 */
bool is_motion(const Command &command) {
    const auto args=tokens(command.line);
    if(args.empty()||command.has_config)return false;
    const auto &op=args[0];
    return op=="velocity"||op=="v"||op=="home"||op=="goto"||op=="pos"||op=="+"||op=="-"||op=="open"||op=="close"||op=="half_open";
}
/**
 * @brief 用 SDK 打开达妙串口并接上当前会话的帧日志
 * @param[in] port Linux 串口路径
 * @param[in] baud UART 波特率，单位 bit/s
 * @param[in,out] shared 会话的日志队列
 * @param[in,out] segment 当前采样段，在包装传输释放前保持有效
 * @return 日志包装后的 CAN 传输
 */
std::unique_ptr<gripper::CanTransport> open_transport(
    const std::string &port, int baud, Shared &shared, std::string &segment) {
    return std::make_unique<LoggedCanTransport>(
        gripper::open_damiao_usb2can(port, static_cast<std::uint32_t>(baud)), shared, segment);
}

/**
 * @brief 在独立控制线程中驱动 SDK、处理命令并发布整定快照
 * @param[in,out] s 与主线程共享的命令、日志、保存请求和快照队列
 * @param[in] port 初始串口路径，重连命令可更新本线程持有的路径
 * @param[in] baud UART 波特率，单位 bit/s
 * @param[in] initial 初始待用 SDK 配置、工具参数和加载来源
 * @param[in] startup_config 推广已用参数时使用的文件目标路径
 * @note 本线程独占 SDK 调用，目标控制周期为 1 ms，磁盘写入交给主线程
 * @note 连接或控制异常写入事件和退出码，线程结束时设置 done 标记
 */
void control_worker(Shared &s,std::string port,int baud,Profile initial,fs::path startup_config){
    std::string segment="off";
    Segment stats;
    try {
        std::map<std::string,std::string> api{{"init","ok"}},samples;
        auto sdk=std::make_unique<gripper::Gripper>(open_transport(port, baud, s, segment),Config{});
        Config draft=initial.config;
        TuningSettings applied_tuning,draft_tuning=initial.tuning;
        std::string source=initial.source.empty()?"SDK 默认配置":initial.source;
        Snapshot::Trial trial;
        double trial_start_position=0;
        Clock::time_point trial_started;
        std::string trial_operation;
        auto velocity_end=Clock::time_point::max(),next=Clock::now();
        std::uint64_t last_log=0,apply_receipt=0;
        std::uint32_t last_stats_stamp=0;
        bool has_stats_stamp=false;
        std::string apply_error;
        /**
         * @brief 更新接口结果及其显示别名，并写入操作事件
         * op：SDK 操作名称
         * result：操作返回状态
         */
        auto event_status=[&](const std::string &op,gripper::Status result){
            api[op]=gripper::to_string(result);
            if(op=="velocity")api["set_velocity"]=gripper::to_string(result);
            if(op=="goto")api["set_position"]=gripper::to_string(result);
            if(op=="home_enable")api["home"]=result==gripper::Status::ok?"已接受，等待回调":gripper::to_string(result);
            s.event(op+": "+gripper::to_string(result));
        };
        /**
         * @brief 汇集 SDK 读回值、参数草稿和本轮试验记录
         * 返回：控制线程当前状态的按值快照
         */
        auto snapshot=[&]{
            Snapshot snap;
            snap.applied=sdk->get_config();snap.draft=draft;snap.state=sdk->get_state();
            snap.position=sdk->get_position();snap.feedback=sdk->get_feedback();
            snap.segment=stats.summary();snap.connected=true;snap.apply_error=apply_error;snap.apply_receipt=apply_receipt;
            snap.tuning_applied=applied_tuning;snap.tuning_draft=draft_tuning;
            snap.port=port;snap.baud=baud;snap.config_source=source;snap.startup_config=startup_config.string();
            snap.api=api;snap.samples=samples;snap.trial=trial;
            return snap;
        };
        /**
         * @brief 将新控制快照发布到界面共享区
         */
        auto publish=[&]{auto snap=snapshot();std::lock_guard<std::mutex> lock(s.mutex);s.snapshot=std::move(snap);};
        /**
         * @brief 结束正在进行的位置试验并记录原因
         * reason：试验结束时显示的阶段说明
         */
        auto finish_trial=[&](const std::string &reason){
            if(trial.active){trial.active=false;trial.phase=reason;}
        };
        /**
         * @brief 取消速度定时与位置试验，并通过 SDK 卸流
         * operation：写入事件日志的停止原因
         * 返回：SDK 停止操作的状态
         */
        auto stop=[&](const std::string &operation){
            velocity_end=Clock::time_point::max();finish_trial("已停止");
            const auto result=sdk->stop();event_status("stop",result);s.event(operation);
            return result;
        };
        /**
         * @brief 停止输出后校验并提交本页 SDK 和工具参数
         * page：需要应用的页面名称
         * @note 记录每次应用请求的回执，成功时才替换已用工具参数
         */
        auto apply=[&](const std::string &page){
            ++apply_receipt;
            if(stop("应用本页前卸流")!=gripper::Status::ok){apply_error="停止输出失败，参数未应用";return;}
            const auto proposed=page_config(sdk->get_config(),draft,page);
            const auto proposed_tuning=page_tuning(applied_tuning,draft_tuning,page);
            apply_error=config_issue(proposed);
            if(apply_error.empty())apply_error=tuning_issue(proposed_tuning);
            if(!apply_error.empty()){api["apply"]="invalid_argument";s.event("应用失败："+apply_error);return;}
            const auto result=sdk->apply_config(proposed);event_status("apply",result);
            if(result==gripper::Status::ok){applied_tuning=proposed_tuning;apply_error.clear();s.event("本页参数已应用："+page);}
            else {apply_error="SDK 拒绝应用参数："+std::string(gripper::to_string(result));s.event("应用失败："+apply_error);}
        };
        /**
         * @brief 基于当前控制快照检查本页待用修改
         * page：页面名称
         * 返回：本页候选值与已用值不同时返回 true
         */
        auto pending=[&](const std::string &page){return page_pending(snapshot(),page);};
        /**
         * @brief 调用位置类 SDK 接口并启动本轮响应统计
         * op：close、open、half_open 或普通位置操作名称
         * target：普通位置命令的目标开度，单位 rad
         * 异常：std::runtime_error 位置参数或工作位仍有未应用修改
         */
        auto position_command=[&](const std::string &op,float target){
            if(pending("position")||pending("work"))throw std::runtime_error("位置或工作位存在待用修改，请先在对应页按 A 应用");
            gripper::Status result;
            if(op=="close")result=sdk->close();
            else if(op=="open")result=sdk->open();
            else if(op=="half_open")result=sdk->half_open();
            else result=sdk->set_position(target);
            event_status(op,result);
            if(result!=gripper::Status::ok)return;
            trial={};trial.active=true;trial.phase="移动中";
            trial.target_rad=sdk->get_state().target_position_rad;
            trial_start_position=sdk->get_position().opening_rad;
            trial_started=Clock::now();trial_operation=op;
        };
        s.event("连接成功；M2006/C610 ID1，RX0x201/TX0x200；已载入夹爪默认参数，未下发运动命令");
        publish();
        while(!s.quit&&!interrupted){
            bool discard_motion=false;
            if(s.stop.exchange(false)){
                {std::lock_guard<std::mutex> lock(s.mutex);s.commands.erase(std::remove_if(s.commands.begin(),s.commands.end(),is_motion),s.commands.end());}
                discard_motion=true;stop("停止并清除待执行运动命令");
            }
            if(Clock::now()>=velocity_end)stop("速度试验到时卸流，停稳后再启动");
            std::deque<Command> commands;
            {std::lock_guard<std::mutex> lock(s.mutex);commands.swap(s.commands);}
            for(const auto &command:commands){
                if(s.quit||interrupted)break;
                if(s.stop.exchange(false)){discard_motion=true;stop("停止并清除待执行运动命令");}
                if(discard_motion&&is_motion(command))continue;
                try {
                    const auto args=tokens(command.line);if(args.empty())continue;
                    const auto &op=args[0];
                    /**
                     * @brief 检查当前脚本命令的参数数量
                     * n：预期参数数量，包含命令名
                     * 异常：std::runtime_error 实际数量与预期不符
                     */
                    auto count=[&](std::size_t n){if(args.size()!=n)throw std::runtime_error("参数数量不正确");};
                    s.event("命令: "+command.line);
                    if(command.has_config){
                        draft=command.config;draft_tuning=command.tuning;source=command.source;
                        s.event("配置已加载到 draft；尚未应用，运行零点未恢复");
                    }else if(op=="set"){
                        count(3);auto proposed=draft;set_config(proposed,args[1],args[2]);draft=proposed;
                        if(!apply_error.empty())apply_error=config_issue(draft);
                        s.event("draft 已更新；用 A 应用本页参数");
                    }else if(op=="set_tuning"){
                        count(3);auto proposed=draft_tuning;set_tuning(proposed,args[1],args[2]);draft_tuning=proposed;
                        s.event("draft 已更新；用 A 应用本页参数");
                    }else if(op=="apply_page"){count(2);apply(args[1]);}
                    else if(op=="apply"){count(1);apply("all");}
                    else if(op=="velocity"||op=="v"){
                        if(pending("speed"))throw std::runtime_error("速度试验参数尚未应用，请先按 A");
                        if(sdk->get_state().homed)throw std::runtime_error("已回零；重做速度整定请在连接页重新连接，之后再回零");
                        double speed,duration;
                        if(op=="velocity"){
                            count(2);const auto direction=number(args[1]);
                            if(direction!=1&&direction!=-1)throw std::runtime_error("方向须为 1 或 -1");
                            speed=direction*applied_tuning.speed_rad_s;duration=applied_tuning.duration_s;
                        }else{
                            count(4);speed=number(args[1]);duration=number(args[3]);
                            if(number(args[2])!=sdk->get_config().current_limit_a)throw std::runtime_error("请先应用试验电流上限");
                            if(std::abs(speed)>100||duration<=0||duration>3600)throw std::runtime_error("速度或持续时间越界");
                        }
                        if(stop("速度探测前卸流")!=gripper::Status::ok)throw std::runtime_error("卸流失败，未启动速度试验");
                        if(speed==0)continue;
                        const auto feedback=sdk->get_feedback();
                        if(!feedback.valid)throw std::runtime_error("尚无新鲜反馈，请检查连接后重新启动");
                        if(std::abs(feedback.velocity_rad_s)>0.1f)throw std::runtime_error("尚未停稳，已卸流；待实速低于 0.1 rad/s 再启动");
                        const auto result=sdk->set_motor_velocity(static_cast<float>(speed));event_status("velocity",result);
                        if(result==gripper::Status::ok){
                            velocity_end=Clock::now()+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(duration));
                            s.event("速度目标 "+decimal(speed)+" rad/s，本次 "+decimal(duration)+" 秒");
                        }
                    }else if(op=="home"){
                        count(1);const auto issue=config_issue(page_config(sdk->get_config(),draft,"home"),true);if(!issue.empty())throw std::runtime_error(issue);
                        const auto not_applied=home_pending(sdk->get_config(),draft);
                        if(!not_applied.empty())throw std::runtime_error("待用"+not_applied+"尚未应用，请先按 A");
                        if(stop("回零前卸流")!=gripper::Status::ok)throw std::runtime_error("卸流失败，未开始回零");
                        event_status("home_enable",sdk->home_enable(
                            /**
                             * @brief 在控制线程记录回零完成状态与事件
                             * result：SDK 回零完成、取消或失败的状态
                             */
                            [&s,&api](gripper::Status result){
                            api["回零完成回调"]=gripper::to_string(result);api["home"]="完成："+std::string(gripper::to_string(result));
                            s.event(std::string("回零完成回调: ")+gripper::to_string(result));
                        }));
                    }else if(op=="goto"||op=="pos"){
                        count(2);position_command("goto",static_cast<float>(number(args[1])));
                    }else if(op=="+"||op=="-"){
                        count(1);const auto target=sdk->get_state().target_position_rad+(op=="+"?1:-1)*applied_tuning.step_rad;
                        position_command("goto",static_cast<float>(target));
                    }else if(op=="close"||op=="open"||op=="half_open"){count(1);position_command(op,0);}
                    else if(op=="seg"){
                        count(2);const auto type=args[1]=="start"?applied_tuning.sample_type:args[1];
                        if(type!="free"&&type!="stall"&&type!="off")throw std::runtime_error("采样类型错误");
                        if(segment!="off")samples[segment]=stats.summary();
                        s.event("采样段结束: "+stats.summary());segment=type;stats={};stats.label=segment;
                        has_stats_stamp=false;s.event("采样段开始: "+segment);
                    }else if(op=="read"||op=="show"){
                        count(1);(void)sdk->get_config();(void)sdk->get_state();(void)sdk->get_position();(void)sdk->get_feedback();
                        for(const auto *key:{"get_config","get_state","get_position","get_feedback"})api[key]="ok";
                        s.event("读取接口完成，页面显示配置、状态、位置与反馈快照");
                    }else if(op=="promote"){count(1);s.promote_requested=true;}
                    else if(op=="connect"){
                        count(2);
                        if(stop("切换串口前卸流")!=gripper::Status::ok)throw std::runtime_error("卸流失败，未切换串口");
                        const auto config=sdk->get_config();sdk.reset();port=args[1];
                        sdk=std::make_unique<gripper::Gripper>(open_transport(port, baud, s, segment),config);
                        if(segment!="off")samples[segment]=stats.summary();
                        segment="off";stats={};has_stats_stamp=false;
                        trial={};api.clear();api["init"]="ok";s.event("已重新连接串口，本次零点清除，需重新回零");
                    }else if(op=="stop"){count(1);stop("停止输出");}
                    else throw std::runtime_error("未知命令，输入 help 查看用法");
                }catch(const std::exception &error){
                    s.event(std::string("命令失败: ")+error.what());
                    if(!sdk)throw;
                }
            }
            const auto before=sdk->get_state();const auto result=sdk->poll();
            api["poll"]=gripper::to_string(result);
            const auto state=sdk->get_state();const auto feedback=sdk->get_feedback();
            const auto position=sdk->get_position();
            if(trial.active||trial.finished)trial.error_rad=trial.target_rad-position.opening_rad;
            if(feedback.valid&&(!has_stats_stamp||feedback.received_ms!=last_stats_stamp)){
                if(segment!="off")stats.add(feedback.current_raw);
                last_stats_stamp=feedback.received_ms;has_stats_stamp=true;
            }
            if(trial.active){
                trial.elapsed_s=std::chrono::duration<double>(Clock::now()-trial_started).count();
                if(feedback.valid)trial.peak_rad_s=std::max(trial.peak_rad_s,std::abs(static_cast<double>(feedback.velocity_rad_s)));
                trial.average_rad_s=trial.elapsed_s>0?std::abs(position.opening_rad-trial_start_position)/trial.elapsed_s:0;
                if(state.mode==gripper::Mode::fault){finish_trial("异常停止");api[trial_operation]=gripper::to_string(state.last_error);}
                else if(state.at_target){
                    trial.active=false;trial.finished=true;trial.phase="首次到位";api[trial_operation]="首次到位";
                    if(trial_operation=="goto")api["set_position"]="首次到位";
                    s.event("位置首次到位，耗时 "+decimal(trial.elapsed_s)+" s，峰值 "+decimal(trial.peak_rad_s)+" rad/s");
                }
            }
            if(state.mode!=before.mode||state.home_phase!=before.home_phase||state.last_error!=before.last_error)
                s.event(std::string("状态: ")+gripper::to_string(state.mode)+"/"+gripper::to_string(state.home_phase)+" "+gripper::to_string(result));
            publish();
            const bool requested_save=s.save_requested.exchange(false),promote=s.promote_requested.exchange(false);
            if(requested_save||promote){auto snap=s.get();snap.promote=promote;std::lock_guard<std::mutex> lock(s.mutex);s.saves.push_back(std::move(snap));}
            const auto stamp=monotonic_ms();
            if(stamp!=last_log){
                last_log=stamp;std::ostringstream row;
                row<<std::setprecision(9)<<stamp<<','<<feedback.received_ms<<','<<feedback.age_ms<<','<<feedback.valid<<','
                   <<position.motor_position_rad<<','<<position.opening_rad<<','<<position.opening_valid<<','<<feedback.velocity_rad_s<<','<<feedback.current_raw<<','
                   <<state.target_position_rad<<','<<state.target_motor_velocity_rad_s<<','<<gripper::to_string(state.mode)<<','
                   <<gripper::to_string(state.home_phase)<<','<<state.homed<<','<<state.at_target<<','<<gripper::to_string(state.last_error)<<','<<csv(segment);
                s.log('T',row.str());
            }
            next+=std::chrono::milliseconds(1);if(next<Clock::now())next=Clock::now();std::this_thread::sleep_until(next);
        }
        stop("退出卸流");s.event("采样段结束: "+stats.summary());publish();
    }catch(const std::exception &error){s.event(std::string("连接/控制失败: ")+error.what());s.exit_code=1;}
    s.done=true;
}

/** @brief 管理调参终端的输入模式和退出恢复 */
class Terminal {
    termios old_{}; ///< 进入逐字符模式前保存的终端属性
    bool changed_ = false; ///< 析构时是否有终端属性需要恢复
public:
    bool interactive = ::isatty(STDIN_FILENO) && ::isatty(STDOUT_FILENO); ///< 输入和输出均为交互终端
    /**
     * @brief 将交互终端切换为逐字符输入并关闭回显
     * @throws std::runtime_error 终端属性无法读取或设置
     * @note 非交互输入保持原模式，原终端属性由本对象保存
     */
    Terminal() {
        if (!interactive) return;
        if (::tcgetattr(STDIN_FILENO, &old_) != 0) throw std::runtime_error("读取终端属性失败");
        auto raw = old_; raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO)); raw.c_cc[VMIN] = 0; raw.c_cc[VTIME] = 0;
        if (::tcsetattr(STDIN_FILENO, TCSANOW, &raw) != 0) throw std::runtime_error("设置终端属性失败");
        changed_ = true;
    }
    /**
     * @brief 在对象有效期结束时恢复曾修改的终端属性
     */
    ~Terminal() { if (changed_) ::tcsetattr(STDIN_FILENO, TCSANOW, &old_); }
};
/**
 * @brief 向标准输出显示七步流程、快捷键和脚本命令用法
 */
void help() {
    std::cout << "\nGripper Tuner：连接配置 → 方向电流 → 回零 → 位置整定 → 工作位 → 接口验证 → 保存\n"
        "交互终端：数字编辑，A应用本页，独立字母动作；P/N前后，0总览\n"
        "Space卸流并清除待执行运动，S保存，Esc取消输入，Q退出\n"
        "脚本：set,key,value | set_tuning,key,value | apply_page,connection|speed|home|position|work|all\n"
        "velocity,1|-1 | seg,start|free|stall|off | home | goto,rad | + | -\n"
        "open | half_open | close | stop | read | save | load,路径 | connect,/dev/... | promote | quit\n"
        "tuning键：speed_rad_s / duration_s / step_rad / sample_type(free或stall)\n"
        "默认闭合10、半开35、张开60 rad；机械回零点0，软限位0–100 rad\n"
        "加载只更新待用参数，不恢复零点；promote只保存已用参数到启动配置\n"
        "raw为转矩电流反馈原始值；UART默认921600，CAN速率须预先与电调匹配\n" << std::flush;
}
/** @brief 管理调参会话日志和启动配置的文件写入 */
class SessionFiles {
    fs::path dir_; ///< 当前会话的输出目录
    std::ofstream telemetry_; ///< 遥测 CSV 输出流
    std::ofstream frames_; ///< CAN 帧 CSV 输出流
    std::ofstream events_; ///< 事件 CSV 输出流
    bool interactive_ = ::isatty(STDIN_FILENO) && ::isatty(STDOUT_FILENO); ///< 是否由菜单消费提示
    Clock::time_point flushed_=Clock::now(); ///< 上一次刷新日志流的单调时刻
public:
    bool failed = false; ///< 本次会话是否遇到写入失败
    std::string persistent_error; ///< 界面保留显示的最近错误
    std::deque<std::string> notices; ///< 界面展示的最近提示队列
    /**
     * @brief 保存供菜单显示的最近三条单行提示
     * @param[in] text 提示原文，其中的换行转为空格
     */
    void notice(std::string text) {
        std::replace(text.begin(), text.end(), '\n', ' ');
        notices.push_back(std::move(text));
        while (notices.size() > 3) notices.pop_front();
    }
    /**
     * @brief 设置持续显示的错误，并追加最近提示
     * @param[in] message 错误说明
     */
    void error(const std::string &message){persistent_error=message;notice(message);}
    /**
     * @brief 清除持续错误文本，保留最近提示记录
     */
    void clear_error(){persistent_error.clear();}
    /**
     * @brief 创建会话目录并打开遥测、帧和事件 CSV 日志
     * @param[in] dir 本对象持有的会话目录路径
     * @throws std::filesystem::filesystem_error 会话目录无法创建
     * @throws std::runtime_error 任一日志无法打开
     * @note 同名日志在打开时截断，输出流由本对象持有并在析构时关闭
     */
    SessionFiles(fs::path dir, const std::string &, int) : dir_(std::move(dir)) {
        fs::create_directories(dir_);
        telemetry_.open(dir_ / "telemetry.csv"); frames_.open(dir_ / "frames.csv"); events_.open(dir_ / "events.csv");
        if (!telemetry_ || !frames_ || !events_) throw std::runtime_error("无法创建会话日志: " + dir_.string());
        telemetry_ << "host_ms,received_ms,age_ms,feedback_valid,motor_rad,opening_rad,opening_valid,velocity_rad_s,current_raw,target_rad,target_motor_velocity,mode,home_phase,homed,at_target,error,segment\n";
        frames_ << "host_ms,direction,received_ms,id_decimal,dlc,success,segment,data_hex\n";
        events_ << "host_ms,event\n";
        events_.flush();
    }
    /**
     * @brief 取得当前会话日志目录
     * @return 借用的只读路径引用，有效期与本对象一致
     */
    const fs::path &dir() const { return dir_; }
    /**
     * @brief 写出排队的日志，并更新菜单提示与持续错误
     * @param[in,out] s 待消费日志队列及写入失败时更新的退出码
     * @note 由主线程调用，锁内只取走队列，磁盘写入在锁外执行
     */
    void drain(Shared &s) {
        std::deque<Record> records;
        { std::lock_guard<std::mutex> l(s.mutex); records.swap(s.records); }
        for (const auto &record : records) {
            auto &out = record.kind == 'T' ? telemetry_ : record.kind == 'F' ? frames_ : events_;
            out << record.line << '\n';
            if (record.kind == 'E') {
                events_.flush();
                auto message = record.line.substr(record.line.find(',') + 1);
                if (message.size() >= 2 && message.front() == '"' && message.back() == '"') {
                    message = message.substr(1, message.size() - 2);
                    for (std::size_t i = 0; (i = message.find("\"\"", i)) != std::string::npos; ++i) message.erase(i, 1);
                }
                if (message.rfind("命令:", 0) != 0) {
                    if(message.rfind("draft 已更新",0)==0)message="待用参数已更新；尚未应用到控制器";
                    if(message.rfind("配置已加载到 draft",0)==0)message="配置已加载到待用参数；检查后再应用，不恢复机械零点";
                    if(message.rfind("采样段开始:",0)==0)message=message.find("free")!=std::string::npos?"已开始空转采样":message.find("stall")!=std::string::npos?"已开始堵转采样":"采样已结束";
                    if(message.rfind("采样段结束:",0)==0)message="上一采样段已结束，统计已写入日志";
                    const auto colon = message.rfind(": ");
                    auto status = colon == std::string::npos ? "" : message.substr(colon + 2);
                    std::string operation = colon == std::string::npos ? message : message.substr(0, colon);
                    if(operation=="状态"){
                        const auto last=status.find_last_of(' ');
                        if(last!=std::string::npos)status=status.substr(last+1);
                    }
                    if (status == "ok") {
                        if (operation == "home_enable") message = "标定进行中，请观察回零进度；Space 可立即停止";
                        else if (operation == "回零完成回调") message = "标定完成，请进入位置测试";
                        else if (operation == "velocity") {message = "速度试验已启动";clear_error();}
                        else if (operation == "apply") {message = "待用参数已应用；未自动启动运动";clear_error();}
                        else if(operation=="position_motion"){message="位置速度、比例与电流上限已应用；回零和位置范围保留";clear_error();}
                        else if (operation == "range") {message = "位置范围已应用，已确认工作位保留";clear_error();}
                        else if (operation == "final") {message = "张开位与最终上限已应用";clear_error();}
                        else if (operation == "goto" || operation == "pos") {message = "位置目标已接受，正在移动";clear_error();}
                        else if (!operation.empty() && (operation.front()=='+' || operation.front()=='-')) message = "位置步进目标已接受";
                        else if (operation == "open") {message = "张开目标已接受";clear_error();}
                        else if (operation == "close") {message = "闭合目标已接受";clear_error();}
                        else if (operation == "half_open") {message = "半张开目标已接受";clear_error();}
                        else if(operation.find("速度持续时间")!=std::string::npos)message="本次试验到时已卸流，可能继续滑行；停稳后再启动";
                        else if (operation.find("stop") != std::string::npos) message = "已停止输出";
                        else message = operation + "：成功";
                    } else if (!status.empty()) {
                        if (status == "invalid_argument") message = "参数未就绪或数值无效，请检查待用参数";
                        else if (status == "not_ready") message = "尚未就绪，请先完成回零与位置范围设置";
                        else if (status == "out_of_range") message = "目标超出已用位置范围，原目标保持不变";
                        else if (status == "busy") message = "标定进行中，请等待或按 Space 停止";
                        else if (status == "cancelled") message = "标定已取消，需重新回零";
                        else if (status == "home_timeout") message = "标定超时，已停止；请检查方向、阈值与机械行程";
                        else if (status == "feedback_timeout") message = "反馈超时，已停止；请检查电机与 CAN 连接";
                        else if (status == "port_error") message = "通信失败，已停止；请检查串口与 CAN 连接";
                    }
                    // 实时状态由面板显示，原始状态切换记录保留在 events.csv
                    if (operation != "状态" || status != "ok") {
                        if((!status.empty()&&status!="ok")||message.rfind("应用失败",0)==0||message.rfind("操作未完成",0)==0||message.rfind("命令失败",0)==0)error(message);
                        else notice(message);
                    }
                }
                if (!interactive_) std::cout << record.line << '\n';
            }
        }
        if(Clock::now()-flushed_>=std::chrono::seconds(1)){
            telemetry_.flush();frames_.flush();events_.flush();flushed_=Clock::now();
        }
        if ((!telemetry_ || !frames_ || !events_) && !failed) {
            failed = true; s.exit_code = 1;
            notice("日志写入失败；控制仍在运行，请停止后检查磁盘/权限");
            std::cerr << "\n日志写入失败；控制仍在运行，请停止后检查磁盘/权限\n";
        }
    }
    /**
     * @brief 刷新会话日志并保存已用、待用配置与运行快照
     * @param[in,out] s 保存前需要排空的共享日志队列
     * @param[in] snap 本次保存使用的控制快照
     * @throws std::runtime_error 日志或配置写入失败，或设备尚未连接
     * @throws std::filesystem::filesystem_error 临时配置文件无法替换目标文件
     * @note 由主线程写入相邻临时配置文件，再重命名为 config.conf
     */
    void save(Shared &s, const Snapshot &snap) {
        drain(s);
        telemetry_.flush(); frames_.flush(); events_.flush();
        if (failed || !telemetry_ || !frames_ || !events_) throw std::runtime_error("日志写入或flush失败，未报告保存成功");
        if (!snap.connected) throw std::runtime_error("连接尚未完成，配置尚未保存");
        const auto temp = dir_ / "config.conf.tmp";
        std::ofstream out(temp);
        out << "# M2006/C610 ID1 夹爪会话配置\n# applied为当前生效配置，draft为待确认配置；加载仅采用draft，需显式apply\n";
        write_config(out, snap.applied, "applied."); write_config(out, snap.draft, "draft.");
        write_tuning(out,snap.tuning_applied,"applied.tuning.");
        write_tuning(out,snap.tuning_draft,"draft.tuning.");
        out << "# 运行快照仅供分析，不会用于恢复homed/zero\nruntime.homed=" << snap.state.homed
            << "\nruntime.motor_position_rad=" << snap.position.motor_position_rad << "\nruntime.opening_rad=" << snap.position.opening_rad
            << "\nruntime.serial_port=" << snap.port << "\nruntime.uart_baud=" << snap.baud
            << "\nruntime.config_source="<<snap.config_source<<"\nruntime.startup_config="<<snap.startup_config<<'\n';
        out.flush(); if (!out) throw std::runtime_error("配置写入失败");
        out.close(); if (out.fail()) throw std::runtime_error("配置关闭失败");
        fs::rename(temp, dir_ / "config.conf");
        notice("已保存日志与已用 / 待用配置；目录见保存菜单");
        if (!interactive_) std::cout << "已保存日志与 applied/draft 配置: " << dir_ << '\n';
    }
    /**
     * @brief 将已用 SDK 与工具参数写为指定的启动配置
     * @param[in] snap 包含已用参数与启动配置目标路径的快照
     * @throws std::runtime_error 启动配置路径为空或文件写入失败
     * @throws std::filesystem::filesystem_error 目录创建或临时文件替换失败
     * @note 由主线程写入目标旁的临时文件，再重命名替换启动配置
     */
    void promote(const Snapshot &snap){
        const fs::path destination=snap.startup_config;
        if(destination.empty())throw std::runtime_error("未指定启动配置路径");
        if(!destination.parent_path().empty())fs::create_directories(destination.parent_path());
        const auto temp=fs::path(destination.string()+".tmp");
        std::ofstream out(temp);
        out<<"# Gripper Tuner 已用参数；加载后显式应用，机械零点不会恢复\n";
        write_config(out,snap.applied,"");write_tuning(out,snap.tuning_applied,"tuning.");
        out.flush();if(!out)throw std::runtime_error("启动配置写入失败");
        out.close();if(out.fail())throw std::runtime_error("启动配置关闭失败");
        fs::rename(temp,destination);
        clear_error();notice("已用参数已设为启动配置："+destination.string());
    }
};

/**
 * @brief 按 ASCII 单列、非 ASCII 双列规则拆分 UTF-8 文本行
 * @param[in] lines 待显示的文本行
 * @param[in] width 每行允许的终端列数
 * @return 按列宽拆分后的行，原有空行保留
 */
std::vector<std::string> screen_lines(const std::vector<std::string> &lines, unsigned width) {
    std::vector<std::string> out;
    for (const auto &line : lines) {
        std::string part; unsigned cells = 0;
        for (std::size_t i = 0; i < line.size();) {
            const auto c = static_cast<unsigned char>(line[i]);
            const std::size_t bytes = c < 0x80 ? 1 : c < 0xe0 ? 2 : c < 0xf0 ? 3 : 4;
            const unsigned columns = c < 0x80 ? 1 : 2;
            if (cells + columns > width && !part.empty()) { out.push_back(part); part.clear(); cells = 0; }
            part.append(line, i, std::min(bytes, line.size() - i)); cells += columns; i += bytes;
        }
        out.push_back(part);
    }
    return out;
}
/**
 * @brief 生成六位有效数字的菜单数值文本
 * @param[in] value 待显示的数值
 * @return 使用默认浮点格式生成的文本
 */
std::string decimal(double value) { std::ostringstream s; s << std::setprecision(6) << value; return s.str(); }
/**
 * @brief 将连接状态、运行模式和回零阶段转换为菜单状态说明
 * @param[in] s 最新控制快照
 * @return 当前连接或运动阶段的中文说明
 */
std::string mode_label(const Snapshot &s) {
    if (!s.connected) return "正在连接设备";
    if (s.state.mode == gripper::Mode::homing) {
        switch (s.state.home_phase) {
        case gripper::HomePhase::waiting_feedback: return "标定进行中：等待电机反馈";
        case gripper::HomePhase::seeking: return "标定进行中：向闭合方向寻找零点";
        case gripper::HomePhase::confirming: return "标定进行中：确认碰停";
        case gripper::HomePhase::backoff: return "标定进行中：退开";
        default: return "标定进行中";
        }
    }
    if (s.state.mode == gripper::Mode::velocity) return "速度试验运行中";
    if (s.state.mode == gripper::Mode::position) return s.state.at_target ? "位置已到达" : "正在移动至位置目标";
    if (s.state.mode == gripper::Mode::fault) return "已停止：请检查最近结果与设备连接";
    return s.state.homed ? "已回零，可以测试位置" : "待标定，可先做速度试验";
}
#include "menu.hpp"

/**
 * @brief 启动终端整定工具，协调界面、控制线程与会话文件
 * @param[in] argc 命令行参数数量
 * @param[in] argv 参数数组，支持串口、配置和会话目录选项
 * @return 正常结束返回 0，参数、控制或文件处理失败返回非零退出码
 * @note 主线程处理输入、菜单刷新和磁盘日志，结束时等待控制线程退出
 */
int main(int argc, char **argv) {
    std::string port, config_path; fs::path session_dir,startup_config;
    int baud = 921600;
    try {
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            /**
             * @brief 读取当前命令行选项后紧随的一个参数
             * 返回：选项参数的字符串副本
             * 异常：std::runtime_error 选项之后缺少参数
             */
            auto value = [&]() { if (++i >= argc) throw std::runtime_error(arg + " 缺少参数"); return std::string(argv[i]); };
            if (arg == "--help" || arg == "-h") {
                std::cout << "用法: gripper_tuner [--port /dev/...] [--baud 921600] [--config file] [--startup-config file] [--session-dir dir]\n--list-ports 只列串口，不打开设备；未给--port时按编号或手输选择\n";
                help(); return 0;
            } else if (arg == "--list-ports") { list_ports(scan_ports()); return 0; }
            else if (arg == "--port") port = value();
            else if (arg == "--baud") { const auto n = number(value()); if (n <= 0 || n > std::numeric_limits<int>::max()) throw std::runtime_error("baud无效"); baud = static_cast<int>(n); }
            else if (arg == "--config") config_path = value();
            else if (arg == "--startup-config") startup_config = value();
            else if (arg == "--session-dir" || arg == "--log-dir") session_dir = value();
            else throw std::runtime_error("未知选项: " + arg);
        }
        Profile profile=config_path.empty()?Profile{}:load_profile(config_path);
        if(startup_config.empty())startup_config=config_path.empty()?fs::current_path()/"m2006-id1.conf":fs::path(config_path);
        startup_config=fs::absolute(startup_config).lexically_normal();
        if (port.empty()) port = select_port();
        if (port.empty()) return 0;
        if (session_dir.empty()) session_dir = fs::current_path() / "sessions" / ("gripper-tuner-" + std::to_string(::getpid()) + "-" + std::to_string(monotonic_ms()));
        session_dir = fs::absolute(session_dir);
        SessionFiles files(session_dir, port, baud);
        std::cout << "设备: " << port << "；UART " << baud << "；M2006/C610 物理ID1\n"
                  << "日志持续写入: " << session_dir << "\n已载入夹爪默认配置；连接后不自动运动，每次启动仍需回零\n";
        if (!config_path.empty()) std::cout << "已加载 draft；请检查后 apply，不会恢复运行零点\n";
        Terminal terminal;
        if (!terminal.interactive) help();
        std::signal(SIGINT, signal_stop); std::signal(SIGTERM, signal_stop);
        Shared shared;
        std::thread worker(control_worker, std::ref(shared), port, baud, profile,startup_config);
        std::string input;
        MenuUi menu(port,baud,config_path);
        auto next_display = Clock::now();
        /**
         * @brief 提交当前编辑输入或将脚本命令送入控制队列
         * @note 在主线程执行，交互编辑失败时保留输入，脚本配置加载也在此读取文件
         */
        auto submit = [&] {
            const auto line = trim(input);
            if (terminal.interactive) {
                const bool editing=menu.editing();
                try { menu.enter(line,shared.get(),shared,files); }
                catch (...) { if(!editing)input.clear();throw; }
                input.clear(); return;
            }
            input.clear();
            if (line.empty()) return;
            if (line == "stop") { shared.stop = true; return; }
            if (line == "quit" || line == "q") { shared.stop = true; shared.quit = true; return; }
            const auto args = tokens(line);
            if (!args.empty() && (args[0] == "help" || args[0] == "h" || args[0] == "show" || args[0] == "status")) {
                if (args[0] == "help" || args[0] == "h") help(); else shared.command({"show", false, {}});
                return;
            }
            if (line == "save" || line == "s") { shared.save_requested = true; return; }
            if (line.rfind("load,", 0) == 0 || line.rfind("load ", 0) == 0) {
                const auto path = trim(line.substr(5)); auto loaded = load_profile(path);
                shared.command({"load," + path,true,loaded.config,loaded.tuning,loaded.source});return;
            }
            shared.command({line, false, {}});
        };
        while (!shared.done) {
            if (interrupted) { shared.stop = true; shared.quit = true; }
            files.drain(shared);
            std::deque<Snapshot> saves;
            { std::lock_guard<std::mutex> l(shared.mutex); saves.swap(shared.saves); }
            for (const auto &snap : saves) {
                try { files.save(shared, snap);if(snap.promote)files.promote(snap); }
                catch (const std::exception &e) { shared.exit_code = 1; std::cerr << "保存失败: " << e.what() << '\n'; shared.event(std::string("保存失败: ") + e.what()); }
            }
            pollfd fd{STDIN_FILENO, POLLIN, 0};
            const int result = ::poll(&fd, 1, 20);
            if (result > 0 && (fd.revents & (POLLIN | POLLHUP))) {
                char buffer[256]; const auto n = ::read(STDIN_FILENO, buffer, sizeof(buffer));
                if (n == 0) { shared.stop = true; shared.quit = true; }
                for (ssize_t i = 0; i < n; ++i) {
                    const char c = buffer[i];
                    try {
                        if (terminal.interactive && c == ' ') {
                            if (menu.path_input()) input += c;
                            shared.stop = true;
                        }
                        else if (terminal.interactive && c == 'S') {
                            if (menu.path_input()) input += c;
                            shared.save_requested = true;
                        }
                        else if (terminal.interactive && c == 27) { input.clear(); menu.cancel(files); }
                        else if (terminal.interactive && !menu.editing() && (c == 'q' || c == 'Q')) { shared.stop = true; shared.quit = true; }
                        else if (c == '\r' || c == '\n') submit();
                        else if (c == 127 || c == '\b') { if (!input.empty()) input.pop_back(); }
                        else if (static_cast<unsigned char>(c) >= 32 || c == '\t') input += c;
                    } catch (const std::exception &e) {
                        files.error(std::string("操作未完成：")+e.what());
                        if(!terminal.interactive)std::cerr << "操作失败: " << e.what() << '\n';
                        shared.event(std::string("操作未完成：") + e.what());
                    }
                }
            }
            if (terminal.interactive && Clock::now() >= next_display) {
                menu.draw(shared.get(), input, files);
                next_display = Clock::now() + std::chrono::milliseconds(100);
            }
        }
        worker.join(); files.drain(shared);
        if (shared.exit_code != 0 && !files.notices.empty()) std::cerr << "控制已停止：" << files.notices.back() << '\n';
        try { if (shared.get().connected) files.save(shared, shared.get()); }
        catch (const std::exception &e) { std::cerr << "退出保存失败: " << e.what() << '\n'; shared.exit_code = 1; }
        std::cout << '\n'; return shared.exit_code;
    } catch (const std::exception &e) { std::cerr << "错误: " << e.what() << '\n'; return 1; }
}
