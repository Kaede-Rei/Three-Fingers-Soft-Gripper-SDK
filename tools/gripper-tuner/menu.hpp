/** @file
 * @brief 夹爪调参终端的菜单和编辑状态
 */

#pragma once

#include <algorithm>
#include <cctype>
#include <functional>
#include <string>
#include <utility>
#include <vector>

/**
 * @brief 调参流程页、参数编辑和界面命令的交互入口
 * @note 在共享状态、配置和会话文件类型声明之后包含
 */
class MenuUi {
    /** @brief 菜单中的一个可编辑字段及其输入约束 */
    struct Field {
        std::string label; ///< 操作者看到的字段名称
        std::string value; ///< 当前输入或默认值的文本
        std::string key; ///< 配置命令使用的字段键
        double min = 0; ///< 数值输入的下界
        double max = 0; ///< 数值输入的上界
        bool integer = false; ///< 是否要求整数输入
        bool text = false; ///< 是否接受文本输入
        bool tuning = false; ///< 是否属于调参工具配置
        bool direction = false; ///< 是否将方向选择映射到电机坐标
        bool sample = false; ///< 是否将采样编号映射为采样类型
    };
    int page_ = 0; ///< 当前调参流程页
    int read_view_ = 0; ///< SDK 接口验证页当前的读取视图
    bool pid_page_ = false; ///< 速度工具页是否显示 PID 子页
    bool target_initialized_ = false; ///< 位置试验目标是否已经初始化
    double target_rad_ = 35; ///< 当前手动位置试验的目标开度，rad
    std::string port_; ///< 默认显示的串口路径
    std::string source_; ///< 初始配置的加载来源
    std::string title_; ///< 当前字段编辑组的标题
    std::string note_; ///< 当前字段编辑组的操作说明
    int baud_ = 921600; ///< 当前 USB 串口波特率，bit/s
    std::vector<Field> fields_; ///< 当前编辑中的字段列表
    std::size_t field_ = 0; ///< 当前编辑字段的索引
    std::vector<Port> port_choices_; ///< 最近枚举所得的串口候选项
    std::function<void(const std::vector<std::string> &)> completed_; ///< 字段组确认后接收值列表的回调

    /**
     * @brief 将菜单命令加入控制线程队列
     * @param[in,out] s 持有命令队列的共享状态
     * @param[in] line 控制线程识别的命令文本
     */
    static void send(Shared &s, const std::string &line) {
        s.command({line, false, {}});
    }
    /**
     * @brief 解析有限数值并将解析错误转为字段编辑提示
     * @param[in] text 待解析的完整输入
     * @return 解析后的数值
     * @throws std::runtime_error 输入无效或超出可表示范围
     */
    static double input_number(const std::string &text) {
        try { return number(text); }
        catch (const std::exception &) { throw std::runtime_error("请输入有效数字；可退格修改，Esc 取消编辑"); }
    }
    /**
     * @brief 校验从 1 开始的菜单编号
     * @param[in] text 仅包含十进制数字的输入
     * @param[in] count 本页可选项目数量
     * @return 位于 1 至 count 范围内的编号
     * @throws std::runtime_error 输入格式或编号范围无效
     */
    static std::size_t menu_choice(const std::string &text, std::size_t count) {
        // 按无符号字节检查菜单编号中的十进制数字
        if (text.empty() || !std::all_of(text.begin(), text.end(),
            [](unsigned char c) { return std::isdigit(c); }))
            throw std::runtime_error("请输入本页显示的数字或动作字母");
        const auto n = input_number(text);
        if (n < 1 || n > count || std::trunc(n) != n)
            throw std::runtime_error("请输入本页显示的编号 1–" + std::to_string(count));
        return static_cast<std::size_t>(n);
    }
    /**
     * @brief 按终端显示列宽截取文本的首行
     * @param[in] line 待显示文本
     * @param[in] width 最大显示列数
     * @return 首行文本，无可显示内容时为空字符串
     */
    static std::string clipped(const std::string &line, unsigned width) {
        const auto parts = screen_lines({line}, width);
        return parts.empty() ? std::string{} : parts.front();
    }
    /**
     * @brief 将张开方向配置转换为闭合方向标签
     * @param[in] c 夹爪配置
     * @return 正转、反转或未设标签
     */
    static std::string closing(const Config &c) {
        return c.opening_direction == 0 ? "未设" : c.opening_direction < 0 ? "正转" : "反转";
    }
    /**
     * @brief 将采样段类型转换为菜单标签
     * @param[in] name free、stall 或其它采样标识
     * @return 空转、堵转或未采样标签
     */
    static std::string sample_name(const std::string &name) {
        return name == "free" ? "空转" : name == "stall" ? "堵转" : "未采样";
    }
    /**
     * @brief 生成当前步骤的待用参数应用提示
     * @param[in] snap 已用与待用参数快照
     * @param[in] page 参数所属步骤标识
     * @return 该步骤是否仍有待用修改的提示
     */
    static std::string pending_label(const Snapshot &snap, const std::string &page) {
        return page_pending(snap, page) ? "本页有待用修改，按 A 后才生效" : "本页已用与待用一致";
    }
    /**
     * @brief 格式化待用值与已用值的并列显示
     * @param[in] draft 待用值
     * @param[in] applied 已用值
     * @param[in] unit 两个数值共用的单位，可为空
     * @return 待用值、已用值与可选单位组成的文本
     */
    static std::string pair(double draft, double applied, const std::string &unit = "") {
        return decimal(draft) + " / " + decimal(applied) + (unit.empty() ? "" : " " + unit);
    }
    /**
     * @brief 创建编辑 SDK 配置项的数值字段
     * @param[in] label 字段提示文本
     * @param[in] key SDK 配置键，为空时由完成回调处理
     * @param[in] value 字段初始值
     * @param[in] min 允许的最小值
     * @param[in] max 允许的最大值
     * @param[in] integer 是否仅允许整数
     * @return 带显示值和输入约束的字段
     */
    static Field config_field(std::string label, std::string key, double value,
                              double min, double max, bool integer = false) {
        Field f;
        f.label = std::move(label); f.key = std::move(key); f.value = decimal(value);
        f.min = min; f.max = max; f.integer = integer;
        return f;
    }
    /**
     * @brief 创建编辑终端试验设置的数值字段
     * @param[in] label 字段提示文本
     * @param[in] key 终端试验设置键
     * @param[in] value 字段初始值
     * @param[in] min 允许的最小值
     * @param[in] max 允许的最大值
     * @return 标记为试验设置的字段
     */
    static Field tuning_field(std::string label, std::string key, double value,
                              double min, double max) {
        auto f = config_field(std::move(label), std::move(key), value, min, max);
        f.tuning = true;
        return f;
    }
    /**
     * @brief 创建通过正转或反转选择闭合方向的字段
     * @param[in] c 提供当前张开方向的配置
     * @return 闭合方向字段，方向未设时保留空输入
     */
    static Field direction_field(const Config &c) {
        auto f = config_field("闭合方向：1 正转，2 反转", "closing_direction", 1, 1, 2, true);
        f.value = c.opening_direction == 0 ? "" : c.opening_direction < 0 ? "1" : "2";
        f.direction = true;
        return f;
    }
    /**
     * @brief 开始一组字段编辑并保存完成回调
     * @param[in] title 编辑区域标题
     * @param[in] fields 按输入顺序排列的字段
     * @param[in] done 全部字段确认后在界面线程执行的回调
     * @param[in] note 字段编辑说明
     * @note 回调捕获对象必须存活到完成或取消编辑
     */
    void begin(std::string title, std::vector<Field> fields,
               std::function<void(const std::vector<std::string> &)> done,
               std::string note = "") {
        title_ = std::move(title); fields_ = std::move(fields); field_ = 0;
        completed_ = std::move(done); note_ = std::move(note);
    }
    /**
     * @brief 开始单项待用参数编辑并设置确认提示
     * @param[in] field 待编辑字段
     * @param[in,out] files 接收界面提示的会话文件管理器
     */
    void edit(Field field, SessionFiles &files) {
        const auto label = field.label;
        port_choices_.clear();
        begin("修改待用参数", {std::move(field)},
            /** @brief 单项字段确认后显示待用参数已提交的提示 */
            [&files, label](const auto &) {
            files.notice(label + "已记入待用参数；按 A 应用本页，S 可随时保存");
        }, "只编辑这一项；确认后保留草稿，不应用、不启动运动");
    }
    /**
     * @brief 切换流程页并在首次进入位置相关页时初始化待执行目标
     * @param[in] page 流程页编号，范围为 0 至 7
     * @param[in] snap 提供已用工作位的快照
     * @note 目标初值为闭合与张开工作位的中点，切页不发送运动命令
     */
    void change_page(int page, const Snapshot &snap) {
        page_ = page;
        if ((page == 4 || page == 6) && !target_initialized_) {
            target_rad_ = snap.applied.closed_position_rad +
                (snap.applied.open_position_rad - snap.applied.closed_position_rad) / 2;
            target_initialized_ = true;
        }
    }
    /**
     * @brief 提交当前步骤的参数应用请求并显示等待提示
     * @param[in,out] s 接收应用命令的共享状态
     * @param[in,out] files 接收界面提示的会话文件管理器
     * @param[in] page 参数所属步骤标识
     */
    static void apply(Shared &s, SessionFiles &files, const std::string &page) {
        send(s, "apply_page," + page);
        files.notice("正在校验并应用参数；请等待应用结果，不会自动运动");
    }
    /**
     * @brief 校验连接、回零和位置相关参数的应用状态
     * @param[in] snap 当前运行与配置快照
     * @throws std::runtime_error 尚未连接、未回零或位置相关参数仍待应用
     */
    static void require_position(const Snapshot &snap) {
        if (!snap.connected) throw std::runtime_error("设备尚未连接");
        if (!snap.state.homed) throw std::runtime_error("尚未回零；请进入第 3 步完成回零，再测试位置");
        if (page_pending(snap, "position"))
            throw std::runtime_error("第 4 步位置参数尚未应用；请先在第 4 步按 A");
        if (page_pending(snap, "work"))
            throw std::runtime_error("第 5 步工作位或限位尚未应用；请先在第 5 步按 A");
    }
    /**
     * @brief 校验已用回零参数后提交回零请求
     * @param[in] snap 当前已用与待用参数快照
     * @param[in,out] s 接收回零命令的共享状态
     * @throws std::runtime_error 回零配置无效或相关待用参数尚未应用
     */
    static void start_home(const Snapshot &snap, Shared &s) {
        const auto issue = config_issue(page_config(snap.applied, snap.draft, "home"), true);
        if (!issue.empty()) throw std::runtime_error(issue);
        if (page_pending(snap, "home"))
            throw std::runtime_error("零位参数有待用修改；请先在第 3 步按 A 应用");
        const auto pending = home_pending(snap.applied, snap.draft);
        if (!pending.empty())
            throw std::runtime_error(pending + "尚未应用；请在对应步骤应用后再回零");
        send(s, "home");
    }
    /**
     * @brief 在回零前按已用试验设置提交指定方向的速度请求
     * @param[in] snap 当前运行与试验设置快照
     * @param[in,out] s 接收速度命令的共享状态
     * @param[in] sign 原始电机方向，正转为 1，反转为 -1
     * @throws std::runtime_error 已回零或速度试验参数仍待应用
     */
    static void start_velocity(const Snapshot &snap, Shared &s, int sign) {
        if (snap.state.homed)
            throw std::runtime_error("已回零，速度试验已禁用；本阶段请使用位置接口");
        if (page_pending(snap, "speed"))
            throw std::runtime_error("速度试验参数有待用修改；请先在第 2 步按 A");
        send(s, "velocity," + std::to_string(sign));
    }
    /**
     * @brief 打开配置路径编辑并在确认后提交待用配置
     * @param[in,out] s 接收加载命令的共享状态
     * @param[in,out] files 接收加载提示的会话文件管理器
     * @note 文件读取在字段完成回调中执行，加载不恢复运行零点
     */
    void load(Shared &s, SessionFiles &files) {
        Field f; f.label = "配置文件完整路径"; f.text = true;
        port_choices_.clear();
        begin("加载到待用参数", {f},
            /**
             * @brief 读取用户选定的配置并提交为待用参数
             * values：首项为已确认的配置路径
             * 异常：std::runtime_error，配置无法读取或内容无效
             */
            [&s, &files](const auto &values) {
            const auto p = load_profile(values.front());
            s.command({"load," + values.front(), true, p.config, p.tuning, p.source});
            files.notice("配置已提交加载；逐步检查并应用，不恢复机械零点");
        }, "可粘贴含空格路径；Space/S 同时保留字符并停止/保存");
    }
    /**
     * @brief 枚举串口并打开编号或设备路径编辑
     * @param[in,out] s 接收重连命令的共享状态
     * @param[in,out] files 接收串口切换提示的会话文件管理器
     * @param[in] snap 提供当前串口的运行快照
     * @note 确认后由控制线程重建连接并清除本次回零
     */
    void choose_port(Shared &s, SessionFiles &files, const Snapshot &snap) {
        port_choices_ = scan_ports();
        Field f; f.label = "串口编号或完整路径"; f.text = true;
        f.value = snap.port.empty() ? port_ : snap.port;
        begin("扫描并切换串口", {f},
            /**
             * @brief 将串口编号或路径转换为连接重建请求
             * values：首项为已确认的串口编号或路径
             * 异常：std::runtime_error，输入为空或编号无效
             */
            [this, &s, &files](const auto &values) {
            std::string path = trim(values.front());
            if (path.empty()) throw std::runtime_error("请输入串口编号或完整路径");
            if (path.front() != '/') {
                const auto n = input_number(path);
                if (n < 1 || std::trunc(n) != n || n > port_choices_.size())
                    throw std::runtime_error("串口编号无效；也可输入 /dev/... 完整路径");
                path = port_choices_[static_cast<std::size_t>(n) - 1].path;
            }
            send(s, "connect," + path);
            files.notice("正在切换串口；本次回零将清除，请等待连接结果");
        }, "确认后卸流并重建连接，清除本次回零；不会启动运动");
    }
    /**
     * @brief 查询本轮 SDK 接口验证结果并转换成功标签
     * @param[in] snap 当前接口结果快照
     * @param[in] key SDK 接口结果键
     * @return 成功、具体结果文本或未验证标签
     */
    static std::string api_result(const Snapshot &snap, const std::string &key) {
        const auto item = snap.api.find(key);
        if (item == snap.api.end()) return "未验证";
        if (item->second == "ok") return "成功";
        return item->second;
    }
    /**
     * @brief 查询采样统计并转换其中的显示标签
     * @param[in] snap 当前采样结果快照
     * @param[in] key 采样类型键
     * @return 采样统计文本，无结果时返回尚无已完成采样提示
     */
    static std::string sample_result(const Snapshot &snap, const std::string &key) {
        const auto item = snap.samples.find(key);
        if (item == snap.samples.end()) return "尚无已完成采样";
        std::string text = item->second;
        for (const auto &replacement : std::vector<std::pair<std::string, std::string>>{
                 {"free", "空转"}, {"stall", "堵转"}, {"n=", "样本="},
                 {"|raw| min/avg/max=", "最小/均值/最大="}}) {
            const auto pos = text.find(replacement.first);
            if (pos != std::string::npos) text.replace(pos, replacement.first.size(), replacement.second);
        }
        return text;
    }

public:
    /**
     * @brief 使用默认串口与界面状态构造菜单
     */
    MenuUi() = default;
    /**
     * @brief 以当前连接信息构造流程菜单
     * @param[in] port 当前串口设备路径
     * @param[in] baud UART 波特率，单位为 bit/s
     * @param[in] source 待用参数的加载来源
     */
    MenuUi(std::string port, int baud, std::string source)
        : port_(std::move(port)), source_(std::move(source)), baud_(baud) {}
    /**
     * @brief 判断当前是否正在编辑字段
     * @return 存在待确认字段时返回 true
     */
    bool editing() const { return !fields_.empty(); }
    /**
     * @brief 判断当前字段是否接受路径或串口编号文本
     * @return 正在编辑文本字段时返回 true
     */
    bool path_input() const { return editing() && fields_[field_].text; }
    /**
     * @brief 取消当前字段编辑并清除临时错误提示
     * @param[in,out] files 接收取消提示的会话文件管理器
     * @note 已经提交的待用参数保留
     */
    void cancel(SessionFiles &files) {
        fields_.clear(); field_ = 0; completed_ = {}; port_choices_.clear();
        files.clear_error();
        files.notice("已取消当前编辑；此前确认的待用参数保留，已用参数未改变");
    }
    /**
     * @brief 处理一行已确认的字段输入或当前页动作
     * @param[in] line 用户确认的输入文本
     * @param[in] snap 当前运行与配置快照
     * @param[in,out] s 接收命令的共享状态
     * @param[in,out] files 接收界面提示并提供会话保存信息的文件管理器
     * @throws std::runtime_error 输入、参数或动作前提无效
     * @note 字段编辑只提交待用值，运动由相应动作单独触发
     */
    void enter(const std::string &line, const Snapshot &snap, Shared &s, SessionFiles &files) {
        if (editing()) {
            const auto f = fields_[field_];
            const auto value = line.empty() ? f.value : line;
            if (value.empty()) throw std::runtime_error("此项尚未设置，请输入数值或路径");
            if (!f.text) {
                const auto n = input_number(value);
                if (n < f.min || n > f.max || (f.integer && std::trunc(n) != n))
                    throw std::runtime_error(f.label + "须在 " + decimal(f.min) + " 至 " + decimal(f.max) +
                                             (f.integer ? " 之间且为整数" : " 之间"));
            }
            const auto setting = f.direction ? (number(value) == 1 ? "1" : "-1")
                : f.sample ? (number(value) == 1 ? "free" : "stall") : value;
            if (!f.key.empty()) {
                if (f.tuning) {
                    auto proposed = snap.tuning_draft;
                    set_tuning(proposed, f.key, setting);
                    const auto issue = tuning_issue(proposed);
                    if (!issue.empty()) throw std::runtime_error(issue);
                    send(s, "set_tuning," + f.key + ',' + setting);
                } else {
                    auto proposed = snap.draft;
                    set_config(proposed, f.key, setting);
                    const auto issue = field_issue(proposed, f.key);
                    if (!issue.empty()) throw std::runtime_error(issue);
                    send(s, "set," + f.key + ',' + setting);
                }
            }
            fields_[field_].value = value;
            files.clear_error();
            if (field_ + 1 < fields_.size()) { ++field_; return; }
            std::vector<std::string> values;
            for (const auto &item : fields_) values.push_back(item.value);
            auto done = completed_;
            done(values);
            fields_.clear(); field_ = 0; completed_ = {}; port_choices_.clear();
            return;
        }
        if (line.empty()) return;
        std::string action = line;
        if (action.size() == 1) action[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(action[0])));
        if (action == "Q") { s.stop = true; s.quit = true; return; }
        if (action == "0") { change_page(0, snap); return; }
        if (action == "P") { change_page(page_ > 1 ? page_ - 1 : 0, snap); return; }
        if (action == "N") { change_page(page_ < 7 ? page_ + 1 : 7, snap); return; }
        if (page_ == 0) {
            const auto n = menu_choice(line, 7);
            change_page(static_cast<int>(n), snap); return;
        }
        const auto &c = snap.draft;
        if (page_ == 1) {
            if (action == "1") { edit(config_field("反馈有效时间 (ms)", "feedback_timeout_ms", c.feedback_timeout_ms, 1, 2147483647, true), files); return; }
            if (action == "A") { apply(s, files, "connection"); return; }
            if (action == "L") { load(s, files); return; }
            if (action == "R") { choose_port(s, files, snap); return; }
        } else if (page_ == 2) {
            if (action == "1") { edit(tuning_field("试验速度幅值 (rad/s)", "speed_rad_s", snap.tuning_draft.speed_rad_s, 0.000001, 100), files); return; }
            if (action == "2") { edit(config_field("电流上限 (A)", "current_limit_a", c.current_limit_a, 0.000001, 10), files); return; }
            if (action == "3") { edit(tuning_field("单次试验时长 (s)", "duration_s", snap.tuning_draft.duration_s, 0.001, 3600), files); return; }
            if (action == "4") { edit(direction_field(c), files); return; }
            if (action == "5") {
                auto f = tuning_field("采样类型：1 空转，2 堵转", "sample_type", snap.tuning_draft.sample_type == "stall" ? 2 : 1, 1, 2);
                f.integer = true; f.sample = true; edit(std::move(f), files); return;
            }
            if (action == "A") { apply(s, files, "speed"); return; }
            if (action == "F" || action == "R") { start_velocity(snap, s, action == "F" ? 1 : -1); return; }
            if (action == "U") {
                if (page_pending(snap, "speed")) throw std::runtime_error("速度与采样设置尚未应用；请先按 A");
                send(s, "seg,start"); return;
            }
            if (action == "E") { send(s, "seg,off"); return; }
        } else if (page_ == 3) {
            if (action == "A") { apply(s, files, "home"); return; }
            if (action == "H") { start_home(snap, s); return; }
            const std::vector<Field> fields{
                direction_field(c),
                config_field("回零速度幅值 (rad/s)", "home_speed_rad_s", c.home_speed_rad_s, 0.000001, 100),
                config_field("碰停电流阈值 (raw)", "home_current_raw", c.home_current_raw, 1, 32768, true),
                config_field("碰停确认时间 (ms)", "home_confirm_ms", c.home_confirm_ms, 1, 60000, true),
                config_field("碰停低速阈值 (rad/s)", "stall_speed_rad_s", c.stall_speed_rad_s, 0, 100),
                config_field("退开距离 (rad)", "backoff_position_rad", c.backoff_position_rad, 0.000001, 100),
                config_field("退开速度 (rad/s)", "backoff_speed_rad_s", c.backoff_speed_rad_s, 0.000001, 100),
                config_field("电流上限 (A)", "current_limit_a", c.current_limit_a, 0.000001, 10),
                config_field("回零总超时 (ms)", "home_timeout_ms", c.home_timeout_ms, 2, 2147483647, true)};
            edit(fields[menu_choice(line, fields.size()) - 1], files); return;
        } else if (page_ == 4) {
            if (action == "T") { pid_page_ = !pid_page_; return; }
            if (action == "A") { apply(s, files, "position"); return; }
            if (action == "G" || action == "+" || action == "-") {
                require_position(snap);
                send(s, action == "G" ? "goto," + decimal(target_rad_) : action); return;
            }
            if (pid_page_) {
                const std::vector<Field> fields{
                    config_field("速度环 KP (A/(rad/s))", "speed_kp", c.speed_kp, 0.000001, 1000000),
                    config_field("速度环 KI (A/rad)", "speed_ki", c.speed_ki, 0, 1000000),
                    config_field("速度环 KD (A/(rad/s²))", "speed_kd", c.speed_kd, 0, 1000000)};
                edit(fields[menu_choice(line, fields.size()) - 1], files); return;
            } else {
                if (action == "5") {
                    auto f = config_field("下一次位置目标 (rad)", "", target_rad_, snap.applied.min_position_rad, snap.applied.max_position_rad);
                    begin("编辑待执行目标", {f},
                        /**
                         * @brief 保存待执行的位置目标并提示由 G 动作触发运动
                         * values：首项为已通过字段校验的目标开度，单位为 rad
                         */
                        [this, &files](const auto &values) {
                        target_rad_ = number(values.front()); target_initialized_ = true;
                        files.notice("目标已编辑；按 G 才会移动，当前未发送运动命令");
                    }, "只设置下次目标；确认此字段不会启动运动");
                    return;
                }
                if (action == "6") { edit(tuning_field("位置试探步长 (rad)", "step_rad", snap.tuning_draft.step_rad, 0.000001, 100), files); return; }
                const std::vector<Field> fields{
                    config_field("位置速度上限 (rad/s)", "position_speed_rad_s", c.position_speed_rad_s, 0.000001, 100),
                    config_field("位置环 KP (1/s)", "position_kp", c.position_kp, 0.000001, 1000000),
                    config_field("电流上限 (A)", "current_limit_a", c.current_limit_a, 0.000001, 10),
                    config_field("位置到位容差 (rad)", "position_tolerance_rad", c.position_tolerance_rad, 0.000001, 100)};
                edit(fields[menu_choice(line, fields.size()) - 1], files); return;
            }
        } else if (page_ == 5) {
            if (action == "A") { apply(s, files, "work"); return; }
            if (action == "C" || action == "O") {
                if (!snap.position.opening_valid) throw std::runtime_error("尚无有效开度；请先完成第 3 步回零");
                const auto key = action == "C" ? "closed_position_rad" : "open_position_rad";
                Config proposed = c; set_config(proposed, key, decimal(snap.position.opening_rad));
                const auto issue = field_issue(proposed, key);
                if (!issue.empty()) throw std::runtime_error(issue);
                send(s, std::string("set,") + key + ',' + decimal(snap.position.opening_rad));
                files.notice(std::string("当前开度已记为待用") + (action == "C" ? "闭合位" : "张开位") + "；按 A 才会应用，不会运动");
                return;
            }
            const std::vector<Field> fields{
                config_field("最小位置 (rad)", "min_position_rad", c.min_position_rad, 0, 100),
                config_field("最大位置 (rad)", "max_position_rad", c.max_position_rad, 0.000001, 100),
                config_field("闭合工作位 (rad)", "closed_position_rad", c.closed_position_rad, 0, 100),
                config_field("张开工作位 (rad)", "open_position_rad", c.open_position_rad, 0, 100)};
            edit(fields[menu_choice(line, fields.size()) - 1], files); return;
        } else if (page_ == 6) {
            if (action == "T") { read_view_ = (read_view_ + 1) % 3; return; }
            if (action == "R") { send(s, "read"); return; }
            if (read_view_ != 0) throw std::runtime_error("当前为只读快照；请按 T 返回接口动作页再执行运动");
            if (action == "H") { start_home(snap, s); return; }
            if (action == "V") { start_velocity(snap, s, 1); return; }
            if (action == "G" || action == "C" || action == "M" || action == "O") {
                require_position(snap);
                send(s, action == "G" ? "goto," + decimal(target_rad_) :
                    action == "C" ? "close" : action == "M" ? "half_open" : "open");
                return;
            }
        } else if (page_ == 7) {
            if (action == "L") { load(s, files); return; }
            if (action == "A") { apply(s, files, "all"); return; }
            if (action == "D") { send(s, "promote"); files.notice("正在将已用参数写为启动配置；请等待文件写入结果"); return; }
        }
        throw std::runtime_error("请输入本页显示的数字或动作字母；0 返回流程总览");
    }

    /**
     * @brief 按终端尺寸绘制当前流程页、最近结果和输入提示
     * @param[in] snap 当前运行与配置快照
     * @param[in] input 尚未确认的用户输入
     * @param[in] files 提供保存路径、提示与错误的会话文件管理器
     * @note 使用标准输出与 ANSI 光标控制绘制，无法读取尺寸时采用 80 列 24 行布局
     */
    void draw(const Snapshot &snap, const std::string &input, const SessionFiles &files) const {
        winsize size{}; ::ioctl(STDOUT_FILENO, TIOCGWINSZ, &size);
        const unsigned width = size.ws_col > 20 ? size.ws_col - 1 : 79;
        const unsigned height = size.ws_row > 10 ? size.ws_row : 24;
        const std::string major(width, '='), minor(width, '-');
        const std::vector<std::string> titles{"流程总览", "连接与配置", "方向与电流采样", "零位标定",
            "位置整定", "工作位与限位", "SDK 接口验证", "保存与启动配置"};
        const auto heading = "夹爪整定 | " + (page_ ? std::to_string(page_) + "/7 " : "") + titles[page_];
        const auto opening = snap.position.opening_valid ? decimal(snap.position.opening_rad) + " rad" : "未回零";
        std::vector<std::string> lines{major, heading + " | " + mode_label(snap),
            "raw " + std::to_string(snap.feedback.current_raw) + " | 实速 " + decimal(snap.feedback.velocity_rad_s) +
                " rad/s | 开度 " + opening + " | RX " + (snap.feedback.valid ? "OK" : "--"), minor};
        /**
         * @brief 向页面内容追加一行带编号的参数对照
         * n：编辑字段编号
         * label：参数显示名称
         * draft：待用值
         * applied：已用值
         * unit：参数单位，可为空
         */
        auto row = [&](int n, const std::string &label, double draft, double applied, const std::string &unit) {
            lines.push_back("[" + std::to_string(n) + "] " + label + "  " + pair(draft, applied, unit));
        };
        /**
         * @brief 向页面内容追加路径标签和至多两行路径文本
         * label：路径显示名称
         * path：待显示路径，为空时显示未指定
         */
        auto text_path = [&](const std::string &label, const std::string &path) {
            lines.push_back(label);
            const auto wrapped = screen_lines({path.empty() ? "未指定" : path}, width);
            for (std::size_t i = 0; i < std::min<std::size_t>(wrapped.size(), 2); ++i) lines.push_back(wrapped[i]);
        };
        std::string prompt = "输入数字 / 字母后 Enter";
        if (editing()) {
            lines.push_back(title_);
            for (const auto &line : screen_lines({note_}, width)) {
                if (lines.size() >= 7) break;
                lines.push_back(line);
            }
            if (!port_choices_.empty()) {
                for (std::size_t i = 0; i < std::min<std::size_t>(port_choices_.size(), 5); ++i)
                    lines.push_back("[" + std::to_string(i + 1) + "] " + port_choices_[i].path);
                if (port_choices_.size() > 5) lines.push_back("共 " + std::to_string(port_choices_.size()) + " 个串口；其他端口可手输完整路径");
            } else if (title_ == "扫描并切换串口") lines.push_back("未发现串口；可手输 /dev/... 完整路径");
            lines.push_back(minor);
            const auto &f = fields_[field_];
            lines.push_back(f.label);
            lines.push_back(f.value.empty() ? "尚未填写，请输入" : "默认值：" + f.value + "；Enter 保留");
            if (!f.text) lines.push_back("范围 " + decimal(f.min) + "–" + decimal(f.max) + (f.integer ? "，仅整数" : ""));
            lines.push_back("输入错误可退格修改；Esc 取消；数值 0 可正常输入");
            prompt = f.text ? "输入路径 / 编号后 Enter" : "输入数值后 Enter";
        } else if (page_ == 0) {
            lines.insert(lines.end(), {"按整定顺序操作，也可直接输入步骤编号", "[1] 连接与配置：选串口 / 预载参数",
                "[2] 方向与电流采样：正反速度 / 空转堵转", "[3] 零位标定：确认参数 / 应用 / 回零",
                "[4] 位置整定：速度 / 位置 KP / 速度 PID / 响应", "[5] 工作位与限位：闭合 / 半开 / 张开",
                "[6] SDK 接口验证：逐项操作与读取结果", "[7] 保存：会话记录 / 设为启动配置", minor,
                "当前：" + std::string(snap.state.homed ? "已完成本次回零" : "本次尚未回零"),
                page_pending(snap, "all") ? "存在待用修改，请在对应步骤按 A 应用" : "全部待用参数与已用一致",
                "动作需单独确认；加载、编辑、应用不会自动启动运动"});
        } else if (page_ == 1) {
            lines.push_back("M2006 / C610 | CAN ID 1 | UART " + std::to_string(snap.baud ? snap.baud : baud_));
            text_path("当前串口：", snap.port.empty() ? port_ : snap.port);
            text_path("参数加载来源：", snap.config_source.empty() ? source_ : snap.config_source);
            row(1, "反馈有效时间", snap.draft.feedback_timeout_ms, snap.applied.feedback_timeout_ms, "ms");
            lines.push_back("数值为 待用 / 已用；加载只预载草稿，各步骤分别应用");
            lines.push_back(pending_label(snap, "connection"));
            lines.insert(lines.end(), {minor, "[R] 扫描 / 切换串口  [L] 加载配置", "[A] 应用本页反馈参数；切换串口会清除本次回零"});
        } else if (page_ == 2) {
            lines.push_back("数字编辑 待用 / 已用；正反共用幅值、电流与时长");
            row(1, "速度幅值 ±", snap.tuning_draft.speed_rad_s, snap.tuning_applied.speed_rad_s, "rad/s");
            row(2, "电流上限", snap.draft.current_limit_a, snap.applied.current_limit_a, "A");
            row(3, "单次时长", snap.tuning_draft.duration_s, snap.tuning_applied.duration_s, "s");
            lines.push_back("[4] 闭合方向  " + closing(snap.draft) + " / " + closing(snap.applied));
            lines.push_back("[5] 采样类型  " + sample_name(snap.tuning_draft.sample_type) + " / " + sample_name(snap.tuning_applied.sample_type));
            lines.push_back("电机目标 " + decimal(snap.state.target_motor_velocity_rad_s) + " rad/s；正反均需 |实速|≤0.1");
            lines.push_back("空转：" + sample_result(snap, "free"));
            lines.push_back("堵转：" + sample_result(snap, "stall"));
            lines.push_back(snap.state.homed ? "已回零：速度动作禁用，请继续位置整定" : "每次到时卸流，可能滑行；停稳后再启动");
            lines.push_back((page_pending(snap, "speed") ? "待应用；" : "") + std::string("当前采样：") + snap.segment);
            lines.insert(lines.end(), {"[A] 应用本页  [F] 正转试验  [R] 反转试验", "[U] 按已用类型开始采样  [E] 结束采样"});
        } else if (page_ == 3) {
            lines.push_back("数字编辑零位参数：待用 / 已用");
            lines.push_back("[1] 闭合方向  " + closing(snap.draft) + " / " + closing(snap.applied));
            row(2, "回零速度", snap.draft.home_speed_rad_s, snap.applied.home_speed_rad_s, "rad/s");
            row(3, "碰停电流", snap.draft.home_current_raw, snap.applied.home_current_raw, "raw");
            row(4, "确认时间", snap.draft.home_confirm_ms, snap.applied.home_confirm_ms, "ms");
            row(5, "低速阈值", snap.draft.stall_speed_rad_s, snap.applied.stall_speed_rad_s, "rad/s");
            row(6, "退开距离", snap.draft.backoff_position_rad, snap.applied.backoff_position_rad, "rad");
            row(7, "退开速度", snap.draft.backoff_speed_rad_s, snap.applied.backoff_speed_rad_s, "rad/s");
            row(8, "电流上限", snap.draft.current_limit_a, snap.applied.current_limit_a, "A");
            row(9, "回零总超时", snap.draft.home_timeout_ms, snap.applied.home_timeout_ms, "ms");
            const auto issue = config_issue(page_config(snap.applied, snap.draft, "home"), true);
            lines.push_back(!issue.empty() ? "未就绪：" + issue : pending_label(snap, "home"));
            lines.push_back("[A] 校验并应用本页  [H] 开始回零（完成后才算标定成功）");
        } else if (page_ == 4) {
            if (pid_page_) {
                lines.push_back("速度内环 PID：待用 / 已用；[T] 返回位置响应页");
                row(1, "速度 KP", snap.draft.speed_kp, snap.applied.speed_kp, "A/(rad/s)");
                row(2, "速度 KI", snap.draft.speed_ki, snap.applied.speed_ki, "A/rad");
                row(3, "速度 KD", snap.draft.speed_kd, snap.applied.speed_kd, "A/(rad/s²)");
                lines.push_back("内环与位置响应参数共同按 A 应用；数字编辑不会运动");
                lines.push_back("已用位置速度 " + decimal(snap.applied.position_speed_rad_s) + " rad/s | 位置 KP " + decimal(snap.applied.position_kp));
                lines.push_back("已用电流上限 " + decimal(snap.applied.current_limit_a) + " A | 第4步目标 " + decimal(target_rad_) + " rad");
            } else {
                lines.push_back("位置响应：数字编辑 待用 / 已用；[T] 速度 PID");
                row(1, "位置速度上限", snap.draft.position_speed_rad_s, snap.applied.position_speed_rad_s, "rad/s");
                row(2, "位置 KP", snap.draft.position_kp, snap.applied.position_kp, "1/s");
                row(3, "电流上限", snap.draft.current_limit_a, snap.applied.current_limit_a, "A");
                row(4, "到位容差", snap.draft.position_tolerance_rad, snap.applied.position_tolerance_rad, "rad");
                lines.push_back("[5] 待执行目标 " + decimal(target_rad_) + " rad（G 才启动）");
                row(6, "试探步长", snap.tuning_draft.step_rad, snap.tuning_applied.step_rad, "rad");
            }
            lines.push_back("本轮 " + snap.trial.phase + " | 耗时 " + decimal(snap.trial.elapsed_s) + " s | 峰速 " + decimal(snap.trial.peak_rad_s) + " rad/s");
            lines.push_back("均速 " + decimal(snap.trial.average_rad_s) + " | 实时误差 " + decimal(snap.trial.error_rad) + " rad | 减速区 " + decimal(snap.applied.position_speed_rad_s / snap.applied.position_kp) + " rad");
            lines.push_back(!snap.state.homed ? "请先完成第 3 步回零；现在可以编辑与应用参数" : pending_label(snap, "position"));
            lines.insert(lines.end(), {"[A] 应用本页  [G] 执行第4步目标  [+/-] 按已用步长运动"});
        } else if (page_ == 5) {
            lines.push_back("工作位与软限位：待用 / 已用，单位 rad");
            row(1, "最小位置", snap.draft.min_position_rad, snap.applied.min_position_rad, "");
            row(2, "最大位置", snap.draft.max_position_rad, snap.applied.max_position_rad, "");
            row(3, "闭合工作位", snap.draft.closed_position_rad, snap.applied.closed_position_rad, "");
            row(4, "张开工作位", snap.draft.open_position_rad, snap.applied.open_position_rad, "");
            lines.push_back("半开中点  " + pair((snap.draft.closed_position_rad + snap.draft.open_position_rad) / 2,
                (snap.applied.closed_position_rad + snap.applied.open_position_rad) / 2, "rad"));
            lines.push_back("机械回零点为 0；闭合工作位可以大于 0");
            lines.push_back("当前实际开度：" + opening);
            lines.push_back(pending_label(snap, "work"));
            lines.insert(lines.end(), {minor, "[C] 记当前为待用闭合位  [O] 记当前为待用张开位", "[A] 应用本页（不运动）；位置探索请回第 4 步", "下一步在第 6 步分别验证闭合 / 半开 / 张开接口"});
        } else if (page_ == 6) {
            if (read_view_ == 1) {
                const auto &a = snap.applied;
                lines.push_back("get_config 已用参数读回（只读）");
                lines.push_back("型号 M2006/C610 | CAN ID " + std::to_string(a.can_id) + " | opening_direction " + std::to_string(a.opening_direction));
                lines.push_back("电流上限 " + decimal(a.current_limit_a) + " A | 速度 KP " + decimal(a.speed_kp));
                lines.push_back("速度 KI " + decimal(a.speed_ki) + " | 速度 KD " + decimal(a.speed_kd));
                lines.push_back("最小位置 " + decimal(a.min_position_rad) + " | 最大位置 " + decimal(a.max_position_rad) + " rad");
                lines.push_back("闭合 " + decimal(a.closed_position_rad) + " | 半开 " + decimal((a.closed_position_rad + a.open_position_rad) / 2) + " | 张开 " + decimal(a.open_position_rad) + " rad");
                lines.push_back("位置 KP " + decimal(a.position_kp) + " 1/s | 位置速度 " + decimal(a.position_speed_rad_s) + " rad/s");
                lines.push_back("到位容差 " + decimal(a.position_tolerance_rad) + " rad | 反馈有效时间 " + std::to_string(a.feedback_timeout_ms) + " ms");
                lines.push_back("回零速度 " + decimal(a.home_speed_rad_s) + " | 碰停低速 " + decimal(a.stall_speed_rad_s) + " rad/s");
                lines.push_back("碰停电流 " + std::to_string(a.home_current_raw) + " raw | 确认 " + std::to_string(a.home_confirm_ms) + " ms");
                lines.push_back("退开距离 " + decimal(a.backoff_position_rad) + " rad | 退开速度 " + decimal(a.backoff_speed_rad_s) + " rad/s");
                lines.push_back("回零总超时 " + std::to_string(a.home_timeout_ms) + " ms");
                lines.push_back("[R] 调用读取接口  [T] 查看状态 / 位置 / 反馈读回");
            } else if (read_view_ == 2) {
                /**
                 * @brief 将快照中的布尔标志转换为中文标签
                 * value：待读取的布尔标志
                 * 返回：true 对应是，false 对应否
                 */
                /** @brief 将布尔状态显示为中文是或否 */
                const auto yes = [](bool value) { return value ? "是" : "否"; };
                lines.push_back("get_state / get_position / get_feedback（只读快照）");
                lines.push_back(std::string("模式 ") + gripper::to_string(snap.state.mode) + " | 回零阶段 " + gripper::to_string(snap.state.home_phase));
                lines.push_back(std::string("已回零 ") + yes(snap.state.homed) + " | 状态反馈有效 " + yes(snap.state.feedback_valid) + " | 已到位 " + yes(snap.state.at_target));
                lines.push_back(std::string("最近错误 ") + gripper::to_string(snap.state.last_error));
                lines.push_back("目标位置 " + decimal(snap.state.target_position_rad) + " rad | 电机目标速度 " + decimal(snap.state.target_motor_velocity_rad_s) + " rad/s");
                lines.push_back("电机累计位置 " + decimal(snap.position.motor_position_rad) + " rad | 有效 " + yes(snap.position.motor_valid));
                lines.push_back("开度 " + decimal(snap.position.opening_rad) + " rad | 有效 " + yes(snap.position.opening_valid));
                lines.push_back("实际速度 " + decimal(snap.feedback.velocity_rad_s) + " rad/s | 电流 " + std::to_string(snap.feedback.current_raw) + " raw");
                lines.push_back("反馈时间戳 " + std::to_string(snap.feedback.received_ms) + " ms | 帧龄 " + std::to_string(snap.feedback.age_ms) + " ms | 有效 " + yes(snap.feedback.valid));
                lines.push_back("raw 为转矩电流原始值；不是 N·m");
                lines.push_back("[R] 调用读取接口  [T] 返回接口验证动作页");
            } else {
            lines.push_back("接口结果贯穿本轮记录；动作均通过 Linux SDK");
            /**
             * @brief 将两个接口的验证结果排为同一显示行
             * first：左侧接口结果键
             * second：右侧接口结果键
             */
            auto api_pair = [&](const std::string &first, const std::string &second) {
                const auto left = clipped(first + " " + api_result(snap, first), (width - 3) / 2);
                const auto right = clipped(second + " " + api_result(snap, second), (width - 3) / 2);
                lines.push_back(left + " | " + right);
            };
            api_pair("init", "poll");
            api_pair("get_config", "get_state");
            api_pair("get_feedback", "get_position");
            api_pair("home", "set_velocity");
            api_pair("set_position", "stop");
            api_pair("close", "half_open");
            lines.push_back("open " + api_result(snap, "open"));
            lines.push_back("第4步目标 " + decimal(target_rad_) + " rad | 闭合/半开/张开 " +
                decimal(snap.applied.closed_position_rad) + "/" +
                decimal((snap.applied.closed_position_rad + snap.applied.open_position_rad) / 2) + "/" + decimal(snap.applied.open_position_rad));
            lines.push_back("[G] 执行第4步目标  [C] 闭合  [M] 半开  [O] 张开");
            lines.push_back("[H] 回零  [V] 正速度接口（仅回零前）  [R] 读取四项");
            lines.push_back("Space 验证停止；异步动作需观察到位 / 回零完成结果");
            lines.push_back("[T] 查看完整参数 / 状态 / 位置 / 反馈读回");
            }
        } else if (page_ == 7) {
            text_path("配置加载来源：", snap.config_source.empty() ? source_ : snap.config_source);
            text_path("本次会话保存目录：", files.dir().string());
            text_path("D 将写入的启动配置：", snap.startup_config);
            lines.push_back(page_pending(snap, "all") ? "存在待用修改；D 只写已用值，待用修改不会写入启动配置" : "待用与已用一致；D 写入已用 SDK 参数与整定参数");
            lines.push_back("[S] 保存会话  [L] 加载到待用  [A] 校验应用全部待用");
            lines.push_back("[D] 将已用参数设为启动配置（文件写入，不启动运动）");
        }
        if (!editing() && page_) lines.push_back("[P] 上一步  [N] 下一步  [0] 流程总览");
        std::cout << "\033[H\033[2J";
        const auto content_rows = height - 6;
        for (std::size_t i = 0; i < std::min<std::size_t>(lines.size(), content_rows); ++i)
            std::cout << clipped(lines[i], width) << '\n';
        const auto message = !snap.apply_error.empty() ? "应用失败：" + snap.apply_error :
            !files.persistent_error.empty() ? files.persistent_error :
            files.notices.empty() ? "请选择整定步骤；连接后不会自动运动" : files.notices.back();
        const auto messages = screen_lines({"最近：" + message}, width);
        std::cout << "\033[" << height - 5 << ";1H" << major;
        for (unsigned i = 0; i < 2; ++i)
            std::cout << "\033[" << height - 4 + i << ";1H" << (i < messages.size() ? messages[i] : "");
        const auto shortcuts = editing() ? "Space 卸流停止 | S 保存 | Esc 取消编辑（随后 Q 退出）" :
            "Space 卸流停止 | S 保存 | Esc 取消 | 0 总览 | Q 退出";
        std::cout << "\033[" << height - 2 << ";1H" << clipped(shortcuts, width);
        std::cout << "\033[" << height - 1 << ";1H" << clipped(prompt + "：" + input, width) << std::flush;
    }
};
