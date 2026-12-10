// 本文件实现 KRL 词法合法性校验、关节轴映射、注释清洗、CRLF 换行规范化及实数格式化等公共工具函数。

#include "utils/krl_utils.h"

#include <cctype>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace utils {
namespace {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

}  // namespace

// 逐字符检查程序名是否满足 KRL 标识符规范（非空、长度受限、字母开头、仅含字母/数字/下划线）
KrlNameError check_krl_program_name(std::string_view name, std::size_t max_len) {
    if (name.empty()) {
        return KrlNameError::EMPTY;
    }
    if (name.size() > max_len) {
        return KrlNameError::TOO_LONG;
    }
    if (!std::isalpha(static_cast<unsigned char>(name.front()))) {
        return KrlNameError::NON_ALPHA_START;
    }
    for (char ch : name) {
        const auto uch = static_cast<unsigned char>(ch);
        if (!std::isalnum(uch) && ch != '_') {
            return KrlNameError::INVALID_CHAR;
        }
    }
    return KrlNameError::OK;
}

bool is_valid_krl_program_name(std::string_view name, std::size_t max_len) {
    return check_krl_program_name(name, max_len) == KrlNameError::OK;
}

// KRL 枚举值以 '#' 开头，其后必须为合法标识符（例如 #Triangle、#StdArcOn）
bool is_valid_krl_enum_literal(std::string_view literal) {
    return literal.size() >= 2 &&
           literal.front() == '#' &&
           is_valid_krl_program_name(literal.substr(1), literal.size() - 1);
}

std::string to_lower_ascii(std::string_view s) {
    std::string out(s);
    for (char &ch : out) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return out;
}

std::string to_upper_ascii(std::string_view s) {
    std::string out(s);
    for (char &ch : out) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return out;
}

std::string trim_krl_line(std::string_view s) {
    std::size_t b = 0;
    while (b < s.size() && (s[b] == ' ' || s[b] == '\t' || s[b] == '\r' || s[b] == '\n')) {
        ++b;
    }
    std::size_t e = s.size();
    while (e > b && (s[e - 1] == ' ' || s[e - 1] == '\t' || s[e - 1] == '\r' || s[e - 1] == '\n')) {
        --e;
    }
    return std::string(s.substr(b, e - b));
}

// 剥离 KRL 单行中 ';' 之后的行内注释并去除首尾空白
std::string strip_krl_comment(std::string_view raw_line) {
    const std::size_t semi = raw_line.find(';');
    return trim_krl_line(semi == std::string_view::npos ? raw_line : raw_line.substr(0, semi));
}

// 将外部字符串中的回车/换行符替换为空格，避免写入 KRL ';' 注释行后折行变成可执行指令
std::string sanitize_krl_comment_field(std::string_view s) {
    std::string out(s);
    for (char &ch : out) {
        if (ch == '\r' || ch == '\n') {
            ch = ' ';
        }
    }
    return out;
}

// 将任意混合换行（\n / \r\n）统一转换为 KRC 控制器标准 CRLF（单独的 \r 会被忽略）
std::string to_crlf(std::string_view text) {
    std::string out;
    out.reserve(text.size() + 64);
    for (char ch : text) {
        if (ch == '\r') {
            continue;
        }
        if (ch == '\n') {
            out += "\r\n";
        } else {
            out.push_back(ch);
        }
    }
    return out;
}

std::string format_fixed(double value, int precision) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(precision) << value;
    return oss.str();
}

// 格式化 KRL REAL 数值：归零微小负零（避免输出 -0.0），裁剪多余尾零并至少保留一位小数（如 18.0）
std::string format_krl_real(double value) {
    if (std::abs(value) < 1e-12) {
        value = 0.0;
    }
    std::string s = format_fixed(value, 4);
    const std::size_t dot = s.find('.');
    if (dot != std::string::npos) {
        while (s.size() > dot + 2 && s.back() == '0') {
            s.pop_back();
        }
    }
    return s;
}

int parse_canonical_krl_axis_slot(std::string_view krl_axis) {
    const std::string name = to_lower_ascii(krl_axis);
    if (name.size() == 2 && name[0] == 'a' && name[1] >= '1' && name[1] <= '6') {
        return name[1] - '1';
    }
    if (name.size() == 2 && name[0] == 'e' && name[1] >= '1' && name[1] <= '6') {
        return static_cast<int>(kKrlBaseAxisCount) + (name[1] - '1');
    }
    return -1;
}

std::string krl_axis_slot_name(int slot) {
    if (slot >= 0 && slot < static_cast<int>(kKrlBaseAxisCount)) {
        return "A" + std::to_string(slot + 1);
    }
    if (slot >= static_cast<int>(kKrlBaseAxisCount) &&
        slot < static_cast<int>(kMaxKrlE6AxisSlots)) {
        return "E" + std::to_string(slot - static_cast<int>(kKrlBaseAxisCount) + 1);
    }
    return "UNKNOWN";
}

int parse_krl_joint_axis_index(std::string_view joint_name) {
    const std::string name = to_lower_ascii(joint_name);
    if (name.size() == 2 && (name[0] == 'a' || name[0] == 'j') &&
        name[1] >= '1' && name[1] <= '6') {
        return name[1] - '1';
    }
    if (name.rfind("joint_", 0) == 0 && name.size() == 7 &&
        name[6] >= '1' && name[6] <= '6') {
        return name[6] - '1';
    }
    if (name.rfind("joint", 0) == 0 && name.size() == 6 &&
        name[5] >= '1' && name[5] <= '6') {
        return name[5] - '1';
    }
    return -1;
}

namespace {

int parse_default_krl_axis_slot(std::string_view joint_name) {
    const int canonical_slot = parse_canonical_krl_axis_slot(joint_name);
    if (canonical_slot >= 0) {
        return canonical_slot;
    }
    return parse_krl_joint_axis_index(joint_name);
}

}  // namespace

bool resolve_krl_external_axes(
    const std::vector<ExternalAxisTarget> &external_axes,
    KrlExternalAxesValues &out_ext,
    std::string &error_message) {
    out_ext = KrlExternalAxesValues{};
    for (const auto &ext_target : external_axes) {
        const int slot = parse_canonical_krl_axis_slot(ext_target.krl_axis);
        if (slot < static_cast<int>(kKrlBaseAxisCount) ||
            slot >= static_cast<int>(kMaxKrlE6AxisSlots)) {
            error_message = "外部轴目标物理轴名非法：" + ext_target.krl_axis;
            return false;
        }
        if (!std::isfinite(ext_target.position_krl)) {
            error_message =
                "外部轴 " + krl_axis_slot_name(slot) + " 的 KUKA 原生目标值无效（NaN 或 Inf）。";
            return false;
        }
        const std::size_t ext_idx = static_cast<std::size_t>(slot) - kKrlBaseAxisCount;
        if (out_ext.e_filled[ext_idx]) {
            error_message =
                "存在重复映射到外部轴 " + krl_axis_slot_name(slot) + " 的目标。";
            return false;
        }
        out_ext.e[ext_idx] = ext_target.position_krl;
        out_ext.e_filled[ext_idx] = true;
    }
    return true;
}

bool resolve_krl_e6axis_deg(
    const MoveJointStep &step,
    KrlE6AxisDeg &out_axis_deg,
    std::string &error_message) {
    out_axis_deg = KrlE6AxisDeg{};
    if (step.joint_names.empty()) {
        error_message = "move_joint 的 joint_names 不能为空。";
        return false;
    }
    if (step.joint_names.size() != step.target_rad.size()) {
        error_message = "move_joint 的 joint_names 与 target_rad 数量不一致。";
        return false;
    }
    if (step.joint_names.size() > kMaxKrlE6AxisSlots) {
        error_message = "move_joint 关节数量超出 KUKA E6AXIS 上限（12 轴：A1~A6 + E1~E6）。";
        return false;
    }

    bool use_resolved_bindings = (step.resolved_axes.size() == step.joint_names.size());
    if (use_resolved_bindings) {
        for (std::size_t idx = 0; idx < step.joint_names.size(); ++idx) {
            if (step.resolved_axes[idx].joint_name != step.joint_names[idx]) {
                use_resolved_bindings = false;
                break;
            }
        }
    }

    std::array<bool, kMaxKrlE6AxisSlots> filled{};
    filled.fill(false);
    for (std::size_t idx = 0; idx < step.joint_names.size(); ++idx) {
        const int slot = use_resolved_bindings
                             ? parse_canonical_krl_axis_slot(step.resolved_axes[idx].krl_axis)
                             : parse_default_krl_axis_slot(step.joint_names[idx]);
        if (slot < 0 || slot >= static_cast<int>(kMaxKrlE6AxisSlots)) {
            error_message = "无法将关节名 '" + step.joint_names[idx] +
                            "' 映射到 KUKA E6AXIS（支持在 mapper.json 的 joint_axis_map 中配置 A1~A6 / E1~E6）。";
            return false;
        }
        if (!std::isfinite(step.target_rad[idx])) {
            error_message = "move_joint 第 " + std::to_string(idx) + " 个关节目标角包含非法浮点值。";
            return false;
        }
        const auto slot_idx = static_cast<std::size_t>(slot);
        if (filled[slot_idx]) {
            error_message = "joint_names 中存在重复映射到 " + krl_axis_slot_name(slot) + " 的关节名。";
            return false;
        }
        filled[slot_idx] = true;
        const double deg = step.target_rad[idx] * kRadToDeg;
        if (slot_idx < kKrlBaseAxisCount) {
            out_axis_deg.a[slot_idx] = deg;
            out_axis_deg.a_filled[slot_idx] = true;
        } else {
            const std::size_t ext_idx = slot_idx - kKrlBaseAxisCount;
            out_axis_deg.e[ext_idx] = deg;
            out_axis_deg.e_filled[ext_idx] = true;
        }
    }

    KrlExternalAxesValues resolved_ext{};
    if (!resolve_krl_external_axes(step.external_axes, resolved_ext, error_message)) {
        error_message = "move_joint " + error_message;
        return false;
    }
    for (std::size_t ext_idx = 0; ext_idx < kKrlExternalAxisCount; ++ext_idx) {
        if (!resolved_ext.e_filled[ext_idx]) {
            continue;
        }
        const std::size_t slot_idx = kKrlBaseAxisCount + ext_idx;
        if (filled[slot_idx]) {
            error_message = "move_joint 中存在重复映射到外部轴 " +
                            krl_axis_slot_name(static_cast<int>(slot_idx)) + " 的目标。";
            return false;
        }
        filled[slot_idx] = true;
        out_axis_deg.e[ext_idx] = resolved_ext.e[ext_idx];
        out_axis_deg.e_filled[ext_idx] = true;
    }

    if (step.joint_names.size() >= kKrlBaseAxisCount) {
        for (std::size_t a_idx = 0; a_idx < kKrlBaseAxisCount; ++a_idx) {
            if (!out_axis_deg.a_filled[a_idx]) {
                error_message = "关节数 >= 6 时必须完整覆盖本体 6 轴，当前缺少 A" +
                                std::to_string(a_idx + 1) + "。";
                return false;
            }
        }
    }
    return true;
}

bool resolve_krl_joint_axes_deg(
    const std::array<std::string, 6> &joint_names,
    const std::array<double, 6> &target_rad,
    std::array<double, 6> &out_axis_deg,
    std::string &error_message) {
    MoveJointStep step;
    step.joint_names.assign(joint_names.begin(), joint_names.end());
    step.target_rad.assign(target_rad.begin(), target_rad.end());
    KrlE6AxisDeg resolved{};
    if (!resolve_krl_e6axis_deg(step, resolved, error_message)) {
        return false;
    }
    out_axis_deg = resolved.a;
    return true;
}

double external_axis_si_to_krl_scale(ExternalAxisType type) {
    return type == ExternalAxisType::PRISMATIC ? 1000.0 : kRadToDeg;
}

double external_axis_si_to_krl(const ExternalAxisSpec &spec, double value_si) {
    const double scale = external_axis_si_to_krl_scale(spec.type);
    return static_cast<double>(spec.direction) * scale * value_si + spec.offset;
}

double external_axis_krl_to_si(const ExternalAxisSpec &spec, double value_krl) {
    const double scale = external_axis_si_to_krl_scale(spec.type);
    return static_cast<double>(spec.direction) * (value_krl - spec.offset) / scale;
}

const char *external_axis_krl_unit(ExternalAxisType type) {
    return type == ExternalAxisType::PRISMATIC ? "mm" : "deg";
}

const char *external_axis_si_unit(ExternalAxisType type) {
    return type == ExternalAxisType::PRISMATIC ? "m" : "rad";
}

}  // namespace utils
