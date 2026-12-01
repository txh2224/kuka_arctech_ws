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

bool resolve_krl_joint_axes_deg(
    const std::array<std::string, 6> &joint_names,
    const std::array<double, 6> &target_rad,
    std::array<double, 6> &out_axis_deg,
    std::string &error_message) {
    std::array<bool, 6> filled{false, false, false, false, false, false};
    for (std::size_t idx = 0; idx < joint_names.size(); ++idx) {
        const int axis_slot = parse_krl_joint_axis_index(joint_names[idx]);
        if (axis_slot < 0 || axis_slot >= 6) {
            error_message = "无法将关节名 '" + joint_names[idx] +
                            "' 映射到 KUKA A1~A6（支持 A1..A6 / joint_1..joint_6 / j1..j6）。";
            return false;
        }
        if (filled[static_cast<std::size_t>(axis_slot)]) {
            error_message =
                "joint_names 中存在重复映射到 A" + std::to_string(axis_slot + 1) + " 的关节名。";
            return false;
        }
        filled[static_cast<std::size_t>(axis_slot)] = true;
        out_axis_deg[static_cast<std::size_t>(axis_slot)] = target_rad[idx] * kRadToDeg;
    }
    return true;
}

}  // namespace utils
