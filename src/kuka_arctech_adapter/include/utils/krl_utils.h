#ifndef UTILS_KRL_UTILS_H
#define UTILS_KRL_UTILS_H

// 这个头文件汇总了 KRL 代码生成与静态检查共用的无状态字符串/数值处理函数，
// 包括程序名与枚举字面量校验、注释去换行防注入、行内注释剥离、CRLF 换行转换和浮点数格式化。

#include <array>
#include <cstddef>
#include <string>
#include <string_view>

namespace utils {

// KRL 标识符/程序名合法性校验失败原因细分（便于校验器输出具体报错提示）
enum class KrlNameError {
    OK = 0,
    EMPTY,
    TOO_LONG,
    NON_ALPHA_START,
    INVALID_CHAR,
};

// 校验 KRL 程序名：非空、不超过 max_len、字母开头、仅含 ASCII 字母/数字/下划线。
KrlNameError check_krl_program_name(std::string_view name, std::size_t max_len);
bool is_valid_krl_program_name(std::string_view name, std::size_t max_len);

// 校验 KRL 枚举字面量（如 #Triangle、#StdArcOn）。
bool is_valid_krl_enum_literal(std::string_view literal);

// ASCII 大小写转换与 KRL 代码行首尾空白裁剪、分号（;）行内注释剥离。
std::string to_lower_ascii(std::string_view s);
std::string to_upper_ascii(std::string_view s);
std::string trim_krl_line(std::string_view s);
std::string strip_krl_comment(std::string_view raw_line);

// 清洗写入 KRL 注释或元信息占位符的字符串：替换 \r / \n 为空格，防止折行注入可执行代码。
std::string sanitize_krl_comment_field(std::string_view s);

// 统一将换行规范化为 KSS 控制器要求的 CRLF (\r\n)。
std::string to_crlf(std::string_view text);

// 固定小数位格式化与 KRL REAL 字面量格式化（最多保留 4 位小数并去除多余尾零，至少保留 1 位小数）。
std::string format_fixed(double value, int precision = 3);
std::string format_krl_real(double value);

// 解析关节名对应的 KUKA A1~A6 轴槽位（0~5），支持 A1..A6 / J1..J6 / joint_1..joint_6 / joint1..joint6；非法返回 -1。
int parse_krl_joint_axis_index(std::string_view joint_name);

// 将 6 轴关节名与弧度目标角按 KUKA A1~A6 顺序重排并转换为角度（deg），同时拦截未知或重复关节名。
bool resolve_krl_joint_axes_deg(
    const std::array<std::string, 6> &joint_names,
    const std::array<double, 6> &target_rad,
    std::array<double, 6> &out_axis_deg,
    std::string &error_message);

}  // namespace utils

#endif  // UTILS_KRL_UTILS_H
