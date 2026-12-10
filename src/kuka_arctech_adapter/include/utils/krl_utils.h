#ifndef UTILS_KRL_UTILS_H
#define UTILS_KRL_UTILS_H

// 这个头文件汇总了 KRL 代码生成与静态检查共用的无状态字符串/数值处理函数，
// 包括程序名与枚举字面量校验、注释去换行防注入、行内注释剥离、CRLF 换行转换和浮点数格式化。

#include <array>
#include <cstddef>
#include <string>
#include <string_view>

#include "common/job_ir.h"

namespace utils {

constexpr std::size_t kKrlBaseAxisCount = 6;
constexpr std::size_t kKrlExternalAxisCount = 6;
constexpr std::size_t kMaxKrlE6AxisSlots = kKrlBaseAxisCount + kKrlExternalAxisCount;

// KUKA 外部附加轴 E1~E6 原生目标槽位（旋转 deg / 直线 mm），未配置槽位保持 e_filled=false 且默认输出 0.0
struct KrlExternalAxesValues {
    std::array<double, kKrlExternalAxisCount> e{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    std::array<bool, kKrlExternalAxisCount> e_filled{false, false, false, false, false, false};
};

// KUKA E6AXIS 轴目标：A1~A6 为本体 6 轴（deg），E1~E6 为外部附加轴（KUKA 原生单位：旋转 deg / 直线 mm）
struct KrlE6AxisDeg {
    std::array<double, kKrlBaseAxisCount> a{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    std::array<double, kKrlExternalAxisCount> e{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    std::array<bool, kKrlBaseAxisCount> a_filled{false, false, false, false, false, false};
    std::array<bool, kKrlExternalAxisCount> e_filled{false, false, false, false, false, false};
};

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

// 解析规范 KUKA E6AXIS 目标轴名：A1~A6 返回槽位 0~5，E1~E6 返回槽位 6~11，其余返回 -1。
int parse_canonical_krl_axis_slot(std::string_view krl_axis);

// 将 E6AXIS 槽位编号（0~11）还原为规范轴名（A1~A6 / E1~E6）。
std::string krl_axis_slot_name(int slot);

// 解析关节名对应的默认 KUKA A1~A6 轴槽位（0~5），支持 A1..A6 / J1..J6 / joint_1..joint_6 / joint1..joint6；非法返回 -1。
int parse_krl_joint_axis_index(std::string_view joint_name);

// 将外部轴目标列表按物理轴名（E1~E6）装填到 6 个外部轴槽位，拦截非法轴名、重复轴与非有限值。
bool resolve_krl_external_axes(
    const std::vector<ExternalAxisTarget> &external_axes,
    KrlExternalAxesValues &out_ext,
    std::string &error_message);

// 将 MoveJointStep 中的关节角（rad）按 mapper.json 绑定（或直构 IR 时的默认轴名规则）解析为 KUKA E6AXIS（deg/mm）。
bool resolve_krl_e6axis_deg(
    const MoveJointStep &step,
    KrlE6AxisDeg &out_axis_deg,
    std::string &error_message);

// 将 6 轴关节名与弧度目标角按 KUKA A1~A6 顺序重排并转换为角度（deg），同时拦截未知或重复关节名。
bool resolve_krl_joint_axes_deg(
    const std::array<std::string, 6> &joint_names,
    const std::array<double, 6> &target_rad,
    std::array<double, 6> &out_axis_deg,
    std::string &error_message);

// 外部轴 SI 单位与 KUKA 原生单位的比例因子（revolute: rad->deg, prismatic: m->mm）
double external_axis_si_to_krl_scale(ExternalAxisType type);

// 外部轴正向换算（SI -> KUKA 原生单位：q_krl = direction * scale * q_si + offset）
double external_axis_si_to_krl(const ExternalAxisSpec &spec, double value_si);

// 外部轴反向换算（KUKA 原生单位 -> SI：q_si = direction * (q_krl - offset) / scale）
double external_axis_krl_to_si(const ExternalAxisSpec &spec, double value_krl);

// 外部轴 KUKA 原生单位名称（"deg" / "mm"）与 SI 单位名称（"rad" / "m"）
const char *external_axis_krl_unit(ExternalAxisType type);
const char *external_axis_si_unit(ExternalAxisType type);

}  // namespace utils

#endif  // UTILS_KRL_UTILS_H
