// 本文件实现 validator.json 的加载：逐字段严格读取，再做取值合理性检查。

#include "config/validator_config.h"

#include <filesystem>
#include <utility>

#include "utils/json_config.h"
#include "utils/krl_utils.h"
#include "utils/package_path.h"

namespace {

void check_positive(const utils::ConfigNode &root, const char *key, double value) {
    if (value <= 0.0) {
        root.fail(key, "必须大于 0。");
    }
}

void check_less(
    const utils::ConfigNode &root,
    const char *lo_key,
    double lo,
    const char *hi_key,
    double hi) {
    if (lo >= hi) {
        root.fail(lo_key, std::string("必须小于 ") + hi_key + "。");
    }
}

void check_no_empty_string(
    const utils::ConfigNode &root,
    const char *key,
    const std::unordered_set<std::string> &values) {
    if (values.count("") != 0) {
        root.fail(key, "不能包含空字符串。");
    }
}

// 读取 A1~A6 或 E1~E6 的逐轴软限位表 { "min": ..., "max": ... }
std::unordered_map<std::string, AxisRangeLimit> read_axis_limits_map(
    utils::ConfigNode limits_node,
    bool is_external) {
    std::unordered_map<std::string, AxisRangeLimit> out;
    for (const auto &raw_axis : limits_node.keys()) {
        const int slot = utils::parse_canonical_krl_axis_slot(raw_axis);
        const bool valid_slot =
            is_external ? (slot >= static_cast<int>(utils::kKrlBaseAxisCount) &&
                           slot < static_cast<int>(utils::kMaxKrlE6AxisSlots))
                        : (slot >= 0 && slot < static_cast<int>(utils::kKrlBaseAxisCount));
        if (!valid_slot) {
            limits_node.fail(
                raw_axis,
                is_external ? "不是合法的外部物理轴名（仅支持 E1~E6）。"
                            : "不是合法的机械臂本体轴名（仅支持 A1~A6）。");
        }
        const std::string canonical_axis = utils::krl_axis_slot_name(slot);
        if (out.find(canonical_axis) != out.end()) {
            limits_node.fail(raw_axis,
                             "与另一个仅大小写不同的轴键重复（" + canonical_axis + "）。");
        }

        utils::ConfigNode item = limits_node.section(raw_axis);
        AxisRangeLimit lim{};
        if (!item.read("min", lim.min)) {
            item.fail("min", "为必填字段。");
        }
        if (!item.read("max", lim.max)) {
            item.fail("max", "为必填字段。");
        }
        item.finish();

        if (lim.min >= lim.max) {
            item.fail("min", "必须小于 max。");
        }
        out.emplace(canonical_axis, lim);
    }
    limits_node.finish();
    return out;
}

// 读取后对最终取值（含未在文件中给出的默认值）做合理性检查
void check_values(const utils::ConfigNode &root, const vali_config &c) {
    if (c.max_program_name_length == 0) {
        root.fail("max_program_name_length", "必须大于 0。");
    }
    if (c.max_tool_id < 0) {
        root.fail("max_tool_id", "不能为负数。");
    }
    if (c.max_base_id < 0) {
        root.fail("max_base_id", "不能为负数。");
    }
    if (c.max_seam_id == 0) {
        root.fail("max_seam_id", "必须大于 0。");
    }
    if (c.min_weld_path_points == 0) {
        root.fail("min_weld_path_points", "必须大于 0。");
    }
    if (c.min_weld_path_points > c.max_weld_path_points) {
        root.fail("min_weld_path_points", "不能大于 max_weld_path_points。");
    }
    if (c.expected_joint_count == 0 || c.expected_joint_count > utils::kMaxKrlE6AxisSlots) {
        root.fail("expected_joint_count",
                  "必须为 1 ~ " + std::to_string(utils::kMaxKrlE6AxisSlots) + "。");
    }
    if (c.max_ptp_speed_percent <= 0.0 || c.max_ptp_speed_percent > 100.0) {
        root.fail("max_ptp_speed_percent", "必须在 (0, 100] 内。");
    }
    check_positive(root, "max_joint_velocity_rad_s", c.max_joint_velocity_rad_s);
    check_positive(root, "max_joint_acceleration_rad_s2", c.max_joint_acceleration_rad_s2);
    check_positive(root, "max_lin_speed_m_s", c.max_lin_speed_m_s);
    check_positive(root, "max_lin_acceleration_m_s2", c.max_lin_acceleration_m_s2);
    check_positive(root, "max_weld_speed_m_s", c.max_weld_speed_m_s);

    check_less(root, "min_joint_rad", c.min_joint_rad, "max_joint_rad", c.max_joint_rad);
    check_less(root, "min_x_mm", c.min_x_mm, "max_x_mm", c.max_x_mm);
    check_less(root, "min_y_mm", c.min_y_mm, "max_y_mm", c.max_y_mm);
    check_less(root, "min_z_mm", c.min_z_mm, "max_z_mm", c.max_z_mm);
    check_less(root, "min_angle_deg", c.min_angle_deg, "max_angle_deg", c.max_angle_deg);

    check_no_empty_string(root, "wdat_allowlist", c.wdat_allowlist);
    check_no_empty_string(root, "allowed_measure_channels", c.allowed_measure_channels);
}

}  // namespace

std::string default_validator_config_path() {
    return utils::resolve_package_share_path(std::filesystem::path("config") / "validator.json")
        .string();
}

vali_config load_validator_config(const std::string &config_path) {
    utils::ConfigNode root = utils::ConfigNode::load_file(config_path);
    vali_config c;

    root.read("max_program_name_length", c.max_program_name_length);
    root.read("max_tool_id", c.max_tool_id);
    root.read("max_base_id", c.max_base_id);
    root.read("max_seam_id", c.max_seam_id);
    root.read("min_weld_path_points", c.min_weld_path_points);
    root.read("max_weld_path_points", c.max_weld_path_points);
    root.read("expected_joint_count", c.expected_joint_count);

    root.read("max_ptp_speed_percent", c.max_ptp_speed_percent);
    root.read("max_joint_velocity_rad_s", c.max_joint_velocity_rad_s);
    root.read("max_joint_acceleration_rad_s2", c.max_joint_acceleration_rad_s2);
    root.read("max_lin_speed_m_s", c.max_lin_speed_m_s);
    root.read("max_lin_acceleration_m_s2", c.max_lin_acceleration_m_s2);
    root.read("max_weld_speed_m_s", c.max_weld_speed_m_s);

    root.read("min_joint_rad", c.min_joint_rad);
    root.read("max_joint_rad", c.max_joint_rad);
    root.read("min_x_mm", c.min_x_mm);
    root.read("max_x_mm", c.max_x_mm);
    root.read("min_y_mm", c.min_y_mm);
    root.read("max_y_mm", c.max_y_mm);
    root.read("min_z_mm", c.min_z_mm);
    root.read("max_z_mm", c.max_z_mm);
    root.read("min_angle_deg", c.min_angle_deg);
    root.read("max_angle_deg", c.max_angle_deg);

    root.read("wdat_allowlist", c.wdat_allowlist);
    root.read("allowed_measure_channels", c.allowed_measure_channels);
    if (root.has("joint_axis_limits")) {
        c.joint_axis_limits =
            read_axis_limits_map(root.section("joint_axis_limits"), /*is_external=*/false);
    }
    if (root.has("external_axis_limits")) {
        c.external_axis_limits =
            read_axis_limits_map(root.section("external_axis_limits"), /*is_external=*/true);
    }

    root.finish();
    check_values(root, c);
    return c;
}
