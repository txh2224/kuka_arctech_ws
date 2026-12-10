// 本文件实现 SemanticMapper：依据 mapper.json 映射表（由 config/mapper_config 加载），逐条解析 7 类原子指令的 JSON 参数，
// 完成坐标系/焊枪/配方名称映射与单位换算（米/四元数 -> 毫米/欧拉角），产出 KukaArcTechJobIR。

#include "frontend/semantic_mapper.h"
#include "utils/krl_utils.h"
#include "utils/pose_conversion.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <utility>

#include <nlohmann/json.hpp>

namespace {

//这一部分也是哈基米写的

// 将 A 组的 {position_m: [x,y,z], quaternion_xyzw: [x,y,z,w]} 转换为 KUKA 位姿（mm + ZYX 欧拉角 deg）
bool parse_pose_json(
    const nlohmann::json &pose_obj,
    KukaPose &out_pose,
    std::string &error_message) {
    if (!pose_obj.is_object()) {
        error_message = "位姿字段必须为 JSON 对象。";
        return false;
    }
    if (!pose_obj.contains("position_m") || !pose_obj.at("position_m").is_array() ||
        pose_obj.at("position_m").size() != 3) {
        error_message = "位姿缺少合法的 position_m（长度为 3 的数组）。";
        return false;
    }
    if (!pose_obj.contains("quaternion_xyzw") || !pose_obj.at("quaternion_xyzw").is_array() ||
        pose_obj.at("quaternion_xyzw").size() != 4) {
        error_message = "位姿缺少合法的 quaternion_xyzw（长度为 4 的数组）。";
        return false;
    }

    const auto &pos = pose_obj.at("position_m");
    const auto &quat = pose_obj.at("quaternion_xyzw");
    utils::RosPose pose;
    for (std::size_t i = 0; i < pose.position_m.size(); ++i) {
        if (!pos[i].is_number()) {
            error_message = "position_m 元素必须为数值。";
            return false;
        }
        pose.position_m[i] = pos[i].get<double>();
    }
    for (std::size_t i = 0; i < pose.quaternion_xyzw.size(); ++i) {
        if (!quat[i].is_number()) {
            error_message = "quaternion_xyzw 元素必须为数值。";
            return false;
        }
        pose.quaternion_xyzw[i] = quat[i].get<double>();
    }

    if (!utils::ros_to_kuka_pose(pose, out_pose)) {
        error_message = "quaternion_xyzw 模长非法（不能为零向量或 NaN）。";
        return false;
    }
    return true;
}

bool extract_required_string(
    const nlohmann::json &obj,
    const std::string &key,
    const std::string &field_label,
    std::string &out,
    std::string &error_message) {
    if (!obj.contains(key)) {
        error_message = "缺少 " + field_label + "。";
        return false;
    }
    if (!obj.at(key).is_string()) {
        error_message = field_label + " 类型错误（必须为字符串）。";
        return false;
    }
    out = obj.at(key).get<std::string>();
    if (out.empty()) {
        error_message = field_label + " 不能为空。";
        return false;
    }
    return true;
}

bool parse_json_object(
    const std::string &raw,
    const std::string &field_name,
    nlohmann::json &out,
    std::string &error_message) {
    if (raw.empty()) {
        out = nlohmann::json::object();
        return true;
    }
    try {
        out = nlohmann::json::parse(raw);
    } catch (const std::exception &e) {
        error_message = field_name + " JSON 解析失败：" + e.what();
        return false;
    }
    if (!out.is_object()) {
        error_message = field_name + " 必须为 JSON 对象。";
        return false;
    }
    return true;
}

// 将原始字符串清洗为大写 KRL 标识符片段（非字母数字统一替换为下划线）
void append_sanitized_identifier(const std::string &src, std::string &out) {
    for (char ch : src) {
        const auto uch = static_cast<unsigned char>(ch);
        if (std::isalnum(uch) || ch == '_') {
            out.push_back(static_cast<char>(std::toupper(uch)));
        } else {
            out.push_back('_');
        }
    }
}

bool extract_required_finite_double(
    const nlohmann::json &obj,
    const std::string &key,
    const std::string &field_label,
    double &out,
    std::string &error_message) {
    if (!obj.contains(key)) {
        error_message = "缺少 " + field_label + "。";
        return false;
    }
    if (!obj.at(key).is_number()) {
        error_message = field_label + " 类型错误（必须为数值）。";
        return false;
    }
    out = obj.at(key).get<double>();
    if (!std::isfinite(out)) {
        error_message = field_label + " 包含非法浮点值（NaN 或 Inf）。";
        return false;
    }
    return true;
}

// 按 mapper.json 查找逻辑外部轴对应的物理轴标定参数与 E1~E6 槽位下标（0~5）
bool resolve_configured_external_axis(
    const std::string &axis_id,
    const MapperConfig &config,
    const ExternalAxisSpec *&out_spec,
    std::size_t &out_ext_idx,
    std::string &error_message) {
    if (config.external_joint_map.empty()) {
        error_message = "当前工作站未配置外部轴，但指令下发了外部轴 '" + axis_id + "'。";
        return false;
    }
    const auto map_it = config.external_joint_map.find(axis_id);
    if (map_it == config.external_joint_map.end() || map_it->second.empty()) {
        error_message = "未在 mapper.json 的 external_joint_map 中注册外部轴映射：" + axis_id;
        return false;
    }
    const std::string &krl_axis = map_it->second;
    const int slot = utils::parse_canonical_krl_axis_slot(krl_axis);
    if (slot < static_cast<int>(utils::kKrlBaseAxisCount) ||
        slot >= static_cast<int>(utils::kMaxKrlE6AxisSlots)) {
        error_message = "external_joint_map 目标轴名非法：" + krl_axis;
        return false;
    }
    const auto spec_it = config.external_axis_map.find(krl_axis);
    if (spec_it == config.external_axis_map.end()) {
        error_message = "external_axis_map 中缺少外部物理轴定义：" + krl_axis;
        return false;
    }
    out_spec = &spec_it->second;
    out_ext_idx = static_cast<std::size_t>(slot) - utils::kKrlBaseAxisCount;
    return true;
}

// 解析 V2.10 AxisTarget[]（严格限定 {axis_id, position}，拦截未知/重复轴并完成 SI -> KUKA 换算）
ErrorCode map_external_axes_array(
    const nlohmann::json &container,
    const std::string &field_label,
    const MapperConfig &config,
    std::vector<ExternalAxisTarget> &out_targets,
    std::string &error_message) {
    out_targets.clear();
    if (!container.contains("external_axes")) {
        return ErrorCode::OK;
    }
    const auto &arr = container.at("external_axes");
    if (!arr.is_array()) {
        error_message = field_label + " 必须为 JSON 数组。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (config.external_joint_map.empty()) {
        error_message = "当前工作站未配置外部轴，不支持下发 " + field_label + "。";
        return ErrorCode::KA_JOB_INVALID;
    }

    out_targets.reserve(arr.size());
    std::array<bool, utils::kKrlExternalAxisCount> used_ext_slots{};
    used_ext_slots.fill(false);

    for (std::size_t idx = 0; idx < arr.size(); ++idx) {
        const auto &item = arr[idx];
        const std::string item_label = field_label + "[" + std::to_string(idx) + "]";
        if (!item.is_object()) {
            error_message = item_label + " 必须为 JSON 对象。";
            return ErrorCode::KA_JOB_INVALID;
        }
        for (auto it = item.begin(); it != item.end(); ++it) {
            if (it.key() != "axis_id" && it.key() != "position") {
                error_message = item_label + " 包含未知字段：" + it.key();
                return ErrorCode::KA_JOB_INVALID;
            }
        }

        std::string axis_id;
        double pos_si = 0.0;
        if (!extract_required_string(
                item, "axis_id", item_label + ".axis_id", axis_id, error_message) ||
            !extract_required_finite_double(
                item, "position", item_label + ".position", pos_si, error_message)) {
            return ErrorCode::KA_JOB_INVALID;
        }

        const ExternalAxisSpec *spec = nullptr;
        std::size_t ext_idx = 0;
        if (!resolve_configured_external_axis(axis_id, config, spec, ext_idx, error_message)) {
            return ErrorCode::KA_JOB_INVALID;
        }
        if (used_ext_slots[ext_idx]) {
            error_message = field_label + " 中存在重复的外部轴目标：" + axis_id +
                            "（映射到 " + spec->krl_axis + "）。";
            return ErrorCode::KA_JOB_INVALID;
        }
        used_ext_slots[ext_idx] = true;

        ExternalAxisTarget target;
        target.axis_id = axis_id;
        target.krl_axis = spec->krl_axis;
        target.type = spec->type;
        target.position_si = pos_si;
        target.position_krl = utils::external_axis_si_to_krl(*spec, pos_si);
        out_targets.push_back(std::move(target));
    }
    return ErrorCode::OK;
}

// 解析单步 constraint_json 中的外部轴绑定版本号与可选动态 AxisLimit[]（做法 A）
ErrorCode map_step_external_axis_constraints(
    const nlohmann::json &constraint_doc,
    const MapperConfig &config,
    JobStep &step,
    std::string &error_message) {
    if (constraint_doc.contains("external_axis_binding_version")) {
        if (!extract_required_string(
                constraint_doc,
                "external_axis_binding_version",
                "constraint_json.external_axis_binding_version",
                step.external_axis_binding_version,
                error_message)) {
            return ErrorCode::KA_JOB_INVALID;
        }
        step.has_external_axis_binding_version = true;
    }

    if (!constraint_doc.contains("external_axis_limits")) {
        return ErrorCode::OK;
    }
    const auto &arr = constraint_doc.at("external_axis_limits");
    if (!arr.is_array()) {
        error_message = "constraint_json.external_axis_limits 必须为 JSON 数组。";
        return ErrorCode::KA_JOB_INVALID;
    }
    step.has_external_axis_limits = true;
    if (arr.empty()) {
        error_message =
            "constraint_json.external_axis_limits 不能为空数组（若无动态外部轴限位请省略该字段）。";
        return ErrorCode::KA_JOB_INVALID;
    }

    step.external_axis_limits.clear();
    step.external_axis_limits.reserve(arr.size());
    std::array<bool, utils::kKrlExternalAxisCount> used_ext_slots{};
    used_ext_slots.fill(false);

    for (std::size_t idx = 0; idx < arr.size(); ++idx) {
        const auto &item = arr[idx];
        const std::string item_label =
            "constraint_json.external_axis_limits[" + std::to_string(idx) + "]";
        if (!item.is_object()) {
            error_message = item_label + " 必须为 JSON 对象。";
            return ErrorCode::KA_JOB_INVALID;
        }
        for (auto it = item.begin(); it != item.end(); ++it) {
            const std::string &k = it.key();
            if (k != "axis_id" && k != "position_min" && k != "position_max" &&
                k != "max_velocity" && k != "max_acceleration" &&
                k != "position_tolerance" && k != "settle_velocity") {
                error_message = item_label + " 包含未知字段：" + k;
                return ErrorCode::KA_JOB_INVALID;
            }
        }

        ExternalAxisLimitConstraint lim;
        if (!extract_required_string(
                item, "axis_id", item_label + ".axis_id", lim.axis_id, error_message) ||
            !extract_required_finite_double(
                item, "position_min", item_label + ".position_min", lim.position_min_si, error_message) ||
            !extract_required_finite_double(
                item, "position_max", item_label + ".position_max", lim.position_max_si, error_message) ||
            !extract_required_finite_double(
                item, "max_velocity", item_label + ".max_velocity", lim.max_velocity_si, error_message) ||
            !extract_required_finite_double(
                item, "max_acceleration", item_label + ".max_acceleration", lim.max_acceleration_si, error_message) ||
            !extract_required_finite_double(
                item, "position_tolerance", item_label + ".position_tolerance", lim.position_tolerance_si, error_message) ||
            !extract_required_finite_double(
                item, "settle_velocity", item_label + ".settle_velocity", lim.settle_velocity_si, error_message)) {
            return ErrorCode::KA_JOB_INVALID;
        }
        if (lim.position_min_si > lim.position_max_si) {
            error_message = item_label + " 的 position_min 不能大于 position_max。";
            return ErrorCode::KA_JOB_INVALID;
        }
        if (lim.max_velocity_si <= 0.0 || lim.max_acceleration_si <= 0.0 ||
            lim.position_tolerance_si <= 0.0 || lim.settle_velocity_si <= 0.0) {
            error_message = item_label +
                            " 的速度、加速度、位置容差与停稳速度约束必须全部大于 0。";
            return ErrorCode::KA_JOB_INVALID;
        }

        const ExternalAxisSpec *spec = nullptr;
        std::size_t ext_idx = 0;
        if (!resolve_configured_external_axis(lim.axis_id, config, spec, ext_idx, error_message)) {
            return ErrorCode::KA_JOB_INVALID;
        }
        if (used_ext_slots[ext_idx]) {
            error_message = "constraint_json.external_axis_limits 中存在重复的外部轴：" +
                            lim.axis_id + "（映射到 " + spec->krl_axis + "）。";
            return ErrorCode::KA_JOB_INVALID;
        }
        used_ext_slots[ext_idx] = true;

        lim.krl_axis = spec->krl_axis;
        lim.type = spec->type;
        const double bound_a = utils::external_axis_si_to_krl(*spec, lim.position_min_si);
        const double bound_b = utils::external_axis_si_to_krl(*spec, lim.position_max_si);
        lim.position_min_krl = std::min(bound_a, bound_b);
        lim.position_max_krl = std::max(bound_a, bound_b);
        step.external_axis_limits.push_back(std::move(lim));
    }
    return ErrorCode::OK;
}

// ROB-010 (robot.motion.move_joint) 参数解析与关节轴名语义映射
ErrorCode map_move_joint_payload(
    const nlohmann::json &param_json,
    const MapperConfig &config,
    MoveJointStep &payload,
    std::string &error_message) {
    if (!param_json.contains("joint_names") ||
        !param_json.at("joint_names").is_array() ||
        param_json.at("joint_names").empty()) {
        error_message = "缺少合法的 joint_names（须为非空字符串数组）。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (!param_json.contains("target_rad") ||
        !param_json.at("target_rad").is_array() ||
        param_json.at("target_rad").empty()) {
        error_message = "缺少合法的 target_rad（须为非空数值数组）。";
        return ErrorCode::KA_JOB_INVALID;
    }
    const auto &names_json = param_json.at("joint_names");
    const auto &rad_json = param_json.at("target_rad");
    if (names_json.size() != rad_json.size()) {
        error_message = "joint_names 与 target_rad 数组长度不一致。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (names_json.size() > utils::kMaxKrlE6AxisSlots) {
        error_message = "joint_names 数量超出 KUKA E6AXIS 上限（12 轴）。";
        return ErrorCode::KA_JOB_INVALID;
    }

    payload.joint_names.clear();
    payload.target_rad.clear();
    payload.resolved_axes.clear();
    payload.joint_names.reserve(names_json.size());
    payload.target_rad.reserve(rad_json.size());
    payload.resolved_axes.reserve(names_json.size());

    std::array<bool, utils::kMaxKrlE6AxisSlots> used_slots{};
    used_slots.fill(false);

    for (std::size_t j = 0; j < names_json.size(); ++j) {
        if (!names_json[j].is_string() || !rad_json[j].is_number()) {
            error_message = "joint_names 或 target_rad 元素类型非法。";
            return ErrorCode::KA_JOB_INVALID;
        }
        const std::string joint_name = names_json[j].get<std::string>();
        if (joint_name.empty()) {
            error_message = "joint_names 包含空关节名。";
            return ErrorCode::KA_JOB_INVALID;
        }
        const auto axis_it = config.joint_axis_map.find(utils::to_lower_ascii(joint_name));
        if (axis_it == config.joint_axis_map.end() || axis_it->second.empty()) {
            error_message = "未在 mapper.json 的 joint_axis_map 中注册关节名映射：" + joint_name;
            return ErrorCode::KA_JOB_INVALID;
        }
        const int slot = utils::parse_canonical_krl_axis_slot(axis_it->second);
        if (slot < 0 || slot >= static_cast<int>(utils::kMaxKrlE6AxisSlots)) {
            error_message = "joint_axis_map 目标轴名非法：" + axis_it->second;
            return ErrorCode::KA_JOB_INVALID;
        }
        const auto slot_idx = static_cast<std::size_t>(slot);
        if (used_slots[slot_idx]) {
            error_message =
                "joint_names 中存在重复映射到 " + utils::krl_axis_slot_name(slot) + " 的关节名。";
            return ErrorCode::KA_JOB_INVALID;
        }
        used_slots[slot_idx] = true;

        payload.joint_names.push_back(joint_name);
        payload.target_rad.push_back(rad_json[j].get<double>());
        payload.resolved_axes.push_back(JointAxisBinding{joint_name, axis_it->second});
    }
    if (const auto err = map_external_axes_array(
            param_json, "parameter_json.external_axes", config, payload.external_axes, error_message);
        err != ErrorCode::OK) {
        return err;
    }
    if (param_json.contains("max_velocity_rad_s") &&
        param_json.at("max_velocity_rad_s").is_number()) {
        payload.max_velocity_rad_s = param_json.at("max_velocity_rad_s").get<double>();
    }
    if (param_json.contains("max_acceleration_rad_s2") &&
        param_json.at("max_acceleration_rad_s2").is_number()) {
        payload.max_acceleration_rad_s2 = param_json.at("max_acceleration_rad_s2").get<double>();
    }
    return ErrorCode::OK;
}

// ROB-011 (robot.motion.move_linear) 参数解析
ErrorCode map_move_linear_payload(
    const nlohmann::json &param_json,
    const MapperConfig &config,
    MoveLinearStep &payload,
    std::string &error_message) {
    if (!param_json.contains("target_pose") ||
        !parse_pose_json(param_json.at("target_pose"), payload.target_pose, error_message)) {
        if (error_message.empty()) {
            error_message = "缺少 target_pose。";
        }
        return ErrorCode::KA_JOB_INVALID;
    }
    if (param_json.at("target_pose").contains("external_axes")) {
        error_message =
            "move_linear 的 external_axes 必须定义在 parameter_json 顶层，不能嵌套在 target_pose 内。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (const auto err = map_external_axes_array(
            param_json, "parameter_json.external_axes", config, payload.external_axes, error_message);
        err != ErrorCode::OK) {
        return err;
    }
    if (param_json.contains("speed_m_s") && param_json.at("speed_m_s").is_number()) {
        payload.speed_m_s = param_json.at("speed_m_s").get<double>();
    }
    if (param_json.contains("acceleration_m_s2") &&
        param_json.at("acceleration_m_s2").is_number()) {
        payload.acceleration_m_s2 = param_json.at("acceleration_m_s2").get<double>();
    }
    return ErrorCode::OK;
}

// ROB-015 (robot.motion.follow_path) 参数解析
ErrorCode map_follow_path_payload(
    const nlohmann::json &param_json,
    const MapperConfig &config,
    FollowPathStep &payload,
    std::string &error_message) {
    if (!param_json.contains("waypoints") || !param_json.at("waypoints").is_array()) {
        error_message = "缺少 waypoints 数组。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (param_json.contains("external_axes")) {
        error_message =
            "follow_path 的 external_axes 必须定义在每个 waypoints[i] 元素内，不支持 parameter_json 顶层 external_axes。";
        return ErrorCode::KA_JOB_INVALID;
    }
    const auto &waypoints_json = param_json.at("waypoints");
    payload.waypoints.clear();
    payload.waypoint_external_axes.clear();
    payload.waypoints.reserve(waypoints_json.size());
    payload.waypoint_external_axes.reserve(waypoints_json.size());
    for (std::size_t wp_idx = 0; wp_idx < waypoints_json.size(); ++wp_idx) {
        const auto &wp = waypoints_json[wp_idx];
        KukaPose pose;
        if (!parse_pose_json(wp, pose, error_message)) {
            return ErrorCode::KA_JOB_INVALID;
        }
        std::vector<ExternalAxisTarget> wp_ext;
        if (const auto err = map_external_axes_array(
                wp,
                "parameter_json.waypoints[" + std::to_string(wp_idx) + "].external_axes",
                config,
                wp_ext,
                error_message);
            err != ErrorCode::OK) {
            return err;
        }
        payload.waypoints.push_back(pose);
        payload.waypoint_external_axes.push_back(std::move(wp_ext));
    }
    if (param_json.contains("speed_m_s") && param_json.at("speed_m_s").is_number()) {
        payload.speed_m_s = param_json.at("speed_m_s").get<double>();
    }
    return ErrorCode::OK;
}

// WLD-003 (welder.recipe.select) 参数解析与 WDAT 映射
ErrorCode map_recipe_select_payload(
    const nlohmann::json &param_json,
    const std::unordered_map<std::string, std::string> &recipe_wdat_map,
    RecipeSelectStep &payload,
    std::string &error_message) {
    if (!extract_required_string(
            param_json, "program_id", "parameter_json.program_id",
            payload.program_id, error_message)) {
        return ErrorCode::KA_JOB_INVALID;
    }
    const auto it = recipe_wdat_map.find(payload.program_id);
    if (it == recipe_wdat_map.end() || it->second.empty()) {
        error_message = "未在 mapper.json 中注册对应的 WDAT 配方映射：" + payload.program_id;
        return ErrorCode::KA_JOB_INVALID;
    }
    payload.weld_data_ref = it->second;
    return ErrorCode::OK;
}

// WLD-015 (welder.arc.start) 参数解析
ArcStartStep map_arc_start_payload(const nlohmann::json &param_json) {
    ArcStartStep payload;
    if (param_json.contains("start_profile_id") &&
        param_json.at("start_profile_id").is_string()) {
        payload.start_profile_id = param_json.at("start_profile_id").get<std::string>();
    }
    if (param_json.contains("lease_ms") && param_json.at("lease_ms").is_number_unsigned()) {
        payload.lease_ms = param_json.at("lease_ms").get<uint32_t>();
    }
    return payload;
}

// WLD-016 (welder.arc.stop) 参数解析
ArcStopStep map_arc_stop_payload(const nlohmann::json &param_json) {
    ArcStopStep payload;
    if (param_json.contains("crater_profile_id") &&
        param_json.at("crater_profile_id").is_string()) {
        payload.crater_profile_id = param_json.at("crater_profile_id").get<std::string>();
    }
    return payload;
}

// WLD-024 (welder.measure.get_process) 参数解析
ErrorCode map_measure_process_payload(
    const nlohmann::json &param_json,
    MeasureProcessStep &payload,
    std::string &error_message) {
    if (param_json.contains("channels") && param_json.at("channels").is_array()) {
        for (const auto &ch : param_json.at("channels")) {
            if (!ch.is_string()) {
                error_message = "channels 元素必须为字符串。";
                return ErrorCode::KA_JOB_INVALID;
            }
            payload.channels.push_back(ch.get<std::string>());
        }
    }
    return ErrorCode::OK;
}

}  // namespace

std::string SemanticMapper::make_program_name(const std::string &job_id) const {
    std::string sanitized;
    sanitized.reserve(config_.program_name_prefix.size() + job_id.size());

    append_sanitized_identifier(config_.program_name_prefix, sanitized);
    append_sanitized_identifier(job_id, sanitized);

    if (sanitized.empty() || !std::isalpha(static_cast<unsigned char>(sanitized.front()))) {
        sanitized = "P_" + sanitized;
    }
    if (sanitized.size() > config_.max_program_name_length) {
        sanitized.resize(config_.max_program_name_length);
    }
    return sanitized;
}

ErrorCode SemanticMapper::bind_tool_and_base(
    const std::string &tool_name,
    const std::string &frame_name,
    KukaArcTechJobIR &ir,
    std::string &error_message) const {
    if (tool_name.empty()) {
        error_message = "笛卡尔运动缺少 object_json.tool_id。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (frame_name.empty()) {
        error_message = "笛卡尔运动缺少 object_json.frame_id。";
        return ErrorCode::KA_JOB_INVALID;
    }

    const auto tool_it = config_.tool_id_map.find(tool_name);
    if (tool_it == config_.tool_id_map.end()) {
        error_message = "未知的 tool_id 映射：" + tool_name;
        return ErrorCode::KA_JOB_INVALID;
    }
    const auto frame_it = config_.frame_id_map.find(frame_name);
    if (frame_it == config_.frame_id_map.end()) {
        error_message = "未知的 frame_id 映射：" + frame_name;
        return ErrorCode::KA_JOB_INVALID;
    }

    const int mapped_tool = tool_it->second;
    const int mapped_base = frame_it->second;

    if (ir.tool_id < 0) {
        ir.tool_id = mapped_tool;
    } else if (ir.tool_id != mapped_tool) {
        error_message = "同一作业内不允许切换 tool_id：" + tool_name;
        return ErrorCode::KA_JOB_INVALID;
    }

    if (ir.base_id < 0) {
        ir.base_id = mapped_base;
    } else if (ir.base_id != mapped_base) {
        error_message = "同一作业内不允许切换 frame_id：" + frame_name;
        return ErrorCode::KA_JOB_INVALID;
    }

    return ErrorCode::OK;
}

ErrorCode SemanticMapper::bind_cartesian_context(
    const nlohmann::json &obj_json,
    KukaArcTechJobIR &ir,
    std::string &error_message) const {
    std::string tool_name;
    std::string frame_name;
    if (!extract_required_string(obj_json, "tool_id", "object_json.tool_id", tool_name, error_message) ||
        !extract_required_string(obj_json, "frame_id", "object_json.frame_id", frame_name, error_message)) {
        return ErrorCode::KA_JOB_INVALID;
    }
    return bind_tool_and_base(tool_name, frame_name, ir, error_message);
}

ErrorCode SemanticMapper::map_instruction_payload(
    const std::string &capability_id,
    const nlohmann::json &obj_json,
    const nlohmann::json &param_json,
    KukaArcTechJobIR &ir,
    StepPayload &out_payload,
    std::string &error_message) const {
    if (capability_id == "robot.motion.move_joint") {
        MoveJointStep payload;
        if (const auto err =
                map_move_joint_payload(param_json, config_, payload, error_message);
            err != ErrorCode::OK) {
            return err;
        }
        out_payload = std::move(payload);
        return ErrorCode::OK;
    }

    if (capability_id == "robot.motion.move_linear") {
        if (const auto err = bind_cartesian_context(obj_json, ir, error_message);
            err != ErrorCode::OK) {
            return err;
        }
        MoveLinearStep payload;
        if (const auto err = map_move_linear_payload(param_json, config_, payload, error_message);
            err != ErrorCode::OK) {
            return err;
        }
        out_payload = std::move(payload);
        return ErrorCode::OK;
    }

    if (capability_id == "robot.motion.follow_path") {
        if (const auto err = bind_cartesian_context(obj_json, ir, error_message);
            err != ErrorCode::OK) {
            return err;
        }
        FollowPathStep payload;
        if (const auto err = map_follow_path_payload(param_json, config_, payload, error_message);
            err != ErrorCode::OK) {
            return err;
        }
        out_payload = std::move(payload);
        return ErrorCode::OK;
    }

    if (capability_id == "welder.recipe.select") {
        RecipeSelectStep payload;
        if (const auto err =
                map_recipe_select_payload(param_json, config_.recipe_wdat_map, payload, error_message);
            err != ErrorCode::OK) {
            return err;
        }
        out_payload = std::move(payload);
        return ErrorCode::OK;
    }

    if (capability_id == "welder.arc.start") {
        if (ir.seam_id == 0) {
            ir.seam_id = config_.default_seam_id;
        }
        out_payload = map_arc_start_payload(param_json);
        return ErrorCode::OK;
    }

    if (capability_id == "welder.arc.stop") {
        out_payload = map_arc_stop_payload(param_json);
        return ErrorCode::OK;
    }

    if (capability_id == "welder.measure.get_process") {
        MeasureProcessStep payload;
        if (const auto err = map_measure_process_payload(param_json, payload, error_message);
            err != ErrorCode::OK) {
            return err;
        }
        out_payload = std::move(payload);
        return ErrorCode::OK;
    }

    error_message = "不支持的 capability_id：" + capability_id;
    return ErrorCode::KA_JOB_INVALID;
}

ErrorCode SemanticMapper::map(
    const atomic_adapter_interfaces::action::ExecuteBackendJob::Goal &goal,
    KukaArcTechJobIR &out_ir,
    std::string &error_message) const {
    error_message.clear();

    KukaArcTechJobIR ir;
    ir.job_id = goal.job_id;
    ir.trace_id = goal.trace_id;
    ir.program_name = make_program_name(goal.job_id);
    ir.dry_run = goal.dry_run;
    if (!config_.external_axis_map.empty()) {
        ir.external_axis_binding_version = config_.external_axis_binding_version;
        ir.active_external_axes.reserve(config_.external_axis_map.size());
        for (std::size_t ext_idx = 0; ext_idx < utils::kKrlExternalAxisCount; ++ext_idx) {
            const std::string krl_axis = "E" + std::to_string(ext_idx + 1);
            const auto spec_it = config_.external_axis_map.find(krl_axis);
            if (spec_it != config_.external_axis_map.end()) {
                ir.active_external_axes.push_back(spec_it->second);
            }
        }
    }
    ir.steps.reserve(goal.instructions.size());

    for (std::size_t i = 0; i < goal.instructions.size(); ++i) {
        const auto &inst = goal.instructions[i];
        const std::string step_prefix = "第 " + std::to_string(i) + " 步 (" +
                                        inst.instruction_id + "/" + inst.capability_id + ")：";

        nlohmann::json obj_json;
        nlohmann::json param_json;
        nlohmann::json constraint_doc;
        nlohmann::json safety_doc;
        nlohmann::json contract_doc;
        // 解析必填与可选的 JSON 对象字段（非空时必须为合法 JSON 对象）
        if (!parse_json_object(inst.object_json, "object_json", obj_json, error_message) ||
            !parse_json_object(inst.parameter_json, "parameter_json", param_json, error_message) ||
            !parse_json_object(inst.constraint_json, "constraint_json", constraint_doc, error_message) ||
            !parse_json_object(inst.safety_json, "safety_json", safety_doc, error_message) ||
            !parse_json_object(inst.result_contract_json, "result_contract_json", contract_doc, error_message)) {
            error_message = step_prefix + error_message;
            return ErrorCode::KA_JOB_INVALID;
        }

        JobStep step;
        step.index = static_cast<uint32_t>(i);
        step.instruction_id = inst.instruction_id;
        step.instance_id = inst.instance_id;
        step.capability_id = inst.capability_id;
        step.timeout_ms = inst.timeout_ms;
        step.constraint_json = inst.constraint_json;
        step.safety_json = inst.safety_json;
        step.result_contract_json = inst.result_contract_json;
        if (constraint_doc.contains("settle_duration_ms") &&
            constraint_doc.at("settle_duration_ms").is_number_unsigned()) {
            step.settle_duration_ms = constraint_doc.at("settle_duration_ms").get<uint32_t>();
        }
        if (const auto err =
                map_step_external_axis_constraints(constraint_doc, config_, step, error_message);
            err != ErrorCode::OK) {
            error_message = step_prefix + error_message;
            return err;
        }

        if (const auto err = map_instruction_payload(
                inst.capability_id, obj_json, param_json, ir, step.payload, error_message);
            err != ErrorCode::OK) {
            error_message = step_prefix + error_message;
            return err;
        }

        ir.steps.push_back(std::move(step));
    }

    out_ir = std::move(ir);
    return ErrorCode::OK;
}
