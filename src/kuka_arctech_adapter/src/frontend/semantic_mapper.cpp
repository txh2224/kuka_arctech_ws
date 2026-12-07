// 本文件实现 SemanticMapper：加载 config/mapper.json 映射表，逐条解析 7 类原子指令的 JSON 参数，
// 完成坐标系/焊枪/配方名称映射与单位换算（米/四元数 -> 毫米/欧拉角），产出 KukaArcTechJobIR。

#include "frontend/semantic_mapper.h"
#include "utils/krl_utils.h"
#include "utils/package_path.h"
#include "utils/pose_conversion.h"

#include <array>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iostream>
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

// ROB-010 (robot.motion.move_joint) 参数解析与关节轴名语义映射
ErrorCode map_move_joint_payload(
    const nlohmann::json &param_json,
    const std::unordered_map<std::string, std::string> &joint_axis_map,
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
        const auto axis_it = joint_axis_map.find(utils::to_lower_ascii(joint_name));
        if (axis_it == joint_axis_map.end() || axis_it->second.empty()) {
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
    MoveLinearStep &payload,
    std::string &error_message) {
    if (!param_json.contains("target_pose") ||
        !parse_pose_json(param_json.at("target_pose"), payload.target_pose, error_message)) {
        if (error_message.empty()) {
            error_message = "缺少 target_pose。";
        }
        return ErrorCode::KA_JOB_INVALID;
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
    FollowPathStep &payload,
    std::string &error_message) {
    if (!param_json.contains("waypoints") || !param_json.at("waypoints").is_array()) {
        error_message = "缺少 waypoints 数组。";
        return ErrorCode::KA_JOB_INVALID;
    }
    payload.waypoints.reserve(param_json.at("waypoints").size());
    for (const auto &wp : param_json.at("waypoints")) {
        KukaPose pose;
        if (!parse_pose_json(wp, pose, error_message)) {
            return ErrorCode::KA_JOB_INVALID;
        }
        payload.waypoints.push_back(pose);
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

SemanticMapper::SemanticMapper() {
    read_config(
        utils::resolve_package_share_path(std::filesystem::path("config") / "mapper.json")
            .string());
}

SemanticMapper::SemanticMapper(const std::string &config_path) {
    read_config(config_path);
}

void SemanticMapper::read_config(const std::string &config_path) {
    if (!std::filesystem::exists(config_path)) {
        std::cerr << "[SemanticMapper] 未找到配置文件，使用默认映射："
                  << config_path << std::endl;
        return;
    }

    std::ifstream ifs(config_path);
    if (!ifs.is_open()) {
        std::cerr << "[SemanticMapper] 无法打开配置文件，使用默认映射："
                  << config_path << std::endl;
        return;
    }

    try {
        // 开启 ignore_comments=true，既支持标准 _comment_* 说明字段也支持 // 或 /* */ 注释
        nlohmann::json j = nlohmann::json::parse(ifs, nullptr, true, true);

        if (j.contains("program_name_prefix") && j.at("program_name_prefix").is_string()) {
            config_.program_name_prefix = j.at("program_name_prefix").get<std::string>();
        }
        if (j.contains("max_program_name_length") &&
            j.at("max_program_name_length").is_number_unsigned()) {
            config_.max_program_name_length =
                j.at("max_program_name_length").get<std::size_t>();
        }
        if (j.contains("default_seam_id") && j.at("default_seam_id").is_number_unsigned()) {
            config_.default_seam_id = j.at("default_seam_id").get<uint32_t>();
        }
        if (j.contains("tool_id_map") && j.at("tool_id_map").is_object()) {
            config_.tool_id_map.clear();
            for (const auto &[k, v] : j.at("tool_id_map").items()) {
                if (k.rfind("_comment", 0) == 0) {
                    continue;
                }
                if (v.is_number_integer()) {
                    config_.tool_id_map[k] = v.get<int>();
                }
            }
        }
        if (j.contains("frame_id_map") && j.at("frame_id_map").is_object()) {
            config_.frame_id_map.clear();
            for (const auto &[k, v] : j.at("frame_id_map").items()) {
                if (k.rfind("_comment", 0) == 0) {
                    continue;
                }
                if (v.is_number_integer()) {
                    config_.frame_id_map[k] = v.get<int>();
                }
            }
        }
        if (j.contains("recipe_wdat_map") && j.at("recipe_wdat_map").is_object()) {
            config_.recipe_wdat_map.clear();
            for (const auto &[k, v] : j.at("recipe_wdat_map").items()) {
                if (k.rfind("_comment", 0) == 0) {
                    continue;
                }
                if (v.is_string()) {
                    config_.recipe_wdat_map[k] = v.get<std::string>();
                }
            }
        }
        if (j.contains("joint_axis_map") && j.at("joint_axis_map").is_object()) {
            config_.joint_axis_map.clear();
            for (const auto &[k, v] : j.at("joint_axis_map").items()) {
                if (k.empty() || k.rfind("_comment", 0) == 0) {
                    continue;
                }
                std::string target_axis;
                if (v.is_string()) {
                    target_axis = utils::to_upper_ascii(v.get<std::string>());
                } else if (v.is_number_integer()) {
                    const int axis_no = v.get<int>();
                    if (axis_no >= 1 && axis_no <= static_cast<int>(utils::kKrlBaseAxisCount)) {
                        target_axis = "A" + std::to_string(axis_no);
                    }
                }
                if (utils::parse_canonical_krl_axis_slot(target_axis) < 0) {
                    std::cerr << "[SemanticMapper] mapper.json 中 joint_axis_map 目标轴非法（仅支持 A1~A6 / E1~E6）："
                              << k << std::endl;
                    continue;
                }
                config_.joint_axis_map[utils::to_lower_ascii(k)] = target_axis;
            }
        }
    } catch (const std::exception &e) {
        std::cerr << "[SemanticMapper] 解析配置文件失败，保留默认映射："
                  << e.what() << std::endl;
    }
}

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
                map_move_joint_payload(param_json, config_.joint_axis_map, payload, error_message);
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
        if (const auto err = map_move_linear_payload(param_json, payload, error_message);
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
        if (const auto err = map_follow_path_payload(param_json, payload, error_message);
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
