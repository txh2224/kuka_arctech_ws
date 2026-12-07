// 本文件实现 JobValidator：读取 config/validator.json 阈值与白名单配置，
// 完成外层 Goal 基础校验、IR 运动/工艺参数范围校验以及焊接指令成对时序校验。

#include "frontend/job_validator.h"
#include "utils/krl_utils.h"
#include "utils/package_path.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <utility>
#include <variant>

#include <nlohmann/json.hpp>

//有些数据需要从string中解析出来以后才能判断是否合法,下面这个函数是检查一些基本字段是否合法的函数,如果不合法就返回错误码,并且把错误信息写入error_message中
ErrorCode JobValidator::validate(
    const atomic_adapter_interfaces::action::ExecuteBackendJob::Goal &goal,
    std::string &error_message) const {
    error_message.clear();

    if (goal.job_id.empty()) {
        error_message = "job_id 不能为空。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (goal.trace_id.empty()) {
        error_message = "trace_id 不能为空。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (goal.backend != "kuka_arctech") {
        error_message = "不支持的后端类型：" + goal.backend;
        return ErrorCode::KA_JOB_INVALID;
    }
    if (goal.instructions.empty()) {
        error_message = "原子指令序列不能为空。";
        return ErrorCode::KA_JOB_INVALID;
    }

    return ErrorCode::OK;
}

//这里的检查是在原子指令被解析为IR之后的检查
//这部分给哈基米写了，改的太多了

ErrorCode JobValidator::validate_program_name(
    const std::string &program_name,
    std::string &error_message) const {
    switch (utils::check_krl_program_name(program_name, config_.max_program_name_length)) {
        case utils::KrlNameError::OK:
            return ErrorCode::OK;
        case utils::KrlNameError::EMPTY:
            error_message = "program_name 不能为空。";
            return ErrorCode::KA_JOB_INVALID;
        case utils::KrlNameError::TOO_LONG:
            error_message = "program_name 长度超过限制。";
            return ErrorCode::KA_JOB_INVALID;
        case utils::KrlNameError::NON_ALPHA_START:
            error_message = "program_name 必须以字母开头：" + program_name;
            return ErrorCode::KA_JOB_INVALID;
        case utils::KrlNameError::INVALID_CHAR:
            error_message = "program_name 包含非法字符（仅允许字母、数字和下划线）：" + program_name;
            return ErrorCode::KA_JOB_INVALID;
    }
    return ErrorCode::OK;
}

ErrorCode JobValidator::validate_pose(
    const KukaPose &pose,
    const std::string &label,
    std::string &error_message) const {
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.z) ||
        !std::isfinite(pose.a) || !std::isfinite(pose.b) || !std::isfinite(pose.c)) {
        error_message = label + " 位姿包含未赋值或非法浮点值（NaN 或 Inf）。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (pose.x < config_.min_x_mm || pose.x > config_.max_x_mm ||
        pose.y < config_.min_y_mm || pose.y > config_.max_y_mm ||
        pose.z < config_.min_z_mm || pose.z > config_.max_z_mm) {
        error_message = label + " 位置超出 KUKA 允许范围。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (pose.a < config_.min_angle_deg || pose.a > config_.max_angle_deg ||
        pose.b < config_.min_angle_deg || pose.b > config_.max_angle_deg ||
        pose.c < config_.min_angle_deg || pose.c > config_.max_angle_deg) {
        error_message = label + " 姿态角超出允许范围。";
        return ErrorCode::KA_JOB_INVALID;
    }
    return ErrorCode::OK;
}

ErrorCode JobValidator::validate_step(
    const MoveJointStep &step,
    std::string &error_message) const {
    if (config_.expected_joint_count == 0 ||
        config_.expected_joint_count > utils::kMaxKrlE6AxisSlots) {
        error_message = "validator.json 中 expected_joint_count 配置非法（KUKA E6AXIS 仅支持 1~12）。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (step.joint_names.size() != config_.expected_joint_count) {
        error_message = "move_joint 的 joint_names 数量（" +
                        std::to_string(step.joint_names.size()) +
                        "）与配置期望值（" +
                        std::to_string(config_.expected_joint_count) + "）不一致。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (step.target_rad.size() != config_.expected_joint_count) {
        error_message = "move_joint 的 target_rad 数量（" +
                        std::to_string(step.target_rad.size()) +
                        "）与配置期望值（" +
                        std::to_string(config_.expected_joint_count) + "）不一致。";
        return ErrorCode::KA_JOB_INVALID;
    }
    for (std::size_t i = 0; i < step.joint_names.size(); ++i) {
        if (step.joint_names[i].empty()) {
            error_message = "move_joint 第 " + std::to_string(i) + " 个关节名不能为空。";
            return ErrorCode::KA_JOB_INVALID;
        }
        const double q = step.target_rad[i];
        if (!std::isfinite(q)) {
            error_message = "move_joint 第 " + std::to_string(i) + " 个关节目标角未赋值或非法。";
            return ErrorCode::KA_JOB_INVALID;
        }
        if (q < config_.min_joint_rad || q > config_.max_joint_rad) {
            error_message = "move_joint 第 " + std::to_string(i) + " 个关节目标角超出允许范围。";
            return ErrorCode::KA_JOB_INVALID;
        }
    }
    utils::KrlE6AxisDeg axis_deg{};
    if (!utils::resolve_krl_e6axis_deg(step, axis_deg, error_message)) {
        return ErrorCode::KA_JOB_INVALID;
    }
    if (!std::isfinite(step.max_velocity_rad_s) || step.max_velocity_rad_s <= 0.0 ||
        step.max_velocity_rad_s > config_.max_joint_velocity_rad_s) {
        error_message = "move_joint 关节速度未赋值或超出允许范围。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (!std::isfinite(step.max_acceleration_rad_s2) || step.max_acceleration_rad_s2 <= 0.0 ||
        step.max_acceleration_rad_s2 > config_.max_joint_acceleration_rad_s2) {
        error_message = "move_joint 关节加速度未赋值或超出允许范围。";
        return ErrorCode::KA_JOB_INVALID;
    }
    return ErrorCode::OK;
}

ErrorCode JobValidator::validate_step(
    const MoveLinearStep &step,
    std::string &error_message) const {
    if (const auto err = validate_pose(step.target_pose, "move_linear", error_message);
        err != ErrorCode::OK) {
        return err;
    }
    if (!std::isfinite(step.speed_m_s) || step.speed_m_s <= 0.0 ||
        step.speed_m_s > config_.max_lin_speed_m_s) {
        error_message = "move_linear 速度未赋值或超出允许范围。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (!std::isfinite(step.acceleration_m_s2) || step.acceleration_m_s2 <= 0.0 ||
        step.acceleration_m_s2 > config_.max_lin_acceleration_m_s2) {
        error_message = "move_linear 加速度未赋值或超出允许范围。";
        return ErrorCode::KA_JOB_INVALID;
    }
    return ErrorCode::OK;
}

ErrorCode JobValidator::validate_step(
    const FollowPathStep &step,
    std::string &error_message) const {
    if (config_.min_weld_path_points == 0 ||
        config_.min_weld_path_points > config_.max_weld_path_points) {
        error_message = "validator.json 中 min_weld_path_points / max_weld_path_points 配置非法。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (step.waypoints.empty()) {
        error_message = "缺少焊接路径点（follow_path.waypoints 为空）。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (step.waypoints.size() < config_.min_weld_path_points) {
        error_message = "焊接路径点数少于配置下限（至少 " +
                        std::to_string(config_.min_weld_path_points) + " 个点）。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (step.waypoints.size() > config_.max_weld_path_points) {
        error_message = "焊接路径点数超出配置上限（最多 " +
                        std::to_string(config_.max_weld_path_points) + " 个点）。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (!std::isfinite(step.speed_m_s) || step.speed_m_s <= 0.0 ||
        step.speed_m_s > config_.max_weld_speed_m_s) {
        error_message = "follow_path 焊接速度未赋值或超出允许范围。";
        return ErrorCode::KA_JOB_INVALID;
    }
    for (std::size_t i = 0; i < step.waypoints.size(); ++i) {
        if (const auto err = validate_pose(
                step.waypoints[i],
                "follow_path[" + std::to_string(i) + "]",
                error_message);
            err != ErrorCode::OK) {
            return err;
        }
    }
    return ErrorCode::OK;
}

ErrorCode JobValidator::validate_step(
    const RecipeSelectStep &step,
    std::string &error_message) const {
    if (step.program_id.empty()) {
        error_message = "welder.recipe.select 缺少 program_id。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (step.weld_data_ref.empty()) {
        error_message = "welder.recipe.select 缺少映射后的 WDAT 配方名（weld_data_ref）。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (!config_.wdat_allowlist.empty() &&
        config_.wdat_allowlist.find(step.weld_data_ref) == config_.wdat_allowlist.end()) {
        error_message = "焊接配方不在允许的 WDAT 白名单内：" + step.weld_data_ref;
        return ErrorCode::KA_JOB_INVALID;
    }
    return ErrorCode::OK;
}

ErrorCode JobValidator::validate_step(
    const ArcStartStep &step,
    std::string &error_message) const {
    if (step.start_profile_id.empty()) {
        error_message = "welder.arc.start 缺少 start_profile_id。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (step.lease_ms == 0) {
        error_message = "welder.arc.start 的 lease_ms 必须大于 0。";
        return ErrorCode::KA_JOB_INVALID;
    }
    return ErrorCode::OK;
}

ErrorCode JobValidator::validate_step(
    const ArcStopStep &step,
    std::string &error_message) const {
    if (step.crater_profile_id.empty()) {
        error_message = "welder.arc.stop 缺少 crater_profile_id。";
        return ErrorCode::KA_JOB_INVALID;
    }
    return ErrorCode::OK;
}

ErrorCode JobValidator::validate_step(
    const MeasureProcessStep &step,
    std::string &error_message) const {
    if (step.channels.empty()) {
        error_message = "welder.measure.get_process 缺少 channels。";
        return ErrorCode::KA_JOB_INVALID;
    }
    for (const auto &ch : step.channels) {
        if (ch.empty()) {
            error_message = "welder.measure.get_process 包含空通道名。";
            return ErrorCode::KA_JOB_INVALID;
        }
        if (!config_.allowed_measure_channels.empty() &&
            config_.allowed_measure_channels.find(ch) == config_.allowed_measure_channels.end()) {
            error_message = "不支持的过程量采样通道：" + ch;
            return ErrorCode::KA_JOB_INVALID;
        }
    }
    return ErrorCode::OK;
}

ErrorCode JobValidator::validate_sequence(
    const struct KukaArcTechJobIR &job_ir,
    std::string &error_message) const {
    bool has_recipe = false;
    bool arc_active = false;

    for (const auto &step : job_ir.steps) {
        if (std::holds_alternative<RecipeSelectStep>(step.payload)) {
            has_recipe = true;
        } else if (std::holds_alternative<ArcStartStep>(step.payload)) {
            if (!has_recipe) {
                error_message = "序列中在起弧（ARC ON）前缺少焊接配方选择（welder.recipe.select）。";
                return ErrorCode::KA_JOB_INVALID;
            }
            if (arc_active) {
                error_message = "序列中出现重复起弧（ARC ON），前一次电弧尚未关闭。";
                return ErrorCode::KA_JOB_INVALID;
            }
            arc_active = true;
        } else if (std::holds_alternative<ArcStopStep>(step.payload)) {
            if (!arc_active) {
                error_message = "序列中收弧（ARC OFF）出现在起弧（ARC ON）之前或缺少配对起弧。";
                return ErrorCode::KA_JOB_INVALID;
            }
            arc_active = false;
        }
    }

    if (arc_active) {
        error_message = "序列中起弧（ARC ON）与收弧（ARC OFF）不成对，缺少收弧指令。";
        return ErrorCode::KA_JOB_INVALID;
    }

    return ErrorCode::OK;
}

ErrorCode JobValidator::validate_ir(
    const struct KukaArcTechJobIR &job_ir,
    std::string &error_message) const {
    error_message.clear();

    // 1. 基础元信息
    if (job_ir.job_id.empty()) {
        error_message = "IR 中 job_id 不能为空。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (job_ir.trace_id.empty()) {
        error_message = "IR 中 trace_id 不能为空。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (!job_ir.program_name.empty()) {
        if (const auto err = validate_program_name(job_ir.program_name, error_message);
            err != ErrorCode::OK) {
            return err;
        }
    }
    if (job_ir.tool_id >= 0 && job_ir.tool_id > config_.max_tool_id) {
        error_message = "tool_id 超出允许范围。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (job_ir.base_id >= 0 && job_ir.base_id > config_.max_base_id) {
        error_message = "base_id 超出允许范围。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (job_ir.steps.empty()) {
        error_message = "IR 中 steps 不能为空。";
        return ErrorCode::KA_JOB_INVALID;
    }

    // 2. 逐条检查每一步的元信息与参数，同时统计作业包含的运动/焊接类型
    bool has_cartesian_step = false;
    bool has_arc_start = false;
    for (std::size_t i = 0; i < job_ir.steps.size(); ++i) {
        const auto &step = job_ir.steps[i];
        if (step.index != i) {
            error_message = "步骤索引不连续：期望 " + std::to_string(i) +
                            "，实际为 " + std::to_string(step.index) + "。";
            return ErrorCode::KA_JOB_INVALID;
        }
        if (step.instruction_id.empty() || step.instance_id.empty() ||
            step.capability_id.empty()) {
            error_message = "第 " + std::to_string(i) +
                            " 步缺少 instruction_id / instance_id / capability_id。";
            return ErrorCode::KA_JOB_INVALID;
        }

        if (std::holds_alternative<MoveLinearStep>(step.payload) ||
            std::holds_alternative<FollowPathStep>(step.payload)) {
            has_cartesian_step = true;
        } else if (std::holds_alternative<ArcStartStep>(step.payload)) {
            has_arc_start = true;
        }

        const auto err = validate_step_payload(step.payload, error_message);
        if (err != ErrorCode::OK) {
            return err;
        }
    }

    // 3. 按作业实际包含的步骤校验顶层 tool_id / base_id / seam_id
    if (has_cartesian_step) {
        if (job_ir.tool_id < 0 || job_ir.tool_id > config_.max_tool_id) {
            error_message = "包含笛卡尔运动但 tool_id 未赋值或超出允许范围。";
            return ErrorCode::KA_JOB_INVALID;
        }
        if (job_ir.base_id < 0 || job_ir.base_id > config_.max_base_id) {
            error_message = "包含笛卡尔运动但 base_id 未赋值或超出允许范围。";
            return ErrorCode::KA_JOB_INVALID;
        }
    }
    if (job_ir.seam_id > config_.max_seam_id) {
        error_message =
            "seam_id 超出 KUKA ArcTech 3.8 允许范围（0 ~ " +
            std::to_string(config_.max_seam_id) + "）。";
        return ErrorCode::KA_JOB_INVALID;
    }
    if (has_arc_start && !job_ir.dry_run && job_ir.seam_id == 0) {
        error_message =
            "实焊任务包含起弧但 seam_id 未赋值（必须为 1 ~ " +
            std::to_string(config_.max_seam_id) + "）。";
        return ErrorCode::KA_JOB_INVALID;
    }

    // 4. 多步序列的时序与工艺检查（N=1 单条指令跳过多步配对约束）
    if (job_ir.steps.size() > 1) {
        if (const auto err = validate_sequence(job_ir, error_message);
            err != ErrorCode::OK) {
            return err;
        }
    }

    return ErrorCode::OK;
}

ErrorCode JobValidator::validate_step_payload(
    const StepPayload &payload,
    std::string &error_message) const {
    struct StepValidateVisitor {
        const JobValidator &self;
        std::string &err_msg;

        ErrorCode operator()(const MoveJointStep &step) const {
            return self.validate_step(step, err_msg);
        }
        ErrorCode operator()(const MoveLinearStep &step) const {
            return self.validate_step(step, err_msg);
        }
        ErrorCode operator()(const FollowPathStep &step) const {
            return self.validate_step(step, err_msg);
        }
        ErrorCode operator()(const RecipeSelectStep &step) const {
            return self.validate_step(step, err_msg);
        }
        ErrorCode operator()(const ArcStartStep &step) const {
            return self.validate_step(step, err_msg);
        }
        ErrorCode operator()(const ArcStopStep &step) const {
            return self.validate_step(step, err_msg);
        }
        ErrorCode operator()(const MeasureProcessStep &step) const {
            return self.validate_step(step, err_msg);
        }
    };
    return std::visit(StepValidateVisitor{*this, error_message}, payload);
}

namespace {

void read_optional_size(const nlohmann::json &doc, const char *key, std::size_t &target) {
    if (doc.contains(key) && doc.at(key).is_number_unsigned()) {
        target = doc.at(key).get<std::size_t>();
    }
}

void read_optional_uint32(const nlohmann::json &doc, const char *key, uint32_t &target) {
    if (doc.contains(key) && doc.at(key).is_number_unsigned()) {
        target = doc.at(key).get<uint32_t>();
    }
}

void read_optional_int(const nlohmann::json &doc, const char *key, int &target) {
    if (doc.contains(key) && doc.at(key).is_number_integer()) {
        target = doc.at(key).get<int>();
    }
}

void read_optional_double(const nlohmann::json &doc, const char *key, double &target) {
    if (doc.contains(key) && doc.at(key).is_number()) {
        target = doc.at(key).get<double>();
    }
}

void read_optional_string_set(
    const nlohmann::json &doc,
    const char *key,
    std::unordered_set<std::string> &target) {
    if (doc.contains(key) && doc.at(key).is_array()) {
        target.clear();
        for (const auto &item : doc.at(key)) {
            if (item.is_string()) {
                target.insert(item.get<std::string>());
            }
        }
    }
}

}  // namespace

bool load_validator_config(
    const std::string &config_path,
    vali_config &config,
    bool warn_on_error) {
    if (!std::filesystem::exists(config_path)) {
        if (warn_on_error) {
            std::cerr << "[JobValidator] 未找到配置文件，使用默认参数："
                      << config_path << std::endl;
        }
        return false;
    }

    std::ifstream ifs(config_path);
    if (!ifs.is_open()) {
        if (warn_on_error) {
            std::cerr << "[JobValidator] 无法打开配置文件，使用默认参数："
                      << config_path << std::endl;
        }
        return false;
    }

    try {
        // 开启 ignore_comments=true，同时兼容 _comment_* 字段与 // 注释
        nlohmann::json j = nlohmann::json::parse(ifs, nullptr, true, true);

        read_optional_size(j, "max_program_name_length", config.max_program_name_length);
        read_optional_int(j, "max_tool_id", config.max_tool_id);
        read_optional_int(j, "max_base_id", config.max_base_id);
        read_optional_uint32(j, "max_seam_id", config.max_seam_id);
        read_optional_size(j, "min_weld_path_points", config.min_weld_path_points);
        read_optional_size(j, "max_weld_path_points", config.max_weld_path_points);
        read_optional_size(j, "expected_joint_count", config.expected_joint_count);

        read_optional_double(j, "max_ptp_speed_percent", config.max_ptp_speed_percent);
        read_optional_double(j, "max_joint_velocity_rad_s", config.max_joint_velocity_rad_s);
        read_optional_double(j, "max_joint_acceleration_rad_s2", config.max_joint_acceleration_rad_s2);
        read_optional_double(j, "max_lin_speed_m_s", config.max_lin_speed_m_s);
        read_optional_double(j, "max_lin_acceleration_m_s2", config.max_lin_acceleration_m_s2);
        read_optional_double(j, "max_weld_speed_m_s", config.max_weld_speed_m_s);

        read_optional_double(j, "min_joint_rad", config.min_joint_rad);
        read_optional_double(j, "max_joint_rad", config.max_joint_rad);
        read_optional_double(j, "min_x_mm", config.min_x_mm);
        read_optional_double(j, "max_x_mm", config.max_x_mm);
        read_optional_double(j, "min_y_mm", config.min_y_mm);
        read_optional_double(j, "max_y_mm", config.max_y_mm);
        read_optional_double(j, "min_z_mm", config.min_z_mm);
        read_optional_double(j, "max_z_mm", config.max_z_mm);
        read_optional_double(j, "min_angle_deg", config.min_angle_deg);
        read_optional_double(j, "max_angle_deg", config.max_angle_deg);

        read_optional_string_set(j, "wdat_allowlist", config.wdat_allowlist);
        read_optional_string_set(j, "allowed_measure_channels", config.allowed_measure_channels);
        return true;
    } catch (const std::exception &e) {
        if (warn_on_error) {
            std::cerr << "[JobValidator] 解析配置文件失败，保留默认参数："
                      << e.what() << std::endl;
        }
        return false;
    }
}

//读取配置文件，覆盖默认参数，可能以后上真机调试时才知道一些范围
void JobValidator::read_config() {
    read_config(
        utils::resolve_package_share_path(std::filesystem::path("config") / "validator.json")
            .string());
}

void JobValidator::read_config(const std::string &config_path) {
    load_validator_config(config_path, config_, true);
}
