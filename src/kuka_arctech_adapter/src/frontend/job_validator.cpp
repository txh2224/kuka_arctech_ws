// 本文件实现 JobValidator：依据 validator.json 的阈值与白名单配置（由 config/validator_config 加载），
// 完成外层 Goal 基础校验、IR 运动/工艺参数范围校验以及焊接指令成对时序校验。

#include "frontend/job_validator.h"
#include "utils/krl_utils.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>
#include <variant>

namespace {

struct ActiveExternalAxisTable {
    std::array<const ExternalAxisSpec *, utils::kKrlExternalAxisCount> by_ext_idx{};
    std::size_t count{0};
};

bool is_motion_payload(const StepPayload &payload) {
    return std::holds_alternative<MoveJointStep>(payload) ||
           std::holds_alternative<MoveLinearStep>(payload) ||
           std::holds_alternative<FollowPathStep>(payload);
}

// 校验 IR 顶层的外部轴绑定快照并构建按 E1~E6 索引的查找表
ErrorCode build_active_external_axis_table(
    const KukaArcTechJobIR &job_ir,
    ActiveExternalAxisTable &out_table,
    std::string &error_message) {
    out_table.by_ext_idx.fill(nullptr);
    out_table.count = 0;

    if (job_ir.active_external_axes.empty()) {
        if (!job_ir.external_axis_binding_version.empty()) {
            error_message =
                "IR 未配置 active_external_axes 时 external_axis_binding_version 必须为空。";
            return ErrorCode::KA_JOB_INVALID;
        }
        return ErrorCode::OK;
    }

    if (job_ir.external_axis_binding_version.empty()) {
        error_message = "IR 配置了外部轴时 external_axis_binding_version 不能为空。";
        return ErrorCode::KA_JOB_INVALID;
    }

    for (const auto &spec : job_ir.active_external_axes) {
        if (spec.axis_id.empty()) {
            error_message = "active_external_axes 中存在空的 axis_id。";
            return ErrorCode::KA_JOB_INVALID;
        }
        const int slot = utils::parse_canonical_krl_axis_slot(spec.krl_axis);
        if (slot < static_cast<int>(utils::kKrlBaseAxisCount) ||
            slot >= static_cast<int>(utils::kMaxKrlE6AxisSlots)) {
            error_message = "active_external_axes 包含非法的外部物理轴名：" + spec.krl_axis;
            return ErrorCode::KA_JOB_INVALID;
        }
        if ((spec.direction != 1 && spec.direction != -1) || !std::isfinite(spec.offset)) {
            error_message = "active_external_axes 中外部轴 " + spec.krl_axis + " 方向或零偏参数非法。";
            return ErrorCode::KA_JOB_INVALID;
        }
        const std::size_t ext_idx = static_cast<std::size_t>(slot) - utils::kKrlBaseAxisCount;
        if (out_table.by_ext_idx[ext_idx] != nullptr) {
            error_message = "active_external_axes 中重复定义了外部物理轴：" + spec.krl_axis;
            return ErrorCode::KA_JOB_INVALID;
        }
        const std::string lower_id = utils::to_lower_ascii(spec.axis_id);
        for (std::size_t prev = 0; prev < utils::kKrlExternalAxisCount; ++prev) {
            if (out_table.by_ext_idx[prev] != nullptr &&
                utils::to_lower_ascii(out_table.by_ext_idx[prev]->axis_id) == lower_id) {
                error_message = "active_external_axes 中存在重复的逻辑外部轴名：" + spec.axis_id;
                return ErrorCode::KA_JOB_INVALID;
            }
        }
        out_table.by_ext_idx[ext_idx] = &spec;
        ++out_table.count;
    }
    return ErrorCode::OK;
}

// 计算单步各外部轴的有效 KUKA 原生软限位：以 validator.json 为基线，与可选的 constraint_json.external_axis_limits 取交集收紧
ErrorCode resolve_step_effective_external_limits(
    const ActiveExternalAxisTable &active_axes,
    const std::unordered_map<std::string, AxisRangeLimit> &configured_limits,
    const JobStep &step,
    const std::string &step_label,
    std::array<AxisRangeLimit, utils::kKrlExternalAxisCount> &out_effective_limits,
    std::string &error_message) {
    for (std::size_t ext_idx = 0; ext_idx < utils::kKrlExternalAxisCount; ++ext_idx) {
        if (active_axes.by_ext_idx[ext_idx] == nullptr) {
            continue;
        }
        const ExternalAxisSpec &spec = *active_axes.by_ext_idx[ext_idx];
        const auto lim_it = configured_limits.find(spec.krl_axis);
        if (lim_it == configured_limits.end()) {
            error_message = "validator.json 的 external_axis_limits 缺少已启用外部轴 " +
                            spec.krl_axis + "（" + spec.axis_id + "）的软限位配置。";
            return ErrorCode::KA_JOB_INVALID;
        }
        if (!std::isfinite(lim_it->second.min) || !std::isfinite(lim_it->second.max) ||
            lim_it->second.min >= lim_it->second.max) {
            error_message = "validator.json 的 external_axis_limits." + spec.krl_axis +
                            " 软限位区间非法。";
            return ErrorCode::KA_JOB_INVALID;
        }
        out_effective_limits[ext_idx] = lim_it->second;
    }

    if (!step.has_external_axis_limits && step.external_axis_limits.empty()) {
        return ErrorCode::OK;
    }
    if (step.external_axis_limits.empty()) {
        error_message = step_label + " 的 constraint_json.external_axis_limits 不能为空数组。";
        return ErrorCode::KA_JOB_INVALID;
    }

    std::array<bool, utils::kKrlExternalAxisCount> seen_constraint{};
    seen_constraint.fill(false);
    for (const auto &dyn_lim : step.external_axis_limits) {
        const int slot = utils::parse_canonical_krl_axis_slot(dyn_lim.krl_axis);
        if (slot < static_cast<int>(utils::kKrlBaseAxisCount) ||
            slot >= static_cast<int>(utils::kMaxKrlE6AxisSlots)) {
            error_message = step_label + " 的 external_axis_limits 包含非法的外部物理轴名 '" +
                            dyn_lim.krl_axis + "'。";
            return ErrorCode::KA_JOB_INVALID;
        }
        const std::size_t ext_idx = static_cast<std::size_t>(slot) - utils::kKrlBaseAxisCount;
        const ExternalAxisSpec *spec = active_axes.by_ext_idx[ext_idx];
        if (spec == nullptr || dyn_lim.axis_id != spec->axis_id || dyn_lim.type != spec->type) {
            error_message = step_label +
                            " 的 external_axis_limits 包含未配置或绑定不一致的外部轴 '" +
                            dyn_lim.axis_id + "'。";
            return ErrorCode::KA_JOB_INVALID;
        }
        if (seen_constraint[ext_idx]) {
            error_message = step_label + " 的 external_axis_limits 重复定义了外部轴 '" +
                            dyn_lim.axis_id + "'。";
            return ErrorCode::KA_JOB_INVALID;
        }
        seen_constraint[ext_idx] = true;

        if (!std::isfinite(dyn_lim.position_min_si) || !std::isfinite(dyn_lim.position_max_si) ||
            dyn_lim.position_min_si > dyn_lim.position_max_si ||
            !std::isfinite(dyn_lim.position_min_krl) || !std::isfinite(dyn_lim.position_max_krl) ||
            dyn_lim.position_min_krl > dyn_lim.position_max_krl) {
            error_message = step_label + " 外部轴 '" + dyn_lim.axis_id + "' 的动态位置限位区间非法。";
            return ErrorCode::KA_JOB_INVALID;
        }
        if (!std::isfinite(dyn_lim.max_velocity_si) || dyn_lim.max_velocity_si <= 0.0 ||
            !std::isfinite(dyn_lim.max_acceleration_si) || dyn_lim.max_acceleration_si <= 0.0 ||
            !std::isfinite(dyn_lim.position_tolerance_si) || dyn_lim.position_tolerance_si <= 0.0 ||
            !std::isfinite(dyn_lim.settle_velocity_si) || dyn_lim.settle_velocity_si <= 0.0) {
            error_message = step_label + " 外部轴 '" + dyn_lim.axis_id +
                            "' 的动态速度/加速度/容差/停稳约束必须大于 0。";
            return ErrorCode::KA_JOB_INVALID;
        }
        const double bound_a = utils::external_axis_si_to_krl(*spec, dyn_lim.position_min_si);
        const double bound_b = utils::external_axis_si_to_krl(*spec, dyn_lim.position_max_si);
        const double expected_min = std::min(bound_a, bound_b);
        const double expected_max = std::max(bound_a, bound_b);
        if (std::abs(dyn_lim.position_min_krl - expected_min) > 1e-6 ||
            std::abs(dyn_lim.position_max_krl - expected_max) > 1e-6) {
            error_message = step_label + " 外部轴 '" + dyn_lim.axis_id +
                            "' 的动态限位换算结果与当前方向/零偏标定不一致。";
            return ErrorCode::KA_JOB_INVALID;
        }

        AxisRangeLimit &eff = out_effective_limits[ext_idx];
        eff.min = std::max(eff.min, dyn_lim.position_min_krl);
        eff.max = std::min(eff.max, dyn_lim.position_max_krl);
        if (eff.min > eff.max) {
            const char *unit = utils::external_axis_krl_unit(spec->type);
            error_message = step_label + " 外部轴 '" + dyn_lim.axis_id + "' (" + spec->krl_axis +
                            ") 的动态限位 [" + utils::format_krl_real(dyn_lim.position_min_krl) +
                            ", " + utils::format_krl_real(dyn_lim.position_max_krl) + "] " + unit +
                            " 与本地软限位无交集。";
            return ErrorCode::KA_JOB_INVALID;
        }
    }
    return ErrorCode::OK;
}

// 校验单个运动目标（或路径点）的外部轴集合完整性、无重复性及有效原生位置限位（AX-T02 ~ AX-T05）
ErrorCode validate_external_axis_target_set(
    const std::vector<ExternalAxisTarget> &targets,
    const std::string &target_label,
    const ActiveExternalAxisTable &active_axes,
    const std::array<AxisRangeLimit, utils::kKrlExternalAxisCount> &effective_limits,
    std::string &error_message) {
    std::array<bool, utils::kKrlExternalAxisCount> seen{};
    seen.fill(false);

    for (const auto &target : targets) {
        const int slot = utils::parse_canonical_krl_axis_slot(target.krl_axis);
        if (slot < static_cast<int>(utils::kKrlBaseAxisCount) ||
            slot >= static_cast<int>(utils::kMaxKrlE6AxisSlots)) {
            error_message = target_label + " 包含非法的外部物理轴名 '" + target.krl_axis + "'。";
            return ErrorCode::KA_JOB_INVALID;
        }
        const std::size_t ext_idx = static_cast<std::size_t>(slot) - utils::kKrlBaseAxisCount;
        const ExternalAxisSpec *spec = active_axes.by_ext_idx[ext_idx];
        if (spec == nullptr || target.axis_id != spec->axis_id || target.type != spec->type) {
            error_message =
                target_label + " 包含未配置或映射不一致的外部轴 '" + target.axis_id + "'。";
            return ErrorCode::KA_JOB_INVALID;
        }
        if (seen[ext_idx]) {
            error_message = target_label + " 重复指定了外部轴 '" + target.axis_id + "'（" +
                            spec->krl_axis + "）。";
            return ErrorCode::KA_JOB_INVALID;
        }
        seen[ext_idx] = true;

        if (!std::isfinite(target.position_si) || !std::isfinite(target.position_krl)) {
            error_message =
                target_label + " 外部轴 '" + target.axis_id + "' 目标位置包含非法浮点值。";
            return ErrorCode::KA_JOB_INVALID;
        }
        const double expected_krl = utils::external_axis_si_to_krl(*spec, target.position_si);
        if (std::abs(target.position_krl - expected_krl) > 1e-6) {
            error_message = target_label + " 外部轴 '" + target.axis_id +
                            "' 的原生目标值与当前方向/零偏标定不一致。";
            return ErrorCode::KA_JOB_INVALID;
        }

        const AxisRangeLimit &eff = effective_limits[ext_idx];
        if (target.position_krl < eff.min || target.position_krl > eff.max) {
            const char *unit = utils::external_axis_krl_unit(spec->type);
            error_message = target_label + " 外部轴 '" + target.axis_id + "' (" + spec->krl_axis +
                            ") 目标位置（" + utils::format_krl_real(target.position_krl) + " " +
                            unit + "）超出有效限位 [" + utils::format_krl_real(eff.min) + ", " +
                            utils::format_krl_real(eff.max) + "] " + unit + "。";
            return ErrorCode::KA_JOB_INVALID;
        }
    }

    for (std::size_t ext_idx = 0; ext_idx < utils::kKrlExternalAxisCount; ++ext_idx) {
        if (active_axes.by_ext_idx[ext_idx] != nullptr && !seen[ext_idx]) {
            const ExternalAxisSpec &spec = *active_axes.by_ext_idx[ext_idx];
            error_message = target_label + " 省略了已配置的外部轴 '" + spec.axis_id + "' (" +
                            spec.krl_axis + ")；未验证保持策略前禁止隐式省略或置零。";
            return ErrorCode::KA_JOB_INVALID;
        }
    }
    return ErrorCode::OK;
}

}  // namespace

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
    for (std::size_t a_idx = 0; a_idx < utils::kKrlBaseAxisCount; ++a_idx) {
        if (!axis_deg.a_filled[a_idx]) {
            continue;
        }
        const std::string axis_name = "A" + std::to_string(a_idx + 1);
        const auto lim_it = config_.joint_axis_limits.find(axis_name);
        if (lim_it != config_.joint_axis_limits.end()) {
            const double deg = axis_deg.a[a_idx];
            if (deg < lim_it->second.min || deg > lim_it->second.max) {
                error_message = "move_joint 机械臂轴 " + axis_name + " 目标角（" +
                                utils::format_krl_real(deg) + " deg）超出允许范围 [" +
                                utils::format_krl_real(lim_it->second.min) + ", " +
                                utils::format_krl_real(lim_it->second.max) + "] deg。";
                return ErrorCode::KA_JOB_INVALID;
            }
        }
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

    ActiveExternalAxisTable active_ext_axes{};
    if (const auto err = build_active_external_axis_table(job_ir, active_ext_axes, error_message);
        err != ErrorCode::OK) {
        return err;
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
        if (const auto ext_err = validate_step_external_axes(job_ir, step, error_message);
            ext_err != ErrorCode::OK) {
            return ext_err;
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

ErrorCode JobValidator::validate_step_external_axes(
    const struct KukaArcTechJobIR &job_ir,
    const JobStep &step,
    std::string &error_message) const {
    ActiveExternalAxisTable active_axes{};
    if (const auto err = build_active_external_axis_table(job_ir, active_axes, error_message);
        err != ErrorCode::OK) {
        return err;
    }

    const std::string step_label = "第 " + std::to_string(step.index) + " 步 (" +
                                   step.instruction_id + "/" + step.capability_id + ")";
    const bool motion_step = is_motion_payload(step.payload);

    // 1. 纯 6 轴模式（AX-T01）：禁止夹带任何外部轴绑定版本、动态限位或目标
    if (active_axes.count == 0) {
        if (step.has_external_axis_binding_version) {
            error_message = step_label + " 下发了 external_axis_binding_version='" +
                            step.external_axis_binding_version +
                            "'，但当前工作站未配置外部轴（映射版本不一致）。";
            return ErrorCode::KA_JOB_INVALID;
        }
        if (step.has_external_axis_limits || !step.external_axis_limits.empty()) {
            error_message =
                step_label + " 下发了 external_axis_limits，但当前工作站未配置外部轴。";
            return ErrorCode::KA_JOB_INVALID;
        }
        if (std::holds_alternative<MoveJointStep>(step.payload)) {
            const auto &joint_step = std::get<MoveJointStep>(step.payload);
            if (!joint_step.external_axes.empty()) {
                error_message =
                    step_label + " move_joint 包含 external_axes，但当前工作站未配置外部轴。";
                return ErrorCode::KA_JOB_INVALID;
            }
        } else if (std::holds_alternative<MoveLinearStep>(step.payload)) {
            const auto &lin_step = std::get<MoveLinearStep>(step.payload);
            if (!lin_step.external_axes.empty()) {
                error_message =
                    step_label + " move_linear 包含 external_axes，但当前工作站未配置外部轴。";
                return ErrorCode::KA_JOB_INVALID;
            }
        } else if (std::holds_alternative<FollowPathStep>(step.payload)) {
            const auto &path_step = std::get<FollowPathStep>(step.payload);
            if (!path_step.waypoint_external_axes.empty() &&
                path_step.waypoint_external_axes.size() != path_step.waypoints.size()) {
                error_message = step_label +
                                " follow_path 的 waypoint_external_axes 长度与 waypoints 不一致。";
                return ErrorCode::KA_JOB_INVALID;
            }
            for (const auto &wp_ext : path_step.waypoint_external_axes) {
                if (!wp_ext.empty()) {
                    error_message = step_label +
                                    " follow_path 路径点包含 external_axes，但当前工作站未配置外部轴。";
                    return ErrorCode::KA_JOB_INVALID;
                }
            }
        }
        return ErrorCode::OK;
    }

    // 2. 启用外部轴模式：校验 external_axis_binding_version（AX-T06）
    if (step.has_external_axis_binding_version) {
        if (step.external_axis_binding_version != job_ir.external_axis_binding_version) {
            error_message = step_label + " 的 external_axis_binding_version（'" +
                            step.external_axis_binding_version + "'）与当前适配器绑定版本（'" +
                            job_ir.external_axis_binding_version + "'）不一致。";
            return ErrorCode::KA_JOB_INVALID;
        }
    } else if (motion_step) {
        error_message = step_label +
                        " 运动指令缺少 constraint_json.external_axis_binding_version（当前配置版本为 '" +
                        job_ir.external_axis_binding_version + "'）。";
        return ErrorCode::KA_JOB_INVALID;
    }

    if (!motion_step) {
        if (step.has_external_axis_limits || !step.external_axis_limits.empty()) {
            error_message = step_label + " 非运动指令不支持 constraint_json.external_axis_limits。";
            return ErrorCode::KA_JOB_INVALID;
        }
        return ErrorCode::OK;
    }

    // 3. 计算单步有效 KUKA 原生限位（validator.json 软限位与可选动态限位取交集，AX-T04）
    std::array<AxisRangeLimit, utils::kKrlExternalAxisCount> effective_limits{};
    if (const auto err = resolve_step_effective_external_limits(
            active_axes, config_.external_axis_limits, step, step_label, effective_limits, error_message);
        err != ErrorCode::OK) {
        return err;
    }

    // 4. 校验运动指令外部轴目标集合完整性、一致性与有效限位（AX-T02 ~ AX-T05）
    if (std::holds_alternative<MoveJointStep>(step.payload)) {
        const auto &joint_step = std::get<MoveJointStep>(step.payload);
        return validate_external_axis_target_set(
            joint_step.external_axes,
            step_label + " move_joint",
            active_axes,
            effective_limits,
            error_message);
    }
    if (std::holds_alternative<MoveLinearStep>(step.payload)) {
        const auto &lin_step = std::get<MoveLinearStep>(step.payload);
        return validate_external_axis_target_set(
            lin_step.external_axes,
            step_label + " move_linear",
            active_axes,
            effective_limits,
            error_message);
    }
    if (std::holds_alternative<FollowPathStep>(step.payload)) {
        const auto &path_step = std::get<FollowPathStep>(step.payload);
        if (path_step.waypoint_external_axes.size() != path_step.waypoints.size()) {
            error_message = step_label +
                            " follow_path 路径点缺少外部轴目标定义（未验证保持策略前禁止隐式省略）。";
            return ErrorCode::KA_JOB_INVALID;
        }
        for (std::size_t wp_idx = 0; wp_idx < path_step.waypoints.size(); ++wp_idx) {
            if (const auto err = validate_external_axis_target_set(
                    path_step.waypoint_external_axes[wp_idx],
                    step_label + " follow_path.waypoints[" + std::to_string(wp_idx) + "]",
                    active_axes,
                    effective_limits,
                    error_message);
                err != ErrorCode::OK) {
                return err;
            }
        }
    }
    return ErrorCode::OK;
}
