// 本文件实现契约要求的作业结果 JSON 组装逻辑，在通信序列化边界将内部模式与步骤终态
// 转换为对外冻结枚举（MOCK/DRY_RUN/REAL 与 SUCCEEDED/FAILED/CANCELLED/NOT_EXECUTED/UNKNOWN）。

#include "utils/result_json.h"

#include <utility>
#include <variant>
#include <vector>

#include <nlohmann/json.hpp>

#include "common/status_constants.h"
#include "utils/krl_utils.h"
#include "utils/pose_conversion.h"
#include "utils/time_utils.h"
#include "utils/wire_status.h"

namespace utils {
namespace {

// A/B 接口中的位置用米表示，四元数分量按 xyzw 排列。
nlohmann::json kuka_pose_to_ros_json(const KukaPose &pose) {
    const auto ros_pose = kuka_to_ros_pose(pose);
    return nlohmann::json{
        {"position_m", ros_pose.position_m},
        {"quaternion_xyzw", ros_pose.quaternion_xyzw},
    };
}

nlohmann::json make_evidence_json(const std::string &mode, bool dry_run) {
    const std::string wire_mode = to_wire_execution_mode(mode, dry_run);
    nlohmann::json evidence{
        {"mode", wire_mode},
        {"simulated", is_simulated_transport_mode(mode)},
    };
    // 非 MOCK 传输模式在转换为 DRY_RUN / REAL 后保留原始传输通道标识便于排障审计
    if (!mode.empty() && mode != wire_mode) {
        evidence["transport_mode"] = mode;
    }
    return evidence;
}

// 统一逐步结果的公共字段，并在序列化边界完成内部步骤状态/错误码到对外冻结枚举及证据字段的转换。
nlohmann::json make_step_result_json(
    uint32_t index,
    const std::string &instance_id,
    const std::string &instruction_id,
    const std::string &state,
    ErrorCode code,
    const std::string &message,
    nlohmann::json payload,
    nlohmann::json evidence) {
    const std::string wire_state = to_wire_step_state(state);
    if (wire_state == wire_step_state::kNotExecuted) {
        evidence["not_started"] = true;
    } else if (wire_state != wire_step_state::kSucceeded && !evidence.contains("not_started")) {
        evidence["not_started"] = false;
    }
    if (code != ErrorCode::OK) {
        evidence["backend_error_code"] = to_error_code_string(code);
    }
    return nlohmann::json{
        {"index", index},
        {"instance_id", instance_id},
        {"instruction_id", instruction_id},
        {"state", wire_state},
        {"payload", std::move(payload)},
        {"error_code", to_wire_error_code_string(code)},
        {"message", message},
        {"evidence", std::move(evidence)},
    };
}

// 向运动步骤 payload 与 evidence 追加 V2.10 1.1.0 外部逻辑轴状态与停稳跟踪证据（均采用 SI 单位，不暴露物理 E 编号）
void append_mock_external_axis_outputs(
    const std::vector<ExternalAxisTarget> &external_axes,
    const std::string &binding_version,
    const std::string &observed_at,
    nlohmann::json &out_payload,
    nlohmann::json &out_evidence) {
    nlohmann::json states = nlohmann::json::array();
    nlohmann::json tracking = nlohmann::json::array();
    for (const auto &ext : external_axes) {
        const char *si_unit = external_axis_si_unit(ext.type);
        states.push_back(nlohmann::json{
            {"axis_id", ext.axis_id},
            {"position", ext.position_si},
            {"velocity", 0.0},
            {"unit", si_unit},
            {"valid", true},
            {"observed_at", observed_at},
        });
        tracking.push_back(nlohmann::json{
            {"axis_id", ext.axis_id},
            {"max_abs_error", 0.0},
            {"unit", si_unit},
            {"settled", true},
        });
    }
    out_payload["external_axis_binding_version"] = binding_version;
    out_payload["external_axis_states"] = std::move(states);
    out_payload["external_axis_tracking"] = std::move(tracking);
    if (out_evidence.value("simulated", false)) {
        out_evidence["external_axis_validation"] = "MOCK_ONLY";
    }
    out_evidence["external_axis_binding_version"] = binding_version;
}

// 按首路径点的逻辑轴顺序提取末路径点的最终外部轴目标（兼容路径点间轴顺序重排）
std::vector<ExternalAxisTarget> collect_final_waypoint_external_axes(
    const std::vector<std::vector<ExternalAxisTarget>> &waypoint_external_axes) {
    if (waypoint_external_axes.empty() || waypoint_external_axes.back().empty()) {
        return {};
    }
    const auto &first_axes = waypoint_external_axes.front();
    const auto &final_axes = waypoint_external_axes.back();
    if (first_axes.size() != final_axes.size()) {
        return final_axes;
    }
    std::vector<ExternalAxisTarget> ordered;
    ordered.reserve(final_axes.size());
    for (std::size_t idx = 0; idx < first_axes.size(); ++idx) {
        if (final_axes[idx].axis_id == first_axes[idx].axis_id) {
            ordered.push_back(final_axes[idx]);
            continue;
        }
        bool matched = false;
        for (const auto &candidate : final_axes) {
            if (candidate.axis_id == first_axes[idx].axis_id) {
                ordered.push_back(candidate);
                matched = true;
                break;
            }
        }
        if (!matched) {
            return final_axes;
        }
    }
    return ordered;
}

void fill_mock_step_output(
    const MoveJointStep &step,
    uint32_t settle_duration_ms,
    const std::string &binding_version,
    const std::string &observed_at,
    nlohmann::json &out_payload,
    nlohmann::json &out_evidence) {
    out_payload = nlohmann::json{
        {"joint_names", step.joint_names},
        {"actual_rad", step.target_rad},
        {"max_error_rad", 0.0},
        {"settled", true},
        {"observed_at", observed_at},
    };
    out_evidence["completion_condition"] = "target_reached";
    out_evidence["settle_duration_ms"] = settle_duration_ms;
    out_evidence["settle_velocity_rad_s"] = 0.0;
    if (!step.external_axes.empty()) {
        append_mock_external_axis_outputs(
            step.external_axes, binding_version, observed_at, out_payload, out_evidence);
    }
}

void fill_mock_step_output(
    const MoveLinearStep &step,
    uint32_t settle_duration_ms,
    const std::string &binding_version,
    const std::string &observed_at,
    nlohmann::json &out_payload,
    nlohmann::json &out_evidence) {
    out_payload = nlohmann::json{
        {"actual_pose", kuka_pose_to_ros_json(step.target_pose)},
        {"position_error_m", 0.0},
        {"orientation_error_rad", 0.0},
        {"max_path_deviation_m", 0.0},
        {"settled", true},
        {"observed_at", observed_at},
    };
    out_evidence["completion_condition"] = "target_reached";
    out_evidence["settle_duration_ms"] = settle_duration_ms;
    if (!step.external_axes.empty()) {
        append_mock_external_axis_outputs(
            step.external_axes, binding_version, observed_at, out_payload, out_evidence);
    }
}

void fill_mock_step_output(
    const FollowPathStep &step,
    uint32_t,
    const std::string &binding_version,
    const std::string &observed_at,
    nlohmann::json &out_payload,
    nlohmann::json &out_evidence) {
    const KukaPose final_pose = step.waypoints.empty() ? KukaPose{} : step.waypoints.back();
    out_payload = nlohmann::json{
        {"completed_waypoints", step.waypoints.size()},
        {"actual_pose", kuka_pose_to_ros_json(final_pose)},
        {"max_path_deviation_m", 0.0},
        {"observed_at", observed_at},
    };
    out_evidence["completion_condition"] = "path_completed";
    const std::vector<ExternalAxisTarget> final_ext =
        collect_final_waypoint_external_axes(step.waypoint_external_axes);
    if (!final_ext.empty()) {
        append_mock_external_axis_outputs(
            final_ext, binding_version, observed_at, out_payload, out_evidence);
        out_payload["external_axis_waypoints_completed"] =
            static_cast<uint32_t>(step.waypoint_external_axes.size());
    }
}

void fill_mock_step_output(
    const RecipeSelectStep &step,
    uint32_t,
    const std::string &,
    const std::string &observed_at,
    nlohmann::json &out_payload,
    nlohmann::json &out_evidence) {
    out_payload = nlohmann::json{
        {"active_program_id", step.program_id},
        {"observed_at", observed_at},
    };
    out_evidence["completion_condition"] = "program_active";
}

void fill_mock_step_output(
    const ArcStartStep &,
    uint32_t,
    const std::string &,
    const std::string &observed_at,
    nlohmann::json &out_payload,
    nlohmann::json &out_evidence) {
    out_payload = nlohmann::json{
        {"arc_established", true},
        {"observed_at", observed_at},
    };
    out_evidence["completion_condition"] = "arc_established";
}

void fill_mock_step_output(
    const ArcStopStep &,
    uint32_t,
    const std::string &,
    const std::string &observed_at,
    nlohmann::json &out_payload,
    nlohmann::json &out_evidence) {
    out_payload = nlohmann::json{
        {"arc_stopped", true},
        {"observed_at", observed_at},
    };
    out_evidence["completion_condition"] = "arc_stopped";
}

void fill_mock_step_output(
    const MeasureProcessStep &step,
    uint32_t,
    const std::string &,
    const std::string &observed_at,
    nlohmann::json &out_payload,
    nlohmann::json &out_evidence) {
    nlohmann::json readings = nlohmann::json::array();
    for (const auto &ch : step.channels) {
        if (ch == "current") {
            readings.push_back({
                {"channel_id", "current"},
                {"value", 182.4},
                {"unit", "A"},
                {"valid", true},
            });
        } else if (ch == "voltage") {
            readings.push_back({
                {"channel_id", "voltage"},
                {"value", 22.7},
                {"unit", "V"},
                {"valid", true},
            });
        } else {
            readings.push_back({
                {"channel_id", ch},
                {"value", 0.0},
                {"unit", ""},
                {"valid", true},
            });
        }
    }
    out_payload = nlohmann::json{
        {"readings", std::move(readings)},
        {"observed_at", observed_at},
    };
    out_evidence["completion_condition"] = "measurements_returned";
}

struct MockStepOutputVisitor {
    uint32_t settle_duration_ms;
    const std::string &binding_version;
    const std::string &observed_at;
    nlohmann::json &out_payload;
    nlohmann::json &out_evidence;

    template <typename StepT>
    void operator()(const StepT &step) const {
        fill_mock_step_output(
            step, settle_duration_ms, binding_version, observed_at, out_payload, out_evidence);
    }
};

// 按 IR 步骤类型生成模拟业务数据和完成条件，两者共用同一观测时间。
void build_mock_step_output(
    const JobStep &job_step,
    const std::string &mode,
    bool dry_run,
    const std::string &fallback_binding_version,
    const std::string &observed_at,
    nlohmann::json &out_payload,
    nlohmann::json &out_evidence) {
    out_evidence = make_evidence_json(mode, dry_run);
    out_evidence["observed_at"] = observed_at;
    const std::string &binding_version = !job_step.external_axis_binding_version.empty()
                                             ? job_step.external_axis_binding_version
                                             : fallback_binding_version;
    std::visit(
        MockStepOutputVisitor{
            job_step.settle_duration_ms,
            binding_version,
            observed_at,
            out_payload,
            out_evidence},
        job_step.payload);
}

}  // namespace

nlohmann::json make_job_result_json(
    const std::string &job_id,
    const std::string &trace_id,
    const std::string &mode,
    bool dry_run) {
    return nlohmann::json{
        {"contract_version", "1.0"},
        {"job_id", job_id},
        {"trace_id", trace_id},
        {"mode", to_wire_execution_mode(mode, dry_run)},
        {"step_results", nlohmann::json::array()},
    };
}

std::string make_rejected_result_json(
    const atomic_adapter_interfaces::action::ExecuteBackendJob::Goal &goal,
    const std::string &mode,
    ErrorCode code,
    const std::string &message) {
    auto result = make_job_result_json(goal.job_id, goal.trace_id, mode, goal.dry_run);
    if (code != ErrorCode::OK) {
        result["evidence"]["backend_error_code"] = to_error_code_string(code);
    }
    auto &steps = result["step_results"];
    // 同一次作业拒绝产生的所有跳过记录共用拒绝时刻。
    const std::string observed_at = utc_now_iso8601();
    for (std::size_t i = 0; i < goal.instructions.size(); ++i) {
        const auto &instruction = goal.instructions[i];
        auto evidence = make_evidence_json(mode, goal.dry_run);
        evidence["observed_at"] = observed_at;
        steps.push_back(make_step_result_json(
            static_cast<uint32_t>(i),
            instruction.instance_id,
            instruction.instruction_id,
            step_state::kSkipped,
            code,
            message,
            nlohmann::json::object(),
            std::move(evidence)));
    }
    return result.dump();
}

nlohmann::json make_terminal_step_json(
    const JobStep &step,
    const std::string &mode,
    const std::string &state,
    ErrorCode code,
    const std::string &message,
    const std::string &raw_evidence,
    bool dry_run) {
    auto evidence = make_evidence_json(mode, dry_run);
    evidence["observed_at"] = utc_now_iso8601();
    if (!raw_evidence.empty()) {
        evidence["raw"] = raw_evidence;
    }
    return make_step_result_json(
        step.index,
        step.instance_id,
        step.instruction_id,
        state,
        code,
        message,
        nlohmann::json::object(),
        std::move(evidence));
}

nlohmann::json make_mock_step_json(
    const JobStep &step,
    const std::string &mode,
    const std::string &message,
    bool dry_run,
    const std::string &fallback_binding_version) {
    const std::string observed_at = utc_now_iso8601();
    nlohmann::json payload;
    nlohmann::json evidence;
    build_mock_step_output(
        step, mode, dry_run, fallback_binding_version, observed_at, payload, evidence);
    return make_step_result_json(
        step.index,
        step.instance_id,
        step.instruction_id,
        step_state::kSucceeded,
        ErrorCode::OK,
        message,
        std::move(payload),
        std::move(evidence));
}

}  // namespace utils
