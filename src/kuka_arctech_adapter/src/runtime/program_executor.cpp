// 本文件实现 ProgramExecutor：编排只读测量查询分流、Manual 离线导出人工交接、
// 在线 KRC 探活/部署/选程序/启动，以及逐步故障/焊缝许可握手/超时与取消停机收敛，
// 并组装契约要求的完整 result_json。

#include "runtime/program_executor.h"
#include "utils/result_json.h"

#include <algorithm>
#include <chrono>
#include <thread>
#include <utility>
#include <variant>

#include <nlohmann/json.hpp>

namespace {

// 根据当前步骤类型映射 Action Feedback 的阶段值（起收弧与过程量测量归入 WELDING，其余归入 RUNNING）
ExecutionStage stage_for_step(const StepPayload &payload) {
    if (std::holds_alternative<ArcStartStep>(payload) ||
        std::holds_alternative<ArcStopStep>(payload) ||
        std::holds_alternative<MeasureProcessStep>(payload)) {
        return ExecutionStage::WELDING;
    }
    return ExecutionStage::RUNNING;
}

}  // namespace

// 单次作业执行的上下文与结果拼装辅助结构（统一管理逐步终态与停机收敛，替代捕获局部变量的闭包）
struct ProgramExecutor::ExecutionSession {
    const KukaArcTechJobIR &job_ir;
    IKrcTransport *transport{nullptr};
    std::string mode_name;
    ExecutionResult exec_res;
    nlohmann::json result_doc;

    ExecutionSession(const KukaArcTechJobIR &ir, IKrcTransport *trans)
        : job_ir(ir),
          transport(trans),
          mode_name(trans != nullptr ? trans->mode_name()
                                     : to_transport_mode_string(TransportMode::MOCK)) {
        exec_res.backend_job_id = "b_" + ir.job_id;
        result_doc = utils::make_job_result_json(ir.job_id, ir.trace_id, mode_name, ir.dry_run);
    }

    // 由执行线程独占底层启停，先切到可观测的 STOPPING 状态再停机
    CommandResult stop_transport_once() {
        transport->set_runtime_state(
            program_state::kStopping, weld_state::kArcOff, "Stopping active program");
        CommandResult res = transport->stop_program();
        if (!res.ok) {
            // 任何停机未确认原因（包括停机期间断连 KA_KRC_UNREACHABLE）均归并为 KA_STOP_FAILED 以便上层锁槽
            const std::string orig_code = to_error_code_string(res.error_code);
            if (!orig_code.empty() && res.error_code != ErrorCode::KA_STOP_FAILED) {
                res.raw_evidence =
                    "stop_cause=" + orig_code +
                    (res.raw_evidence.empty() ? "" : ("; " + res.raw_evidence));
            }
            res.error_code = ErrorCode::KA_STOP_FAILED;
        }
        return res;
    }

    void append_step_terminal(
        const JobStep &step,
        const std::string &state,
        ErrorCode code,
        const std::string &msg,
        const std::string &raw_evidence = "") {
        result_doc["step_results"].push_back(utils::make_terminal_step_json(
            step, mode_name, state, code, msg, raw_evidence, job_ir.dry_run));
    }

    void fill_remaining_steps(
        std::size_t start_index,
        const std::string &state,
        ErrorCode code,
        const std::string &msg) {
        for (std::size_t k = start_index; k < job_ir.steps.size(); ++k) {
            append_step_terminal(job_ir.steps[k], state, code, msg);
        }
    }

    ExecutionResult finalize_succeeded(const std::string &msg) {
        exec_res.outcome = ExecutionOutcome::SUCCEEDED;
        exec_res.error_code = ErrorCode::OK;
        exec_res.message = msg;
        exec_res.result_json = result_doc.dump();
        return exec_res;
    }

    ExecutionResult finalize_canceled(const std::string &msg) {
        exec_res.outcome = ExecutionOutcome::CANCELED;
        exec_res.error_code = ErrorCode::OK;
        exec_res.message = msg;
        exec_res.result_json = result_doc.dump();
        return exec_res;
    }

    // 程序启动前已收到停止请求：首步记为取消（对外 CANCELLED），后续步记为跳过（对外 NOT_EXECUTED）
    ExecutionResult cancel_before_start(const std::string &msg) {
        result_doc["stop_confirmed"] = true;
        if (!job_ir.steps.empty()) {
            append_step_terminal(job_ir.steps[0], step_state::kCanceled, ErrorCode::OK, msg);
            fill_remaining_steps(1, step_state::kSkipped, ErrorCode::OK, "因作业已停止而未执行。");
        }
        return finalize_canceled(msg);
    }

    ExecutionResult finalize_failed(
        ErrorCode code,
        const std::string &msg,
        const std::string &raw_evidence = "") {
        if (code != ErrorCode::OK) {
            result_doc["evidence"]["backend_error_code"] = to_error_code_string(code);
        }
        if (!raw_evidence.empty()) {
            result_doc["evidence"]["raw"] = raw_evidence;
        }
        exec_res.outcome = ExecutionOutcome::FAILED;
        exec_res.error_code = code;
        exec_res.message = msg;
        exec_res.result_json = result_doc.dump();
        return exec_res;
    }

    // 处理外部取消请求触发的停机收敛；若停机未确认则升级为 KA_STOP_FAILED 失败
    ExecutionResult handle_stop_at_step(std::size_t step_idx, const std::string &cancel_msg) {
        const auto &step = job_ir.steps[step_idx];
        const CommandResult stop_res = stop_transport_once();
        result_doc["stop_confirmed"] = stop_res.ok;
        if (!stop_res.ok) {
            append_step_terminal(
                step,
                step_state::kFailed,
                stop_res.error_code,
                stop_res.message,
                stop_res.raw_evidence);
            fill_remaining_steps(
                step_idx + 1, step_state::kSkipped, ErrorCode::OK, "因前序步骤停机失败而跳过。");
            return finalize_failed(stop_res.error_code, stop_res.message, stop_res.raw_evidence);
        }
        append_step_terminal(step, step_state::kCanceled, ErrorCode::OK, cancel_msg);
        fill_remaining_steps(
            step_idx + 1, step_state::kSkipped, ErrorCode::OK, "因作业已停止而未执行。");
        return finalize_canceled(cancel_msg);
    }

    // 步骤发生故障/许可失败/超时后统一触发停机；若停机未确认则升级为 KA_STOP_FAILED 锁槽
    ExecutionResult fail_step_with_stop(
        std::size_t step_idx,
        ErrorCode err_code,
        const std::string &err_msg,
        const std::string &raw_ev,
        const std::string &stop_ev_prefix,
        const std::string &skip_msg,
        const std::string &stop_fail_skip_msg,
        bool mark_fault_state = false,
        const std::string &fault_state_msg = "") {
        const auto &step = job_ir.steps[step_idx];
        const CommandResult stop_res = stop_transport_once();
        result_doc["stop_confirmed"] = stop_res.ok;
        if (mark_fault_state) {
            transport->set_runtime_state(
                program_state::kFault, weld_state::kFault, fault_state_msg);
        }
        if (!stop_res.ok) {
            const std::string combined_msg = err_msg + "；且后续停止失败：" + stop_res.message;
            const std::string combined_ev =
                stop_ev_prefix + "; stop_failed=" + stop_res.raw_evidence;
            append_step_terminal(
                step, step_state::kFailed, ErrorCode::KA_STOP_FAILED, combined_msg, combined_ev);
            fill_remaining_steps(
                step_idx + 1, step_state::kSkipped, ErrorCode::OK, stop_fail_skip_msg);
            return finalize_failed(ErrorCode::KA_STOP_FAILED, combined_msg, combined_ev);
        }
        append_step_terminal(step, step_state::kFailed, err_code, err_msg, raw_ev);
        fill_remaining_steps(step_idx + 1, step_state::kSkipped, ErrorCode::OK, skip_msg);
        return finalize_failed(err_code, err_msg, raw_ev);
    }
};

ProgramExecutor::ProgramExecutor(
    std::shared_ptr<IKrcTransport> transport,
    uint32_t step_delay_ms)
    : transport_(std::move(transport)), step_delay_ms_(step_delay_ms) {}

ExecutionResult ProgramExecutor::execute(
    const KukaArcTechJobIR &job_ir,
    const std::atomic<bool> &stop_requested,
    const FeedbackCallback &feedback_cb,
    const ProgramPackage *package_override) {
    ExecutionSession session(job_ir, transport_.get());

    if (!transport_) {
        const std::string msg = "KRC Transport 未初始化。";
        session.fill_remaining_steps(0, step_state::kSkipped, ErrorCode::KA_KRC_UNREACHABLE, msg);
        return session.finalize_failed(ErrorCode::KA_KRC_UNREACHABLE, msg);
    }

    // 封住未接入真实采集的 Transport（如未完成的 VERIFIED）误走模拟输出的安全门
    const TransportMode mode = transport_->mode();
    if (mode != TransportMode::MOCK && mode != TransportMode::MANUAL) {
        const std::string msg =
            "当前 Transport 模式 (" + session.mode_name + ") 尚未接入真实执行反馈采集，禁止使用模拟结果替代。";
        session.fill_remaining_steps(
            0, step_state::kSkipped, ErrorCode::KA_PROGRAM_START_FAILED, msg);
        return session.finalize_failed(ErrorCode::KA_PROGRAM_START_FAILED, msg);
    }

    // 启动前先检查是否已收到停止/取消请求，避免取消后仍导出或启动程序
    if (stop_requested.load()) {
        return session.cancel_before_start("作业在启动前已按请求取消。");
    }

    if (is_read_only_query_job(job_ir)) {
        return execute_query_only(job_ir, stop_requested, feedback_cb, session);
    }

    if (mode == TransportMode::MANUAL) {
        return execute_manual_export(
            job_ir, stop_requested, feedback_cb, package_override, session);
    }

    return execute_online_program(
        job_ir, stop_requested, feedback_cb, package_override, session);
}

// 1. 只读查询路径（全部为 WLD-024 测量步骤）：不部署、不启动 KRL 运动程序
ExecutionResult ProgramExecutor::execute_query_only(
    const KukaArcTechJobIR &job_ir,
    const std::atomic<bool> &stop_requested,
    const FeedbackCallback &feedback_cb,
    ExecutionSession &session) {
    session.result_doc["query_only"] = true;
    session.exec_res.artifact_manifest_json = "{}";

    if (transport_->mode() == TransportMode::MANUAL) {
        const std::string msg =
            "Manual 模式为离线程序包导出，未连接真实 KRC 控制器，无法执行只读在线测量（WLD-024）。";
        session.fill_remaining_steps(0, step_state::kSkipped, ErrorCode::KA_KRC_UNREACHABLE, msg);
        return session.finalize_failed(ErrorCode::KA_KRC_UNREACHABLE, msg);
    }

    if (const ProbeResult probe_res = transport_->probe(); !probe_res.connected) {
        session.fill_remaining_steps(
            0, step_state::kSkipped, probe_res.error_code, probe_res.message);
        return session.finalize_failed(probe_res.error_code, probe_res.message);
    }

    const std::size_t total_steps = job_ir.steps.size();
    for (std::size_t i = 0; i < total_steps; ++i) {
        const auto &step = job_ir.steps[i];
        if (stop_requested.load()) {
            session.result_doc["stop_confirmed"] = true;
            session.append_step_terminal(
                step, step_state::kCanceled, ErrorCode::OK, "只读查询在执行前已取消。");
            session.fill_remaining_steps(
                i + 1, step_state::kSkipped, ErrorCode::OK, "因作业已取消而未执行。");
            return session.finalize_canceled("只读查询作业已取消。");
        }

        if (feedback_cb) {
            const float progress =
                static_cast<float>(i + 1) / static_cast<float>(total_steps);
            feedback_cb(
                static_cast<uint8_t>(ExecutionStage::WELDING),
                step.index,
                progress,
                step.instruction_id,
                session.mode_name + " querying process measurements");
        }

        session.result_doc["step_results"].push_back(utils::make_mock_step_json(
            step,
            session.mode_name,
            "OK",
            job_ir.dry_run,
            job_ir.external_axis_binding_version));
    }

    return session.finalize_succeeded(session.mode_name + " 只读测量查询完成。");
}

// 准备程序包并执行部署/导出（Manual 与在线模式共用的前置部署环节）
bool ProgramExecutor::deploy_program_package(
    const KukaArcTechJobIR &job_ir,
    const std::atomic<bool> &stop_requested,
    const FeedbackCallback &feedback_cb,
    const ProgramPackage *package_override,
    ExecutionSession &session,
    ProgramPackage &out_pkg,
    DeployResult &out_deploy_res,
    ExecutionResult &out_early_result) {
    if (package_override != nullptr) {
        out_pkg = *package_override;
    } else {
        out_pkg = ProgramPackage{};
        out_pkg.program_name = job_ir.program_name;
        out_pkg.manifest_json = "{}";
    }
    session.exec_res.artifact_manifest_json = out_pkg.manifest_json;

    if (feedback_cb) {
        feedback_cb(
            static_cast<uint8_t>(ExecutionStage::COMPILING),
            0,
            0.2f,
            job_ir.steps.empty() ? "" : job_ir.steps.front().instruction_id,
            session.mode_name + " deploying package");
    }

    if (stop_requested.load()) {
        out_early_result = session.cancel_before_start("作业在导出/部署前已按请求停止。");
        return false;
    }

    out_deploy_res = transport_->deploy(out_pkg);
    if (!out_deploy_res.ok) {
        session.fill_remaining_steps(
            0, step_state::kSkipped, out_deploy_res.error_code, out_deploy_res.message);
        out_early_result = session.finalize_failed(
            out_deploy_res.error_code, out_deploy_res.message, out_deploy_res.raw_evidence);
        return false;
    }

    return true;
}

// 2. Manual 离线导出路径：原子落盘程序包后以 WAITING_OPERATOR + KA_PROGRAM_START_FAILED 提示人工导入
ExecutionResult ProgramExecutor::execute_manual_export(
    const KukaArcTechJobIR &job_ir,
    const std::atomic<bool> &stop_requested,
    const FeedbackCallback &feedback_cb,
    const ProgramPackage *package_override,
    ExecutionSession &session) {
    // Manual 模式未连接真实控制器（controller_connected 恒为 false），仅检查本地导出目录是否就绪
    if (const ProbeResult probe_res = transport_->probe();
        probe_res.error_code != ErrorCode::OK) {
        session.fill_remaining_steps(
            0, step_state::kSkipped, probe_res.error_code, probe_res.message);
        return session.finalize_failed(probe_res.error_code, probe_res.message);
    }

    ProgramPackage pkg;
    DeployResult deploy_res;
    ExecutionResult early_result;
    if (!deploy_program_package(
            job_ir, stop_requested, feedback_cb, package_override,
            session, pkg, deploy_res, early_result)) {
        return early_result;
    }

    // 程序包已落盘但未在 KRC 上执行，不能返回 SUCCEEDED / success=true
    const std::string wait_msg =
        deploy_res.message + "（Manual 模式无法自动在 KRC 上启动，作业尚未执行完成）";
    for (const auto &step : job_ir.steps) {
        auto step_json = utils::make_terminal_step_json(
            step,
            session.mode_name,
            step_state::kSkipped,
            ErrorCode::KA_PROGRAM_START_FAILED,
            wait_msg,
            deploy_res.raw_evidence,
            job_ir.dry_run);
        step_json["evidence"]["adapter_state"] = program_state::kWaitingOperator;
        session.result_doc["step_results"].push_back(std::move(step_json));
    }
    session.result_doc["export_dir"] = deploy_res.raw_evidence;
    session.result_doc["execution_completed"] = false;
    session.result_doc["manual_handoff_required"] = true;

    if (feedback_cb) {
        feedback_cb(
            static_cast<uint8_t>(ExecutionStage::COMPILING),
            job_ir.steps.empty() ? 0 : job_ir.steps.back().index,
            0.9f,
            job_ir.steps.empty() ? "" : job_ir.steps.back().instruction_id,
            wait_msg);
    }

    return session.finalize_failed(ErrorCode::KA_PROGRAM_START_FAILED, wait_msg);
}

// 3. 在线程序执行路径：探活 -> 部署 -> 选程序 -> 启动 -> 逐步安全检查与状态回传
ExecutionResult ProgramExecutor::execute_online_program(
    const KukaArcTechJobIR &job_ir,
    const std::atomic<bool> &stop_requested,
    const FeedbackCallback &feedback_cb,
    const ProgramPackage *package_override,
    ExecutionSession &session) {
    if (const ProbeResult probe_res = transport_->probe(); !probe_res.connected) {
        session.fill_remaining_steps(
            0, step_state::kSkipped, probe_res.error_code, probe_res.message);
        return session.finalize_failed(probe_res.error_code, probe_res.message);
    }

    ProgramPackage pkg;
    DeployResult deploy_res;
    ExecutionResult early_result;
    if (!deploy_program_package(
            job_ir, stop_requested, feedback_cb, package_override,
            session, pkg, deploy_res, early_result)) {
        return early_result;
    }

    if (stop_requested.load()) {
        return session.cancel_before_start("作业在程序启动前已按请求停止。");
    }

    if (const CommandResult select_res = transport_->select_program(pkg.program_name);
        !select_res.ok) {
        session.fill_remaining_steps(
            0, step_state::kSkipped, select_res.error_code, select_res.message);
        return session.finalize_failed(
            select_res.error_code, select_res.message, select_res.raw_evidence);
    }

    if (stop_requested.load()) {
        return session.cancel_before_start("作业在程序启动前已按请求停止。");
    }

    if (const CommandResult start_res = transport_->start_program(pkg.program_name);
        !start_res.ok) {
        session.fill_remaining_steps(
            0, step_state::kSkipped, start_res.error_code, start_res.message);
        return session.finalize_failed(
            start_res.error_code, start_res.message, start_res.raw_evidence);
    }

    const std::size_t total_steps = job_ir.steps.size();
    bool arc_active = false;

    for (std::size_t i = 0; i < total_steps; ++i) {
        const auto &step = job_ir.steps[i];

        if (stop_requested.load()) {
            return session.handle_stop_at_step(i, "作业已按请求停止。");
        }

        if (const auto faults = transport_->read_faults(); !faults.empty()) {
            const std::string orig_msg = "检测到 KRC/ArcTech 故障：" + faults.front().message;
            return session.fail_step_with_stop(
                i,
                ErrorCode::KA_ARCTECH_FAULT,
                orig_msg,
                faults.front().code,
                faults.front().code,
                "因前序步骤发生故障而跳过。",
                "因前序步骤故障且停机失败而跳过。",
                true,
                faults.front().message);
        }

        // 遇到起弧步骤时执行焊缝许可握手，并校验返回焊缝号与请求一致
        if (std::holds_alternative<ArcStartStep>(step.payload) && job_ir.seam_id > 0) {
            const SeamHandshakeResult seam_res =
                transport_->set_seam_permission(job_ir.seam_id, true);
            const bool seam_ok =
                seam_res.granted && (seam_res.granted_seam_id == job_ir.seam_id);
            if (!seam_ok) {
                const ErrorCode seam_err =
                    (seam_res.error_code != ErrorCode::OK)
                        ? seam_res.error_code
                        : ErrorCode::KA_SEAM_PERMISSION_TIMEOUT;
                const std::string seam_msg =
                    !seam_res.granted
                        ? seam_res.message
                        : ("焊缝许可返回编号不匹配：请求=" + std::to_string(job_ir.seam_id) +
                           "，授予=" + std::to_string(seam_res.granted_seam_id) + "。");
                return session.fail_step_with_stop(
                    i,
                    seam_err,
                    seam_msg,
                    "",
                    "seam_permission_denied",
                    "因前序步骤焊缝许可失败而跳过。",
                    "因前序步骤许可失败且停机失败而跳过。");
            }
        }

        const ExecutionStage stage = stage_for_step(step.payload);
        if (std::holds_alternative<ArcStartStep>(step.payload)) {
            arc_active = true;
        } else if (std::holds_alternative<ArcStopStep>(step.payload)) {
            arc_active = false;
        }

        transport_->set_runtime_state(
            program_state::kRunning,
            arc_active ? weld_state::kWelding : weld_state::kArcOff,
            session.mode_name + " step active: " + step.instruction_id);

        if (feedback_cb) {
            // 部署阶段占 0.0~0.2，步骤执行阶段单调推进 0.2~1.0，避免进度回退
            const float progress =
                0.2f + 0.8f * ((static_cast<float>(i) + 0.5f) / static_cast<float>(total_steps));
            feedback_cb(
                static_cast<uint8_t>(stage),
                step.index,
                progress,
                step.instruction_id,
                session.mode_name + " step active");
        }

        if (!wait_mock_step_completion(step, i, stop_requested, session, early_result)) {
            return early_result;
        }

        session.result_doc["step_results"].push_back(utils::make_mock_step_json(
            step,
            session.mode_name,
            "simulated completion",
            job_ir.dry_run,
            job_ir.external_axis_binding_version));
    }

    transport_->set_runtime_state(
        program_state::kIdle, weld_state::kArcOff, session.mode_name + " completed");
    return session.finalize_succeeded(session.mode_name + " completed");
}

// Mock 专属单步延时推进与取消/超时轮询（接入真机后替换为真实控制器步号与采样等待）
bool ProgramExecutor::wait_mock_step_completion(
    const JobStep &step,
    std::size_t step_idx,
    const std::atomic<bool> &stop_requested,
    ExecutionSession &session,
    ExecutionResult &out_early_result) const {
    using Clock = std::chrono::steady_clock;
    constexpr auto check_interval = std::chrono::milliseconds(10);
    const auto step_start = Clock::now();
    const auto step_finish = step_start + std::chrono::milliseconds(step_delay_ms_);
    const auto step_deadline = step.timeout_ms == 0
        ? Clock::time_point::max()
        : step_start + std::chrono::milliseconds(step.timeout_ms);

    // 每次唤醒先检查停止和超时，再判断模拟步骤是否完成
    while (true) {
        if (stop_requested.load()) {
            out_early_result = session.handle_stop_at_step(
                step_idx, "作业在执行过程中已按请求停止。");
            return false;
        }

        const auto now = Clock::now();
        if (now >= step_deadline) {
            const std::string timeout_evidence =
                "timeout_ms=" + std::to_string(step.timeout_ms);
            const std::string timeout_msg =
                "步骤 " + step.instruction_id + " 执行超过 " +
                std::to_string(step.timeout_ms) + "ms，已触发停机。";
            out_early_result = session.fail_step_with_stop(
                step_idx,
                ErrorCode::KA_PROGRAM_TIMEOUT,
                timeout_msg,
                timeout_evidence,
                timeout_evidence,
                "因前序步骤执行超时而跳过。",
                "因前序步骤超时且停机失败而跳过。");
            return false;
        }

        if (now >= step_finish) {
            return true;
        }

        std::this_thread::sleep_until(
            std::min({now + check_interval, step_deadline, step_finish}));
    }
}
