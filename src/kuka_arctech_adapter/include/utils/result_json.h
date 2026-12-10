#ifndef UTILS_RESULT_JSON_H
#define UTILS_RESULT_JSON_H

// 这个头文件提供按 A/B 冻结契约组装 result_json、逐步结果（step_results）和执行证据（evidence）的工具函数。

#include <string>

#include <atomic_adapter_interfaces/action/execute_backend_job.hpp>
#include <nlohmann/json_fwd.hpp>

#include "common/error_code.h"
#include "common/job_ir.h"

namespace utils {

// 初始化作业结果，写入契约版本、作业 ID、追踪 ID 和对外后端模式（MOCK / DRY_RUN / REAL）。
// 执行器按 Goal 的原始顺序向 step_results 追加逐步结果。
nlohmann::json make_job_result_json(
    const std::string &job_id,
    const std::string &trace_id,
    const std::string &mode,
    bool dry_run = true);

// 作业在执行前失败时，根据原始 Goal 生成 result_json 字符串。
// 每条指令在对外契约中标记为 NOT_EXECUTED（not_started=true），并携带作业错误码和原因。
std::string make_rejected_result_json(
    const atomic_adapter_interfaces::action::ExecuteBackendJob::Goal &goal,
    const std::string &mode,
    ErrorCode code,
    const std::string &message);

// 生成失败、取消或未执行的步骤结果。payload 为空对象，内部状态自动转换为对外冻结枚举，
// raw_evidence 非空时，将底层故障或导出路径等原始信息写入 evidence.raw。
nlohmann::json make_terminal_step_json(
    const JobStep &step,
    const std::string &mode,
    const std::string &state,
    ErrorCode code,
    const std::string &message,
    const std::string &raw_evidence,
    bool dry_run = true);

// 生成 Mock 步骤的成功结果。payload 按指令类型填充模拟数据，evidence 标记模拟来源；
// 若运动步骤携带 V2.10 外部轴目标，则同步输出 1.1.0 契约要求的逻辑轴状态、跟踪与路径完成字段。
nlohmann::json make_mock_step_json(
    const JobStep &step,
    const std::string &mode,
    const std::string &message,
    bool dry_run = true,
    const std::string &fallback_binding_version = "");

}  // namespace utils

#endif  // UTILS_RESULT_JSON_H
