#ifndef UTILS_WIRE_STATUS_H
#define UTILS_WIRE_STATUS_H

// 这个头文件定义 ROS 2 通信边界的 A/B 冻结对外状态枚举常量与转换函数，
// 在发布 BackendStatus 与序列化 result_json 时将内部 KRC/执行器状态映射为对外契约值。

#include <cstdint>
#include <string>

#include "runtime/program_executor.h"

namespace utils {

// BackendStatus.program_state 对外冻结枚举（对齐 V2.9 6.6）
namespace wire_program_state {
inline constexpr const char *kIdle = "IDLE";
inline constexpr const char *kValidating = "VALIDATING";
inline constexpr const char *kCompiling = "COMPILING";
inline constexpr const char *kRunning = "RUNNING";
inline constexpr const char *kStopping = "STOPPING";
inline constexpr const char *kStopped = "STOPPED";
inline constexpr const char *kFault = "FAULT";
inline constexpr const char *kUnknown = "UNKNOWN";
}  // namespace wire_program_state

// BackendStatus.weld_state 对外冻结枚举（对齐 V2.9 6.6）
namespace wire_weld_state {
inline constexpr const char *kOff = "OFF";
inline constexpr const char *kOn = "ON";
inline constexpr const char *kUnknown = "UNKNOWN";
}  // namespace wire_weld_state

// result_json 顶层 mode 与 evidence.mode 对外冻结枚举（对齐 V2.9 6.6）
namespace wire_execution_mode {
inline constexpr const char *kMock = "MOCK";
inline constexpr const char *kDryRun = "DRY_RUN";
inline constexpr const char *kReal = "REAL";
}  // namespace wire_execution_mode

// result_json step_results[*].state 对外冻结枚举（对齐 V2.9 6.6）
namespace wire_step_state {
inline constexpr const char *kSucceeded = "SUCCEEDED";
inline constexpr const char *kFailed = "FAILED";
inline constexpr const char *kCancelled = "CANCELLED";
inline constexpr const char *kNotExecuted = "NOT_EXECUTED";
inline constexpr const char *kUnknown = "UNKNOWN";
}  // namespace wire_step_state

// 仅根据底层 KrcStatus.program_state 做无上下文的对外 program_state 转换
const char *to_wire_program_state(const std::string &internal_program_state);

// 结合 AdapterNode 活动作业阶段、停机请求与 KA_STOP_FAILED 锁槽标志解析对外 program_state
const char *resolve_wire_program_state(
    const std::string &internal_program_state,
    bool has_active_job,
    uint8_t active_stage,
    bool stopping_active,
    bool stop_failed_latched);

// 仅根据底层 KrcStatus.weld_state 做无上下文的对外 weld_state 转换
const char *to_wire_weld_state(const std::string &internal_weld_state);

// 结合 KA_STOP_FAILED 锁槽标志解析对外 weld_state（停机未确认时禁止报告 OFF）
const char *resolve_wire_weld_state(
    const std::string &internal_weld_state,
    bool stop_failed_latched);

// 将内部 Transport 模式（MOCK / MANUAL / VERIFIED）与 Goal.dry_run 转换为对外 mode
const char *to_wire_execution_mode(const std::string &internal_transport_mode, bool dry_run);

// 判断内部 Transport 模式是否属于模拟执行（用于填充 evidence.simulated）
bool is_simulated_transport_mode(const std::string &internal_transport_mode);

// 将内部步骤终态（含 CANCELED / SKIPPED）转换为对外冻结步骤终态（CANCELLED / NOT_EXECUTED 等）
const char *to_wire_step_state(const std::string &internal_step_state);

}  // namespace utils

#endif  // UTILS_WIRE_STATUS_H
