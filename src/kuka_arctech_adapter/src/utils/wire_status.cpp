// 本文件实现 ROS 2 通信边界的对外状态枚举转换逻辑：保持内部 KRC/执行器状态原语不变，
// 在发布 BackendStatus 与生成 result_json 时统一收敛到 A 组冻结契约枚举集合。

#include "utils/wire_status.h"

#include "common/status_constants.h"
#include "runtime/krc_transport.h"

namespace utils {

const char *to_wire_program_state(const std::string &internal_program_state) {
    if (internal_program_state == program_state::kIdle) {
        return wire_program_state::kIdle;
    }
    if (internal_program_state == wire_program_state::kValidating) {
        return wire_program_state::kValidating;
    }
    if (internal_program_state == wire_program_state::kCompiling) {
        return wire_program_state::kCompiling;
    }
    // 无活动编译作业时，控制器程序已装入就绪但未启动，对外视为 IDLE
    if (internal_program_state == program_state::kReady) {
        return wire_program_state::kIdle;
    }
    if (internal_program_state == program_state::kRunning) {
        return wire_program_state::kRunning;
    }
    if (internal_program_state == program_state::kStopping) {
        return wire_program_state::kStopping;
    }
    if (internal_program_state == program_state::kStopped) {
        return wire_program_state::kStopped;
    }
    if (internal_program_state == program_state::kFault) {
        return wire_program_state::kFault;
    }
    // Manual 离线导出等待人工操作（未直连真机）或未识别状态统一如实报告 UNKNOWN
    if (internal_program_state == program_state::kWaitingOperator) {
        return wire_program_state::kUnknown;
    }
    return wire_program_state::kUnknown;
}

const char *resolve_wire_program_state(
    const std::string &internal_program_state,
    bool has_active_job,
    uint8_t active_stage,
    bool stopping_active,
    bool stop_failed_latched) {
    // 停机未确认（KA_STOP_FAILED 锁槽）时，除非底层已明确报 FAULT，否则不能报告 STOPPING/STOPPED/IDLE
    if (stop_failed_latched) {
        return (internal_program_state == program_state::kFault)
                   ? wire_program_state::kFault
                   : wire_program_state::kUnknown;
    }
    if (stopping_active) {
        return wire_program_state::kStopping;
    }
    if (has_active_job &&
        internal_program_state != program_state::kFault &&
        internal_program_state != program_state::kRunning) {
        if (active_stage == static_cast<uint8_t>(ExecutionStage::VALIDATING)) {
            return wire_program_state::kValidating;
        }
        if (active_stage == static_cast<uint8_t>(ExecutionStage::COMPILING)) {
            return wire_program_state::kCompiling;
        }
    }
    return to_wire_program_state(internal_program_state);
}

const char *to_wire_weld_state(const std::string &internal_weld_state) {
    if (internal_weld_state == weld_state::kArcOff ||
        internal_weld_state == wire_weld_state::kOff) {
        return wire_weld_state::kOff;
    }
    if (internal_weld_state == weld_state::kArcOn ||
        internal_weld_state == weld_state::kWelding ||
        internal_weld_state == wire_weld_state::kOn) {
        return wire_weld_state::kOn;
    }
    return wire_weld_state::kUnknown;
}

const char *resolve_wire_weld_state(
    const std::string &internal_weld_state,
    bool stop_failed_latched) {
    if (stop_failed_latched) {
        return wire_weld_state::kUnknown;
    }
    return to_wire_weld_state(internal_weld_state);
}

const char *to_wire_execution_mode(const std::string &internal_transport_mode, bool dry_run) {
    if (internal_transport_mode == to_transport_mode_string(TransportMode::MOCK)) {
        return wire_execution_mode::kMock;
    }
    if (internal_transport_mode == wire_execution_mode::kDryRun) {
        return wire_execution_mode::kDryRun;
    }
    if (internal_transport_mode == wire_execution_mode::kReal) {
        return wire_execution_mode::kReal;
    }
    return dry_run ? wire_execution_mode::kDryRun : wire_execution_mode::kReal;
}

bool is_simulated_transport_mode(const std::string &internal_transport_mode) {
    return internal_transport_mode == to_transport_mode_string(TransportMode::MOCK);
}

const char *to_wire_step_state(const std::string &internal_step_state) {
    if (internal_step_state == step_state::kSucceeded) {
        return wire_step_state::kSucceeded;
    }
    if (internal_step_state == step_state::kFailed) {
        return wire_step_state::kFailed;
    }
    if (internal_step_state == step_state::kCanceled ||
        internal_step_state == wire_step_state::kCancelled) {
        return wire_step_state::kCancelled;
    }
    if (internal_step_state == step_state::kSkipped ||
        internal_step_state == wire_step_state::kNotExecuted) {
        return wire_step_state::kNotExecuted;
    }
    return wire_step_state::kUnknown;
}

}  // namespace utils
