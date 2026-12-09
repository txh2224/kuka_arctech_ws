#ifndef STATUS_CONSTANTS_H
#define STATUS_CONSTANTS_H

// 这个头文件集中定义控制器程序状态、电弧状态、步骤终态、Action 终态字符串常量，
// 以及跨层共用的执行阶段（ExecutionStage）与底层传输模式（TransportMode）枚举。

#include <cstdint>

// Feedback.stage 约定（对齐 A/B 通信定义与规格书第 11 节）
enum class ExecutionStage : uint8_t {
    IDLE = 0,
    VALIDATING = 1,
    COMPILING = 2,
    RUNNING = 3,
    WELDING = 4,
};

// 底层 KRC 传输模式枚举（避免业务层与工具层手敲字符串或反向依赖 runtime）
enum class TransportMode {
    MOCK,
    MANUAL,
    VERIFIED,
};

constexpr const char *to_transport_mode_string(TransportMode mode) {
    switch (mode) {
        case TransportMode::MOCK:
            return "MOCK";
        case TransportMode::MANUAL:
            return "MANUAL";
        case TransportMode::VERIFIED:
            return "VERIFIED";
    }
    return "UNKNOWN";
}

namespace program_state {
inline constexpr const char *kIdle = "IDLE";
inline constexpr const char *kReady = "READY";
inline constexpr const char *kRunning = "RUNNING";
inline constexpr const char *kStopping = "STOPPING";
inline constexpr const char *kStopped = "STOPPED";
inline constexpr const char *kWaitingOperator = "WAITING_OPERATOR";
inline constexpr const char *kFault = "FAULT";
}  // namespace program_state

namespace weld_state {
inline constexpr const char *kArcOff = "ARC_OFF";
inline constexpr const char *kArcOn = "ARC_ON";
inline constexpr const char *kWelding = "WELDING";
inline constexpr const char *kFault = "FAULT";
}  // namespace weld_state

namespace step_state {
inline constexpr const char *kSucceeded = "SUCCEEDED";
inline constexpr const char *kFailed = "FAILED";
inline constexpr const char *kCanceled = "CANCELED";
inline constexpr const char *kSkipped = "SKIPPED";
}  // namespace step_state

namespace action_state {
inline constexpr const char *kSucceeded = "SUCCEEDED";
inline constexpr const char *kCanceled = "CANCELED";
inline constexpr const char *kAborted = "ABORTED";
}  // namespace action_state

#endif  // STATUS_CONSTANTS_H
