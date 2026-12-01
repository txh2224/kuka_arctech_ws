#ifndef STATUS_CONSTANTS_H
#define STATUS_CONSTANTS_H

// 这个头文件集中定义控制器程序状态、电弧状态、步骤终态与 Action 终态字符串常量，
// 避免在传输层、执行器、节点与结果组装逻辑中散落手写字符串字面量。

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
