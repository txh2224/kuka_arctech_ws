#ifndef UTILS_TIME_UTILS_H
#define UTILS_TIME_UTILS_H

// 这个头文件提供统一的 UTC ISO-8601 毫秒时间戳格式化函数，供结果组装与调试日志共用。

#include <chrono>
#include <string>

namespace utils {

// 将系统时间点格式化为带毫秒的 UTC ISO-8601 字符串（YYYY-MM-DDTHH:MM:SS.mmmZ）。
std::string format_utc_iso8601(std::chrono::system_clock::time_point timestamp);

// 获取当前时刻的 UTC ISO-8601 毫秒时间戳。
std::string utc_now_iso8601();

}  // namespace utils

#endif  // UTILS_TIME_UTILS_H
