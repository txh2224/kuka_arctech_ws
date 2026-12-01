// 本文件实现线程安全的 UTC ISO-8601（精确到毫秒）时间格式化工具函数。

#include "utils/time_utils.h"

#include <ctime>
#include <iomanip>
#include <sstream>

namespace utils {

std::string format_utc_iso8601(std::chrono::system_clock::time_point timestamp) {
    const auto seconds = std::chrono::floor<std::chrono::seconds>(timestamp);
    const auto millis =
        std::chrono::duration_cast<std::chrono::milliseconds>(timestamp - seconds).count();
    const std::time_t time = std::chrono::system_clock::to_time_t(seconds);
    // 使用 gmtime_r 避免多线程并发写日志/生成结果时共享静态 std::tm 缓冲区竞争
    std::tm utc{};
    gmtime_r(&time, &utc);

    std::ostringstream oss;
    oss << std::put_time(&utc, "%Y-%m-%dT%H:%M:%S")
        << '.' << std::setw(3) << std::setfill('0') << millis << 'Z';
    return oss.str();
}

std::string utc_now_iso8601() {
    return format_utc_iso8601(std::chrono::system_clock::now());
}

}  // namespace utils
