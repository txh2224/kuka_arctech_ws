#ifndef UTILS_PACKAGE_PATH_H
#define UTILS_PACKAGE_PATH_H

// 这个头文件提供 ROS 2 包 share 资源目录的统一解析工具，供各模块定位默认配置与模板目录。

#include <filesystem>
#include <string>

namespace utils {

// 解析 ROS 2 包 share 目录下的相对路径；若未在 ament 索引中注册则回退为本地相对路径。
std::filesystem::path resolve_package_share_path(
    const std::filesystem::path &relative_path,
    const std::string &package_name = "kuka_arctech_adapter");

}  // namespace utils

#endif  // UTILS_PACKAGE_PATH_H
