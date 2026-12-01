// 本文件封装基于 ament_index_cpp 的 ROS 2 包资源路径解析，
// 当包尚未安装或处于本地工作目录直跑单测时自动回退为本地相对路径。

#include "utils/package_path.h"

#include <exception>

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace utils {

std::filesystem::path resolve_package_share_path(
    const std::filesystem::path &relative_path,
    const std::string &package_name) {
    try {
        const auto share_dir = ament_index_cpp::get_package_share_directory(package_name);
        return std::filesystem::path(share_dir) / relative_path;
    } catch (const std::exception &) {
        return relative_path;
    }
}

}  // namespace utils
