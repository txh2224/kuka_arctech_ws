#ifndef POSE_CONVERSION_H
#define POSE_CONVERSION_H

// 这个头文件提供 ROS 笛卡尔位姿（米 + xyzw 四元数）与 KUKA 位姿（毫米 + ZYX 欧拉角 A/B/C）的双向转换接口。

#include <array>

#include "common/job_ir.h"

namespace utils {

struct RosPose {
    std::array<double, 3> position_m;
    std::array<double, 4> quaternion_xyzw;
};

// 返回 false 时四元数模长非法，out_pose 保持不变。
bool ros_to_kuka_pose(const RosPose &pose, KukaPose &out_pose);
RosPose kuka_to_ros_pose(const KukaPose &pose);

}  // namespace utils

#endif  // POSE_CONVERSION_H
