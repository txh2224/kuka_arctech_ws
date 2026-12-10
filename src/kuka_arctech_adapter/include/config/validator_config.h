#ifndef CONFIG_VALIDATOR_CONFIG_H
#define CONFIG_VALIDATOR_CONFIG_H

// 这个头文件定义 config/validator.json 的配置结构与加载入口。
// 节点启动时加载一次，同一份配置交给 JobValidator 与 StaticChecker。

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <unordered_set>

// 单轴位置软限位（本体轴 A1~A6 单位为 deg；外部轴 E1~E6 旋转轴为 deg、直线轴为 mm）
struct AxisRangeLimit {
    double min{0.0};
    double max{0.0};
};

//目前不知道数据的合法范围时多少
struct vali_config{

    std::size_t max_program_name_length{24};//程序名的最大长度
    int max_tool_id{16};//焊枪编号的最大值
    int max_base_id{32};//坐标系编号的最大值
    uint32_t max_seam_id{65535};//ArcTech 3.8 PLC 焊缝许可编号上限（0=未启用，1~65535=启用）
    std::size_t min_weld_path_points{2};//焊接路径点的最小数量
    std::size_t max_weld_path_points{100};//焊接路径点的最大数量
    std::size_t expected_joint_count{6};//关节运动期望的关节轴数量（KUKA E6AXIS 支持 1~12）

    double max_ptp_speed_percent{100.0};//点位移动速度的最大百分比
    double max_joint_velocity_rad_s{3.14};//关节运动最大角速度（rad/s）
    double max_joint_acceleration_rad_s2{10.0};//关节运动最大角加速度（rad/s^2）
    double max_lin_speed_m_s{2.0};//线性移动速度的最大值（m/s）
    double max_lin_acceleration_m_s2{5.0};//线性移动加速度的最大值（m/s^2）
    double max_weld_speed_m_s{0.2};//焊接速度的最大值（m/s）

    double min_joint_rad{-6.283185307179586};
    double max_joint_rad{6.283185307179586};
    double min_x_mm{-3000.0};
    double max_x_mm{3000.0};
    double min_y_mm{-3000.0};
    double max_y_mm{3000.0};
    double min_z_mm{-1000.0};
    double max_z_mm{3000.0};
    double min_angle_deg{-180.0};
    double max_angle_deg{180.0};

    // 非空时强制要求 weld_data_ref 必须在白名单内（KA-T05）
    std::unordered_set<std::string> wdat_allowlist;
    // 允许读取的过程量通道名（WLD-024）
    std::unordered_set<std::string> allowed_measure_channels{"current", "voltage"};

    // 机械臂本体各轴（A1~A6）独立角度软限位（单位：deg）
    std::unordered_map<std::string, AxisRangeLimit> joint_axis_limits;
    // 外部附加轴（E1~E6）独立位置软限位（KUKA 原生单位：旋转轴 deg / 直线轴 mm）
    std::unordered_map<std::string, AxisRangeLimit> external_axis_limits;
};

// 已安装包 share/config/validator.json 的路径
std::string default_validator_config_path();

// 读取 validator.json：文件中未给出的字段保留 vali_config 的默认值。
// 文件缺失、解析失败、字段类型错误、未知字段或取值不合理时抛 utils::ConfigError。
vali_config load_validator_config(const std::string &config_path);

#endif  // CONFIG_VALIDATOR_CONFIG_H
