#ifndef CONFIG_MAPPER_CONFIG_H
#define CONFIG_MAPPER_CONFIG_H

// 这个头文件定义 config/mapper.json 的配置结构与加载入口，供 SemanticMapper 使用。

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>

#include "common/job_ir.h"

// A组业务名称到KUKA内部编号/WDAT的映射配置（统一由 config/mapper.json 加载，不内置业务默认值）
struct MapperConfig {
    std::string program_name_prefix;
    // KRL 程序名最大长度（默认遵循 KUKA KSS 24 字符规范，AdapterNode 启动时统一由 validator.json 同步）
    std::size_t max_program_name_length{24};
    uint32_t default_seam_id{0};

    std::unordered_map<std::string, int> tool_id_map;
    std::unordered_map<std::string, int> frame_id_map;
    std::unordered_map<std::string, std::string> recipe_wdat_map;
    // 机械臂本体关节名（内部统一转小写键匹配）到 KUKA 本体轴名（A1~A6）的映射表
    std::unordered_map<std::string, std::string> joint_axis_map;

    // 外部轴绑定版本号（已配置外部轴时必须非空，用于与 A 组 constraint_json 核对）
    std::string external_axis_binding_version;
    // 外部轴逻辑名（保留原始大小写供结果回填）到 KUKA 外部物理轴（E1~E6）的一一映射
    std::unordered_map<std::string, std::string> external_joint_map;
    // KUKA 外部物理轴（E1~E6）到运动学与零偏参数的映射（须与 external_joint_map 严格配对）
    std::unordered_map<std::string, ExternalAxisSpec> external_axis_map;
};

// 已安装包 share/config/mapper.json 的路径
std::string default_mapper_config_path();

// 读取 mapper.json：基础标量与本体映射表均为必填，外部轴三项缺省时表示纯 6 轴模式。
// 文件缺失、解析失败、必填字段缺失、字段类型错误、未知字段或映射项非法时抛 utils::ConfigError。
MapperConfig load_mapper_config(const std::string &config_path);

#endif  // CONFIG_MAPPER_CONFIG_H
