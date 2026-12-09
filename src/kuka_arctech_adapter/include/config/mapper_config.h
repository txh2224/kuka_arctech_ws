#ifndef CONFIG_MAPPER_CONFIG_H
#define CONFIG_MAPPER_CONFIG_H

// 这个头文件定义 config/mapper.json 的配置结构与加载入口，供 SemanticMapper 使用。

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>

// A组业务名称到KUKA内部编号/WDAT的映射配置（由 config/mapper.json 加载）
struct MapperConfig {
    std::string program_name_prefix{"AI_"};
    std::size_t max_program_name_length{24};
    uint32_t default_seam_id{1};

    std::unordered_map<std::string, int> tool_id_map{{"welding_torch_01", 1}};
    std::unordered_map<std::string, int> frame_id_map{{"base", 0}};
    std::unordered_map<std::string, std::string> recipe_wdat_map{
        {"WELD_PROGRAM_01", "WDAT_DEMO_01"},
        {"WELD_PROGRAM_02", "WDAT_DEMO_02"}};
    // 外部关节名（内部统一转小写键匹配）到 KUKA E6AXIS 轴名（A1~A6 / E1~E6）的映射表
    std::unordered_map<std::string, std::string> joint_axis_map{
        {"a1", "A1"},      {"a2", "A2"},      {"a3", "A3"},
        {"a4", "A4"},      {"a5", "A5"},      {"a6", "A6"},
        {"j1", "A1"},      {"j2", "A2"},      {"j3", "A3"},
        {"j4", "A4"},      {"j5", "A5"},      {"j6", "A6"},
        {"joint_1", "A1"}, {"joint_2", "A2"}, {"joint_3", "A3"},
        {"joint_4", "A4"}, {"joint_5", "A5"}, {"joint_6", "A6"},
        {"joint1", "A1"},  {"joint2", "A2"},  {"joint3", "A3"},
        {"joint4", "A4"},  {"joint5", "A5"},  {"joint6", "A6"}};
};

// 已安装包 share/config/mapper.json 的路径
std::string default_mapper_config_path();

// 读取 mapper.json：文件中给出的映射表整体替换默认表，未给出的字段保留默认值。
// 文件缺失、解析失败、字段类型错误、未知字段或映射项非法时抛 utils::ConfigError。
MapperConfig load_mapper_config(const std::string &config_path);

#endif  // CONFIG_MAPPER_CONFIG_H
