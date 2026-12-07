#ifndef SEMANTIC_MAPPER_H
#define SEMANTIC_MAPPER_H

// 这个头文件定义了业务层到 KUKA 控制层的语义映射配置与映射器类（SemanticMapper），
// 负责将 A 组发来的 AtomicInstruction 序列解析并转换为内部统一 IR（KukaArcTechJobIR）。

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>

#include <atomic_adapter_interfaces/action/execute_backend_job.hpp>
#include <nlohmann/json_fwd.hpp>

#include "common/error_code.h"
#include "common/job_ir.h"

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

//语义映射器，负责将Goal中的原始数据打包为IR结构体
class SemanticMapper {
public:
    SemanticMapper();
    explicit SemanticMapper(const std::string &config_path);
    ~SemanticMapper() = default;

    //将 Goal 中的 AtomicInstruction[] 解析并映射为 KukaArcTechJobIR
    ErrorCode map(
        const atomic_adapter_interfaces::action::ExecuteBackendJob::Goal &goal,
        KukaArcTechJobIR &out_ir,
        std::string &error_message) const;

private:
    void read_config(const std::string &config_path);

    std::string make_program_name(const std::string &job_id) const;

    ErrorCode bind_tool_and_base(
        const std::string &tool_name,
        const std::string &frame_name,
        KukaArcTechJobIR &ir,
        std::string &error_message) const;

    ErrorCode bind_cartesian_context(
        const nlohmann::json &obj_json,
        KukaArcTechJobIR &ir,
        std::string &error_message) const;

    ErrorCode map_instruction_payload(
        const std::string &capability_id,
        const nlohmann::json &obj_json,
        const nlohmann::json &param_json,
        KukaArcTechJobIR &ir,
        StepPayload &out_payload,
        std::string &error_message) const;

    MapperConfig config_;
};

#endif // SEMANTIC_MAPPER_H
