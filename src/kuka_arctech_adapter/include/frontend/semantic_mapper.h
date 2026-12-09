#ifndef SEMANTIC_MAPPER_H
#define SEMANTIC_MAPPER_H

// 这个头文件定义了业务层到 KUKA 控制层的语义映射器类（SemanticMapper，配置结构见 config/mapper_config.h），
// 负责将 A 组发来的 AtomicInstruction 序列解析并转换为内部统一 IR（KukaArcTechJobIR）。

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>

#include <atomic_adapter_interfaces/action/execute_backend_job.hpp>
#include <nlohmann/json_fwd.hpp>

#include "common/error_code.h"
#include "common/job_ir.h"
#include "config/mapper_config.h"

//语义映射器，负责将Goal中的原始数据打包为IR结构体
class SemanticMapper {
public:
    // 配置由调用方加载（见 config/mapper_config.h）；按路径构造只是便捷写法，配置非法时抛 utils::ConfigError
    explicit SemanticMapper(MapperConfig config) : config_(std::move(config)) {}
    SemanticMapper() : SemanticMapper(load_mapper_config(default_mapper_config_path())) {}
    explicit SemanticMapper(const std::string &config_path)
        : SemanticMapper(load_mapper_config(config_path)) {}
    ~SemanticMapper() = default;

    //将 Goal 中的 AtomicInstruction[] 解析并映射为 KukaArcTechJobIR
    ErrorCode map(
        const atomic_adapter_interfaces::action::ExecuteBackendJob::Goal &goal,
        KukaArcTechJobIR &out_ir,
        std::string &error_message) const;

private:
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
