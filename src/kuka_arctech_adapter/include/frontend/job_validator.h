#ifndef JOB_VALIDATOR_H
#define JOB_VALIDATOR_H

//我其实不是很理解为什么任务书要求把这个检查任务是否合法的函数单独分一个文件
//可能以后检查任务是否合法的逻辑会变得很复杂吧
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>

#include <atomic_adapter_interfaces/action/execute_backend_job.hpp>
#include "common/error_code.h"
#include "common/job_ir.h"
#include "config/validator_config.h"

class JobValidator {
public:
    // 配置由调用方加载（见 config/validator_config.h）；按路径构造只是便捷写法，配置非法时抛 utils::ConfigError
    explicit JobValidator(vali_config config) : config_(std::move(config)) {}
    JobValidator() : JobValidator(load_validator_config(default_validator_config_path())) {}
    explicit JobValidator(const std::string &config_path)
        : JobValidator(load_validator_config(config_path)) {}
    ~JobValidator() = default;

    //检查转成 IR 前所需的 Goal 基本字段
    ErrorCode validate(
        const atomic_adapter_interfaces::action::ExecuteBackendJob::Goal &goal,
        std::string &error_message) const;
    //检查 IR 内部字段是否合法
    ErrorCode validate_ir(
        const struct KukaArcTechJobIR &job_ir,
        std::string &error_message) const;

private:
    //检查程序名是否合法
    ErrorCode validate_program_name(
        const std::string &program_name,
        std::string &error_message) const;
    //检查位姿是否合法
    ErrorCode validate_pose(
        const KukaPose &pose,
        const std::string &label,
        std::string &error_message) const;

    //各原子步骤的参数校验
    ErrorCode validate_step_payload(
        const StepPayload &payload,
        std::string &error_message) const;
    ErrorCode validate_step(const MoveJointStep &step, std::string &error_message) const;
    ErrorCode validate_step(const MoveLinearStep &step, std::string &error_message) const;
    ErrorCode validate_step(const FollowPathStep &step, std::string &error_message) const;
    ErrorCode validate_step(const RecipeSelectStep &step, std::string &error_message) const;
    ErrorCode validate_step(const ArcStartStep &step, std::string &error_message) const;
    ErrorCode validate_step(const ArcStopStep &step, std::string &error_message) const;
    ErrorCode validate_step(const MeasureProcessStep &step, std::string &error_message) const;

    //多步序列的时序与工艺约束校验
    ErrorCode validate_sequence(
        const struct KukaArcTechJobIR &job_ir,
        std::string &error_message) const;

    //外部轴绑定版本、目标轴集合完整性与有效软限位校验（AX-T01~AX-T06）
    ErrorCode validate_step_external_axes(
        const struct KukaArcTechJobIR &job_ir,
        const JobStep &step,
        std::string &error_message) const;

    vali_config config_;
};

#endif // JOB_VALIDATOR_H
