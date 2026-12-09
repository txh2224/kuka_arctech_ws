#ifndef ADAPTER_NODE_H
#define ADAPTER_NODE_H

// 这个头文件定义了 KUKA ArcTech 后端适配器的 ROS 2 组件节点（AdapterNode）及单槽位活动任务记录类，
// 对外暴露作业执行 Action、停机 Service 和状态广播 Topic，并串联整个编译执行流水线。

#include "common/error_code.h"
#include "common/status_constants.h"
#include "compiler/static_checker.h"
#include "compiler/template_engine.h"
#include "frontend/job_validator.h"
#include "frontend/semantic_mapper.h"
#include "runtime/krc_transport.h"
#include "runtime/program_executor.h"

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <atomic_adapter_interfaces/action/execute_backend_job.hpp>
#include <atomic_adapter_interfaces/msg/backend_status.hpp>
#include <atomic_adapter_interfaces/srv/stop_backend_job.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

namespace utils {
class DebugRecorder;
}

class active_job
{//从师兄那里学来的方法,这样可以直接记录当前正在执行的任务的uuid和job_id,方便后续的处理
public:
    active_job(const rclcpp_action::GoalUUID &uuid, const std::string &job_id)
        : uuid(uuid), job_id(job_id) {}
    ~active_job() = default;

    const rclcpp_action::GoalUUID uuid;
    const std::string job_id;
    std::atomic<bool> stop_requested{false};//标记是否请求停止
    std::atomic<bool> terminal{false};//标记是否已经终止
    std::atomic<bool> stop_failed{false};//标记是否因停机失败锁槽，需再次确认停机后释放
    std::atomic<uint8_t> stage{static_cast<uint8_t>(ExecutionStage::VALIDATING)};//记录当前任务所处流水线阶段

};

class AdapterNode : public rclcpp::Node 
{
public:
    //tmd这手册里的名字怎么起的这么长
    using ExecuteBackendJob = atomic_adapter_interfaces::action::ExecuteBackendJob;
    using ExecuteGoalHandle = rclcpp_action::ServerGoalHandle<ExecuteBackendJob>;
    using BackendStatus = atomic_adapter_interfaces::msg::BackendStatus;
    using StopBackendJob = atomic_adapter_interfaces::srv::StopBackendJob;
    explicit AdapterNode(const rclcpp::NodeOptions &options);
    ~AdapterNode() override;

    void execute_job(//执行任务的函数，需要单独开线程来执行，避免阻塞动作的回调线程
        std::shared_ptr<active_job> job,
        std::shared_ptr<ExecuteGoalHandle> goal_handle
    );

private:
    //下面是动作的三个回调函数
    rclcpp_action::GoalResponse goal_callback(
        const rclcpp_action::GoalUUID &,
        std::shared_ptr<const ExecuteBackendJob::Goal> goal);

    rclcpp_action::CancelResponse cancel_callback(std::shared_ptr<ExecuteGoalHandle>);

    void accepted_callback(std::shared_ptr<ExecuteGoalHandle> goal_handle);

    // 串联任务校验、语义映射、模板渲染、静态检查与控制器执行的扁平化流水线
    ExecutionOutcome run_job_pipeline(
        active_job &job,
        const std::shared_ptr<ExecuteGoalHandle> &goal_handle,
        ExecuteBackendJob::Result &result,
        ErrorCode &out_internal_error);

    ExecutionOutcome reject_job(
        const ExecuteBackendJob::Goal &goal,
        ErrorCode err,
        const std::string &error_message,
        ExecuteBackendJob::Result &result,
        ErrorCode &out_internal_error);

    ExecutionOutcome apply_execution_result(
        const ExecuteBackendJob::Goal &goal,
        const ExecutionResult &exec_res,
        const char *summary_label,
        ExecuteBackendJob::Result &result,
        ErrorCode &out_internal_error);

    // 创建被拒绝的结果JSON
    std::string make_rejected_result_json(
        const ExecuteBackendJob::Goal &goal,
        ErrorCode code,
        const std::string &message) const;
        
    FeedbackCallback make_feedback_callback(
        active_job &job,
        const std::shared_ptr<ExecuteGoalHandle> &goal_handle);

    void on_executor_feedback(
        active_job *job,
        std::shared_ptr<ExecuteGoalHandle> goal_handle,
        uint8_t stage,
        uint32_t current_index,
        float progress,
        const std::string &instruction_id,
        const std::string &message);

    void publish_feedback(//发布任务执行的反馈信息
        ExecuteGoalHandle &goal_handle,
        uint8_t stage,
        uint32_t current_index,
        float progress,
        const std::string &instruction_id,
        const std::string &message);

    void finish_action(
        ExecuteGoalHandle &goal_handle,
        const std::shared_ptr<ExecuteBackendJob::Result> &result,
        ExecutionOutcome outcome);

    //停止服务回调与周期状态发布
    void stop_job_callback(
        const std::shared_ptr<StopBackendJob::Request> request,
        std::shared_ptr<StopBackendJob::Response> response);

    void handle_stop_job(
        const StopBackendJob::Request &request,
        StopBackendJob::Response &response);

    void publish_status();
    void publish_idle_prompt();

    //成员变量

    vali_config validator_config_;//validator.json 配置，构造时加载一次，供 job_validator_ 与 static_checker_ 共用
    JobValidator job_validator_;//检查任务是否合法的对象
    SemanticMapper semantic_mapper_;//将Goal解析为IR的对象
    TemplateEngine template_engine_;//黄金模板实例化引擎
    StaticChecker static_checker_;//生成程序包静态检查与manifest生成器
    std::shared_ptr<IKrcTransport> transport_;//底层KRC通信抽象（支持mock/manual）
    ProgramExecutor program_executor_;//作业执行器
    std::unique_ptr<utils::DebugRecorder> debug_recorder_;//异步写入 debug/*.jsonl 的通信审计记录器

    //这里定义动作的Server指针
    rclcpp_action::Server<ExecuteBackendJob>::SharedPtr execute_action_;
    rclcpp::Publisher<BackendStatus>::SharedPtr status_pub_;
    rclcpp::Service<StopBackendJob>::SharedPtr stop_service_;
    rclcpp::TimerBase::SharedPtr status_timer_;
    rclcpp::TimerBase::SharedPtr idle_prompt_timer_;

    std::mutex mutex_; //保护共享资源的互斥锁

    std::shared_ptr<active_job> current_job_; //当前正在执行的任务
    bool waiting_line_active_{false}; //标记终端最后一行是否为单行等待提示
    uint8_t waiting_dot_index_{0}; //单行等待提示的省略号轮询索引（0..2）

    std::thread job_thread_; //执行任务的线程
};

#endif // ADAPTER_NODE_H
