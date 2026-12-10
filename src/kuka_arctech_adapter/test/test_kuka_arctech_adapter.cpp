// 本文件为 kuka_arctech_adapter 的 GTest 单元测试套件，
// 覆盖 7 类指令映射与参数校验、黄金模板渲染与静态安全门、Mock/Manual 传输层与故障注入、
// 公共工具层（KRL 清洗校验 / 时间戳 / 路径解析）、DebugRecorder 审计日志及 AdapterNode 端到端流水线。

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "adapter_node.h"
#include "common/error_code.h"
#include "common/job_ir.h"
#include "common/status_constants.h"
#include "compiler/static_checker.h"
#include "compiler/template_engine.h"
#include "compiler/weld_recipe_loader.h"
#include "frontend/job_validator.h"
#include "frontend/semantic_mapper.h"
#include "runtime/manual_krc_transport.h"
#include "runtime/mock_krc_transport.h"
#include "runtime/program_executor.h"
#include "utils/json_config.h"
#include "utils/debug_recorder.h"
#include "utils/krl_utils.h"
#include "utils/package_path.h"
#include "utils/result_json.h"
#include "utils/time_utils.h"
#include "utils/wire_status.h"

namespace {

using ExecuteGoal = atomic_adapter_interfaces::action::ExecuteBackendJob::Goal;
using AtomicInst = atomic_adapter_interfaces::msg::AtomicInstruction;

AtomicInst make_joint_inst(
    const std::string &inst_id = "inst_j1",
    const std::string &joint_names_json = R"(["A1","A2","A3","A4","A5","A6"])",
    const std::string &target_rad_json = R"([0.1, -0.5, 1.0, 0.0, 0.5, 0.0])",
    double max_vel = 1.0,
    double max_acc = 5.0,
    uint32_t timeout_ms = 0,
    const std::string &constraint_json = "") {
    AtomicInst inst;
    inst.instruction_id = "ROB-010";
    inst.instance_id = inst_id;
    inst.capability_id = "robot.motion.move_joint";
    inst.object_json = R"({"robot_id":"kuka_01"})";
    inst.parameter_json =
        std::string(R"({"joint_names":)") + joint_names_json +
        R"(,"target_rad":)" + target_rad_json +
        R"(,"max_velocity_rad_s":)" + std::to_string(max_vel) +
        R"(,"max_acceleration_rad_s2":)" + std::to_string(max_acc) + "}";
    inst.constraint_json = constraint_json;
    inst.timeout_ms = timeout_ms;
    return inst;
}

AtomicInst make_linear_inst(const std::string &inst_id = "inst_l1", double acc = 2.5) {
    AtomicInst inst;
    inst.instruction_id = "ROB-011";
    inst.instance_id = inst_id;
    inst.capability_id = "robot.motion.move_linear";
    inst.object_json = R"({"tool_id":"welding_torch_01","frame_id":"base"})";
    inst.parameter_json =
        R"({"target_pose":{"position_m":[0.45,0.1,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0]},"speed_m_s":0.12,"acceleration_m_s2":)" +
        std::to_string(acc) + "}";
    return inst;
}

AtomicInst make_recipe_inst(const std::string &program_id = "WELD_PROGRAM_01") {
    AtomicInst inst;
    inst.instruction_id = "WLD-003";
    inst.instance_id = "inst_recipe";
    inst.capability_id = "welder.recipe.select";
    inst.object_json = R"({"object_id":"welder"})";
    inst.parameter_json = std::string(R"({"program_id":")") + program_id + R"("})";
    return inst;
}

AtomicInst make_arc_start_inst() {
    AtomicInst inst;
    inst.instruction_id = "WLD-015";
    inst.instance_id = "inst_arc_on";
    inst.capability_id = "welder.arc.start";
    inst.object_json = R"({"object_id":"welder"})";
    inst.parameter_json = R"({"start_profile_id":"START_01","lease_ms":5000})";
    return inst;
}

AtomicInst make_arc_stop_inst() {
    AtomicInst inst;
    inst.instruction_id = "WLD-016";
    inst.instance_id = "inst_arc_off";
    inst.capability_id = "welder.arc.stop";
    inst.object_json = R"({"object_id":"welder"})";
    inst.parameter_json = R"({"crater_profile_id":"CRATER_01"})";
    return inst;
}

AtomicInst make_measure_inst() {
    AtomicInst inst;
    inst.instruction_id = "WLD-024";
    inst.instance_id = "inst_measure";
    inst.capability_id = "welder.measure.get_process";
    inst.object_json = R"({"object_id":"welder"})";
    inst.parameter_json = R"({"channels":["current","voltage"]})";
    return inst;
}

ExecuteGoal make_goal(const std::string &job_id, bool dry_run = true) {
    ExecuteGoal g;
    g.job_id = job_id;
    g.trace_id = "trace_" + job_id;
    g.backend = "kuka_arctech";
    g.dry_run = dry_run;
    return g;
}

std::string templates_root_path() {
    return std::string(KUKA_TEST_SOURCE_DIR) + "/templates";
}

std::string validator_config_path() {
    return std::string(KUKA_TEST_SOURCE_DIR) + "/config/validator.json";
}

std::string mapper_config_path() {
    return std::string(KUKA_TEST_SOURCE_DIR) + "/config/mapper.json";
}

AtomicInst make_follow_path_inst(
    const std::string &waypoints_json,
    const std::string &inst_id = "inst_fp1",
    double speed_m_s = 0.01) {
    AtomicInst inst;
    inst.instruction_id = "ROB-015";
    inst.instance_id = inst_id;
    inst.capability_id = "robot.motion.follow_path";
    inst.object_json = R"({"tool_id":"welding_torch_01","frame_id":"base"})";
    inst.parameter_json =
        std::string(R"({"waypoints":)") + waypoints_json +
        R"(,"speed_m_s":)" + std::to_string(speed_m_s) + "}";
    return inst;
}

// 构造匹配默认 config/mapper.json（已启用 E1 + E2 与 mock-axis-binding-1.0）的 V2.10 运动指令
AtomicInst make_default_v210_joint_inst(
    const std::string &inst_id = "inst_j1",
    const std::string &extra_constraint_kv = "") {
    AtomicInst inst;
    inst.instruction_id = "ROB-010";
    inst.instance_id = inst_id;
    inst.capability_id = "robot.motion.move_joint";
    inst.object_json = R"({"robot_id":"kuka_01"})";
    inst.parameter_json =
        R"({"joint_names":["A1","A2","A3","A4","A5","A6"],)"
        R"("target_rad":[0.1,-0.5,1.0,0.0,0.5,0.0],)"
        R"("external_axes":[{"axis_id":"positioner_01.rotation","position":0.0},)"
        R"({"axis_id":"linear_track_01.translation","position":0.0}],)"
        R"("max_velocity_rad_s":1.0,"max_acceleration_rad_s2":5.0})";
    inst.constraint_json =
        std::string(R"({"external_axis_binding_version":"mock-axis-binding-1.0")") +
        extra_constraint_kv + "}";
    return inst;
}

AtomicInst make_default_v210_linear_inst(
    const std::string &inst_id = "inst_l1",
    double acc = 2.5) {
    AtomicInst inst;
    inst.instruction_id = "ROB-011";
    inst.instance_id = inst_id;
    inst.capability_id = "robot.motion.move_linear";
    inst.object_json = R"({"tool_id":"welding_torch_01","frame_id":"base"})";
    inst.parameter_json =
        R"({"target_pose":{"position_m":[0.45,0.1,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0]},)"
        R"("external_axes":[{"axis_id":"positioner_01.rotation","position":0.0},)"
        R"({"axis_id":"linear_track_01.translation","position":0.0}],)"
        R"("speed_m_s":0.12,"acceleration_m_s2":)" +
        std::to_string(acc) + "}";
    inst.constraint_json = R"({"external_axis_binding_version":"mock-axis-binding-1.0"})";
    return inst;
}

}  // namespace

// KA-T01: 合法单步与只读查询路径 + 约束 settle_duration_ms 透传
TEST(KukaArcTechAdapterTest, KA_T01_ValidMotionAndReadOnlyQuery) {
    JobValidator validator;
    SemanticMapper mapper;
    TemplateEngine engine(templates_root_path());
    StaticChecker checker(validator_config_path());

    // 1. 单步 ROB-010 带默认 E1/E2 外部轴与自定义 settle_duration_ms
    auto goal = make_goal("t01_joint", true);
    goal.instructions.push_back(
        make_default_v210_joint_inst("inst_j1", R"(,"settle_duration_ms":350)"));

    std::string err_msg;
    ASSERT_EQ(validator.validate(goal, err_msg), ErrorCode::OK) << err_msg;

    KukaArcTechJobIR ir;
    ASSERT_EQ(mapper.map(goal, ir, err_msg), ErrorCode::OK) << err_msg;
    ASSERT_EQ(validator.validate_ir(ir, err_msg), ErrorCode::OK) << err_msg;
    EXPECT_EQ(ir.steps[0].settle_duration_ms, 350u);

    ProgramPackage pkg;
    ASSERT_EQ(engine.render(ir, pkg, err_msg), ErrorCode::OK) << err_msg;
    ASSERT_EQ(checker.check_and_build_manifest(ir, "MOCK", pkg, err_msg), ErrorCode::OK) << err_msg;

    auto transport = std::make_shared<MockKrcTransport>();
    ProgramExecutor executor(transport, 10);
    std::atomic<bool> stop_flag{false};
    std::vector<float> progresses;
    const auto res = executor.execute(
        ir,
        stop_flag,
        [&](uint8_t, uint32_t, float p, const std::string &, const std::string &) {
            progresses.push_back(p);
        },
        &pkg);
    ASSERT_EQ(res.outcome, ExecutionOutcome::SUCCEEDED);
    ASSERT_EQ(res.error_code, ErrorCode::OK);

    // 验证进度单调非递减
    for (std::size_t i = 1; i < progresses.size(); ++i) {
        EXPECT_GE(progresses[i], progresses[i - 1]);
    }

    const auto doc = nlohmann::json::parse(res.result_json);
    ASSERT_EQ(doc.at("step_results").size(), 1u);
    EXPECT_EQ(doc.at("step_results")[0].at("evidence").at("settle_duration_ms").get<uint32_t>(), 350u);

    // 2. 纯只读测量 WLD-024 走查询路径
    auto q_goal = make_goal("t01_query", true);
    q_goal.instructions.push_back(make_measure_inst());
    KukaArcTechJobIR q_ir;
    ASSERT_EQ(mapper.map(q_goal, q_ir, err_msg), ErrorCode::OK) << err_msg;
    ASSERT_EQ(validator.validate_ir(q_ir, err_msg), ErrorCode::OK) << err_msg;
    EXPECT_TRUE(is_read_only_query_job(q_ir));

    std::vector<uint8_t> q_stages;
    const auto q_res = executor.execute(
        q_ir,
        stop_flag,
        [&](uint8_t stage, uint32_t, float, const std::string &, const std::string &) {
            q_stages.push_back(stage);
        },
        nullptr);
    ASSERT_EQ(q_res.outcome, ExecutionOutcome::SUCCEEDED);
    ASSERT_EQ(q_stages.size(), 1u);
    EXPECT_EQ(q_stages[0], static_cast<uint8_t>(ExecutionStage::WELDING));
    const auto q_doc = nlohmann::json::parse(q_res.result_json);
    EXPECT_TRUE(q_doc.value("query_only", false));
    ASSERT_EQ(q_doc.at("step_results").size(), 1u);
    EXPECT_EQ(q_doc.at("step_results")[0].at("state").get<std::string>(), "SUCCEEDED");
}

// KA-T02: 非法作业、非法 JSON、seam_id 超限（>65535）返回 KA_JOB_INVALID
TEST(KukaArcTechAdapterTest, KA_T02_InvalidJobAndSeamIdLimit) {
    JobValidator validator;
    SemanticMapper mapper;
    std::string err_msg;

    // 1. 非法 constraint_json
    auto bad_json_goal = make_goal("t02_bad_json", true);
    auto inst = make_joint_inst();
    inst.constraint_json = "{not_json";
    bad_json_goal.instructions.push_back(inst);
    KukaArcTechJobIR ir;
    EXPECT_EQ(mapper.map(bad_json_goal, ir, err_msg), ErrorCode::KA_JOB_INVALID);

    // 2. 缺少配方直接起弧
    auto no_recipe_goal = make_goal("t02_no_recipe", false);
    no_recipe_goal.instructions.push_back(make_arc_start_inst());
    no_recipe_goal.instructions.push_back(make_arc_stop_inst());
    ASSERT_EQ(mapper.map(no_recipe_goal, ir, err_msg), ErrorCode::OK);
    EXPECT_EQ(validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);

    // 3. seam_id > 65535 超出 KUKA ArcTech 3.8 上限
    auto seam_goal = make_goal("t02_seam_limit", false);
    seam_goal.instructions.push_back(make_recipe_inst());
    seam_goal.instructions.push_back(make_arc_start_inst());
    seam_goal.instructions.push_back(make_arc_stop_inst());
    ASSERT_EQ(mapper.map(seam_goal, ir, err_msg), ErrorCode::OK);
    ir.seam_id = 70000;
    EXPECT_EQ(validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);
}

// KA-T03: 模板缺失与未验证实焊模板在非 MOCK 模式下被拦截
TEST(KukaArcTechAdapterTest, KA_T03_TemplateNotFoundAndUnverifiedGate) {
    SemanticMapper mapper;
    StaticChecker checker(validator_config_path());
    std::string err_msg;

    auto goal = make_goal("t03_weld", false);
    goal.instructions.push_back(make_recipe_inst());
    goal.instructions.push_back(make_arc_start_inst());
    goal.instructions.push_back(make_linear_inst());
    goal.instructions.push_back(make_arc_stop_inst());

    KukaArcTechJobIR ir;
    ASSERT_EQ(mapper.map(goal, ir, err_msg), ErrorCode::OK);

    // 不存在的模板目录 -> KA_TEMPLATE_NOT_FOUND
    TemplateEngine missing_engine("/nonexistent/kuka_templates_dir");
    ProgramPackage pkg;
    EXPECT_EQ(missing_engine.render(ir, pkg, err_msg), ErrorCode::KA_TEMPLATE_NOT_FOUND);

    // 未验证模板（straight_weld verified_on_krc=false）在 MANUAL 模式下被拦截
    TemplateEngine engine(templates_root_path());
    ASSERT_EQ(engine.render(ir, pkg, err_msg), ErrorCode::OK) << err_msg;
    EXPECT_FALSE(pkg.template_verified_on_krc);
    EXPECT_EQ(checker.check_and_build_manifest(ir, "MANUAL", pkg, err_msg), ErrorCode::KA_STATIC_CHECK_FAILED);
    EXPECT_EQ(checker.check_and_build_manifest(ir, "MOCK", pkg, err_msg), ErrorCode::OK);
}

// KA-T04: TemplateEngine 遵守 joint_names 轴映射、请求加速度与无硬编码 XHOME
TEST(KukaArcTechAdapterTest, KA_T04_JointNamesMappingAndAcceleration) {
    SemanticMapper mapper;
    TemplateEngine engine(templates_root_path());
    std::string err_msg;

    // 乱序传入 joint_names：A6 在第一位（1.0 rad ≈ 57.296 deg），A1 在最后一位（0.0 rad）
    auto goal = make_goal("t04_axes", true);
    goal.instructions.push_back(make_joint_inst(
        "inst_j1",
        R"(["A6","A5","A4","A3","A2","A1"])",
        R"([1.0, 0.0, 0.0, 0.0, 0.0, 0.0])",
        1.57,
        5.0));
    goal.instructions.push_back(make_linear_inst("inst_l1", 2.5));

    KukaArcTechJobIR ir;
    ASSERT_EQ(mapper.map(goal, ir, err_msg), ErrorCode::OK) << err_msg;

    ProgramPackage pkg;
    ASSERT_EQ(engine.render(ir, pkg, err_msg), ErrorCode::OK) << err_msg;

    // 不应存在硬编码 XHOME
    EXPECT_EQ(pkg.src_content.find("XHOME"), std::string::npos);
    // A1 应为 0.000，A6 应为 57.296
    EXPECT_NE(pkg.dat_content.find("A1 0.000"), std::string::npos);
    EXPECT_NE(pkg.dat_content.find("A6 57.296"), std::string::npos);
    // 关节加速度 5.0 / 10.0 = 50.000%，直线加速度 2.5 / 5.0 = 50.000%
    EXPECT_NE(pkg.dat_content.find("ACC 50.000"), std::string::npos);
}

// KA-T05: StaticChecker 忽略注释并校验 ARCON/ARCOFF 成对顺序与 SHA-256
TEST(KukaArcTechAdapterTest, KA_T05_StaticCheckerOrderedArcCheckAndSha256) {
    StaticChecker checker(validator_config_path());
    std::string err_msg;

    KukaArcTechJobIR ir;
    ir.job_id = "t05";
    ir.trace_id = "trace_t05";
    ir.dry_run = false;

    ProgramPackage pkg;
    pkg.program_name = "AI_T05";
    pkg.template_id = "test@1.0";
    pkg.template_verified_on_krc = true;
    pkg.dat_content = "DEFDAT AI_T05\r\nENDDAT\r\n";

    // 先收弧后起弧 -> 即使数量相等也必须拦截（含混合大小写 Arc_On / Arc_Off）
    pkg.src_content = "DEF AI_T05( )\r\nARCOFF\r\nARCON\r\nEND\r\n";
    EXPECT_EQ(checker.check_and_build_manifest(ir, "MOCK", pkg, err_msg), ErrorCode::KA_STATIC_CHECK_FAILED);

    pkg.src_content =
        "DEF AI_T05( )\r\nArc_Off(1, AC_WDAT1)\r\n"
        "Arc_On(1, AS_WDAT1, ATBg_StartErrSetField[1], AW_WDAT1, WV_WDAT1, ATBg_WeldErrSetField[1], #StdArcOn, \"\")\r\n"
        "END\r\n";
    EXPECT_EQ(checker.check_and_build_manifest(ir, "MOCK", pkg, err_msg), ErrorCode::KA_STATIC_CHECK_FAILED);

    // 兼容 DEFDAT 双空格头，且成对 Arc_On / Arc_Off（含 #StdArcOn 枚举参数）通过检查
    pkg.dat_content = "DEFDAT  AI_T05\r\nENDDAT\r\n";
    pkg.src_content =
        "DEF AI_T05( )\r\n"
        "Arc_On(1, AS_WDAT1, ATBg_StartErrSetField[1], AW_WDAT1, WV_WDAT1, ATBg_WeldErrSetField[1], #StdArcOn, \"\")\r\n"
        "Arc_Off(1, AC_WDAT1)\r\n"
        "END\r\n";
    EXPECT_EQ(checker.check_and_build_manifest(ir, "MOCK", pkg, err_msg), ErrorCode::OK) << err_msg;

    // dry_run=true 时出现真实 Arc_On 必须拦截
    ir.dry_run = true;
    EXPECT_EQ(checker.check_and_build_manifest(ir, "MOCK", pkg, err_msg), ErrorCode::KA_STATIC_CHECK_FAILED);

    // 仅注释里出现 ARCON / Arc_On（dry_run=true）不应误判，且能正常生成 SHA-256
    pkg.src_content = "DEF AI_T05( )\r\n; comment ARCON Arc_On\r\nEND\r\n";
    ASSERT_EQ(checker.check_and_build_manifest(ir, "MOCK", pkg, err_msg), ErrorCode::OK) << err_msg;
    const auto manifest = nlohmann::json::parse(pkg.manifest_json);
    EXPECT_EQ(manifest.at("src_sha256").get<std::string>(), StaticChecker::sha256_hex(pkg.src_content));
    EXPECT_EQ(manifest.at("dat_sha256").get<std::string>(), StaticChecker::sha256_hex(pkg.dat_content));
}

// 实焊模板（straight_weld）Arc_On/Arc_Off、AS/AW/AC/WV_WDAT 结构与 JSON 配方热加载测试
TEST(KukaArcTechAdapterTest, StraightWeldTemplateAndDynamicRecipes) {
    namespace fs = std::filesystem;
    SemanticMapper mapper;
    StaticChecker checker(validator_config_path());
    std::string err_msg;

    // 1. 单焊缝实焊渲染：验证 5 条模板规则（INI、无双机 I/O、E1..E6=0.0、SPTP/SLIN 无 S/T、verified_on_krc=false）
    auto goal = make_goal("weld_single_seam", false);
    goal.instructions.push_back(make_joint_inst("inst_j1"));
    goal.instructions.push_back(make_recipe_inst("WELD_PROGRAM_01"));
    goal.instructions.push_back(make_arc_start_inst());
    goal.instructions.push_back(make_linear_inst("inst_weld_lin", 1.0));
    goal.instructions.push_back(make_arc_stop_inst());

    KukaArcTechJobIR ir;
    ASSERT_EQ(mapper.map(goal, ir, err_msg), ErrorCode::OK) << err_msg;

    TemplateEngine engine(templates_root_path());
    ProgramPackage pkg;
    ASSERT_EQ(engine.render(ir, pkg, err_msg), ErrorCode::OK) << err_msg;

    EXPECT_FALSE(pkg.template_verified_on_krc);
    EXPECT_NE(pkg.src_content.find(";FOLD INI;%{PE}"), std::string::npos);
    EXPECT_NE(pkg.src_content.find("BAS (#INITMOV,0 )"), std::string::npos);
    EXPECT_NE(
        pkg.src_content.find(
            "Arc_On(1, AS_WDAT1, ATBg_StartErrSetField[1], AW_WDAT1, WV_WDAT1, "
            "ATBg_WeldErrSetField[1], #StdArcOn, \"\")"),
        std::string::npos);
    EXPECT_NE(pkg.src_content.find("Arc_Off(1, AC_WDAT1)"), std::string::npos);
    EXPECT_EQ(pkg.src_content.find("WAIT FOR $IN"), std::string::npos);
    EXPECT_EQ(pkg.src_content.find("$OUT["), std::string::npos);
    EXPECT_NE(pkg.src_content.find("SPTP XJ1"), std::string::npos);
    EXPECT_NE(pkg.src_content.find("SLIN XP2"), std::string::npos);

    EXPECT_NE(pkg.dat_content.find(";FOLD EXTERNAL DECLARATIONS"), std::string::npos);
    EXPECT_NE(pkg.dat_content.find("DECL E6AXIS XJ1={"), std::string::npos);
    EXPECT_NE(pkg.dat_content.find("DECL E6POS XP2={"), std::string::npos);
    EXPECT_NE(pkg.dat_content.find(",E1 0.0,E2 0.0,E3 0.0,E4 0.0,E5 0.0,E6 0.0}"), std::string::npos);
    EXPECT_EQ(pkg.dat_content.find(",S "), std::string::npos);
    EXPECT_EQ(pkg.dat_content.find(",T "), std::string::npos);
    EXPECT_NE(
        pkg.dat_content.find(
            "DECL AS_WDAT AS_WDAT1={JobModeId 0, ParamSetId 1, Velocity 0.01, Channel1 150.0, Channel2 18.0}"),
        std::string::npos);
    EXPECT_NE(
        pkg.dat_content.find(
            "DECL AW_WDAT AW_WDAT1={JobModeId 0, ParamSetId 1, Velocity 0.01, Channel1 180.0, Channel2 22.0}"),
        std::string::npos);
    EXPECT_NE(
        pkg.dat_content.find(
            "DECL AC_WDAT AC_WDAT1={JobModeId 0, ParamSetId 1, CraterTime 0.5, Channel1 100.0, Channel2 15.0}"),
        std::string::npos);
    EXPECT_NE(
        pkg.dat_content.find(
            "DECL WV_WDAT WV_WDAT1={Pattern #Triangle, Length 3.0, Amplitude 2.0, Angle 0.0}"),
        std::string::npos);
    EXPECT_NE(pkg.dat_content.find("DECL ATBg_ErrSetField ATBg_StartErrSetField[1]"), std::string::npos);
    EXPECT_NE(pkg.dat_content.find("DECL ATBg_ErrSetField ATBg_WeldErrSetField[1]"), std::string::npos);

    EXPECT_EQ(checker.check_and_build_manifest(ir, "MOCK", pkg, err_msg), ErrorCode::OK) << err_msg;
    EXPECT_EQ(checker.check_and_build_manifest(ir, "MANUAL", pkg, err_msg), ErrorCode::KA_STATIC_CHECK_FAILED);

    // 2. 双焊缝 + 动态热修改 weld_recipes.json（无需重建 TemplateEngine，同时测试 start/crater 覆盖）
    const auto tmp_recipe_path =
        fs::temp_directory_path() /
        ("kuka_weld_recipes_test_" +
         std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".json");
    struct TempFileCleanup {
        fs::path path;
        ~TempFileCleanup() {
            std::error_code ec;
            fs::remove(path, ec);
        }
    } cleanup{tmp_recipe_path};

    {
        std::ofstream ofs(tmp_recipe_path);
        ofs << R"({
  "recipes": {
    "WDAT_DEMO_01": {
      "as_wdat": {"JobModeId": 0, "ParamSetId": 1, "Velocity": 0.012, "Channel1": 155.0, "Channel2": 18.5},
      "aw_wdat": {"JobModeId": 0, "ParamSetId": 1, "Velocity": 0.012, "Channel1": 185.0, "Channel2": 22.5},
      "ac_wdat": {"JobModeId": 0, "ParamSetId": 1, "CraterTime": 0.6, "Channel1": 105.0, "Channel2": 15.5},
      "wv_wdat": {"Pattern": "#Triangle", "Length": 3.5, "Amplitude": 2.2, "Angle": 0.0}
    },
    "WDAT_DEMO_02": {
      "as_wdat": {"JobModeId": 0, "ParamSetId": 2, "Velocity": 0.009, "Channel1": 175.0, "Channel2": 19.5},
      "aw_wdat": {"JobModeId": 0, "ParamSetId": 2, "Velocity": 0.009, "Channel1": 215.0, "Channel2": 24.5},
      "ac_wdat": {"JobModeId": 0, "ParamSetId": 2, "CraterTime": 0.9, "Channel1": 125.0, "Channel2": 16.5},
      "wv_wdat": {"Pattern": "#Sinus", "Length": 4.0, "Amplitude": 2.5, "Angle": 15.0}
    }
  },
  "start_profile_overrides": {
    "START_01": {"JobModeId": 0, "ParamSetId": 9, "Velocity": 0.015, "Channel1": 199.0, "Channel2": 21.0}
  },
  "crater_profile_overrides": {
    "CRATER_01": {"JobModeId": 0, "ParamSetId": 8, "CraterTime": 0.75, "Channel1": 95.0, "Channel2": 14.5}
  }
})";
    }

    auto two_seam_goal = make_goal("weld_two_seams", false);
    two_seam_goal.instructions.push_back(make_recipe_inst("WELD_PROGRAM_01"));
    two_seam_goal.instructions.push_back(make_arc_start_inst());
    two_seam_goal.instructions.push_back(make_linear_inst("inst_l1", 1.0));
    two_seam_goal.instructions.push_back(make_arc_stop_inst());
    auto recipe2 = make_recipe_inst("WELD_PROGRAM_02");
    recipe2.instance_id = "inst_recipe_2";
    two_seam_goal.instructions.push_back(recipe2);
    auto arc_on2 = make_arc_start_inst();
    arc_on2.instance_id = "inst_arc_on_2";
    arc_on2.parameter_json = R"({"start_profile_id":"NO_OVERRIDE","lease_ms":5000})";
    two_seam_goal.instructions.push_back(arc_on2);
    two_seam_goal.instructions.push_back(make_linear_inst("inst_l2", 1.0));
    auto arc_off2 = make_arc_stop_inst();
    arc_off2.instance_id = "inst_arc_off_2";
    arc_off2.parameter_json = R"({"crater_profile_id":"NO_OVERRIDE"})";
    two_seam_goal.instructions.push_back(arc_off2);

    KukaArcTechJobIR two_ir;
    ASSERT_EQ(mapper.map(two_seam_goal, two_ir, err_msg), ErrorCode::OK) << err_msg;

    TemplateEngine custom_engine(templates_root_path(), tmp_recipe_path.string());
    ProgramPackage two_pkg;
    ASSERT_EQ(custom_engine.render(two_ir, two_pkg, err_msg), ErrorCode::OK) << err_msg;
    EXPECT_NE(two_pkg.src_content.find("Arc_On(1, AS_WDAT1, ATBg_StartErrSetField[1]"), std::string::npos);
    EXPECT_NE(two_pkg.src_content.find("Arc_On(1, AS_WDAT2, ATBg_StartErrSetField[2]"), std::string::npos);
    EXPECT_NE(two_pkg.src_content.find("Arc_Off(1, AC_WDAT2)"), std::string::npos);
    // Seam 1 命中 START_01 / CRATER_01 覆盖，Seam 2 使用 WDAT_DEMO_02 默认参数组
    EXPECT_NE(
        two_pkg.dat_content.find(
            "DECL AS_WDAT AS_WDAT1={JobModeId 0, ParamSetId 9, Velocity 0.015, Channel1 199.0, Channel2 21.0}"),
        std::string::npos);
    EXPECT_NE(
        two_pkg.dat_content.find(
            "DECL AC_WDAT AC_WDAT1={JobModeId 0, ParamSetId 8, CraterTime 0.75, Channel1 95.0, Channel2 14.5}"),
        std::string::npos);
    EXPECT_NE(
        two_pkg.dat_content.find(
            "DECL WV_WDAT WV_WDAT2={Pattern #Sinus, Length 4.0, Amplitude 2.5, Angle 15.0}"),
        std::string::npos);
    EXPECT_NE(two_pkg.dat_content.find("DECL ATBg_ErrSetField ATBg_StartErrSetField[2]"), std::string::npos);
    EXPECT_NE(two_pkg.dat_content.find("DECL ATBg_ErrSetField ATBg_WeldErrSetField[2]"), std::string::npos);
    EXPECT_EQ(checker.check_and_build_manifest(two_ir, "MOCK", two_pkg, err_msg), ErrorCode::OK) << err_msg;

    // 3. 原地修改 JSON 配置文件，同一 custom_engine 立即生效；删除配方时报错 KA_TEMPLATE_RENDER_FAILED
    {
        std::ofstream ofs(tmp_recipe_path, std::ios::trunc);
        ofs << R"({"recipes": {}})";
    }
    EXPECT_EQ(custom_engine.render(two_ir, two_pkg, err_msg), ErrorCode::KA_TEMPLATE_RENDER_FAILED);
}

// KA-T06: 焊缝许可被拒绝 -> KA_SEAM_PERMISSION_TIMEOUT
TEST(KukaArcTechAdapterTest, KA_T06_SeamPermissionDenied) {
    SemanticMapper mapper;
    std::string err_msg;

    auto goal = make_goal("t06_seam", false);
    goal.instructions.push_back(make_recipe_inst());
    goal.instructions.push_back(make_arc_start_inst());
    goal.instructions.push_back(make_arc_stop_inst());

    KukaArcTechJobIR ir;
    ASSERT_EQ(mapper.map(goal, ir, err_msg), ErrorCode::OK);

    MockTransportOptions opts;
    opts.deny_seam_permission = true;
    auto transport = std::make_shared<MockKrcTransport>(opts);
    ProgramExecutor executor(transport, 10);
    std::atomic<bool> stop_flag{false};

    const auto res = executor.execute(ir, stop_flag, nullptr, nullptr);
    EXPECT_EQ(res.outcome, ExecutionOutcome::FAILED);
    EXPECT_EQ(res.error_code, ErrorCode::KA_SEAM_PERMISSION_TIMEOUT);
    const auto doc = nlohmann::json::parse(res.result_json);
    EXPECT_EQ(doc.at("step_results").size(), 3u);
}

// KA-T07: ArcTech 故障注入 -> KA_ARCTECH_FAULT 并保留原始故障码
TEST(KukaArcTechAdapterTest, KA_T07_ArcTechFaultEvidence) {
    SemanticMapper mapper;
    std::string err_msg;

    auto goal = make_goal("t07_fault", true);
    goal.instructions.push_back(make_joint_inst());

    KukaArcTechJobIR ir;
    ASSERT_EQ(mapper.map(goal, ir, err_msg), ErrorCode::OK);

    MockTransportOptions opts;
    opts.injected_fault_code = "ARC_10134";
    opts.injected_fault_message = "Arc ignition lost";
    auto transport = std::make_shared<MockKrcTransport>(opts);
    ProgramExecutor executor(transport, 10);
    std::atomic<bool> stop_flag{false};

    const auto res = executor.execute(ir, stop_flag, nullptr, nullptr);
    EXPECT_EQ(res.outcome, ExecutionOutcome::FAILED);
    EXPECT_EQ(res.error_code, ErrorCode::KA_ARCTECH_FAULT);
    EXPECT_NE(res.result_json.find("ARC_10134"), std::string::npos);
}

// KA-T08: 单步 timeout_ms 超时触发停机 -> KA_PROGRAM_TIMEOUT
TEST(KukaArcTechAdapterTest, KA_T08_StepTimeoutTriggersStop) {
    SemanticMapper mapper;
    std::string err_msg;

    auto goal = make_goal("t08_timeout", true);
    goal.instructions.push_back(make_joint_inst(
        "inst_j1",
        R"(["A1","A2","A3","A4","A5","A6"])",
        R"([0.1,-0.5,1.0,0.0,0.5,0.0])",
        1.0,
        5.0,
        25));  // timeout_ms = 25ms，而单步模拟耗时 120ms

    KukaArcTechJobIR ir;
    ASSERT_EQ(mapper.map(goal, ir, err_msg), ErrorCode::OK);

    auto transport = std::make_shared<MockKrcTransport>();
    ProgramExecutor executor(transport, 120);
    std::atomic<bool> stop_flag{false};

    const auto res = executor.execute(ir, stop_flag, nullptr, nullptr);
    EXPECT_EQ(res.outcome, ExecutionOutcome::FAILED);
    EXPECT_EQ(res.error_code, ErrorCode::KA_PROGRAM_TIMEOUT);
    EXPECT_NE(res.message.find("执行超过 25ms"), std::string::npos);
    EXPECT_EQ(res.message.find("timeout_ms="), std::string::npos);
}

TEST(KukaArcTechAdapterTest, StepTimeoutCrossedDuringFinalWaitTriggersStop) {
    auto goal = make_goal("timeout_final_wait");
    auto timed_step = make_joint_inst("inst_timeout");
    timed_step.timeout_ms = 5;
    goal.instructions.push_back(timed_step);
    goal.instructions.push_back(make_joint_inst("inst_remaining"));

    SemanticMapper mapper;
    KukaArcTechJobIR ir;
    std::string error_message;
    ASSERT_EQ(mapper.map(goal, ir, error_message), ErrorCode::OK) << error_message;

    auto transport = std::make_shared<MockKrcTransport>();
    // 单步模拟耗时小于 10 ms 的轮询间隔，超时发生在唯一一次等待期间。
    ProgramExecutor executor(transport, 9);
    std::atomic<bool> stop_flag{false};
    const auto result = executor.execute(ir, stop_flag, nullptr);

    EXPECT_EQ(result.outcome, ExecutionOutcome::FAILED);
    EXPECT_EQ(result.error_code, ErrorCode::KA_PROGRAM_TIMEOUT);
    EXPECT_EQ(transport->read_status().program_state, "STOPPED");

    const auto doc = nlohmann::json::parse(result.result_json);
    EXPECT_TRUE(doc.at("stop_confirmed").get<bool>());
    EXPECT_EQ(doc.at("evidence").at("backend_error_code").get<std::string>(), "KA_PROGRAM_TIMEOUT");
    const auto &steps = doc.at("step_results");
    ASSERT_EQ(steps.size(), 2u);
    EXPECT_EQ(steps[0].at("state").get<std::string>(), "FAILED");
    EXPECT_EQ(steps[0].at("error_code").get<std::string>(), "B_TIMEOUT");
    EXPECT_EQ(
        steps[0].at("evidence").at("backend_error_code").get<std::string>(),
        "KA_PROGRAM_TIMEOUT");
    EXPECT_EQ(steps[1].at("instance_id").get<std::string>(), "inst_remaining");
    EXPECT_EQ(steps[1].at("state").get<std::string>(), "NOT_EXECUTED");
    EXPECT_TRUE(steps[1].at("evidence").at("not_started").get<bool>());
}

// KA-T09: 停机确认、停机失败归并 KA_STOP_FAILED、Manual 模式语义与原子落盘
TEST(KukaArcTechAdapterTest, KA_T09_StopFailedNormalizationAndManualSemantics) {
    SemanticMapper mapper;
    TemplateEngine engine(templates_root_path());
    StaticChecker checker(validator_config_path());
    std::string err_msg;

    auto goal = make_goal("t09_stop", true);
    goal.instructions.push_back(make_joint_inst("inst_1"));
    goal.instructions.push_back(make_joint_inst("inst_2"));

    KukaArcTechJobIR ir;
    ASSERT_EQ(mapper.map(goal, ir, err_msg), ErrorCode::OK);

    // 1. 停机期间断连（stop_program 返回 KA_KRC_UNREACHABLE）也必须归并为 KA_STOP_FAILED 触发锁槽
    auto transport = std::make_shared<MockKrcTransport>();
    ProgramExecutor executor(transport, 80);
    std::atomic<bool> stop_flag{false};

    std::thread stopper([&]() {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        MockTransportOptions disconn;
        disconn.reachable = false;
        transport->set_options(disconn);
        stop_flag.store(true);
    });
    const auto stop_res = executor.execute(ir, stop_flag, nullptr, nullptr);
    stopper.join();

    EXPECT_EQ(stop_res.outcome, ExecutionOutcome::FAILED);
    EXPECT_EQ(stop_res.error_code, ErrorCode::KA_STOP_FAILED);

    // 2. Manual 模式：controller_connected=false、ABORTED+KA_PROGRAM_START_FAILED、产物落盘
    const auto export_root =
        std::filesystem::temp_directory_path() / "kuka_arctech_gtest_manual_export";
    std::filesystem::remove_all(export_root);

    ProgramPackage pkg;
    ASSERT_EQ(engine.render(ir, pkg, err_msg), ErrorCode::OK);
    ASSERT_EQ(checker.check_and_build_manifest(ir, "MANUAL", pkg, err_msg), ErrorCode::OK);

    auto manual_transport = std::make_shared<ManualKrcTransport>(export_root.string());
    EXPECT_FALSE(manual_transport->read_status().controller_connected);
    EXPECT_FALSE(manual_transport->probe().connected);
    EXPECT_FALSE(manual_transport->read_status().controller_connected);

    ProgramExecutor manual_exec(manual_transport, 10);
    std::atomic<bool> no_stop{false};
    const auto m_res = manual_exec.execute(ir, no_stop, nullptr, &pkg);
    EXPECT_EQ(m_res.outcome, ExecutionOutcome::FAILED);
    EXPECT_EQ(m_res.error_code, ErrorCode::KA_PROGRAM_START_FAILED);
    const auto m_doc = nlohmann::json::parse(m_res.result_json);
    EXPECT_EQ(m_doc.at("mode").get<std::string>(), "DRY_RUN");
    ASSERT_EQ(m_doc.at("step_results").size(), 2u);
    EXPECT_EQ(m_doc.at("step_results")[0].at("state").get<std::string>(), "NOT_EXECUTED");
    EXPECT_EQ(
        m_doc.at("step_results")[0].at("evidence").at("mode").get<std::string>(),
        "DRY_RUN");
    EXPECT_EQ(
        m_doc.at("step_results")[0].at("evidence").at("transport_mode").get<std::string>(),
        "MANUAL");
    EXPECT_FALSE(m_doc.at("step_results")[0].at("evidence").at("simulated").get<bool>());
    EXPECT_TRUE(m_doc.at("step_results")[0].at("evidence").at("not_started").get<bool>());
    EXPECT_EQ(
        m_doc.at("step_results")[0].at("evidence").at("adapter_state").get<std::string>(),
        "WAITING_OPERATOR");
    EXPECT_TRUE(std::filesystem::exists(export_root / pkg.program_name / (pkg.program_name + ".src")));
    EXPECT_TRUE(std::filesystem::exists(export_root / pkg.program_name / (pkg.program_name + ".dat")));
    EXPECT_TRUE(std::filesystem::exists(export_root / pkg.program_name / "artifact_manifest.json"));

    std::filesystem::remove_all(export_root);
}

TEST(KukaArcTechAdapterTest, DebugRecorderCapturesTrafficAndDeduplicatesStatus) {
    namespace fs = std::filesystem;
    using ExecuteBackendJob = atomic_adapter_interfaces::action::ExecuteBackendJob;
    using StopBackendJob = atomic_adapter_interfaces::srv::StopBackendJob;

    const auto directory = fs::temp_directory_path() /
        ("kuka_arctech_debug_test_" +
         std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ASSERT_TRUE(fs::create_directory(directory));
    struct TempDirectory {
        fs::path path;
        ~TempDirectory() {
            std::error_code error;
            fs::remove_all(path, error);
        }
    };
    const TempDirectory cleanup{directory};

    constexpr auto node_name = "adapter_debug_test";
    rclcpp_action::GoalUUID uuid{};
    uuid.front() = 0x12;
    uuid.back() = 0xab;

    auto goal = make_goal("job_debug");
    auto &instruction = goal.instructions.emplace_back(make_joint_inst("inst_debug"));
    instruction.schema_version = "1.0";
    instruction.correlation_id = "correlation_debug";
    instruction.target_device = "robot_01";
    instruction.action = "MoveJoint";
    instruction.constraint_json = "{\n  \"settle_duration_ms\": 200\n}";
    instruction.safety_json = R"({ "policy_id": "approved" })";
    instruction.result_contract_json = R"({ "completion_condition": "target_reached" })";
    instruction.timeout_ms = 1000;
    instruction.priority = 5;
    instruction.failure_policy = "ABORT_ON_FAILURE";

    ExecuteBackendJob::Feedback feedback;
    feedback.stage = 3;
    feedback.current_index = 0;
    feedback.progress = 0.5f;
    feedback.current_instruction_id = instruction.instruction_id;
    feedback.message = "Running";

    StopBackendJob::Request stop;
    stop.job_id = goal.job_id;
    StopBackendJob::Response stop_response;
    stop_response.accepted = true;
    stop_response.message = "Stop requested";

    ExecuteBackendJob::Result result;
    result.success = false;
    result.backend_job_id = "b_job_debug";
    result.artifact_manifest_json = R"({ "program_name": "AI_JOB_DEBUG" })";
    result.result_json = R"({ "step_results": [] })";
    result.message = "Canceled";

    atomic_adapter_interfaces::msg::BackendStatus status;
    status.backend = goal.backend;
    status.current_job_id = goal.job_id;
    status.controller_connected = true;
    status.program_state = "RUNNING";
    status.stamp.sec = 10;
    status.stamp.nanosec = 250;

    fs::path record_path;
    {
        utils::DebugRecorder recorder(directory.string(), node_name);
        record_path = recorder.path();
        EXPECT_EQ(record_path.parent_path(), directory);
        recorder.record_goal(uuid, goal, true, "Accepted");
        recorder.record_feedback(uuid, goal, feedback);
        recorder.record_cancel(uuid, goal, true);
        recorder.record_stop_request(stop);
        recorder.record_stop_response(stop, stop_response);
        recorder.record_result(uuid, goal, result, "CANCELED");
        recorder.record_status(status);
        ++status.stamp.sec;
        recorder.record_status(status);
        status.program_state = "STOPPED";
        recorder.record_status(status);
    }

    std::ifstream file(record_path);
    ASSERT_TRUE(file.is_open());
    std::vector<nlohmann::json> events;
    std::vector<std::string> event_names;
    for (std::string line; std::getline(file, line);) {
        const auto &event = events.emplace_back(nlohmann::json::parse(line, nullptr, false));
        ASSERT_TRUE(event.is_object()) << line;
        event_names.push_back(event.at("event").get<std::string>());
        EXPECT_EQ(event.at("node"), node_name);
        EXPECT_FALSE(event.at("timestamp").get<std::string>().empty());
    }

    const std::vector<std::string> expected_events{
        "action_goal", "action_feedback", "action_cancel", "stop_request",
        "stop_response", "action_result", "backend_status", "backend_status"};
    ASSERT_EQ(event_names, expected_events);

    for (const auto index : {0, 1, 2, 5}) {
        EXPECT_EQ(events[index].at("goal_uuid"), rclcpp_action::to_string(uuid));
        EXPECT_EQ(events[index].at("job_id"), goal.job_id);
        EXPECT_EQ(events[index].at("trace_id"), goal.trace_id);
    }

    const auto &goal_event = events[0];
    EXPECT_EQ(goal_event.at("accepted"), true);
    EXPECT_EQ(goal_event.at("reason"), "Accepted");
    EXPECT_EQ(goal_event.at("backend"), goal.backend);
    EXPECT_EQ(goal_event.at("dry_run"), goal.dry_run);
    const auto &instructions = goal_event.at("instructions");
    ASSERT_EQ(instructions.size(), 1u);
    const nlohmann::json expected_instruction{
        {"schema_version", instruction.schema_version}, {"instruction_id", instruction.instruction_id},
        {"instance_id", instruction.instance_id}, {"correlation_id", instruction.correlation_id},
        {"target_device", instruction.target_device}, {"capability_id", instruction.capability_id},
        {"action", instruction.action}, {"object_json", instruction.object_json},
        {"parameter_json", instruction.parameter_json}, {"constraint_json", instruction.constraint_json},
        {"safety_json", instruction.safety_json}, {"result_contract_json", instruction.result_contract_json},
        {"timeout_ms", instruction.timeout_ms}, {"priority", instruction.priority},
        {"failure_policy", instruction.failure_policy},
    };
    for (const auto &[field, value] : expected_instruction.items()) {
        EXPECT_EQ(instructions.front().at(field), value) << field;
    }

    EXPECT_EQ(events[1].at("stage"), feedback.stage);
    EXPECT_EQ(events[1].at("current_index"), feedback.current_index);
    EXPECT_EQ(events[1].at("progress"), feedback.progress);
    EXPECT_EQ(events[1].at("current_instruction_id"), instruction.instruction_id);
    EXPECT_EQ(events[1].at("message"), feedback.message);
    EXPECT_EQ(events[2].at("accepted"), true);
    EXPECT_EQ(events[3].at("job_id"), stop.job_id);
    EXPECT_EQ(events[4].at("job_id"), stop.job_id);
    EXPECT_EQ(events[4].at("accepted"), stop_response.accepted);
    EXPECT_EQ(events[4].at("message"), stop_response.message);
    EXPECT_EQ(events[5].at("success"), result.success);
    EXPECT_EQ(events[5].at("action_state"), "CANCELED");
    EXPECT_EQ(events[5].at("error_code"), result.error_code);
    EXPECT_EQ(events[5].at("message"), result.message);
    EXPECT_EQ(events[5].at("backend_job_id"), result.backend_job_id);
    EXPECT_EQ(events[5].at("artifact_manifest_json"), result.artifact_manifest_json);
    EXPECT_EQ(events[5].at("result_json"), result.result_json);
    EXPECT_EQ(events[6].at("stamp").at("sec"), 10);
    EXPECT_EQ(events[6].at("stamp").at("nanosec"), 250);
    EXPECT_EQ(events[6].at("backend"), goal.backend);
    EXPECT_EQ(events[6].at("controller_connected"), status.controller_connected);
    EXPECT_EQ(events[6].at("current_job_id"), goal.job_id);
    EXPECT_EQ(events[6].at("program_state"), "RUNNING");
    EXPECT_EQ(events[7].at("stamp").at("sec"), 11);
    EXPECT_EQ(events[7].at("program_state"), "STOPPED");
}

// 公共工具层单测：KRL 名称/枚举校验、注释清洗、CRLF/实数格式化、UTC 时间戳与包路径回退
TEST(KukaArcTechAdapterTest, SharedUtilsKrlTimeAndPackagePath) {
    EXPECT_EQ(utils::check_krl_program_name("", 24), utils::KrlNameError::EMPTY);
    EXPECT_EQ(
        utils::check_krl_program_name("AI_THIS_PROGRAM_NAME_IS_TOO_LONG_25", 24),
        utils::KrlNameError::TOO_LONG);
    EXPECT_EQ(utils::check_krl_program_name("1BAD_START", 24), utils::KrlNameError::NON_ALPHA_START);
    EXPECT_EQ(utils::check_krl_program_name("_BAD_START", 24), utils::KrlNameError::NON_ALPHA_START);
    EXPECT_EQ(utils::check_krl_program_name("AI-BAD", 24), utils::KrlNameError::INVALID_CHAR);
    EXPECT_EQ(utils::check_krl_program_name("AI_GOOD_01", 24), utils::KrlNameError::OK);
    EXPECT_TRUE(utils::is_valid_krl_program_name("AI_GOOD_01", 24));

    EXPECT_TRUE(utils::is_valid_krl_enum_literal("#Triangle"));
    EXPECT_TRUE(utils::is_valid_krl_enum_literal("#StdArcOn"));
    EXPECT_FALSE(utils::is_valid_krl_enum_literal("Triangle"));
    EXPECT_FALSE(utils::is_valid_krl_enum_literal("#"));
    EXPECT_FALSE(utils::is_valid_krl_enum_literal("#1Bad"));
    EXPECT_FALSE(utils::is_valid_krl_enum_literal("#Bad;Inject"));

    EXPECT_EQ(utils::sanitize_krl_comment_field("line1\r\nArc_On\nSLIN"), "line1  Arc_On SLIN");
    EXPECT_EQ(utils::strip_krl_comment("  DEF AI_TEST( ) ; trailing comment \r\n"), "DEF AI_TEST( )");
    EXPECT_EQ(utils::to_crlf("A\nB\r\nC\rD\n"), "A\r\nB\r\nCD\r\n");
    EXPECT_EQ(utils::format_krl_real(-1e-15), "0.0");
    EXPECT_EQ(utils::format_krl_real(0.015), "0.015");
    EXPECT_EQ(utils::format_krl_real(199.0), "199.0");

    const auto epoch = std::chrono::system_clock::time_point{};
    EXPECT_EQ(utils::format_utc_iso8601(epoch), "1970-01-01T00:00:00.000Z");
    EXPECT_EQ(
        utils::format_utc_iso8601(epoch + std::chrono::milliseconds(1045)),
        "1970-01-01T00:00:01.045Z");
    const std::string now_iso = utils::utc_now_iso8601();
    EXPECT_EQ(now_iso.size(), 24u);
    EXPECT_EQ(now_iso.back(), 'Z');

    const auto fallback =
        utils::resolve_package_share_path("config/nonexistent.json", "nonexistent_pkg_xyz_123");
    EXPECT_EQ(fallback, std::filesystem::path("config/nonexistent.json"));
}

// KRL 注释换行防注入、焊缝起收弧渲染配对与 weld_recipes.json 非法枚举拦截测试
TEST(KukaArcTechAdapterTest, CommentNewlineSanitizationAndWeldRecipeValidation) {
    namespace fs = std::filesystem;
    TemplateEngine engine(templates_root_path());
    StaticChecker checker(validator_config_path());
    std::string err_msg;

    // 1. dry_run=true 时向元信息和步骤字段注入 \r\n 与伪造 Arc_On / SLIN 指令，渲染后不得逃逸出注释行
    KukaArcTechJobIR ir;
    ir.job_id = "job_inject\r\nSLIN XP99";
    ir.trace_id = "trace\nArc_On(1, AS_WDAT1)";
    ir.program_name = "AI_INJECT_SAFE";
    ir.dry_run = true;

    JobStep s_joint;
    s_joint.index = 0;
    s_joint.instruction_id = "ROB-010\nArc_On";
    s_joint.instance_id = "inst_j\r\nSLIN XP99";
    MoveJointStep j_payload;
    j_payload.joint_names = {"A1", "A2", "A3", "A4", "A5", "A6"};
    j_payload.target_rad = {0.0, -0.5, 1.0, 0.0, 0.5, 0.0};
    j_payload.max_velocity_rad_s = 1.0;
    j_payload.max_acceleration_rad_s2 = 5.0;
    s_joint.payload = j_payload;
    ir.steps.push_back(s_joint);

    JobStep s_arc_on;
    s_arc_on.index = 1;
    s_arc_on.instruction_id = "WLD-015";
    s_arc_on.instance_id = "inst_on";
    s_arc_on.payload = ArcStartStep{"START_01\r\nArc_On(1, AS_WDAT1)", 5000};
    ir.steps.push_back(s_arc_on);

    JobStep s_arc_off;
    s_arc_off.index = 2;
    s_arc_off.instruction_id = "WLD-016";
    s_arc_off.instance_id = "inst_off";
    s_arc_off.payload = ArcStopStep{"CRATER_01\nSLIN XP99"};
    ir.steps.push_back(s_arc_off);

    JobStep s_meas;
    s_meas.index = 3;
    s_meas.instruction_id = "WLD-024";
    s_meas.instance_id = "inst_meas";
    s_meas.payload = MeasureProcessStep{{"current\nSLIN XP99", "voltage"}};
    ir.steps.push_back(s_meas);

    ProgramPackage pkg;
    ASSERT_EQ(engine.render(ir, pkg, err_msg), ErrorCode::OK) << err_msg;
    ASSERT_EQ(checker.check_and_build_manifest(ir, "MOCK", pkg, err_msg), ErrorCode::OK) << err_msg;

    std::istringstream iss(pkg.src_content);
    for (std::string line; std::getline(iss, line);) {
        const std::string code = utils::strip_krl_comment(line);
        EXPECT_EQ(code.find("XP99"), std::string::npos) << code;
    }

    // 2. 实焊渲染阶段对未闭合/嵌套/孤立起收弧的防御校验
    KukaArcTechJobIR bad_weld_ir;
    bad_weld_ir.job_id = "bad_weld";
    bad_weld_ir.trace_id = "trace_bad_weld";
    bad_weld_ir.program_name = "AI_BAD_WELD";
    bad_weld_ir.dry_run = false;

    JobStep s_recipe;
    s_recipe.index = 0;
    s_recipe.instruction_id = "WLD-003";
    s_recipe.instance_id = "r1";
    s_recipe.payload = RecipeSelectStep{"WELD_PROGRAM_01", "WDAT_DEMO_01"};

    JobStep s_real_on;
    s_real_on.index = 1;
    s_real_on.instruction_id = "WLD-015";
    s_real_on.instance_id = "on1";
    s_real_on.payload = ArcStartStep{"START_01", 5000};

    JobStep s_real_off;
    s_real_off.index = 2;
    s_real_off.instruction_id = "WLD-016";
    s_real_off.instance_id = "off1";
    s_real_off.payload = ArcStopStep{"CRATER_01"};

    // 仅有引弧缺少收弧 -> KA_TEMPLATE_RENDER_FAILED
    bad_weld_ir.steps = {s_recipe, s_real_on};
    EXPECT_EQ(engine.render(bad_weld_ir, pkg, err_msg), ErrorCode::KA_TEMPLATE_RENDER_FAILED);

    // 嵌套引弧 -> KA_TEMPLATE_RENDER_FAILED
    bad_weld_ir.steps = {s_recipe, s_real_on, s_real_on, s_real_off};
    EXPECT_EQ(engine.render(bad_weld_ir, pkg, err_msg), ErrorCode::KA_TEMPLATE_RENDER_FAILED);

    // 无前置引弧直接收弧 -> KA_TEMPLATE_RENDER_FAILED
    bad_weld_ir.steps = {s_recipe, s_real_off};
    EXPECT_EQ(engine.render(bad_weld_ir, pkg, err_msg), ErrorCode::KA_TEMPLATE_RENDER_FAILED);

    // 3. weld_recipes.json 中非法 Pattern 枚举字面量拦截
    const fs::path bad_recipe_path =
        fs::temp_directory_path() / "kuka_test_bad_weld_recipes.json";
    struct TempFileGuard {
        fs::path p;
        ~TempFileGuard() {
            std::error_code ec;
            fs::remove(p, ec);
        }
    } guard{bad_recipe_path};

    {
        std::ofstream ofs(bad_recipe_path, std::ios::trunc);
        ofs << R"({
  "recipes": {
    "WDAT_DEMO_01": {
      "as_wdat": {"JobModeId": 0, "ParamSetId": 1, "Velocity": 0.01, "Channel1": 150.0, "Channel2": 18.0},
      "aw_wdat": {"JobModeId": 0, "ParamSetId": 1, "Velocity": 0.01, "Channel1": 180.0, "Channel2": 20.0},
      "ac_wdat": {"JobModeId": 0, "ParamSetId": 1, "CraterTime": 0.5, "Channel1": 100.0, "Channel2": 15.0},
      "wv_wdat": {"Pattern": "TriangleWithoutHash", "Length": 3.0, "Amplitude": 2.0, "Angle": 0.0}
    }
  }
})";
    }
    WeldRecipesConfig loaded_cfg;
    EXPECT_FALSE(load_weld_recipes_config(bad_recipe_path, loaded_cfg, err_msg));
}

// 步骤故障或焊缝许可失败后若停机也失败，统一升级为 KA_STOP_FAILED 并保留复合证据
TEST(KukaArcTechAdapterTest, StepFailureStopFailedNormalization) {
    SemanticMapper mapper;
    std::string err_msg;

    // 1. ArcTech 故障 + 停机失败 -> KA_STOP_FAILED
    auto fault_goal = make_goal("fault_and_stop_fail", true);
    fault_goal.instructions.push_back(make_joint_inst("inst_1"));
    fault_goal.instructions.push_back(make_joint_inst("inst_2"));
    KukaArcTechJobIR fault_ir;
    ASSERT_EQ(mapper.map(fault_goal, fault_ir, err_msg), ErrorCode::OK);

    MockTransportOptions fault_opts;
    fault_opts.injected_fault_code = "ARC_10134";
    fault_opts.injected_fault_message = "Arc ignition lost";
    fault_opts.fail_stop = true;
    auto fault_transport = std::make_shared<MockKrcTransport>(fault_opts);
    ProgramExecutor fault_exec(fault_transport, 10);
    std::atomic<bool> stop_flag{false};

    const auto fault_res = fault_exec.execute(fault_ir, stop_flag, nullptr, nullptr);
    EXPECT_EQ(fault_res.outcome, ExecutionOutcome::FAILED);
    EXPECT_EQ(fault_res.error_code, ErrorCode::KA_STOP_FAILED);
    const auto fault_doc = nlohmann::json::parse(fault_res.result_json);
    EXPECT_FALSE(fault_doc.at("stop_confirmed").get<bool>());
    ASSERT_EQ(fault_doc.at("step_results").size(), 2u);
    EXPECT_EQ(fault_doc.at("step_results")[0].at("state").get<std::string>(), "FAILED");
    EXPECT_EQ(fault_doc.at("step_results")[0].at("error_code").get<std::string>(), "B_DEVICE_FAULT");
    EXPECT_EQ(
        fault_doc.at("step_results")[0].at("evidence").at("backend_error_code").get<std::string>(),
        "KA_STOP_FAILED");
    EXPECT_EQ(fault_doc.at("step_results")[1].at("state").get<std::string>(), "NOT_EXECUTED");
    EXPECT_TRUE(fault_doc.at("step_results")[1].at("evidence").at("not_started").get<bool>());
    EXPECT_EQ(
        fault_doc.at("evidence").at("backend_error_code").get<std::string>(),
        "KA_STOP_FAILED");
    const std::string raw_ev = fault_doc.at("evidence").at("raw").get<std::string>();
    EXPECT_NE(raw_ev.find("ARC_10134"), std::string::npos);
    EXPECT_NE(raw_ev.find("stop_failed="), std::string::npos);

    // 2. 焊缝许可拒绝 + 停机失败 -> KA_STOP_FAILED
    auto seam_goal = make_goal("seam_and_stop_fail", false);
    seam_goal.instructions.push_back(make_recipe_inst());
    seam_goal.instructions.push_back(make_arc_start_inst());
    seam_goal.instructions.push_back(make_arc_stop_inst());
    KukaArcTechJobIR seam_ir;
    ASSERT_EQ(mapper.map(seam_goal, seam_ir, err_msg), ErrorCode::OK);

    MockTransportOptions seam_opts;
    seam_opts.deny_seam_permission = true;
    seam_opts.fail_stop = true;
    auto seam_transport = std::make_shared<MockKrcTransport>(seam_opts);
    ProgramExecutor seam_exec(seam_transport, 10);

    const auto seam_res = seam_exec.execute(seam_ir, stop_flag, nullptr, nullptr);
    EXPECT_EQ(seam_res.outcome, ExecutionOutcome::FAILED);
    EXPECT_EQ(seam_res.error_code, ErrorCode::KA_STOP_FAILED);
    const auto seam_doc = nlohmann::json::parse(seam_res.result_json);
    EXPECT_FALSE(seam_doc.at("stop_confirmed").get<bool>());
    ASSERT_EQ(seam_doc.at("step_results").size(), 3u);
    EXPECT_EQ(seam_doc.at("step_results")[1].at("error_code").get<std::string>(), "B_DEVICE_FAULT");
    EXPECT_EQ(
        seam_doc.at("step_results")[1].at("evidence").at("backend_error_code").get<std::string>(),
        "KA_STOP_FAILED");
    EXPECT_EQ(seam_doc.at("step_results")[2].at("state").get<std::string>(), "NOT_EXECUTED");
    EXPECT_TRUE(seam_doc.at("step_results")[2].at("evidence").at("not_started").get<bool>());
    EXPECT_EQ(
        seam_doc.at("evidence").at("backend_error_code").get<std::string>(),
        "KA_STOP_FAILED");
    EXPECT_NE(
        seam_doc.at("evidence").at("raw").get<std::string>().find("seam_permission_denied"),
        std::string::npos);

    // 3. 未接入真实采集的 TransportMode::VERIFIED 拦截（禁止回退到模拟输出）
    class StubVerifiedTransport : public MockKrcTransport {
    public:
        TransportMode mode() const override { return TransportMode::VERIFIED; }
    };
    EXPECT_EQ(fault_transport->mode(), TransportMode::MOCK);
    auto verified_stub = std::make_shared<StubVerifiedTransport>();
    EXPECT_EQ(verified_stub->mode(), TransportMode::VERIFIED);
    EXPECT_EQ(verified_stub->mode_name(), "VERIFIED");

    ProgramExecutor verified_exec(verified_stub, 10);
    const auto verified_res = verified_exec.execute(fault_ir, stop_flag, nullptr, nullptr);
    EXPECT_EQ(verified_res.outcome, ExecutionOutcome::FAILED);
    EXPECT_EQ(verified_res.error_code, ErrorCode::KA_PROGRAM_START_FAILED);
    const auto verified_doc = nlohmann::json::parse(verified_res.result_json);
    EXPECT_EQ(verified_doc.at("mode").get<std::string>(), "DRY_RUN");
    ASSERT_EQ(verified_doc.at("step_results").size(), 2u);
    EXPECT_EQ(verified_doc.at("step_results")[0].at("state").get<std::string>(), "NOT_EXECUTED");
    EXPECT_EQ(verified_doc.at("step_results")[1].at("state").get<std::string>(), "NOT_EXECUTED");
    EXPECT_TRUE(verified_doc.at("step_results")[0].at("evidence").at("not_started").get<bool>());
    EXPECT_TRUE(verified_doc.at("step_results")[1].at("evidence").at("not_started").get<bool>());
}

// AdapterNode 扁平化流水线端到端单测：覆盖非法拒绝、只读查询直通与运动作业执行
TEST(KukaArcTechAdapterTest, AdapterNodePipelineEndToEnd) {
    struct RclcppSession {
        bool initialized_here{false};
        RclcppSession() {
            if (!rclcpp::ok()) {
                rclcpp::init(0, nullptr);
                initialized_here = true;
            }
        }
        ~RclcppSession() {
            if (initialized_here && rclcpp::ok()) {
                rclcpp::shutdown();
            }
        }
    } session;

    rclcpp::NodeOptions opts;
    opts.append_parameter_override("transport_mode", "mock");
    opts.append_parameter_override("templates_dir", templates_root_path());
    opts.append_parameter_override("debug_dir", "");

    auto adapter = std::make_shared<AdapterNode>(opts);
    EXPECT_EQ(adapter->get_parameter("status_period_ms").as_int(), 200);
    EXPECT_EQ(adapter->get_parameter("idle_prompt_period_ms").as_int(), 500);

    // 非法 status_period_ms（<= 0）在节点构造期快速失败拦截
    {
        rclcpp::NodeOptions bad_period_opts = opts;
        bad_period_opts.append_parameter_override("status_period_ms", 0);
        EXPECT_THROW(std::make_shared<AdapterNode>(bad_period_opts), std::invalid_argument);
    }

    auto client_node = std::make_shared<rclcpp::Node>("test_adapter_client");
    auto action_client = rclcpp_action::create_client<AdapterNode::ExecuteBackendJob>(
        client_node, "/adapter/kuka_arctech/execute_job");

    rclcpp::executors::MultiThreadedExecutor exec;
    exec.add_node(adapter);
    exec.add_node(client_node);
    std::thread spin_thread([&]() { exec.spin(); });

    struct SpinGuard {
        rclcpp::executors::MultiThreadedExecutor &exec;
        std::thread &thread;
        ~SpinGuard() {
            exec.cancel();
            if (thread.joinable()) {
                thread.join();
            }
        }
    } spin_guard{exec, spin_thread};

    ASSERT_TRUE(action_client->wait_for_action_server(std::chrono::seconds(5)));

    auto send_and_wait = [&](const ExecuteGoal &goal) {
        auto gh_future = action_client->async_send_goal(goal);
        EXPECT_EQ(gh_future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
        auto gh = gh_future.get();
        EXPECT_NE(gh, nullptr);
        auto res_future = action_client->async_get_result(gh);
        EXPECT_EQ(res_future.wait_for(std::chrono::seconds(10)), std::future_status::ready);
        return res_future.get();
    };

    // 1. 外层字段非法（backend 不匹配）-> ABORTED + B_INVALID_INSTRUCTION + evidence 保留 KA_JOB_INVALID
    auto invalid_goal = make_goal("node_invalid_backend", true);
    invalid_goal.backend = "unsupported_backend";
    invalid_goal.instructions.push_back(make_joint_inst("inst_bad"));
    const auto invalid_res = send_and_wait(invalid_goal);
    EXPECT_EQ(invalid_res.code, rclcpp_action::ResultCode::ABORTED);
    EXPECT_FALSE(invalid_res.result->success);
    EXPECT_EQ(invalid_res.result->error_code, "B_INVALID_INSTRUCTION");
    const auto invalid_doc = nlohmann::json::parse(invalid_res.result->result_json);
    EXPECT_EQ(
        invalid_doc.at("evidence").at("backend_error_code").get<std::string>(),
        "KA_JOB_INVALID");
    ASSERT_EQ(invalid_doc.at("step_results").size(), 1u);
    EXPECT_EQ(
        invalid_doc.at("step_results")[0].at("error_code").get<std::string>(),
        "B_INVALID_INSTRUCTION");
    EXPECT_EQ(
        invalid_doc.at("step_results")[0].at("evidence").at("backend_error_code").get<std::string>(),
        "KA_JOB_INVALID");

    // 2. 纯只读测量查询作业（WLD-024）-> SUCCEEDED 且跳过模板渲染
    auto query_goal = make_goal("node_query_only", true);
    query_goal.instructions.push_back(make_measure_inst());
    const auto query_res = send_and_wait(query_goal);
    EXPECT_EQ(query_res.code, rclcpp_action::ResultCode::SUCCEEDED);
    EXPECT_TRUE(query_res.result->success);
    EXPECT_TRUE(query_res.result->error_code.empty());
    EXPECT_EQ(query_res.result->artifact_manifest_json, "{}");
    EXPECT_TRUE(
        nlohmann::json::parse(query_res.result->result_json).value("query_only", false));

    // 3. 标准运动作业 -> SUCCEEDED + 生成完整 SHA-256 清单与逐步结果
    auto motion_goal = make_goal("node_motion_ok", true);
    motion_goal.instructions.push_back(make_default_v210_joint_inst("inst_m1"));
    motion_goal.instructions.push_back(make_default_v210_linear_inst("inst_m2"));
    const auto motion_res = send_and_wait(motion_goal);
    EXPECT_EQ(motion_res.code, rclcpp_action::ResultCode::SUCCEEDED);
    EXPECT_TRUE(motion_res.result->success);
    EXPECT_TRUE(motion_res.result->error_code.empty());
    const auto manifest = nlohmann::json::parse(motion_res.result->artifact_manifest_json);
    EXPECT_FALSE(manifest.at("src_sha256").get<std::string>().empty());
    EXPECT_FALSE(manifest.at("dat_sha256").get<std::string>().empty());
    EXPECT_EQ(
        nlohmann::json::parse(motion_res.result->result_json).at("step_results").size(), 2u);
}

// 显式配置路径注入、validator.json 共享加载与 ROB-010 轴名早拦截单测
TEST(KukaArcTechAdapterTest, ExplicitConfigPathsAndEarlyJointAxisValidation) {
    namespace fs = std::filesystem;
    const fs::path tmp_dir =
        fs::temp_directory_path() / ("kuka_cfg_test_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(tmp_dir);
    struct TempDirCleanup {
        fs::path dir;
        ~TempDirCleanup() {
            std::error_code ec;
            fs::remove_all(dir, ec);
        }
    } cleanup{tmp_dir};

    const fs::path custom_mapper_path = tmp_dir / "custom_mapper.json";
    {
        std::ofstream ofs(custom_mapper_path, std::ios::trunc);
        ofs << R"({
            "program_name_prefix": "RB2_",
            "default_seam_id": 12,
            "tool_id_map": {"torch_custom": 7},
            "frame_id_map": {"table_custom": 9},
            "recipe_wdat_map": {"WELD_CUSTOM_99": "WDAT_CUSTOM_99"},
            "joint_axis_map": {
                "a1": "A1", "j2": "A2", "A3": "A3",
                "joint4": "A4", "j5": "A5", "joint_6": "A6"
            }
        })";
    }

    const fs::path custom_validator_path = tmp_dir / "custom_validator.json";
    {
        std::ofstream ofs(custom_validator_path, std::ios::trunc);
        ofs << R"({
            "max_program_name_length": 12,
            "max_joint_velocity_rad_s": 0.5,
            "wdat_allowlist": ["WDAT_CUSTOM_99"]
        })";
    }

    SemanticMapper custom_mapper(custom_mapper_path.string());
    JobValidator custom_validator(custom_validator_path.string());
    StaticChecker custom_checker(custom_validator_path.string());

    std::string err_msg;
    auto goal = make_goal("cfg01", true);
    auto lin = make_linear_inst("inst_l_cfg", 1.0);
    lin.object_json = R"({"tool_id":"torch_custom","frame_id":"table_custom"})";
    goal.instructions.push_back(make_joint_inst(
        "inst_j_cfg",
        R"(["joint_6","j5","joint4","A3","J2","a1"])",
        R"([0.1, 0.0, 0.0, 0.0, 0.0, -0.1])",
        0.4,
        2.0));
    goal.instructions.push_back(lin);

    KukaArcTechJobIR ir;
    ASSERT_EQ(custom_mapper.map(goal, ir, err_msg), ErrorCode::OK) << err_msg;
    EXPECT_EQ(ir.program_name, "RB2_CFG01");
    EXPECT_EQ(ir.tool_id, 7);
    EXPECT_EQ(ir.base_id, 9);
    EXPECT_EQ(custom_validator.validate_ir(ir, err_msg), ErrorCode::OK) << err_msg;

    // 速度超过 custom_validator.json 的 0.5 rad/s -> KA_JOB_INVALID
    std::get<MoveJointStep>(ir.steps[0].payload).max_velocity_rad_s = 0.8;
    EXPECT_EQ(custom_validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);
    std::get<MoveJointStep>(ir.steps[0].payload).max_velocity_rad_s = 0.4;

    // StaticChecker 共享读取 max_program_name_length=12 与 wdat_allowlist
    ProgramPackage pkg;
    pkg.program_name = "RB2_NAME_TOO_LONG";
    pkg.template_id = "test@1.0";
    pkg.template_verified_on_krc = true;
    pkg.src_content = "DEF RB2_NAME_TOO_LONG()\r\nEND\r\n";
    pkg.dat_content = "DEFDAT RB2_NAME_TOO_LONG\r\nENDDAT\r\n";
    EXPECT_EQ(
        custom_checker.check_and_build_manifest(ir, "MOCK", pkg, err_msg),
        ErrorCode::KA_STATIC_CHECK_FAILED);

    // ROB-010 非法关节名（A7）与重复映射（A1 + joint_1）在 JobValidator 阶段提前拦截为 KA_JOB_INVALID
    JobValidator default_validator(validator_config_path());
    std::get<MoveJointStep>(ir.steps[0].payload).joint_names =
        {"A1", "A2", "A3", "A4", "A5", "A7"};
    EXPECT_EQ(default_validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);

    std::get<MoveJointStep>(ir.steps[0].payload).joint_names =
        {"A1", "joint_1", "A3", "A4", "A5", "A6"};
    EXPECT_EQ(default_validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);
}

// AdapterNode 相对 ROS 名称与多机器人命名空间隔离单测
TEST(KukaArcTechAdapterTest, AdapterNodeRelativeNamespaceSupport) {
    struct RclcppSession {
        bool initialized_here{false};
        RclcppSession() {
            if (!rclcpp::ok()) {
                rclcpp::init(0, nullptr);
                initialized_here = true;
            }
        }
        ~RclcppSession() {
            if (initialized_here && rclcpp::ok()) {
                rclcpp::shutdown();
            }
        }
    } session;

    rclcpp::NodeOptions opts;
    opts.arguments({"--ros-args", "-r", "__ns:=/robot1"});
    opts.append_parameter_override("transport_mode", "mock");
    opts.append_parameter_override("templates_dir", templates_root_path());
    opts.append_parameter_override("validator_config_path", validator_config_path());
    opts.append_parameter_override("debug_dir", "");

    auto adapter = std::make_shared<AdapterNode>(opts);
    auto client_node = std::make_shared<rclcpp::Node>("test_ns_adapter_client");
    auto action_client = rclcpp_action::create_client<AdapterNode::ExecuteBackendJob>(
        client_node, "/robot1/adapter/kuka_arctech/execute_job");
    auto stop_client = client_node->create_client<AdapterNode::StopBackendJob>(
        "/robot1/adapter/kuka_arctech/stop_job");

    struct ExecutorRunner {
        rclcpp::executors::MultiThreadedExecutor exec;
        std::thread thread;
        static void run(rclcpp::executors::MultiThreadedExecutor *executor) {
            executor->spin();
        }
        void start() {
            thread = std::thread(&ExecutorRunner::run, &exec);
        }
        ~ExecutorRunner() {
            exec.cancel();
            if (thread.joinable()) {
                thread.join();
            }
        }
    } runner;

    runner.exec.add_node(adapter);
    runner.exec.add_node(client_node);
    runner.start();

    ASSERT_TRUE(action_client->wait_for_action_server(std::chrono::seconds(5)));
    ASSERT_TRUE(stop_client->wait_for_service(std::chrono::seconds(5)));

    auto goal = make_goal("ns_robot1_job", true);
    goal.instructions.push_back(make_default_v210_joint_inst("inst_ns_1"));
    auto gh_future = action_client->async_send_goal(goal);
    ASSERT_EQ(gh_future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
    auto gh = gh_future.get();
    ASSERT_NE(gh, nullptr);
    auto res_future = action_client->async_get_result(gh);
    ASSERT_EQ(res_future.wait_for(std::chrono::seconds(10)), std::future_status::ready);
    const auto wrapped = res_future.get();
    EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::SUCCEEDED);
    EXPECT_TRUE(wrapped.result->success);

    // 验证取消作业时 Action Result 对外返回 B_CANCELLED，且步骤 error_code 保持空字符串
    auto cancel_goal = make_goal("ns_robot1_cancel_job", true);
    for (int idx = 0; idx < 10; ++idx) {
        cancel_goal.instructions.push_back(
            make_default_v210_joint_inst("inst_cancel_" + std::to_string(idx)));
    }
    auto cancel_gh_future = action_client->async_send_goal(cancel_goal);
    ASSERT_EQ(cancel_gh_future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
    auto cancel_gh = cancel_gh_future.get();
    ASSERT_NE(cancel_gh, nullptr);
    auto cancel_req_future = action_client->async_cancel_goal(cancel_gh);
    ASSERT_EQ(cancel_req_future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
    auto cancel_res_future = action_client->async_get_result(cancel_gh);
    ASSERT_EQ(cancel_res_future.wait_for(std::chrono::seconds(10)), std::future_status::ready);
    const auto cancel_wrapped = cancel_res_future.get();
    EXPECT_EQ(cancel_wrapped.code, rclcpp_action::ResultCode::CANCELED);
    EXPECT_FALSE(cancel_wrapped.result->success);
    EXPECT_EQ(cancel_wrapped.result->error_code, "B_CANCELLED");
}

// A2B-4 #1/#2：validator.json 最小路径点数/期望关节数、mapper.json 关节轴名映射及 JSON 注释支持单测
TEST(KukaArcTechAdapterTest, ConfigurablePathPointsJointMappingAndJsonComments) {
    namespace fs = std::filesystem;
    const fs::path tmp_dir =
        fs::temp_directory_path() /
        ("kuka_a2b4_test_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(tmp_dir);
    struct TempDirCleanup {
        fs::path dir;
        ~TempDirCleanup() {
            std::error_code ec;
            fs::remove_all(dir, ec);
        }
    } cleanup{tmp_dir};

    // 1. 默认 config/validator.json（min_weld_path_points=2, expected_joint_count=6）与 config/mapper.json（启用 E1+E2）加载校验
    SemanticMapper default_mapper(mapper_config_path());
    JobValidator default_validator(validator_config_path());
    std::string err_msg;

    const std::string one_wp_json =
        R"([{"position_m":[0.55,0.10,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0],)"
        R"("external_axes":[{"axis_id":"positioner_01.rotation","position":0.0},)"
        R"({"axis_id":"linear_track_01.translation","position":0.0}]}])";
    const std::string two_wp_json =
        R"([{"position_m":[0.45,0.10,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0],)"
        R"("external_axes":[{"axis_id":"positioner_01.rotation","position":0.0},)"
        R"({"axis_id":"linear_track_01.translation","position":0.0}]},)"
        R"({"position_m":[0.55,0.10,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0],)"
        R"("external_axes":[{"axis_id":"positioner_01.rotation","position":0.1},)"
        R"({"axis_id":"linear_track_01.translation","position":0.2}]}])";

    auto one_pt_goal = make_goal("a2b4_one_pt", true);
    auto one_pt_inst = make_follow_path_inst(one_wp_json);
    one_pt_inst.constraint_json = R"({"external_axis_binding_version":"mock-axis-binding-1.0"})";
    one_pt_goal.instructions.push_back(one_pt_inst);
    KukaArcTechJobIR ir;
    ASSERT_EQ(default_mapper.map(one_pt_goal, ir, err_msg), ErrorCode::OK) << err_msg;
    EXPECT_EQ(default_validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);

    auto two_pt_goal = make_goal("a2b4_two_pt", true);
    auto two_pt_inst = make_follow_path_inst(two_wp_json);
    two_pt_inst.constraint_json = R"({"external_axis_binding_version":"mock-axis-binding-1.0"})";
    two_pt_goal.instructions.push_back(two_pt_inst);
    ASSERT_EQ(default_mapper.map(two_pt_goal, ir, err_msg), ErrorCode::OK) << err_msg;
    EXPECT_EQ(default_validator.validate_ir(ir, err_msg), ErrorCode::OK) << err_msg;

    // 2. 带 // 与 /* */ 注释以及 _comment_* 字段的自定义 JSON：
    //    自定义本体 URDF 关节名、外部轴双表配置，以及逐轴角度软限位
    const fs::path commented_mapper_path = tmp_dir / "commented_mapper.json";
    {
        std::ofstream ofs(commented_mapper_path, std::ios::trunc);
        ofs << R"({
            // 自定义业务关节名到 KUKA 本体轴 A1~A6 的映射 + 外部轴双表配置
            "_comment_joints": "仅开放自定义轴名，屏蔽默认 joint_1",
            "program_name_prefix": "AI_",
            "default_seam_id": 1,
            "tool_id_map": {"_comment": "焊枪映射", "welding_torch_01": 1},
            "frame_id_map": {"base": 0},
            "recipe_wdat_map": {"WELD_PROGRAM_01": "WDAT_DEMO_01"},
            "joint_axis_map": {
                "_comment_inner": "6 本体轴",
                "kr8_axis_1": "A1",
                "kr8_axis_2": "A2",
                "kr8_axis_3": "A3",
                "kr8_axis_4": "A4",
                "kr8_axis_5": "A5",
                "kr8_axis_6": "A6"
            },
            "external_axis_binding_version": "cell01-binding-1.0",
            "external_joint_map": {
                "_comment_ext": "变位机旋转轴",
                "pos_table_1": "e1"
            },
            "external_axis_map": {
                "e1": {
                    "_comment_spec": "KUKA 侧零偏单位 deg",
                    "type": "revolute",
                    "direction": -1,
                    "offset": 15.0
                }
            }
        })";
    }
    const fs::path commented_validator_path = tmp_dir / "commented_validator.json";
    {
        std::ofstream ofs(commented_validator_path, std::ios::trunc);
        ofs << R"({
            /* 允许单终点 follow_path 并配置本体逐轴角度软限位 */
            "_comment_limits": "测试 JSONC 注释与逐轴软限位",
            "min_weld_path_points": 1,
            "max_weld_path_points": 50,
            "expected_joint_count": 6,
            "joint_axis_limits": {
                "A2": { "min": -185.0, "max": 65.0 },
                "A6": { "min": -350.0, "max": 350.0 }
            },
            "external_axis_limits": {
                "e1": { "min": -180.0, "max": 180.0 }
            }
        })";
    }

    const MapperConfig loaded_commented_mapper = load_mapper_config(commented_mapper_path.string());
    ASSERT_EQ(loaded_commented_mapper.external_joint_map.at("pos_table_1"), "E1");
    ASSERT_EQ(loaded_commented_mapper.external_axis_map.at("E1").axis_id, "pos_table_1");
    EXPECT_EQ(loaded_commented_mapper.external_axis_map.at("E1").type, ExternalAxisType::REVOLUTE);
    EXPECT_EQ(loaded_commented_mapper.external_axis_map.at("E1").direction, -1);
    EXPECT_DOUBLE_EQ(loaded_commented_mapper.external_axis_map.at("E1").offset, 15.0);

    SemanticMapper custom_mapper(commented_mapper_path.string());
    JobValidator custom_validator(commented_validator_path.string());
    TemplateEngine engine(templates_root_path());

    // min_weld_path_points=1 时带完整已配置外部轴的单点 ROB-015 放行，0 点依旧被拦截
    auto ext_one_pt_goal = make_goal("a2b4_ext_one_pt", true);
    auto ext_one_pt_inst = make_follow_path_inst(
        R"([{"position_m":[0.55,0.10,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0],"external_axes":[{"axis_id":"pos_table_1","position":0.0}]}])");
    ext_one_pt_inst.constraint_json = R"({"external_axis_binding_version":"cell01-binding-1.0"})";
    ext_one_pt_goal.instructions.push_back(ext_one_pt_inst);
    ASSERT_EQ(custom_mapper.map(ext_one_pt_goal, ir, err_msg), ErrorCode::OK) << err_msg;
    EXPECT_EQ(custom_validator.validate_ir(ir, err_msg), ErrorCode::OK) << err_msg;

    auto zero_pt_goal = make_goal("a2b4_zero_pt", true);
    auto zero_pt_inst = make_follow_path_inst("[]");
    zero_pt_inst.constraint_json = R"({"external_axis_binding_version":"cell01-binding-1.0"})";
    zero_pt_goal.instructions.push_back(zero_pt_inst);
    ASSERT_EQ(custom_mapper.map(zero_pt_goal, ir, err_msg), ErrorCode::OK) << err_msg;
    EXPECT_EQ(custom_validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);

    // 自定义 joint_axis_map 已覆盖默认表，旧名 joint_1 应在映射阶段直接拦截
    auto unmapped_joint_goal = make_goal("a2b4_unmapped", true);
    unmapped_joint_goal.instructions.push_back(make_joint_inst("inst_old_names"));
    EXPECT_EQ(custom_mapper.map(unmapped_joint_goal, ir, err_msg), ErrorCode::KA_JOB_INVALID);

    // A2 = 1.57 rad (~90 deg) 未超全局 2*pi，但超过 A2 软限位 65 deg -> 被 JobValidator 拦截
    auto a2_overlimit_goal = make_goal("a2b4_a2_over", true);
    auto a2_over_inst = make_joint_inst(
        "inst_j6_bad_a2",
        R"(["kr8_axis_1","kr8_axis_2","kr8_axis_3","kr8_axis_4","kr8_axis_5","kr8_axis_6"])",
        R"([0.0, 1.57, 1.0, 0.0, 0.5, 0.0])");
    a2_over_inst.constraint_json = R"({"external_axis_binding_version":"cell01-binding-1.0"})";
    a2_overlimit_goal.instructions.push_back(a2_over_inst);
    ASSERT_EQ(custom_mapper.map(a2_overlimit_goal, ir, err_msg), ErrorCode::OK) << err_msg;
    EXPECT_EQ(custom_validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);
    EXPECT_NE(err_msg.find("A2"), std::string::npos) << err_msg;

    // 6 轴乱序合法新名 + 已配置的外部轴 pos_table_1（A6 = 3.49 rad ≈ 200 deg）应打通映射、校验与 KRL 渲染
    auto six_joint_goal = make_goal("a2b4_six_joints", true);
    AtomicInst six_joint_inst;
    six_joint_inst.instruction_id = "ROB-010";
    six_joint_inst.instance_id = "inst_j6";
    six_joint_inst.capability_id = "robot.motion.move_joint";
    six_joint_inst.object_json = R"({"robot_id":"kuka_01"})";
    six_joint_inst.parameter_json =
        R"({"joint_names":["kr8_axis_6","kr8_axis_5","kr8_axis_4","kr8_axis_3","kr8_axis_2","kr8_axis_1"],)"
        R"("target_rad":[3.4906585,0.0,0.0,0.0,-0.5,0.25],)"
        R"("external_axes":[{"axis_id":"pos_table_1","position":0.5}],)"
        R"("max_velocity_rad_s":1.0,"max_acceleration_rad_s2":5.0})";
    six_joint_inst.constraint_json = R"({"external_axis_binding_version":"cell01-binding-1.0"})";
    six_joint_goal.instructions.push_back(six_joint_inst);
    ASSERT_EQ(custom_mapper.map(six_joint_goal, ir, err_msg), ErrorCode::OK) << err_msg;
    ASSERT_EQ(custom_validator.validate_ir(ir, err_msg), ErrorCode::OK) << err_msg;

    ProgramPackage pkg;
    ASSERT_EQ(engine.render(ir, pkg, err_msg), ErrorCode::OK) << err_msg;
    EXPECT_NE(pkg.dat_content.find("A1 14.324"), std::string::npos) << pkg.dat_content;
    EXPECT_NE(pkg.dat_content.find("A6 200.0"), std::string::npos) << pkg.dat_content;
}

namespace {

// 在临时目录中写配置文件，测试结束自动清理
class TempConfigDir {
public:
    explicit TempConfigDir(const std::string &tag)
        : dir_(std::filesystem::temp_directory_path() /
               (tag + "_" +
                std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()))) {
        std::filesystem::create_directories(dir_);
    }
    ~TempConfigDir() {
        std::error_code ec;
        std::filesystem::remove_all(dir_, ec);
    }
    std::string write(const std::string &content) {
        const auto path = dir_ / ("cfg_" + std::to_string(seq_++) + ".json");
        std::ofstream ofs(path, std::ios::trunc);
        ofs << content;
        return path.string();
    }
    std::string missing() const { return (dir_ / "missing.json").string(); }

private:
    std::filesystem::path dir_;
    int seq_{0};
};

// fn() 必须抛 utils::ConfigError，且错误信息包含 needle（用于确认报错能定位到具体字段）
template <typename Fn>
void expect_config_error(Fn &&fn, const std::string &needle) {
    try {
        fn();
        ADD_FAILURE() << "期望抛出 utils::ConfigError，包含：" << needle;
    } catch (const utils::ConfigError &e) {
        EXPECT_NE(std::string(e.what()).find(needle), std::string::npos) << e.what();
    }
}

}  // namespace

// utils::ConfigNode 通用读取层：类型检查、键缺省保留原值、多级键、容器逐元素检查、未知字段与 _comment 处理
TEST(KukaArcTechAdapterTest, JsonConfigLayerStrictReading) {
    TempConfigDir tmp("kuka_json_config");
    const std::string path = tmp.write(R"({
        // JSONC 注释与 _comment 说明字段都应被接受
        "_comment": "说明",
        "enabled": true,
        "count": 3,
        "ratio": 0.5,
        "name": "demo",
        "speeds": [0.1, 0.2],
        "ids": { "_comment": "说明", "a": 1, "b": 2 },
        "outer": { "inner": 7, "_comment_x": 0 }
    })");

    {
        auto root = utils::ConfigNode::load_file(path);
        bool enabled = false;
        int count = 0;
        double ratio = 0.0;
        std::string name;
        std::vector<double> speeds;
        std::unordered_map<std::string, int> ids;
        int untouched = 42;
        EXPECT_TRUE(root.read("enabled", enabled));
        EXPECT_TRUE(root.read("count", count));
        EXPECT_TRUE(root.read("ratio", ratio));
        EXPECT_TRUE(root.read("name", name));
        EXPECT_TRUE(root.read("speeds", speeds));
        EXPECT_TRUE(root.read("ids", ids));
        EXPECT_FALSE(root.read("absent", untouched));  // 键缺省：返回 false 且不改动原值
        auto outer = root.section("outer");
        int inner = 0;
        EXPECT_TRUE(outer.read("inner", inner));
        EXPECT_NO_THROW(outer.finish());
        EXPECT_NO_THROW(root.finish());

        EXPECT_TRUE(enabled);
        EXPECT_EQ(count, 3);
        EXPECT_DOUBLE_EQ(ratio, 0.5);
        EXPECT_EQ(name, "demo");
        EXPECT_EQ(speeds, (std::vector<double>{0.1, 0.2}));
        EXPECT_EQ(ids.size(), 2u);  // _comment 键被跳过
        EXPECT_EQ(ids.at("b"), 2);
        EXPECT_EQ(untouched, 42);
        EXPECT_EQ(inner, 7);
        EXPECT_EQ(outer.keys(), (std::vector<std::string>{"inner"}));
    }

    // 类型错误：报错带完整键路径（含数组下标与子对象前缀）
    {
        auto root = utils::ConfigNode::load_file(path);
        std::string as_string;
        expect_config_error([&] { root.read("count", as_string); }, "'count' 应为字符串");
        std::vector<std::string> names;
        expect_config_error([&] { root.read("speeds", names); }, "'speeds[0]'");
        std::unordered_map<std::string, std::string> wrong_map;
        expect_config_error([&] { root.read("ids", wrong_map); }, "'ids.a'");
        bool flag = false;
        expect_config_error([&] { root.read("count", flag); }, "应为布尔值");
        int as_int = 0;
        expect_config_error([&] { root.read("ratio", as_int); }, "'ratio'");
        expect_config_error([&] { root.section("count"); }, "'count' 应为对象");
        expect_config_error([&] { root.section("absent"); }, "'absent' 缺失");
    }

    // 整数范围：超出目标类型或无符号收到负数都报错
    {
        auto root = utils::ConfigNode::load_file(
            tmp.write(R"({ "big": 3000000000, "neg": -1, "outer": { "typo": 1 } })"));
        int as_int = 0;
        expect_config_error([&] { root.read("big", as_int); }, "'big'");
        uint32_t as_u32 = 0;
        expect_config_error([&] { root.read("neg", as_u32); }, "'neg'");
        int64_t as_i64 = 0;
        EXPECT_TRUE(root.read("big", as_i64));
        EXPECT_EQ(as_i64, 3000000000LL);
        // 未读取的键在 finish() 时报为未知字段，子对象报完整路径
        auto outer = root.section("outer");
        expect_config_error([&] { outer.finish(); }, "'outer.typo' 是未知字段");
    }
    {
        auto root = utils::ConfigNode::load_file(tmp.write(R"({ "known": 1, "knwon": 2 })"));
        int known = 0;
        root.read("known", known);
        expect_config_error([&] { root.finish(); }, "'knwon' 是未知字段");
    }

    // 文件级错误
    expect_config_error([&] { utils::ConfigNode::load_file(tmp.missing()); }, "配置文件不存在");
    expect_config_error([&] { utils::ConfigNode::load_file(tmp.write("")); }, "解析配置文件失败");
    expect_config_error(
        [&] { utils::ConfigNode::load_file(tmp.write(R"({ "a": 1, )")); }, "解析配置文件失败");
    expect_config_error(
        [&] { utils::ConfigNode::load_file(tmp.write("[1, 2]")); }, "顶层必须为 JSON 对象");
}

namespace {

nlohmann::json make_valid_mapper_test_json() {
    return nlohmann::json{
        {"program_name_prefix", "AI_"},
        {"default_seam_id", 1},
        {"tool_id_map", {{"welding_torch_01", 1}}},
        {"frame_id_map", {{"base", 0}}},
        {"recipe_wdat_map", {{"WELD_PROGRAM_01", "WDAT_DEMO_01"}}},
        {"joint_axis_map",
         {{"joint_1", "A1"},
          {"joint_2", "A2"},
          {"joint_3", "A3"},
          {"joint_4", "A4"},
          {"joint_5", "A5"},
          {"joint_6", "A6"}}},
    };
}

std::string dump_mapper_patch(const std::string &patch_json) {
    nlohmann::json doc = make_valid_mapper_test_json();
    const nlohmann::json patch = nlohmann::json::parse(patch_json);
    for (const auto &[k, v] : patch.items()) {
        doc[k] = v;
    }
    return doc.dump();
}

std::string dump_mapper_without_key(const std::string &key) {
    nlohmann::json doc = make_valid_mapper_test_json();
    doc.erase(key);
    return doc.dump();
}

}  // namespace

// validator.json / mapper.json 配置模块与 AdapterNode：配置非法时在构造期抛异常，节点启动即失败
TEST(KukaArcTechAdapterTest, ConfigLoadingFailsFast) {
    TempConfigDir tmp("kuka_cfg_failfast");
    const auto validator_error = [&](const std::string &content, const std::string &needle) {
        const std::string path = tmp.write(content);
        expect_config_error([&] { load_validator_config(path); }, needle);
    };
    const auto mapper_error = [&](const std::string &content, const std::string &needle) {
        const std::string path = tmp.write(content);
        expect_config_error([&] { load_mapper_config(path); }, needle);
    };

    // 1. 仓库内默认配置可加载；同一份 vali_config 可同时交给 JobValidator 与 StaticChecker
    const vali_config shared = load_validator_config(validator_config_path());
    EXPECT_EQ(shared.wdat_allowlist.count("WDAT_DEMO_01"), 1u);
    EXPECT_EQ(shared.joint_axis_limits.size(), 6u);
    EXPECT_DOUBLE_EQ(shared.joint_axis_limits.at("A2").max, 65.0);
    EXPECT_EQ(shared.external_axis_limits.size(), 2u);
    EXPECT_DOUBLE_EQ(shared.external_axis_limits.at("E1").min, -180.0);
    EXPECT_DOUBLE_EQ(shared.external_axis_limits.at("E2").max, 2000.0);
    EXPECT_NO_THROW({
        JobValidator v(shared);
        StaticChecker c(shared);
    });
    const MapperConfig raw_empty_mapper{};
    EXPECT_TRUE(raw_empty_mapper.program_name_prefix.empty());
    EXPECT_EQ(raw_empty_mapper.max_program_name_length, 24u);
    EXPECT_EQ(raw_empty_mapper.default_seam_id, 0u);
    EXPECT_TRUE(raw_empty_mapper.tool_id_map.empty());
    EXPECT_TRUE(raw_empty_mapper.frame_id_map.empty());
    EXPECT_TRUE(raw_empty_mapper.recipe_wdat_map.empty());
    EXPECT_TRUE(raw_empty_mapper.joint_axis_map.empty());

    const MapperConfig default_mapper = load_mapper_config(mapper_config_path());
    EXPECT_EQ(default_mapper.max_program_name_length, 24u);
    EXPECT_EQ(default_mapper.external_axis_binding_version, "mock-axis-binding-1.0");
    EXPECT_EQ(default_mapper.external_joint_map.size(), 2u);
    EXPECT_EQ(default_mapper.external_axis_map.size(), 2u);
    // 部分覆盖：未给出的字段保留默认值
    const vali_config partial = load_validator_config(tmp.write(R"({ "max_tool_id": 8 })"));
    EXPECT_EQ(partial.max_tool_id, 8);
    EXPECT_EQ(partial.max_base_id, vali_config{}.max_base_id);

    // 2. 便捷构造函数（按路径）同样 fail-fast
    expect_config_error([&] { JobValidator v(tmp.missing()); }, "配置文件不存在");
    expect_config_error([&] { StaticChecker c(tmp.missing()); }, "配置文件不存在");
    expect_config_error([&] { SemanticMapper m(tmp.missing()); }, "配置文件不存在");

    // 3. validator.json：未知字段与类型错误
    validator_error(R"({ "max_tool": 16 })", "'max_tool' 是未知字段");
    validator_error(R"({ "max_tool_id": "16" })", "'max_tool_id'");
    validator_error(R"({ "max_seam_id": -1 })", "'max_seam_id'");
    validator_error(R"({ "expected_joint_count": 6.5 })", "'expected_joint_count'");
    validator_error(R"({ "max_lin_speed_m_s": "fast" })", "'max_lin_speed_m_s' 应为有限数值");
    validator_error(R"({ "wdat_allowlist": ["WDAT_DEMO_01", 3] })", "'wdat_allowlist[1]'");
    validator_error(R"({ "wdat_allowlist": "WDAT_DEMO_01" })", "'wdat_allowlist' 应为数组");

    // 4. validator.json：取值不合理
    validator_error(R"({ "max_lin_speed_m_s": 0 })", "'max_lin_speed_m_s' 必须大于 0");
    validator_error(R"({ "max_joint_velocity_rad_s": -1.0 })", "'max_joint_velocity_rad_s'");
    validator_error(R"({ "max_ptp_speed_percent": 150 })", "'max_ptp_speed_percent'");
    validator_error(R"({ "min_x_mm": 100, "max_x_mm": -100 })", "'min_x_mm' 必须小于 max_x_mm");
    validator_error(R"({ "max_z_mm": -2000 })", "'min_z_mm' 必须小于 max_z_mm");
    validator_error(R"({ "min_joint_rad": 1.0, "max_joint_rad": 1.0 })", "'min_joint_rad'");
    validator_error(R"({ "min_weld_path_points": 5, "max_weld_path_points": 3 })",
                    "'min_weld_path_points' 不能大于");
    validator_error(R"({ "min_weld_path_points": 0 })", "'min_weld_path_points' 必须大于 0");
    validator_error(R"({ "expected_joint_count": 13 })", "'expected_joint_count'");
    validator_error(R"({ "max_program_name_length": 0 })", "'max_program_name_length'");
    validator_error(R"({ "max_tool_id": -1 })", "'max_tool_id' 不能为负数");
    validator_error(R"({ "max_seam_id": 0 })", "'max_seam_id' 必须大于 0");
    validator_error(R"({ "allowed_measure_channels": [""] })", "不能包含空字符串");

    // 5. mapper.json：核心必填字段缺失、未知字段（含仅归属 validator.json 的 max_program_name_length）、类型错误与非法映射项
    mapper_error(dump_mapper_without_key("program_name_prefix"),
                 "'program_name_prefix' 为必填字段");
    mapper_error(dump_mapper_without_key("default_seam_id"),
                 "'default_seam_id' 为必填字段");
    mapper_error(dump_mapper_without_key("tool_id_map"), "'tool_id_map' 为必填字段");
    mapper_error(dump_mapper_without_key("frame_id_map"), "'frame_id_map' 为必填字段");
    mapper_error(dump_mapper_without_key("recipe_wdat_map"), "'recipe_wdat_map' 为必填字段");
    mapper_error(dump_mapper_without_key("joint_axis_map"), "'joint_axis_map' 为必填字段");

    mapper_error(dump_mapper_patch(R"({ "tool_map": {} })"), "'tool_map' 是未知字段");
    mapper_error(dump_mapper_patch(R"({ "max_program_name_length": 24 })"),
                 "'max_program_name_length' 是未知字段");
    // 即使同时漏掉必填字段且拼错键名，也优先提示未知字段便于定位拼写错误
    mapper_error(R"({ "tool_map": {} })", "'tool_map' 是未知字段");
    mapper_error(dump_mapper_patch(R"({ "program_name_prefix": 1 })"),
                 "'program_name_prefix' 应为字符串");
    mapper_error(dump_mapper_patch(R"({ "default_seam_id": "1" })"), "'default_seam_id'");
    mapper_error(dump_mapper_patch(R"({ "tool_id_map": [1] })"), "'tool_id_map' 应为对象");
    mapper_error(dump_mapper_patch(R"({ "tool_id_map": { "welding_torch_01": "1" } })"),
                 "'tool_id_map.welding_torch_01'");
    mapper_error(dump_mapper_patch(R"({ "frame_id_map": { "base": -1 } })"),
                 "'frame_id_map.base' 编号不能为负数");
    mapper_error(dump_mapper_patch(R"({ "frame_id_map": { "": 0 } })"), "存在空键名");
    mapper_error(dump_mapper_patch(R"({ "recipe_wdat_map": { "WELD_PROGRAM_01": "" } })"),
                 "'recipe_wdat_map.WELD_PROGRAM_01' 的 WDAT 名不能为空");

    // 6. mapper.json：joint_axis_map 非法目标轴（含误填 E1）与大小写冲突
    mapper_error(dump_mapper_patch(R"({ "joint_axis_map": { "j1": "A7" } })"),
                 "'joint_axis_map.j1' 的目标轴非法");
    mapper_error(dump_mapper_patch(R"({ "joint_axis_map": { "pos": "E1" } })"),
                 "external_joint_map");
    mapper_error(dump_mapper_patch(R"({ "joint_axis_map": { "j1": 7 } })"),
                 "'joint_axis_map.j1' 的目标轴非法");
    mapper_error(dump_mapper_patch(R"({ "joint_axis_map": { "j1": true } })"),
                 "'joint_axis_map.j1' 的目标轴非法");
    mapper_error(dump_mapper_patch(R"({ "joint_axis_map": { "": "A1" } })"), "关节名不能为空");
    mapper_error(dump_mapper_patch(R"({ "joint_axis_map": { "J1": "A1", "j1": "A2" } })"),
                 "仅大小写不同");
    mapper_error(dump_mapper_patch(R"({ "joint_axis_map": [] })"), "'joint_axis_map' 应为对象");
    const MapperConfig axes = load_mapper_config(tmp.write(dump_mapper_patch(
        R"({ "joint_axis_map": { "_comment": "说明", "J1": "A1", "j1": "a1", "j2": 2 } })")));
    EXPECT_EQ(axes.joint_axis_map.size(), 2u);
    EXPECT_EQ(axes.joint_axis_map.at("j1"), "A1");
    EXPECT_EQ(axes.joint_axis_map.at("j2"), "A2");

    // 6b. mapper.json：external_joint_map / external_axis_map / binding_version 严格配对与校验
    const MapperConfig empty_ext = load_mapper_config(
        tmp.write(dump_mapper_patch(R"({ "external_joint_map": {}, "external_axis_map": {} })")));
    EXPECT_TRUE(empty_ext.external_joint_map.empty());
    EXPECT_TRUE(empty_ext.external_axis_map.empty());

    mapper_error(
        dump_mapper_patch(R"({
          "external_axis_binding_version": "v1",
          "external_joint_map": {},
          "external_axis_map": {}
        })"),
        "未配置外部轴时必须为空字符串");
    mapper_error(
        dump_mapper_patch(R"({
          "external_joint_map": { "pos_1": "E1" },
          "external_axis_map": { "E1": { "type": "revolute", "direction": 1, "offset": 0.0 } }
        })"),
        "'external_axis_binding_version' 配置了外部轴时不能为空");
    mapper_error(
        dump_mapper_patch(R"({
          "external_axis_binding_version": "v1",
          "external_joint_map": { "pos_1": "A1" },
          "external_axis_map": {}
        })"),
        "external_joint_map 仅支持 E1~E6");
    mapper_error(
        dump_mapper_patch(R"({
          "external_axis_binding_version": "v1",
          "external_joint_map": { "pos_1": "E1", "pos_2": "e1" },
          "external_axis_map": { "E1": { "type": "revolute", "direction": 1, "offset": 0.0 } }
        })"),
        "重复映射到同一外部物理轴 E1");
    mapper_error(
        dump_mapper_patch(R"({
          "external_axis_binding_version": "v1",
          "external_joint_map": { "Pos_1": "E1", "pos_1": "E2" },
          "external_axis_map": {
            "E1": { "type": "revolute", "direction": 1, "offset": 0.0 },
            "E2": { "type": "prismatic", "direction": 1, "offset": 0.0 }
          }
        })"),
        "仅大小写不同");
    mapper_error(
        dump_mapper_patch(R"({
          "external_axis_binding_version": "v1",
          "external_joint_map": { "joint_1": "E1" },
          "external_axis_map": { "E1": { "type": "revolute", "direction": 1, "offset": 0.0 } }
        })"),
        "与 joint_axis_map 中的本体关节名冲突");
    mapper_error(
        dump_mapper_patch(R"({
          "external_axis_binding_version": "v1",
          "external_joint_map": { "pos_1": "E1" },
          "external_axis_map": {}
        })"),
        "未在 external_axis_map 中定义物理参数");
    mapper_error(
        dump_mapper_patch(R"({
          "external_axis_binding_version": "v1",
          "external_joint_map": {},
          "external_axis_map": { "E1": { "type": "revolute", "direction": 1, "offset": 0.0 } }
        })"),
        "未在 external_joint_map 中绑定");
    mapper_error(
        dump_mapper_patch(R"({
          "external_axis_binding_version": "v1",
          "external_joint_map": { "pos_1": "E1" },
          "external_axis_map": { "A1": { "type": "revolute", "direction": 1, "offset": 0.0 } }
        })"),
        "仅支持 E1~E6");
    mapper_error(
        dump_mapper_patch(R"({
          "external_axis_binding_version": "v1",
          "external_joint_map": { "pos_1": "E1" },
          "external_axis_map": { "E1": { "type": "helical", "direction": 1, "offset": 0.0 } }
        })"),
        "'external_axis_map.E1.type'");
    mapper_error(
        dump_mapper_patch(R"({
          "external_axis_binding_version": "v1",
          "external_joint_map": { "pos_1": "E1" },
          "external_axis_map": { "E1": { "type": "revolute", "direction": 0, "offset": 0.0 } }
        })"),
        "仅允许 1 或 -1");
    mapper_error(
        dump_mapper_patch(R"({
          "external_axis_binding_version": "v1",
          "external_joint_map": { "pos_1": "E1" },
          "external_axis_map": { "E1": { "type": "revolute", "direction": 1 } }
        })"),
        "'external_axis_map.E1.offset' 为必填字段");
    mapper_error(
        dump_mapper_patch(R"({
          "external_axis_binding_version": "v1",
          "external_joint_map": { "pos_1": "E1" },
          "external_axis_map": {
            "E1": { "type": "revolute", "direction": 1, "offset": 0.0, "extra": 1 }
          }
        })"),
        "'external_axis_map.E1.extra' 是未知字段");

    // 6c. validator.json：joint_axis_limits 与 external_axis_limits 校验
    validator_error(R"({ "joint_axis_limits": { "E1": { "min": -90, "max": 90 } } })",
                    "仅支持 A1~A6");
    validator_error(R"({ "external_axis_limits": { "A1": { "min": -90, "max": 90 } } })",
                    "仅支持 E1~E6");
    validator_error(R"({ "joint_axis_limits": { "A1": { "min": 90, "max": -90 } } })",
                    "必须小于 max");
    validator_error(R"({ "external_axis_limits": { "E1": { "min": 0 } } })",
                    "'external_axis_limits.E1.max' 为必填字段");
    validator_error(
        R"({ "external_axis_limits": { "E1": { "min": 0, "max": 100, "unit": "mm" } } })",
        "'external_axis_limits.E1.unit' 是未知字段");
    validator_error(
        R"({ "joint_axis_limits": { "A1": { "min": -90, "max": 90 }, "a1": { "min": -90, "max": 90 } } })",
        "轴键重复");

    // 7. AdapterNode：配置非法时节点构造期直接失败
    struct RclcppSession {
        bool initialized_here{false};
        RclcppSession() {
            if (!rclcpp::ok()) {
                rclcpp::init(0, nullptr);
                initialized_here = true;
            }
        }
        ~RclcppSession() {
            if (initialized_here && rclcpp::ok()) {
                rclcpp::shutdown();
            }
        }
    } session;
    rclcpp::NodeOptions opts;
    opts.append_parameter_override("transport_mode", "mock");
    opts.append_parameter_override("templates_dir", templates_root_path());
    opts.append_parameter_override("debug_dir", "");
    {
        rclcpp::NodeOptions bad_validator_opts = opts;
        bad_validator_opts.append_parameter_override(
            "validator_config_path", tmp.write(R"({ "max_lin_sped_m_s": 1.0 })"));
        expect_config_error(
            [&] { std::make_shared<AdapterNode>(bad_validator_opts); }, "'max_lin_sped_m_s'");
    }
    {
        rclcpp::NodeOptions bad_mapper_opts = opts;
        bad_mapper_opts.append_parameter_override("mapper_config_path", tmp.missing());
        expect_config_error([&] { std::make_shared<AdapterNode>(bad_mapper_opts); }, "配置文件不存在");
    }
}

// 通信边界对外状态枚举纯转换与 ProgramExecutor / result_json 对外契约单测
TEST(KukaArcTechAdapterTest, WireStatusBoundaryTranslationUnit) {
    // 1. 内部状态常量保持原样，不破坏底层 KrcStatus 与内部逻辑语义
    EXPECT_STREQ(program_state::kReady, "READY");
    EXPECT_STREQ(program_state::kWaitingOperator, "WAITING_OPERATOR");
    EXPECT_STREQ(weld_state::kArcOff, "ARC_OFF");
    EXPECT_STREQ(weld_state::kArcOn, "ARC_ON");
    EXPECT_STREQ(weld_state::kWelding, "WELDING");
    EXPECT_STREQ(step_state::kCanceled, "CANCELED");
    EXPECT_STREQ(step_state::kSkipped, "SKIPPED");

    // 2. BackendStatus.program_state 边界转换（含活动阶段覆盖与 KA_STOP_FAILED 锁槽）
    EXPECT_STREQ(utils::to_wire_program_state(program_state::kIdle), "IDLE");
    EXPECT_STREQ(utils::to_wire_program_state(program_state::kReady), "IDLE");
    EXPECT_STREQ(utils::to_wire_program_state(program_state::kRunning), "RUNNING");
    EXPECT_STREQ(utils::to_wire_program_state(program_state::kStopping), "STOPPING");
    EXPECT_STREQ(utils::to_wire_program_state(program_state::kStopped), "STOPPED");
    EXPECT_STREQ(utils::to_wire_program_state(program_state::kFault), "FAULT");
    EXPECT_STREQ(utils::to_wire_program_state(program_state::kWaitingOperator), "UNKNOWN");
    EXPECT_STREQ(utils::to_wire_program_state("UNRECOGNIZED_STATE"), "UNKNOWN");

    EXPECT_STREQ(
        utils::resolve_wire_program_state(
            program_state::kIdle,
            true,
            static_cast<uint8_t>(ExecutionStage::VALIDATING),
            false,
            false),
        "VALIDATING");
    EXPECT_STREQ(
        utils::resolve_wire_program_state(
            program_state::kReady,
            true,
            static_cast<uint8_t>(ExecutionStage::COMPILING),
            false,
            false),
        "COMPILING");
    EXPECT_STREQ(
        utils::resolve_wire_program_state(
            program_state::kWaitingOperator,
            true,
            static_cast<uint8_t>(ExecutionStage::VALIDATING),
            false,
            false),
        "VALIDATING");
    EXPECT_STREQ(
        utils::resolve_wire_program_state(
            program_state::kRunning,
            true,
            static_cast<uint8_t>(ExecutionStage::WELDING),
            false,
            false),
        "RUNNING");
    EXPECT_STREQ(
        utils::resolve_wire_program_state(
            program_state::kRunning,
            true,
            static_cast<uint8_t>(ExecutionStage::RUNNING),
            true,
            false),
        "STOPPING");
    // KA_STOP_FAILED 锁槽时底层残留 STOPPING 必须转为 UNKNOWN，若已明确 FAULT 则保留 FAULT
    EXPECT_STREQ(
        utils::resolve_wire_program_state(
            program_state::kStopping,
            false,
            static_cast<uint8_t>(ExecutionStage::IDLE),
            false,
            true),
        "UNKNOWN");
    EXPECT_STREQ(
        utils::resolve_wire_program_state(
            program_state::kFault,
            false,
            static_cast<uint8_t>(ExecutionStage::IDLE),
            false,
            true),
        "FAULT");

    // 3. BackendStatus.weld_state 边界转换
    EXPECT_STREQ(utils::to_wire_weld_state(weld_state::kArcOff), "OFF");
    EXPECT_STREQ(utils::to_wire_weld_state(weld_state::kArcOn), "ON");
    EXPECT_STREQ(utils::to_wire_weld_state(weld_state::kWelding), "ON");
    EXPECT_STREQ(utils::to_wire_weld_state(weld_state::kFault), "UNKNOWN");
    EXPECT_STREQ(utils::resolve_wire_weld_state(weld_state::kArcOff, true), "UNKNOWN");

    // 4. result_json mode 与 step_results[*].state 边界转换
    EXPECT_STREQ(utils::to_wire_execution_mode("MOCK", true), "MOCK");
    EXPECT_STREQ(utils::to_wire_execution_mode("MOCK", false), "MOCK");
    EXPECT_STREQ(utils::to_wire_execution_mode("MANUAL", true), "DRY_RUN");
    EXPECT_STREQ(utils::to_wire_execution_mode("MANUAL", false), "REAL");
    EXPECT_STREQ(utils::to_wire_execution_mode("VERIFIED", true), "DRY_RUN");
    EXPECT_STREQ(utils::to_wire_execution_mode("VERIFIED", false), "REAL");
    EXPECT_TRUE(utils::is_simulated_transport_mode("MOCK"));
    EXPECT_FALSE(utils::is_simulated_transport_mode("MANUAL"));
    EXPECT_FALSE(utils::is_simulated_transport_mode("VERIFIED"));

    EXPECT_STREQ(utils::to_wire_step_state(step_state::kSucceeded), "SUCCEEDED");
    EXPECT_STREQ(utils::to_wire_step_state(step_state::kFailed), "FAILED");
    EXPECT_STREQ(utils::to_wire_step_state(step_state::kCanceled), "CANCELLED");
    EXPECT_STREQ(utils::to_wire_step_state(step_state::kSkipped), "NOT_EXECUTED");
    EXPECT_STREQ(utils::to_wire_step_state("GARBAGE"), "UNKNOWN");

    // 4b. common/error_code.h 内部 KA_* 与对外 B_* 双层错误码映射校验
    EXPECT_STREQ(to_error_code_string(ErrorCode::OK), "");
    EXPECT_STREQ(to_wire_error_code_string(ErrorCode::OK), "");
    EXPECT_STREQ(to_error_code_string(ErrorCode::KA_JOB_INVALID), "KA_JOB_INVALID");
    EXPECT_STREQ(to_wire_error_code_string(ErrorCode::KA_JOB_INVALID), "B_INVALID_INSTRUCTION");
    EXPECT_STREQ(to_wire_error_code_string(ErrorCode::KA_TEMPLATE_NOT_FOUND), "B_UNSUPPORTED_CONTRACT");
    EXPECT_STREQ(to_wire_error_code_string(ErrorCode::KA_TEMPLATE_RENDER_FAILED), "B_EXECUTION_FAILED");
    EXPECT_STREQ(to_wire_error_code_string(ErrorCode::KA_STATIC_CHECK_FAILED), "B_SAFETY_DENIED");
    EXPECT_STREQ(to_wire_error_code_string(ErrorCode::KA_KRC_UNREACHABLE), "B_PRECONDITION_FAILED");
    EXPECT_STREQ(to_wire_error_code_string(ErrorCode::KA_DEPLOY_FAILED), "B_EXECUTION_FAILED");
    EXPECT_STREQ(to_wire_error_code_string(ErrorCode::KA_PROGRAM_START_FAILED), "B_EXECUTION_FAILED");
    EXPECT_STREQ(to_wire_error_code_string(ErrorCode::KA_SEAM_PERMISSION_TIMEOUT), "B_PRECONDITION_FAILED");
    EXPECT_STREQ(to_wire_error_code_string(ErrorCode::KA_ARCTECH_FAULT), "B_DEVICE_FAULT");
    EXPECT_STREQ(to_wire_error_code_string(ErrorCode::KA_PROGRAM_TIMEOUT), "B_TIMEOUT");
    EXPECT_STREQ(to_wire_error_code_string(ErrorCode::KA_STOP_FAILED), "B_DEVICE_FAULT");
    EXPECT_STREQ(wire_error_code::kCancelled, "B_CANCELLED");
    EXPECT_STREQ(wire_error_code::kResultInvalid, "B_RESULT_INVALID");

    // 5. 前置拒绝 result_json 与启动前取消契约：唯一 CANCELLED + 尾随 NOT_EXECUTED + stop_confirmed
    auto goal = make_goal("wire_cancel_job", false);
    goal.instructions.push_back(make_joint_inst("inst_c1"));
    goal.instructions.push_back(make_joint_inst("inst_c2"));
    goal.instructions.push_back(make_joint_inst("inst_c3"));

    const auto rejected_doc = nlohmann::json::parse(utils::make_rejected_result_json(
        goal, "MANUAL", ErrorCode::KA_JOB_INVALID, "invalid job"));
    EXPECT_EQ(rejected_doc.at("mode").get<std::string>(), "REAL");
    EXPECT_EQ(
        rejected_doc.at("evidence").at("backend_error_code").get<std::string>(),
        "KA_JOB_INVALID");
    ASSERT_EQ(rejected_doc.at("step_results").size(), 3u);
    for (const auto &s : rejected_doc.at("step_results")) {
        EXPECT_EQ(s.at("state").get<std::string>(), "NOT_EXECUTED");
        EXPECT_EQ(s.at("error_code").get<std::string>(), "B_INVALID_INSTRUCTION");
        EXPECT_EQ(s.at("evidence").at("backend_error_code").get<std::string>(), "KA_JOB_INVALID");
        EXPECT_EQ(s.at("evidence").at("mode").get<std::string>(), "REAL");
        EXPECT_EQ(s.at("evidence").at("transport_mode").get<std::string>(), "MANUAL");
        EXPECT_FALSE(s.at("evidence").at("simulated").get<bool>());
        EXPECT_TRUE(s.at("evidence").at("not_started").get<bool>());
    }

    SemanticMapper mapper;
    KukaArcTechJobIR ir;
    std::string err_msg;
    ASSERT_EQ(mapper.map(goal, ir, err_msg), ErrorCode::OK) << err_msg;

    auto transport = std::make_shared<MockKrcTransport>();
    ProgramExecutor executor(transport, 10);
    std::atomic<bool> pre_stop{true};
    const auto pre_cancel_res = executor.execute(ir, pre_stop, nullptr, nullptr);
    EXPECT_EQ(pre_cancel_res.outcome, ExecutionOutcome::CANCELED);
    const auto pre_doc = nlohmann::json::parse(pre_cancel_res.result_json);
    EXPECT_EQ(pre_doc.at("mode").get<std::string>(), "MOCK");
    EXPECT_TRUE(pre_doc.at("stop_confirmed").get<bool>());
    ASSERT_EQ(pre_doc.at("step_results").size(), 3u);
    EXPECT_EQ(pre_doc.at("step_results")[0].at("state").get<std::string>(), "CANCELLED");
    EXPECT_FALSE(pre_doc.at("step_results")[0].at("evidence").at("not_started").get<bool>());
    EXPECT_EQ(pre_doc.at("step_results")[1].at("state").get<std::string>(), "NOT_EXECUTED");
    EXPECT_TRUE(pre_doc.at("step_results")[1].at("evidence").at("not_started").get<bool>());
    EXPECT_EQ(pre_doc.at("step_results")[2].at("state").get<std::string>(), "NOT_EXECUTED");
    EXPECT_TRUE(pre_doc.at("step_results")[2].at("evidence").at("not_started").get<bool>());
}

// AdapterNode ROS 2 通信边界广播与 Manual 导出状态枚举合规集成单测（不使用 lambda）
TEST(KukaArcTechAdapterTest, AdapterNodeWireStatusBroadcastAndManualExportContract) {
    namespace fs = std::filesystem;

    struct RclcppSession {
        bool initialized_here{false};
        RclcppSession() {
            if (!rclcpp::ok()) {
                rclcpp::init(0, nullptr);
                initialized_here = true;
            }
        }
        ~RclcppSession() {
            if (initialized_here && rclcpp::ok()) {
                rclcpp::shutdown();
            }
        }
    } session;

    const fs::path export_root =
        fs::temp_directory_path() /
        ("kuka_wire_manual_node_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    struct TempDirCleanup {
        fs::path dir;
        ~TempDirCleanup() {
            std::error_code ec;
            fs::remove_all(dir, ec);
        }
    } cleanup{export_root};

    struct StatusCollector {
        std::mutex mutex;
        std::vector<AdapterNode::BackendStatus> messages;

        void on_status(const AdapterNode::BackendStatus::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mutex);
            messages.push_back(*msg);
        }

        std::size_t count() {
            std::lock_guard<std::mutex> lock(mutex);
            return messages.size();
        }

        std::vector<AdapterNode::BackendStatus> snapshot() {
            std::lock_guard<std::mutex> lock(mutex);
            return messages;
        }
    } collector;

    struct ExecutorRunner {
        rclcpp::executors::MultiThreadedExecutor exec;
        std::thread thread;
        static void run(rclcpp::executors::MultiThreadedExecutor *executor) {
            executor->spin();
        }
        void start() {
            thread = std::thread(&ExecutorRunner::run, &exec);
        }
        ~ExecutorRunner() {
            exec.cancel();
            if (thread.joinable()) {
                thread.join();
            }
        }
    } runner;

    rclcpp::NodeOptions opts;
    opts.arguments({"--ros-args", "-r", "__ns:=/wire_manual_test"});
    opts.append_parameter_override("transport_mode", "manual");
    opts.append_parameter_override("manual_export_dir", export_root.string());
    opts.append_parameter_override("templates_dir", templates_root_path());
    opts.append_parameter_override("validator_config_path", validator_config_path());
    opts.append_parameter_override("debug_dir", "");

    auto adapter = std::make_shared<AdapterNode>(opts);
    auto client_node = std::make_shared<rclcpp::Node>("test_wire_status_client");
    auto status_sub = client_node->create_subscription<AdapterNode::BackendStatus>(
        "/wire_manual_test/adapter/kuka_arctech/status",
        10,
        std::bind(&StatusCollector::on_status, &collector, std::placeholders::_1));
    auto action_client = rclcpp_action::create_client<AdapterNode::ExecuteBackendJob>(
        client_node, "/wire_manual_test/adapter/kuka_arctech/execute_job");

    runner.exec.add_node(adapter);
    runner.exec.add_node(client_node);
    runner.start();

    ASSERT_TRUE(action_client->wait_for_action_server(std::chrono::seconds(5)));

    // 等待导出前初始状态广播（内部 IDLE + ARC_OFF -> 对外 IDLE + OFF）
    const auto wait_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (collector.count() == 0 && std::chrono::steady_clock::now() < wait_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    ASSERT_GT(collector.count(), 0u);

    // 提交 Manual 模式 dry_run=true 作业：导出后内部切换为 WAITING_OPERATOR，对外必须转换为 UNKNOWN
    auto goal = make_goal("manual_wire_job", true);
    goal.instructions.push_back(make_default_v210_joint_inst("inst_mw_1"));
    goal.instructions.push_back(make_default_v210_linear_inst("inst_mw_2"));

    auto gh_future = action_client->async_send_goal(goal);
    ASSERT_EQ(gh_future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
    auto gh = gh_future.get();
    ASSERT_NE(gh, nullptr);
    auto res_future = action_client->async_get_result(gh);
    ASSERT_EQ(res_future.wait_for(std::chrono::seconds(10)), std::future_status::ready);
    const auto wrapped = res_future.get();
    EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::ABORTED);
    EXPECT_FALSE(wrapped.result->success);
    EXPECT_EQ(wrapped.result->error_code, "B_EXECUTION_FAILED");

    // artifact_manifest_json 包含完整摘要，而 result_json 对外输出 DRY_RUN + NOT_EXECUTED 并在 evidence 保留 transport_mode=MANUAL
    const auto manifest = nlohmann::json::parse(wrapped.result->artifact_manifest_json);
    EXPECT_TRUE(manifest.at("dry_run").get<bool>());
    EXPECT_FALSE(manifest.at("src_sha256").get<std::string>().empty());

    const auto result_doc = nlohmann::json::parse(wrapped.result->result_json);
    EXPECT_EQ(result_doc.at("mode").get<std::string>(), "DRY_RUN");
    EXPECT_EQ(
        result_doc.at("evidence").at("backend_error_code").get<std::string>(),
        "KA_PROGRAM_START_FAILED");
    ASSERT_EQ(result_doc.at("step_results").size(), 2u);
    EXPECT_EQ(result_doc.at("step_results")[0].at("state").get<std::string>(), "NOT_EXECUTED");
    EXPECT_EQ(result_doc.at("step_results")[0].at("error_code").get<std::string>(), "B_EXECUTION_FAILED");
    EXPECT_EQ(
        result_doc.at("step_results")[0].at("evidence").at("backend_error_code").get<std::string>(),
        "KA_PROGRAM_START_FAILED");
    EXPECT_EQ(
        result_doc.at("step_results")[0].at("evidence").at("transport_mode").get<std::string>(),
        "MANUAL");
    EXPECT_TRUE(result_doc.at("step_results")[0].at("evidence").at("not_started").get<bool>());
    EXPECT_EQ(
        result_doc.at("step_results")[0].at("evidence").at("adapter_state").get<std::string>(),
        "WAITING_OPERATOR");

    // 再等待至少一次导出后的周期状态广播
    const std::size_t count_after_job = collector.count();
    const auto post_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (collector.count() <= count_after_job && std::chrono::steady_clock::now() < post_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    const auto statuses = collector.snapshot();
    ASSERT_GT(statuses.size(), count_after_job);

    auto is_valid_wire_program = false;
    for (const auto &st : statuses) {
        const bool prog_ok =
            (st.program_state == "IDLE" || st.program_state == "VALIDATING" ||
             st.program_state == "COMPILING" || st.program_state == "RUNNING" ||
             st.program_state == "STOPPING" || st.program_state == "STOPPED" ||
             st.program_state == "FAULT" || st.program_state == "UNKNOWN");
        const bool weld_ok =
            (st.weld_state == "OFF" || st.weld_state == "ON" || st.weld_state == "UNKNOWN");
        EXPECT_TRUE(prog_ok) << "非法对外 program_state: " << st.program_state;
        EXPECT_TRUE(weld_ok) << "非法对外 weld_state: " << st.weld_state;
        is_valid_wire_program = prog_ok && weld_ok;
    }
    EXPECT_TRUE(is_valid_wire_program);
    EXPECT_FALSE(statuses.back().controller_connected);
    EXPECT_EQ(statuses.back().program_state, "UNKNOWN");
    EXPECT_EQ(statuses.back().weld_state, "OFF");
}

namespace {

MapperConfig make_v210_two_ext_axis_mapper_config() {
    MapperConfig cfg = load_mapper_config(mapper_config_path());
    cfg.external_axis_binding_version = "mock-axis-binding-1.0";
    cfg.external_joint_map = {
        {"positioner_01.rotation", "E1"},
        {"linear_track_01.translation", "E2"},
    };

    ExternalAxisSpec e1_spec;
    e1_spec.krl_axis = "E1";
    e1_spec.axis_id = "positioner_01.rotation";
    e1_spec.type = ExternalAxisType::REVOLUTE;
    e1_spec.direction = -1;
    e1_spec.offset = 10.0;

    ExternalAxisSpec e2_spec;
    e2_spec.krl_axis = "E2";
    e2_spec.axis_id = "linear_track_01.translation";
    e2_spec.type = ExternalAxisType::PRISMATIC;
    e2_spec.direction = 1;
    e2_spec.offset = 100.0;

    cfg.external_axis_map = {
        {"E1", e1_spec},
        {"E2", e2_spec},
    };
    return cfg;
}

std::string make_default_ext_constraint_json(const std::string &binding_version) {
    return std::string(R"({"settle_duration_ms":200,"external_axis_binding_version":")") +
           binding_version +
           R"(","external_axis_limits":[)"
           R"({"axis_id":"positioner_01.rotation","position_min":-1.5,"position_max":1.5,)"
           R"("max_velocity":0.25,"max_acceleration":0.5,"position_tolerance":0.01,"settle_velocity":0.01},)"
           R"({"axis_id":"linear_track_01.translation","position_min":0.0,"position_max":1.8,)"
           R"("max_velocity":0.1,"max_acceleration":0.2,"position_tolerance":0.001,"settle_velocity":0.001}]})";
}

AtomicInst make_ext_joint_inst(
    const std::string &inst_id,
    const std::string &external_axes_json,
    const std::string &constraint_json) {
    AtomicInst inst;
    inst.instruction_id = "ROB-010";
    inst.instance_id = inst_id;
    inst.capability_id = "robot.motion.move_joint";
    inst.object_json = R"({"object_id":"robot_tcp"})";
    inst.parameter_json =
        R"({"joint_names":["joint_1","joint_2","joint_3","joint_4","joint_5","joint_6"],)"
        R"("target_rad":[0.0,-0.7,1.2,0.0,1.05,0.0],)"
        R"("max_velocity_rad_s":0.5,"max_acceleration_rad_s2":1.0,)"
        R"("external_axes":)" +
        external_axes_json + "}";
    inst.constraint_json = constraint_json;
    return inst;
}

AtomicInst make_ext_linear_inst(
    const std::string &inst_id,
    const std::string &external_axes_json,
    const std::string &constraint_json) {
    AtomicInst inst = make_linear_inst(inst_id);
    if (!external_axes_json.empty()) {
        inst.parameter_json =
            R"({"target_pose":{"position_m":[0.45,0.1,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0]},)"
            R"("speed_m_s":0.12,"acceleration_m_s2":0.3,"external_axes":)" +
            external_axes_json + "}";
    }
    inst.constraint_json = constraint_json;
    return inst;
}

}  // namespace

// V2.10 阶段二：外部轴语义映射、SI->KRL 换算与 AX-T01 ~ AX-T06 准入校验回归单测
TEST(KukaArcTechAdapterTest, ExternalAxisMappingAndValidationAXT01ToAXT06) {
    JobValidator validator(validator_config_path());
    std::string err_msg;

    // 1. AX-T01：未配置外部轴的纯 6 轴工作站下原 V2.9 完整 8 步焊接序列直接通过，且拒绝意外下发的外部轴字段
    {
        MapperConfig six_axis_cfg = load_mapper_config(mapper_config_path());
        six_axis_cfg.external_axis_binding_version.clear();
        six_axis_cfg.external_joint_map.clear();
        six_axis_cfg.external_axis_map.clear();
        SemanticMapper mapper6(six_axis_cfg);
        auto goal6 = make_goal("ax_t01_six_axis_8step", true);
        goal6.instructions.push_back(make_joint_inst("s01"));
        goal6.instructions.push_back(make_linear_inst("s02"));
        goal6.instructions.push_back(make_recipe_inst("WELD_PROGRAM_01"));
        goal6.instructions.push_back(make_arc_start_inst());
        goal6.instructions.push_back(make_follow_path_inst(
            R"([{"position_m":[0.45,0.10,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0]},)"
            R"({"position_m":[0.55,0.14,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0]}])",
            "s05",
            0.02));
        goal6.instructions.push_back(make_measure_inst());
        goal6.instructions.push_back(make_arc_stop_inst());
        goal6.instructions.push_back(make_linear_inst("s08"));

        KukaArcTechJobIR ir6;
        ASSERT_EQ(mapper6.map(goal6, ir6, err_msg), ErrorCode::OK) << err_msg;
        EXPECT_TRUE(ir6.external_axis_binding_version.empty());
        EXPECT_TRUE(ir6.active_external_axes.empty());
        EXPECT_EQ(validator.validate_ir(ir6, err_msg), ErrorCode::OK) << err_msg;

        auto bad_ext_on_6 = make_goal("ax_t01_unexpected_ext", true);
        bad_ext_on_6.instructions.push_back(make_ext_joint_inst(
            "s01",
            R"([{"axis_id":"positioner_01.rotation","position":0.5}])",
            R"({"external_axis_binding_version":"mock-axis-binding-1.0"})"));
        EXPECT_EQ(mapper6.map(bad_ext_on_6, ir6, err_msg), ErrorCode::KA_JOB_INVALID);

        auto bad_ver_on_6 = make_goal("ax_t01_unexpected_ver", true);
        bad_ver_on_6.instructions.push_back(make_joint_inst(
            "s01",
            R"(["A1","A2","A3","A4","A5","A6"])",
            R"([0.1,-0.5,1.0,0.0,0.5,0.0])",
            1.0,
            5.0,
            0,
            R"({"external_axis_binding_version":"mock-axis-binding-1.0"})"));
        ASSERT_EQ(mapper6.map(bad_ver_on_6, ir6, err_msg), ErrorCode::OK) << err_msg;
        EXPECT_EQ(validator.validate_ir(ir6, err_msg), ErrorCode::KA_JOB_INVALID);
    }

    SemanticMapper ext_mapper(make_v210_two_ext_axis_mapper_config());
    const std::string valid_c_json = make_default_ext_constraint_json("mock-axis-binding-1.0");
    const std::string min_c_json = R"({"external_axis_binding_version":"mock-axis-binding-1.0"})";

    // 2. 合法 V2.10 外部轴完整 8 步序列（覆盖方向 -1 + 零偏换算、做法 A 可选动态限位、路径点轴数组乱序等价及非运动 WLD 步骤兼容）
    {
        auto goal8 = make_goal("v210_ext_8step", true);
        goal8.instructions.push_back(make_ext_joint_inst(
            "s01",
            R"([{"axis_id":"positioner_01.rotation","position":0.5},)"
            R"({"axis_id":"linear_track_01.translation","position":1.2}])",
            valid_c_json));
        // s02 省略 external_axis_limits，验证做法 A 自动回退使用 validator.json 本地软限位
        goal8.instructions.push_back(make_ext_linear_inst(
            "s02",
            R"([{"axis_id":"positioner_01.rotation","position":0.55},)"
            R"({"axis_id":"linear_track_01.translation","position":1.25}])",
            min_c_json));
        goal8.instructions.push_back(make_recipe_inst("WELD_PROGRAM_01"));
        goal8.instructions.push_back(make_arc_start_inst());
        // s05 两个路径点内 external_axes 顺序相反（[E1,E2] vs [E2,E1]），集合一致应合法通过
        auto fp_inst = make_follow_path_inst(
            R"([{"position_m":[0.45,0.10,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0],)"
            R"("external_axes":[{"axis_id":"positioner_01.rotation","position":0.55},)"
            R"({"axis_id":"linear_track_01.translation","position":1.25}]},)"
            R"({"position_m":[0.55,0.14,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0],)"
            R"("external_axes":[{"axis_id":"linear_track_01.translation","position":1.35},)"
            R"({"axis_id":"positioner_01.rotation","position":0.65}]}])",
            "s05",
            0.02);
        fp_inst.constraint_json = valid_c_json;
        goal8.instructions.push_back(fp_inst);
        goal8.instructions.push_back(make_measure_inst());
        goal8.instructions.push_back(make_arc_stop_inst());
        goal8.instructions.push_back(make_ext_linear_inst(
            "s08",
            R"([{"axis_id":"positioner_01.rotation","position":0.65},)"
            R"({"axis_id":"linear_track_01.translation","position":1.35}])",
            valid_c_json));

        KukaArcTechJobIR ir8;
        ASSERT_EQ(ext_mapper.map(goal8, ir8, err_msg), ErrorCode::OK) << err_msg;
        EXPECT_EQ(ir8.external_axis_binding_version, "mock-axis-binding-1.0");
        ASSERT_EQ(ir8.active_external_axes.size(), 2u);
        EXPECT_EQ(ir8.active_external_axes[0].krl_axis, "E1");
        EXPECT_EQ(ir8.active_external_axes[1].krl_axis, "E2");

        const auto &s01 = std::get<MoveJointStep>(ir8.steps[0].payload);
        ASSERT_EQ(s01.external_axes.size(), 2u);
        // E1: direction=-1, scale=180/pi, offset=10.0 => -0.5 * 180 / pi + 10.0 = -18.6478897565 deg
        EXPECT_NEAR(s01.external_axes[0].position_krl, -18.6478897565, 1e-6);
        // E2: direction=+1, scale=1000, offset=100.0 => 1.2 * 1000 + 100.0 = 1300.0 mm
        EXPECT_DOUBLE_EQ(s01.external_axes[1].position_krl, 1300.0);

        utils::KrlE6AxisDeg resolved_e6{};
        ASSERT_TRUE(utils::resolve_krl_e6axis_deg(s01, resolved_e6, err_msg)) << err_msg;
        EXPECT_TRUE(resolved_e6.e_filled[0]);
        EXPECT_TRUE(resolved_e6.e_filled[1]);
        EXPECT_FALSE(resolved_e6.e_filled[2]);
        EXPECT_NEAR(resolved_e6.e[0], -18.6478897565, 1e-6);
        EXPECT_DOUBLE_EQ(resolved_e6.e[1], 1300.0);

        EXPECT_EQ(validator.validate_ir(ir8, err_msg), ErrorCode::OK) << err_msg;
    }

    // 3. AX-T02：未知 axis_id、重复 axis_id、AxisTarget 多余字段及错误嵌套位置整批拒绝
    {
        KukaArcTechJobIR ir;
        auto unknown_goal = make_goal("ax_t02_unknown", true);
        unknown_goal.instructions.push_back(make_ext_joint_inst(
            "s01",
            R"([{"axis_id":"E1","position":0.5},{"axis_id":"linear_track_01.translation","position":1.2}])",
            min_c_json));
        EXPECT_EQ(ext_mapper.map(unknown_goal, ir, err_msg), ErrorCode::KA_JOB_INVALID);

        auto dup_goal = make_goal("ax_t02_duplicate", true);
        dup_goal.instructions.push_back(make_ext_joint_inst(
            "s01",
            R"([{"axis_id":"positioner_01.rotation","position":0.5},)"
            R"({"axis_id":"positioner_01.rotation","position":0.6}])",
            min_c_json));
        EXPECT_EQ(ext_mapper.map(dup_goal, ir, err_msg), ErrorCode::KA_JOB_INVALID);

        auto extra_field_goal = make_goal("ax_t02_extra_key", true);
        extra_field_goal.instructions.push_back(make_ext_joint_inst(
            "s01",
            R"([{"axis_id":"positioner_01.rotation","position":0.5,"unit":"rad"},)"
            R"({"axis_id":"linear_track_01.translation","position":1.2}])",
            min_c_json));
        EXPECT_EQ(ext_mapper.map(extra_field_goal, ir, err_msg), ErrorCode::KA_JOB_INVALID);

        auto top_level_fp_goal = make_goal("ax_t02_fp_top_level", true);
        AtomicInst bad_fp = make_follow_path_inst(
            R"([{"position_m":[0.45,0.10,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0]},)"
            R"({"position_m":[0.55,0.14,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0]}])");
        bad_fp.parameter_json =
            R"({"waypoints":[{"position_m":[0.45,0.10,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0]},)"
            R"({"position_m":[0.55,0.14,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0]}],)"
            R"("speed_m_s":0.02,"external_axes":[{"axis_id":"positioner_01.rotation","position":0.5}]})";
        bad_fp.constraint_json = min_c_json;
        top_level_fp_goal.instructions.push_back(bad_fp);
        EXPECT_EQ(ext_mapper.map(top_level_fp_goal, ir, err_msg), ErrorCode::KA_JOB_INVALID);
    }

    // 4. AX-T03：运动指令省略已配置的全部或部分外部轴时拒绝（禁止隐式置零）
    {
        KukaArcTechJobIR ir;
        auto omit_all_lin = make_goal("ax_t03_omit_all", true);
        omit_all_lin.instructions.push_back(make_ext_linear_inst("s01", "", min_c_json));
        ASSERT_EQ(ext_mapper.map(omit_all_lin, ir, err_msg), ErrorCode::OK) << err_msg;
        EXPECT_EQ(validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);
        EXPECT_NE(err_msg.find("省略了已配置的外部轴"), std::string::npos) << err_msg;

        auto omit_e2_lin = make_goal("ax_t03_omit_e2", true);
        omit_e2_lin.instructions.push_back(make_ext_linear_inst(
            "s01",
            R"([{"axis_id":"positioner_01.rotation","position":0.5}])",
            min_c_json));
        ASSERT_EQ(ext_mapper.map(omit_e2_lin, ir, err_msg), ErrorCode::OK) << err_msg;
        EXPECT_EQ(validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);
        EXPECT_NE(err_msg.find("linear_track_01.translation"), std::string::npos) << err_msg;
    }

    // 5. AX-T04：本地软限位越界、动态收紧限位越界、TIGHTEN_ONLY 防放宽以及标定偏置无交集拒绝
    {
        KukaArcTechJobIR ir;
        // 5a. 无动态限位时，E2 = 2.0 m -> 2000 + 100 = 2100 mm > validator.json E2.max (2000 mm)
        auto local_over = make_goal("ax_t04_local_over", true);
        local_over.instructions.push_back(make_ext_linear_inst(
            "s01",
            R"([{"axis_id":"positioner_01.rotation","position":0.5},)"
            R"({"axis_id":"linear_track_01.translation","position":2.0}])",
            min_c_json));
        ASSERT_EQ(ext_mapper.map(local_over, ir, err_msg), ErrorCode::OK) << err_msg;
        EXPECT_EQ(validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);
        EXPECT_NE(err_msg.find("E2"), std::string::npos) << err_msg;

        // 5b. 动态限位将 E1 收紧到 [-0.2, 0.2] rad（换算后 [-1.4592, 21.4592] deg），目标 0.5 rad（-18.6479 deg）被拒
        const std::string tight_c_json =
            R"({"external_axis_binding_version":"mock-axis-binding-1.0","external_axis_limits":[)"
            R"({"axis_id":"positioner_01.rotation","position_min":-0.2,"position_max":0.2,)"
            R"("max_velocity":0.25,"max_acceleration":0.5,"position_tolerance":0.01,"settle_velocity":0.01}]})";
        auto tight_over = make_goal("ax_t04_tight_over", true);
        tight_over.instructions.push_back(make_ext_joint_inst(
            "s01",
            R"([{"axis_id":"positioner_01.rotation","position":0.5},)"
            R"({"axis_id":"linear_track_01.translation","position":1.0}])",
            tight_c_json));
        ASSERT_EQ(ext_mapper.map(tight_over, ir, err_msg), ErrorCode::OK) << err_msg;
        EXPECT_EQ(validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);
        EXPECT_NE(err_msg.find("positioner_01.rotation"), std::string::npos) << err_msg;

        // 5c. 动态限位试图放宽 E2 到 [0.0, 5.0] m（[100, 5100] mm），交集仍受本地 2000 mm 限制，目标 2.5 m 被拒
        const std::string wide_c_json =
            R"({"external_axis_binding_version":"mock-axis-binding-1.0","external_axis_limits":[)"
            R"({"axis_id":"linear_track_01.translation","position_min":0.0,"position_max":5.0,)"
            R"("max_velocity":0.1,"max_acceleration":0.2,"position_tolerance":0.001,"settle_velocity":0.001}]})";
        auto wide_over = make_goal("ax_t04_no_widen", true);
        wide_over.instructions.push_back(make_ext_joint_inst(
            "s01",
            R"([{"axis_id":"positioner_01.rotation","position":0.2},)"
            R"({"axis_id":"linear_track_01.translation","position":2.5}])",
            wide_c_json));
        ASSERT_EQ(ext_mapper.map(wide_over, ir, err_msg), ErrorCode::OK) << err_msg;
        EXPECT_EQ(validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);

        // 5d. 动态限位区间 [-2.0, -0.5] m 换算为 [-1900, -400] mm，与本地 E2 [0, 2000] mm 无交集
        const std::string disjoint_c_json =
            R"({"external_axis_binding_version":"mock-axis-binding-1.0","external_axis_limits":[)"
            R"({"axis_id":"linear_track_01.translation","position_min":-2.0,"position_max":-0.5,)"
            R"("max_velocity":0.1,"max_acceleration":0.2,"position_tolerance":0.001,"settle_velocity":0.001}]})";
        auto disjoint_goal = make_goal("ax_t04_disjoint", true);
        disjoint_goal.instructions.push_back(make_ext_joint_inst(
            "s01",
            R"([{"axis_id":"positioner_01.rotation","position":0.2},)"
            R"({"axis_id":"linear_track_01.translation","position":-1.0}])",
            disjoint_c_json));
        ASSERT_EQ(ext_mapper.map(disjoint_goal, ir, err_msg), ErrorCode::OK) << err_msg;
        EXPECT_EQ(validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);
        EXPECT_NE(err_msg.find("无交集"), std::string::npos) << err_msg;
    }

    // 6. AX-T05：ROB-015 某路径点缺失 external_axes 或轴 ID 集合不完整
    {
        KukaArcTechJobIR ir;
        auto fp_missing_wp1 = make_goal("ax_t05_missing_wp1", true);
        auto inst1 = make_follow_path_inst(
            R"([{"position_m":[0.45,0.10,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0],)"
            R"("external_axes":[{"axis_id":"positioner_01.rotation","position":0.5},)"
            R"({"axis_id":"linear_track_01.translation","position":1.2}]},)"
            R"({"position_m":[0.55,0.14,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0]}])");
        inst1.constraint_json = min_c_json;
        fp_missing_wp1.instructions.push_back(inst1);
        ASSERT_EQ(ext_mapper.map(fp_missing_wp1, ir, err_msg), ErrorCode::OK) << err_msg;
        EXPECT_EQ(validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);
        EXPECT_NE(err_msg.find("waypoints[1]"), std::string::npos) << err_msg;

        auto fp_partial_wp1 = make_goal("ax_t05_partial_wp1", true);
        auto inst2 = make_follow_path_inst(
            R"([{"position_m":[0.45,0.10,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0],)"
            R"("external_axes":[{"axis_id":"positioner_01.rotation","position":0.5},)"
            R"({"axis_id":"linear_track_01.translation","position":1.2}]},)"
            R"({"position_m":[0.55,0.14,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0],)"
            R"("external_axes":[{"axis_id":"positioner_01.rotation","position":0.6}]}])");
        inst2.constraint_json = min_c_json;
        fp_partial_wp1.instructions.push_back(inst2);
        ASSERT_EQ(ext_mapper.map(fp_partial_wp1, ir, err_msg), ErrorCode::OK) << err_msg;
        EXPECT_EQ(validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);
        EXPECT_NE(err_msg.find("linear_track_01.translation"), std::string::npos) << err_msg;
    }

    // 7. AX-T06：运动步骤缺失 external_axis_binding_version 或任意步骤绑定版本不匹配时拒绝
    {
        KukaArcTechJobIR ir;
        auto missing_ver_goal = make_goal("ax_t06_missing_ver", true);
        missing_ver_goal.instructions.push_back(make_ext_joint_inst(
            "s01",
            R"([{"axis_id":"positioner_01.rotation","position":0.5},)"
            R"({"axis_id":"linear_track_01.translation","position":1.2}])",
            R"({"settle_duration_ms":200})"));
        ASSERT_EQ(ext_mapper.map(missing_ver_goal, ir, err_msg), ErrorCode::OK) << err_msg;
        EXPECT_EQ(validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);
        EXPECT_NE(err_msg.find("external_axis_binding_version"), std::string::npos) << err_msg;

        auto mismatch_ver_goal = make_goal("ax_t06_mismatch_ver", true);
        mismatch_ver_goal.instructions.push_back(make_ext_joint_inst(
            "s01",
            R"([{"axis_id":"positioner_01.rotation","position":0.5},)"
            R"({"axis_id":"linear_track_01.translation","position":1.2}])",
            R"({"external_axis_binding_version":"mock-axis-binding-2.0"})"));
        ASSERT_EQ(ext_mapper.map(mismatch_ver_goal, ir, err_msg), ErrorCode::OK) << err_msg;
        EXPECT_EQ(validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);
        EXPECT_NE(err_msg.find("mock-axis-binding-2.0"), std::string::npos) << err_msg;

        auto wld_conflict_ver_goal = make_goal("ax_t06_wld_mismatch", true);
        AtomicInst bad_recipe = make_recipe_inst("WELD_PROGRAM_01");
        bad_recipe.constraint_json = R"({"external_axis_binding_version":"stale-binding-0.9"})";
        wld_conflict_ver_goal.instructions.push_back(bad_recipe);
        ASSERT_EQ(ext_mapper.map(wld_conflict_ver_goal, ir, err_msg), ErrorCode::OK) << err_msg;
        EXPECT_EQ(validator.validate_ir(ir, err_msg), ErrorCode::KA_JOB_INVALID);
    }
}

// V2.10 阶段三：.dat E6AXIS/E6POS 外部轴渲染、artifact_manifest 绑定摘要与 1.1.0 结果契约（AX-T07）单测
TEST(KukaArcTechAdapterTest, ExternalAxisDatRenderingManifestAndResultContractAXT07) {
    JobValidator validator(validator_config_path());
    TemplateEngine engine(templates_root_path());
    StaticChecker checker(validator_config_path());
    std::string err_msg;

    // 1. 纯 6 轴工作站回归：.dat E1..E6 保持 0.0，manifest 与 result_json 不输出任何 external_axis_* 扩展字段
    {
        MapperConfig six_axis_cfg = load_mapper_config(mapper_config_path());
        six_axis_cfg.external_axis_binding_version.clear();
        six_axis_cfg.external_joint_map.clear();
        six_axis_cfg.external_axis_map.clear();
        SemanticMapper mapper6(six_axis_cfg);

        auto goal6 = make_goal("stage3_six_axis_reg", true);
        goal6.instructions.push_back(make_joint_inst("s01"));
        goal6.instructions.push_back(make_linear_inst("s02"));
        goal6.instructions.push_back(make_follow_path_inst(
            R"([{"position_m":[0.45,0.10,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0]},)"
            R"({"position_m":[0.55,0.14,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0]}])",
            "s03",
            0.02));

        KukaArcTechJobIR ir6;
        ASSERT_EQ(mapper6.map(goal6, ir6, err_msg), ErrorCode::OK) << err_msg;
        ASSERT_EQ(validator.validate_ir(ir6, err_msg), ErrorCode::OK) << err_msg;

        ProgramPackage pkg6;
        ASSERT_EQ(engine.render(ir6, pkg6, err_msg), ErrorCode::OK) << err_msg;
        EXPECT_NE(
            pkg6.dat_content.find(",E1 0.0,E2 0.0,E3 0.0,E4 0.0,E5 0.0,E6 0.0}"),
            std::string::npos);
        ASSERT_EQ(
            checker.check_and_build_manifest(
                ir6, to_transport_mode_string(TransportMode::MOCK), pkg6, err_msg),
            ErrorCode::OK)
            << err_msg;
        const auto manifest6 = nlohmann::json::parse(pkg6.manifest_json);
        EXPECT_FALSE(manifest6.contains("external_axis_binding_version"));
        EXPECT_FALSE(manifest6.contains("external_axes"));

        auto transport6 = std::make_shared<MockKrcTransport>();
        ProgramExecutor exec6(transport6, 5);
        std::atomic<bool> stop_flag{false};
        const ExecutionResult res6 = exec6.execute(ir6, stop_flag, nullptr, &pkg6);
        ASSERT_EQ(res6.outcome, ExecutionOutcome::SUCCEEDED) << res6.message;
        ASSERT_EQ(res6.error_code, ErrorCode::OK);
        const auto res_doc6 = nlohmann::json::parse(res6.result_json);
        ASSERT_EQ(res_doc6.at("step_results").size(), 3u);
        for (std::size_t idx = 0; idx < 3u; ++idx) {
            const auto &sr = res_doc6.at("step_results").at(idx);
            EXPECT_FALSE(sr.at("payload").contains("external_axis_binding_version"));
            EXPECT_FALSE(sr.at("payload").contains("external_axis_states"));
            EXPECT_FALSE(sr.at("payload").contains("external_axis_tracking"));
            EXPECT_FALSE(sr.at("payload").contains("external_axis_waypoints_completed"));
            EXPECT_FALSE(sr.at("evidence").contains("external_axis_binding_version"));
        }
    }

    // 2. V2.10 外部轴完整 8 步编译与执行：核对 .dat E6AXIS/E6POS 换算实值、manifest 绑定快照及 1.1.0 SI 结果回传
    SemanticMapper ext_mapper(make_v210_two_ext_axis_mapper_config());
    const std::string valid_c_json = make_default_ext_constraint_json("mock-axis-binding-1.0");

    auto goal8 = make_goal("stage3_ext_8step", true);
    goal8.instructions.push_back(make_ext_joint_inst(
        "inst_weld_ext_01",
        R"([{"axis_id":"positioner_01.rotation","position":0.5},)"
        R"({"axis_id":"linear_track_01.translation","position":1.2}])",
        valid_c_json));
    goal8.instructions.push_back(make_ext_linear_inst(
        "inst_weld_ext_02",
        R"([{"axis_id":"positioner_01.rotation","position":0.55},)"
        R"({"axis_id":"linear_track_01.translation","position":1.25}])",
        valid_c_json));
    goal8.instructions.push_back(make_recipe_inst("WELD_PROGRAM_01"));
    goal8.instructions.push_back(make_arc_start_inst());
    // ROB-015 共 3 个轨迹点，且末点故意调换 external_axes 顺序，验证 .dat 按 E1/E2 槽位落盘且回传保持首点逻辑轴顺序
    auto fp_inst = make_follow_path_inst(
        R"([{"position_m":[0.45,0.10,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0],)"
        R"("external_axes":[{"axis_id":"positioner_01.rotation","position":0.55},)"
        R"({"axis_id":"linear_track_01.translation","position":1.25}]},)"
        R"({"position_m":[0.50,0.12,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0],)"
        R"("external_axes":[{"axis_id":"positioner_01.rotation","position":0.60},)"
        R"({"axis_id":"linear_track_01.translation","position":1.30}]},)"
        R"({"position_m":[0.55,0.14,0.35],"quaternion_xyzw":[0.0,0.0,0.0,1.0],)"
        R"("external_axes":[{"axis_id":"linear_track_01.translation","position":1.35},)"
        R"({"axis_id":"positioner_01.rotation","position":0.65}]}])",
        "inst_weld_ext_05",
        0.02);
    fp_inst.constraint_json = valid_c_json;
    goal8.instructions.push_back(fp_inst);
    goal8.instructions.push_back(make_measure_inst());
    goal8.instructions.push_back(make_arc_stop_inst());
    goal8.instructions.push_back(make_ext_linear_inst(
        "inst_weld_ext_08",
        R"([{"axis_id":"positioner_01.rotation","position":0.65},)"
        R"({"axis_id":"linear_track_01.translation","position":1.35}])",
        valid_c_json));

    KukaArcTechJobIR ir8;
    ASSERT_EQ(ext_mapper.map(goal8, ir8, err_msg), ErrorCode::OK) << err_msg;
    ASSERT_EQ(validator.validate_ir(ir8, err_msg), ErrorCode::OK) << err_msg;

    ProgramPackage pkg8;
    ASSERT_EQ(engine.render(ir8, pkg8, err_msg), ErrorCode::OK) << err_msg;
    // E1: direction=-1, offset=10.0 deg; E2: direction=1, offset=100.0 mm; E3..E6 未配置保持 0.0
    EXPECT_NE(
        pkg8.dat_content.find("DECL E6AXIS XJ1={"),
        std::string::npos);
    EXPECT_NE(
        pkg8.dat_content.find(",E1 -18.648,E2 1300.000,E3 0.0,E4 0.0,E5 0.0,E6 0.0}"),
        std::string::npos)
        << pkg8.dat_content;
    EXPECT_NE(
        pkg8.dat_content.find("DECL E6POS XP2={X 450.000,Y 100.000,Z 350.000,"),
        std::string::npos)
        << pkg8.dat_content;
    EXPECT_NE(
        pkg8.dat_content.find(",E1 -21.513,E2 1350.000,E3 0.0,E4 0.0,E5 0.0,E6 0.0}"),
        std::string::npos)
        << pkg8.dat_content;
    EXPECT_NE(
        pkg8.dat_content.find(",E1 -24.377,E2 1400.000,E3 0.0,E4 0.0,E5 0.0,E6 0.0}"),
        std::string::npos)
        << pkg8.dat_content;
    EXPECT_NE(
        pkg8.dat_content.find(",E1 -27.242,E2 1450.000,E3 0.0,E4 0.0,E5 0.0,E6 0.0}"),
        std::string::npos)
        << pkg8.dat_content;

    ASSERT_EQ(
        checker.check_and_build_manifest(
            ir8, to_transport_mode_string(TransportMode::MOCK), pkg8, err_msg),
        ErrorCode::OK)
        << err_msg;
    const auto manifest8 = nlohmann::json::parse(pkg8.manifest_json);
    EXPECT_EQ(manifest8.at("external_axis_binding_version"), "mock-axis-binding-1.0");
    ASSERT_EQ(manifest8.at("external_axes").size(), 2u);
    EXPECT_EQ(manifest8.at("external_axes").at(0).at("axis_id"), "positioner_01.rotation");
    EXPECT_EQ(manifest8.at("external_axes").at(0).at("krl_axis"), "E1");
    EXPECT_EQ(manifest8.at("external_axes").at(0).at("type"), "revolute");
    EXPECT_EQ(manifest8.at("external_axes").at(0).at("unit"), "deg");
    EXPECT_EQ(manifest8.at("external_axes").at(0).at("direction"), -1);
    EXPECT_DOUBLE_EQ(manifest8.at("external_axes").at(0).at("offset").get<double>(), 10.0);
    EXPECT_EQ(manifest8.at("external_axes").at(1).at("axis_id"), "linear_track_01.translation");
    EXPECT_EQ(manifest8.at("external_axes").at(1).at("krl_axis"), "E2");
    EXPECT_EQ(manifest8.at("external_axes").at(1).at("type"), "prismatic");
    EXPECT_EQ(manifest8.at("external_axes").at(1).at("unit"), "mm");

    auto transport8 = std::make_shared<MockKrcTransport>();
    ProgramExecutor exec8(transport8, 5);
    std::atomic<bool> stop_flag{false};
    const ExecutionResult res8 = exec8.execute(ir8, stop_flag, nullptr, &pkg8);
    ASSERT_EQ(res8.outcome, ExecutionOutcome::SUCCEEDED) << res8.message;
    ASSERT_EQ(res8.error_code, ErrorCode::OK);
    const auto res_doc8 = nlohmann::json::parse(res8.result_json);
    EXPECT_EQ(res_doc8.at("contract_version"), "1.0");
    EXPECT_EQ(res_doc8.at("mode"), "MOCK");
    ASSERT_EQ(res_doc8.at("step_results").size(), 8u);

    // 核对 ROB-010 (index=0) 与 ROB-015 (index=4) 的 1.1.0 SI 字段及非运动 WLD 步骤 (index=2,3,5,6) 纯净度
    const auto &sr0 = res_doc8.at("step_results").at(0);
    EXPECT_EQ(sr0.at("payload").at("external_axis_binding_version"), "mock-axis-binding-1.0");
    EXPECT_FALSE(sr0.at("payload").contains("external_axis_waypoints_completed"));
    ASSERT_EQ(sr0.at("payload").at("external_axis_states").size(), 2u);
    EXPECT_EQ(
        sr0.at("payload").at("external_axis_states").at(0).at("axis_id"),
        "positioner_01.rotation");
    EXPECT_DOUBLE_EQ(
        sr0.at("payload").at("external_axis_states").at(0).at("position").get<double>(), 0.5);
    EXPECT_DOUBLE_EQ(
        sr0.at("payload").at("external_axis_states").at(0).at("velocity").get<double>(), 0.0);
    EXPECT_EQ(sr0.at("payload").at("external_axis_states").at(0).at("unit"), "rad");
    EXPECT_TRUE(sr0.at("payload").at("external_axis_states").at(0).at("valid").get<bool>());
    EXPECT_FALSE(
        sr0.at("payload").at("external_axis_states").at(0).at("observed_at").get<std::string>().empty());
    EXPECT_EQ(
        sr0.at("payload").at("external_axis_states").at(1).at("axis_id"),
        "linear_track_01.translation");
    EXPECT_DOUBLE_EQ(
        sr0.at("payload").at("external_axis_states").at(1).at("position").get<double>(), 1.2);
    EXPECT_EQ(sr0.at("payload").at("external_axis_states").at(1).at("unit"), "m");
    ASSERT_EQ(sr0.at("payload").at("external_axis_tracking").size(), 2u);
    EXPECT_EQ(sr0.at("payload").at("external_axis_tracking").at(0).at("unit"), "rad");
    EXPECT_TRUE(sr0.at("payload").at("external_axis_tracking").at(0).at("settled").get<bool>());
    EXPECT_EQ(sr0.at("payload").at("external_axis_tracking").at(1).at("unit"), "m");
    EXPECT_TRUE(sr0.at("payload").at("external_axis_tracking").at(1).at("settled").get<bool>());
    EXPECT_EQ(sr0.at("evidence").at("external_axis_binding_version"), "mock-axis-binding-1.0");
    EXPECT_EQ(sr0.at("evidence").at("external_axis_validation"), "MOCK_ONLY");

    const auto &sr4 = res_doc8.at("step_results").at(4);
    EXPECT_EQ(sr4.at("payload").at("completed_waypoints"), 3u);
    EXPECT_EQ(sr4.at("payload").at("external_axis_waypoints_completed"), 3u);
    ASSERT_EQ(sr4.at("payload").at("external_axis_states").size(), 2u);
    EXPECT_EQ(
        sr4.at("payload").at("external_axis_states").at(0).at("axis_id"),
        "positioner_01.rotation");
    EXPECT_DOUBLE_EQ(
        sr4.at("payload").at("external_axis_states").at(0).at("position").get<double>(), 0.65);
    EXPECT_EQ(
        sr4.at("payload").at("external_axis_states").at(1).at("axis_id"),
        "linear_track_01.translation");
    EXPECT_DOUBLE_EQ(
        sr4.at("payload").at("external_axis_states").at(1).at("position").get<double>(), 1.35);

    for (const std::size_t wld_idx : {2u, 3u, 5u, 6u}) {
        const auto &wld_sr = res_doc8.at("step_results").at(wld_idx);
        EXPECT_FALSE(wld_sr.at("payload").contains("external_axis_binding_version"));
        EXPECT_FALSE(wld_sr.at("payload").contains("external_axis_states"));
        EXPECT_FALSE(wld_sr.at("evidence").contains("external_axis_binding_version"));
    }

    // 3. TemplateEngine 直构 IR 防呆：非有限外部轴原生值或 ROB-015 外部轴路径点数量不匹配时必须拒绝渲染
    {
        KukaArcTechJobIR bad_ir = ir8;
        std::get<MoveLinearStep>(bad_ir.steps[1].payload).external_axes[0].position_krl =
            std::numeric_limits<double>::quiet_NaN();
        ProgramPackage dummy_pkg;
        EXPECT_EQ(engine.render(bad_ir, dummy_pkg, err_msg), ErrorCode::KA_TEMPLATE_RENDER_FAILED);

        KukaArcTechJobIR mismatch_fp_ir = ir8;
        std::get<FollowPathStep>(mismatch_fp_ir.steps[4].payload).waypoint_external_axes.pop_back();
        EXPECT_EQ(
            engine.render(mismatch_fp_ir, dummy_pkg, err_msg),
            ErrorCode::KA_TEMPLATE_RENDER_FAILED);
    }
}
