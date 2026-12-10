// 本文件实现 TemplateEngine：根据作业是否为实焊模式选择 dry_run_motion 或 straight_weld 黄金模板，
// 将 KukaArcTechJobIR 各步骤按类型渲染为 KSS 8.x 风格的运动/起收弧指令与点位/工艺数据声明，
// 并完成严格白名单占位符替换与 CRLF 换行规范化。

#include "compiler/template_engine.h"

#include "compiler/weld_recipe_loader.h"
#include "utils/krl_utils.h"
#include "utils/package_path.h"

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

#include <nlohmann/json.hpp>

namespace {

bool read_text_file(const std::filesystem::path &path, std::string &out) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs.is_open()) {
        return false;
    }
    std::ostringstream oss;
    oss << ifs.rdbuf();
    out = oss.str();
    return true;
}

// 判断 IR 序列中是否包含引弧或收弧步骤（配合 dry_run 决定是否启用实焊模板）
bool has_arc_step(const KukaArcTechJobIR &job_ir) {
    for (const auto &step : job_ir.steps) {
        if (std::holds_alternative<ArcStartStep>(step.payload) ||
            std::holds_alternative<ArcStopStep>(step.payload)) {
            return true;
        }
    }
    return false;
}

// 提取作业中第一条配方选择步骤对应的 WDAT 名称，用于模板头部元信息展示与清单记录
std::string first_wdat_ref(const KukaArcTechJobIR &job_ir) {
    for (const auto &step : job_ir.steps) {
        if (const auto *recipe = std::get_if<RecipeSelectStep>(&step.payload)) {
            if (!recipe->weld_data_ref.empty()) {
                return recipe->weld_data_ref;
            }
        }
    }
    return "";
}

// 向 .dat 写入笛卡尔目标点 E6POS（不写 S/T 以适配逆解未指定的空间轨迹，已配置外部轴输出原生 deg/mm，未配置槽位置 0.0）与 FDAT
void append_e6pos_and_fdat(
    std::ostringstream &dat_body,
    const std::string &point_name,
    const KukaPose &pose,
    const utils::KrlExternalAxesValues &ext_axes,
    int tool_no,
    int base_no) {
    dat_body << "DECL E6POS X" << point_name << "={"
             << "X " << utils::format_fixed(pose.x)
             << ",Y " << utils::format_fixed(pose.y)
             << ",Z " << utils::format_fixed(pose.z)
             << ",A " << utils::format_fixed(pose.a)
             << ",B " << utils::format_fixed(pose.b)
             << ",C " << utils::format_fixed(pose.c);
    for (std::size_t e_idx = 0; e_idx < utils::kKrlExternalAxisCount; ++e_idx) {
        dat_body << ",E" << (e_idx + 1) << " "
                 << (ext_axes.e_filled[e_idx] ? utils::format_fixed(ext_axes.e[e_idx])
                                              : std::string("0.0"));
    }
    dat_body << "}\n";
    dat_body << "DECL FDAT F" << point_name << "={TOOL_NO " << tool_no
             << ",BASE_NO " << base_no
             << ",IPO_FRAME #BASE,POINT2[] \" \"}\n";
}

// 向 .dat 写入直线运动动态参数块 LDAT
void append_ldat(
    std::ostringstream &dat_body,
    const std::string &ldat_name,
    double vel_m_s,
    double acc_pct) {
    dat_body << "DECL LDAT L" << ldat_name << "={VEL " << utils::format_fixed(vel_m_s, 4)
             << ",ACC " << utils::format_fixed(acc_pct)
             << ",APO_DIST 500.000,APO_FAC 50.0000,AXIS_VEL 100.000,"
             << "AXIS_ACC " << utils::format_fixed(acc_pct)
             << ",ORI_TYP #VAR,CIRC_TYP #BASE,JERK_FAC 50.0000,"
             << "GEAR_JERK 100.000,EXAX_IGN 0}\n";
}

// 向 .src 写入 KSS 8.x 样条直线运动指令 SLIN
void append_slin_motion(
    std::ostringstream &src_body,
    const std::string &point_name,
    const std::string &ldat_name,
    double vel_m_s) {
    src_body << "SLIN X" << point_name
             << " WITH $VEL = SVEL_CP(" << utils::format_fixed(vel_m_s, 4) << ", , L" << ldat_name
             << "), $TOOL = STOOL2(F" << point_name
             << "), $BASE = SBASE(F" << point_name << ".BASE_NO)"
             << ", $IPO_MODE = SIPO_MODE(F" << point_name << ".IPO_FRAME)"
             << ", $LOAD = SLOAD(F" << point_name << ".TOOL_NO)"
             << ", $ACC = SACC_CP(L" << ldat_name
             << "), $ORI_TYPE = SORI_TYP(L" << ldat_name
             << "), $APO = SAPO(L" << ldat_name
             << "), $JERK = SJERK(L" << ldat_name
             << "), $COLLMON_TOL_PRO[1] = USE_CM_PRO_VALUES(0)\n";
}

// 逐步渲染共享上下文：维护点位/参数递增序号、当前生效配方与焊缝开关状态，以及输出的指令与数据流
struct StepRenderContext {
    bool is_real_weld{false};
    int tool_no{1};
    int base_no{0};
    uint32_t seam_id{0};
    const WeldRecipesConfig &recipes_cfg;

    int pt_idx{0};
    int pdat_idx{0};
    int ldat_idx{0};
    std::string active_wdat_ref;
    int open_seam_idx{0};
    std::vector<SeamWeldDecl> seam_decls;

    std::ostringstream summary_oss;
    std::ostringstream src_body;
    std::ostringstream dat_body;
};

// ROB-010 关节运动步骤：生成 E6AXIS / FDAT / PDAT 数据声明与 SPTP 指令
bool render_step_krl(
    const MoveJointStep &payload,
    StepRenderContext &ctx,
    std::string &error_message) {
    utils::KrlE6AxisDeg axis_deg{};
    if (!utils::resolve_krl_e6axis_deg(payload, axis_deg, error_message)) {
        return false;
    }
    ++ctx.pt_idx;
    ++ctx.pdat_idx;
    const std::string j_name = "J" + std::to_string(ctx.pt_idx);
    const std::string pdat_name = "PDAT" + std::to_string(ctx.pdat_idx);
    // 将 rad/s 与 rad/s^2 映射到 [1, 100]% 关节速度与加速度百分比
    const double vel_pct = std::clamp((payload.max_velocity_rad_s / 3.14) * 100.0, 1.0, 100.0);
    const double acc_pct =
        std::clamp((payload.max_acceleration_rad_s2 / 10.0) * 100.0, 1.0, 100.0);

    ctx.dat_body << "DECL E6AXIS X" << j_name << "={"
                 << "A1 " << utils::format_fixed(axis_deg.a[0])
                 << ",A2 " << utils::format_fixed(axis_deg.a[1])
                 << ",A3 " << utils::format_fixed(axis_deg.a[2])
                 << ",A4 " << utils::format_fixed(axis_deg.a[3])
                 << ",A5 " << utils::format_fixed(axis_deg.a[4])
                 << ",A6 " << utils::format_fixed(axis_deg.a[5]);
    for (std::size_t e_idx = 0; e_idx < utils::kKrlExternalAxisCount; ++e_idx) {
        ctx.dat_body << ",E" << (e_idx + 1) << " "
                     << (axis_deg.e_filled[e_idx] ? utils::format_fixed(axis_deg.e[e_idx])
                                                  : std::string("0.0"));
    }
    ctx.dat_body << "}\n";
    ctx.dat_body << "DECL FDAT F" << j_name << "={TOOL_NO " << ctx.tool_no
                 << ",BASE_NO " << ctx.base_no
                 << ",IPO_FRAME #BASE,POINT2[] \" \"}\n";
    ctx.dat_body << "DECL PDAT P" << pdat_name << "={VEL " << utils::format_fixed(vel_pct)
                 << ",ACC " << utils::format_fixed(acc_pct)
                 << ",APO_DIST 500.000,APO_MODE #CDIS,GEAR_JERK 100.000,EXAX_IGN 0}\n";

    ctx.src_body << "SPTP X" << j_name
                 << " WITH $VEL_AXIS[1] = SVEL_JOINT(" << utils::format_fixed(vel_pct, 1)
                 << "), $TOOL = STOOL2(F" << j_name
                 << "), $BASE = SBASE(F" << j_name << ".BASE_NO)"
                 << ", $IPO_MODE = SIPO_MODE(F" << j_name << ".IPO_FRAME)"
                 << ", $LOAD = SLOAD(F" << j_name << ".TOOL_NO)"
                 << ", $ACC_AXIS[1] = SACC_JOINT(P" << pdat_name
                 << "), $APO = SAPO_PTP(P" << pdat_name
                 << "), $GEAR_JERK[1] = SGEAR_JERK(P" << pdat_name
                 << "), $COLLMON_TOL_PRO[1] = USE_CM_PRO_VALUES(0)\n";
    return true;
}

// ROB-011 笛卡尔直线运动步骤：生成单点 E6POS / FDAT / LDAT 与 SLIN 指令
bool render_step_krl(
    const MoveLinearStep &payload,
    StepRenderContext &ctx,
    std::string &error_message) {
    utils::KrlExternalAxesValues ext_axes{};
    if (!utils::resolve_krl_external_axes(payload.external_axes, ext_axes, error_message)) {
        error_message = "move_linear " + error_message;
        return false;
    }
    ++ctx.pt_idx;
    ++ctx.ldat_idx;
    const std::string p_name = "P" + std::to_string(ctx.pt_idx);
    const std::string ldat_name = "CPDAT" + std::to_string(ctx.ldat_idx);
    const double vel = std::max(0.001, payload.speed_m_s);
    const double acc_pct = std::clamp((payload.acceleration_m_s2 / 5.0) * 100.0, 1.0, 100.0);

    append_e6pos_and_fdat(
        ctx.dat_body, p_name, payload.target_pose, ext_axes, ctx.tool_no, ctx.base_no);
    append_ldat(ctx.dat_body, ldat_name, vel, acc_pct);
    append_slin_motion(ctx.src_body, p_name, ldat_name, vel);
    return true;
}

// ROB-015 连续路径跟随步骤：共用一组 LDAT，按顺序展开所有轨迹点为 SLIN 指令
bool render_step_krl(
    const FollowPathStep &payload,
    StepRenderContext &ctx,
    std::string &error_message) {
    if (!payload.waypoint_external_axes.empty() &&
        payload.waypoint_external_axes.size() != payload.waypoints.size()) {
        error_message = "follow_path 路径点外部轴目标数量与 waypoints 数量不一致。";
        return false;
    }
    ++ctx.ldat_idx;
    const std::string ldat_name = "CPDAT" + std::to_string(ctx.ldat_idx);
    const double vel = std::max(0.001, payload.speed_m_s);

    append_ldat(ctx.dat_body, ldat_name, vel, 100.0);
    for (std::size_t i = 0; i < payload.waypoints.size(); ++i) {
        utils::KrlExternalAxesValues ext_axes{};
        if (!payload.waypoint_external_axes.empty() &&
            !utils::resolve_krl_external_axes(
                payload.waypoint_external_axes[i], ext_axes, error_message)) {
            error_message = "follow_path[" + std::to_string(i) + "] " + error_message;
            return false;
        }
        ++ctx.pt_idx;
        const std::string p_name = "P" + std::to_string(ctx.pt_idx);
        append_e6pos_and_fdat(
            ctx.dat_body, p_name, payload.waypoints[i], ext_axes, ctx.tool_no, ctx.base_no);
        append_slin_motion(ctx.src_body, p_name, ldat_name, vel);
    }
    return true;
}

// WLD-003 焊接配方选择步骤：切换后续起弧所使用的当前激活 WDAT 名称
bool render_step_krl(
    const RecipeSelectStep &payload,
    StepRenderContext &ctx,
    std::string &) {
    ctx.active_wdat_ref = payload.weld_data_ref;
    ctx.src_body << "; WLD-003 SelectWeldProgram program_id="
                 << utils::sanitize_krl_comment_field(payload.program_id)
                 << " -> WDAT=" << utils::sanitize_krl_comment_field(payload.weld_data_ref)
                 << "\n";
    return true;
}

// WLD-015 引弧步骤：空跑模式仅输出抑制引弧注释；实焊模式按当前配方分配焊缝序号并生成 Arc_On 调用
bool render_step_krl(
    const ArcStartStep &payload,
    StepRenderContext &ctx,
    std::string &error_message) {
    if (!ctx.is_real_weld) {
        ctx.src_body << "; DRY_RUN: arc ignition suppressed (WLD-015 profile="
                     << utils::sanitize_krl_comment_field(payload.start_profile_id) << ")\n";
        return true;
    }

    if (ctx.open_seam_idx != 0) {
        error_message = "模板渲染失败：前一次引弧尚未收弧（Arc_On 不能重复嵌套）。";
        return false;
    }
    if (ctx.active_wdat_ref.empty()) {
        error_message = "模板渲染失败：引弧步骤前缺少有效的焊接配方选择（WLD-003）。";
        return false;
    }
    const auto r_it = ctx.recipes_cfg.recipes.find(ctx.active_wdat_ref);
    if (r_it == ctx.recipes_cfg.recipes.end()) {
        error_message =
            "weld_recipes.json 中未找到配方 '" + ctx.active_wdat_ref + "' 的焊接参数组。";
        return false;
    }

    WeldRecipeBundle bundle = r_it->second;
    if (!payload.start_profile_id.empty()) {
        const auto ov_it = ctx.recipes_cfg.start_overrides.find(payload.start_profile_id);
        if (ov_it != ctx.recipes_cfg.start_overrides.end()) {
            bundle.as_wdat = ov_it->second;
        }
    }

    const int cur_seam = static_cast<int>(ctx.seam_decls.size()) + 1;
    ctx.seam_decls.push_back(SeamWeldDecl{cur_seam, ctx.active_wdat_ref, std::move(bundle)});
    ctx.open_seam_idx = cur_seam;

    ctx.src_body << "; WLD-015 StartArc profile="
                 << utils::sanitize_krl_comment_field(payload.start_profile_id)
                 << " wdat=" << utils::sanitize_krl_comment_field(ctx.active_wdat_ref)
                 << " seam_id=" << ctx.seam_id
                 << " lease_ms=" << payload.lease_ms << "\n";
    ctx.src_body << "Arc_On(1, AS_WDAT" << cur_seam
                 << ", ATBg_StartErrSetField[" << cur_seam
                 << "], AW_WDAT" << cur_seam
                 << ", WV_WDAT" << cur_seam
                 << ", ATBg_WeldErrSetField[" << cur_seam
                 << "], #StdArcOn, \"\")\n";
    return true;
}

// WLD-016 收弧步骤：空跑模式输出注释；实焊模式闭合当前焊缝并生成带弧坑参数的 Arc_Off 调用
bool render_step_krl(
    const ArcStopStep &payload,
    StepRenderContext &ctx,
    std::string &error_message) {
    if (!ctx.is_real_weld) {
        ctx.src_body << "; DRY_RUN: arc stop suppressed (WLD-016 crater="
                     << utils::sanitize_krl_comment_field(payload.crater_profile_id) << ")\n";
        return true;
    }

    if (ctx.open_seam_idx <= 0 ||
        static_cast<std::size_t>(ctx.open_seam_idx) > ctx.seam_decls.size()) {
        error_message = "模板渲染失败：收弧步骤（Arc_Off）缺少前置配对的引弧步骤。";
        return false;
    }
    auto &seam_decl = ctx.seam_decls[static_cast<std::size_t>(ctx.open_seam_idx - 1)];
    if (!payload.crater_profile_id.empty()) {
        const auto ov_it = ctx.recipes_cfg.crater_overrides.find(payload.crater_profile_id);
        if (ov_it != ctx.recipes_cfg.crater_overrides.end()) {
            seam_decl.bundle.ac_wdat = ov_it->second;
        }
    }

    ctx.src_body << "; WLD-016 StopArc crater_profile="
                 << utils::sanitize_krl_comment_field(payload.crater_profile_id) << "\n";
    ctx.src_body << "Arc_Off(1, AC_WDAT" << ctx.open_seam_idx << ")\n";
    ctx.open_seam_idx = 0;
    return true;
}

// WLD-024 焊接过程量采集步骤：在复合运动程序中保留通道标记注释，实际采样由外层传输层负责
bool render_step_krl(
    const MeasureProcessStep &payload,
    StepRenderContext &ctx,
    std::string &) {
    ctx.src_body << "; WLD-024 GetWeldMeasurements channels=";
    for (std::size_t c = 0; c < payload.channels.size(); ++c) {
        if (c > 0) {
            ctx.src_body << ",";
        }
        ctx.src_body << utils::sanitize_krl_comment_field(payload.channels[c]);
    }
    ctx.src_body << "\n";
    return true;
}

struct StepKrlRenderVisitor {
    StepRenderContext &ctx;
    std::string &error_message;

    template <typename StepT>
    bool operator()(const StepT &payload) const {
        return render_step_krl(payload, ctx, error_message);
    }
};

ErrorCode render_all_steps(
    const KukaArcTechJobIR &job_ir,
    StepRenderContext &ctx,
    std::string &error_message) {
    // 按真实 KSS 8.x (test1120) 风格生成各步运动指令与 .dat 声明
    ctx.summary_oss << "STEPS=" << job_ir.steps.size() << " [";
    for (std::size_t i = 0; i < job_ir.steps.size(); ++i) {
        const auto &step = job_ir.steps[i];
        if (i > 0) {
            ctx.summary_oss << ", ";
        }
        ctx.summary_oss << step.index << ":"
                        << utils::sanitize_krl_comment_field(step.instruction_id);

        ctx.src_body << "; --- Step " << step.index
                     << " (" << utils::sanitize_krl_comment_field(step.instruction_id)
                     << " / " << utils::sanitize_krl_comment_field(step.instance_id) << ") ---\n";

        if (!std::visit(StepKrlRenderVisitor{ctx, error_message}, step.payload)) {
            return ErrorCode::KA_TEMPLATE_RENDER_FAILED;
        }
    }
    ctx.summary_oss << "]";

    if (ctx.is_real_weld && ctx.open_seam_idx != 0) {
        error_message = "模板渲染失败：引弧步骤（Arc_On）缺少配对的收弧步骤（Arc_Off）。";
        return ErrorCode::KA_TEMPLATE_RENDER_FAILED;
    }
    return ErrorCode::OK;
}

// 单个黄金模板目录加载后的完整资产结构（清单 + 占位符白名单 + .src / .dat 原文）
struct TemplateBundle {
    std::string template_id;
    bool verified_on_krc{false};
    std::unordered_set<std::string> allowed_placeholders;
    std::vector<std::string> declared_wdats;
    std::string golden_src;
    std::string golden_dat;
};

// 从指定模板目录读取并校验 template_manifest.json、golden.src 与 golden.dat
ErrorCode load_template_bundle(
    const std::filesystem::path &tmpl_dir,
    TemplateBundle &out,
    std::string &error_message) {
    namespace fs = std::filesystem;
    const fs::path manifest_path = tmpl_dir / "template_manifest.json";
    const fs::path src_path = tmpl_dir / "golden.src";
    const fs::path dat_path = tmpl_dir / "golden.dat";

    if (!fs::exists(manifest_path) || !fs::exists(src_path) || !fs::exists(dat_path)) {
        error_message = "找不到黄金模板目录或必需文件: " + tmpl_dir.string();
        return ErrorCode::KA_TEMPLATE_NOT_FOUND;
    }

    std::string manifest_raw;
    if (!read_text_file(manifest_path, manifest_raw) ||
        !read_text_file(src_path, out.golden_src) ||
        !read_text_file(dat_path, out.golden_dat)) {
        error_message = "读取黄金模板文件失败: " + tmpl_dir.string();
        return ErrorCode::KA_TEMPLATE_NOT_FOUND;
    }

    nlohmann::json manifest_doc;
    try {
        manifest_doc = nlohmann::json::parse(manifest_raw);
    } catch (const std::exception &e) {
        error_message = std::string("解析 template_manifest.json 失败: ") + e.what();
        return ErrorCode::KA_TEMPLATE_RENDER_FAILED;
    }

    if (!manifest_doc.is_object() ||
        !manifest_doc.contains("template_id") ||
        !manifest_doc.contains("allowed_placeholders") ||
        !manifest_doc.at("allowed_placeholders").is_array()) {
        error_message = "template_manifest.json 缺少 template_id 或 allowed_placeholders 数组。";
        return ErrorCode::KA_TEMPLATE_RENDER_FAILED;
    }

    out.allowed_placeholders.clear();
    for (const auto &entry : manifest_doc.at("allowed_placeholders")) {
        if (!entry.is_string()) {
            error_message = "template_manifest.json 的 allowed_placeholders 必须全为字符串。";
            return ErrorCode::KA_TEMPLATE_RENDER_FAILED;
        }
        out.allowed_placeholders.insert(entry.get<std::string>());
    }

    out.declared_wdats.clear();
    if (manifest_doc.contains("declared_wdats") && manifest_doc.at("declared_wdats").is_array()) {
        for (const auto &entry : manifest_doc.at("declared_wdats")) {
            if (entry.is_string()) {
                out.declared_wdats.push_back(entry.get<std::string>());
            }
        }
    }

    out.template_id = manifest_doc.at("template_id").get<std::string>();
    out.verified_on_krc = manifest_doc.value("verified_on_krc", false);
    return ErrorCode::OK;
}

// 严格白名单占位符替换：模板中若出现未在 allowed_placeholders 声明的 {{KEY}} 直接报错
ErrorCode render_placeholders(
    const std::string &tmpl,
    const std::unordered_set<std::string> &allowed,
    const std::unordered_map<std::string, std::string> &values,
    std::string &out,
    std::string &error_message) {
    out.clear();
    out.reserve(tmpl.size() + 512);

    std::size_t pos = 0;
    while (pos < tmpl.size()) {
        const std::size_t open = tmpl.find("{{", pos);
        if (open == std::string::npos) {
            out.append(tmpl, pos, std::string::npos);
            break;
        }
        out.append(tmpl, pos, open - pos);

        const std::size_t close = tmpl.find("}}", open + 2);
        if (close == std::string::npos) {
            error_message = "模板语法错误：存在未闭合的占位符 '{{'。";
            return ErrorCode::KA_TEMPLATE_RENDER_FAILED;
        }

        const std::string key = tmpl.substr(open + 2, close - (open + 2));
        if (allowed.find(key) == allowed.end()) {
            error_message = "模板包含未在 allowed_placeholders 白名单中声明的占位符: {{" + key + "}}。";
            return ErrorCode::KA_TEMPLATE_RENDER_FAILED;
        }

        const auto it = values.find(key);
        if (it == values.end()) {
            error_message = "渲染缺少白名单占位符的值: {{" + key + "}}。";
            return ErrorCode::KA_TEMPLATE_RENDER_FAILED;
        }

        out.append(it->second);
        pos = close + 2;
    }

    return ErrorCode::OK;
}

}  // namespace

TemplateEngine::TemplateEngine()
    : templates_root_(utils::resolve_package_share_path("templates").string()) {}

TemplateEngine::TemplateEngine(
    const std::string &templates_root,
    const std::string &recipes_config_path)
    : templates_root_(templates_root),
      recipes_config_path_(recipes_config_path) {}

ErrorCode TemplateEngine::render(
    const KukaArcTechJobIR &job_ir,
    ProgramPackage &out_pkg,
    std::string &error_message) const {
    namespace fs = std::filesystem;

    // 根据是否空跑/是否含引弧收弧步骤选择对应黄金模板目录
    const bool is_real_weld = !job_ir.dry_run && has_arc_step(job_ir);
    const std::string rel_template_dir =
        is_real_weld ? "kss8_arctech38/straight_weld" : "kss8_arctech38/dry_run_motion";
    const fs::path tmpl_dir = fs::path(templates_root_) / rel_template_dir;

    TemplateBundle bundle;
    if (const auto rc = load_template_bundle(tmpl_dir, bundle, error_message);
        rc != ErrorCode::OK) {
        return rc;
    }

    WeldRecipesConfig recipes_cfg;
    if (is_real_weld) {
        const fs::path recipes_path =
            resolve_weld_recipes_config_path(templates_root_, recipes_config_path_);
        if (!load_weld_recipes_config(recipes_path, recipes_cfg, error_message)) {
            return ErrorCode::KA_TEMPLATE_RENDER_FAILED;
        }
    }

    const int tool_no = (job_ir.tool_id >= 0) ? job_ir.tool_id : 1;
    const int base_no = (job_ir.base_id >= 0) ? job_ir.base_id : 0;
    const std::string wdat_name = first_wdat_ref(job_ir);

    StepRenderContext ctx{is_real_weld, tool_no, base_no, job_ir.seam_id, recipes_cfg};
    if (const auto rc = render_all_steps(job_ir, ctx, error_message); rc != ErrorCode::OK) {
        return rc;
    }

    const std::string weld_dat_decls =
        is_real_weld ? format_weld_data_decls(ctx.seam_decls) : std::string{};

    const std::unordered_map<std::string, std::string> values{
        {"PROGRAM_NAME", utils::sanitize_krl_comment_field(job_ir.program_name)},
        {"JOB_ID", utils::sanitize_krl_comment_field(job_ir.job_id)},
        {"TRACE_ID", utils::sanitize_krl_comment_field(job_ir.trace_id)},
        {"TOOL_ID", std::to_string(tool_no)},
        {"BASE_ID", std::to_string(base_no)},
        {"WDAT_NAME", wdat_name.empty() ? "NONE" : utils::sanitize_krl_comment_field(wdat_name)},
        {"SEAM_ID", std::to_string(job_ir.seam_id)},
        {"STEP_SUMMARY", ctx.summary_oss.str()},
        {"MOTION_STATEMENTS", ctx.src_body.str()},
        {"DATA_DECLS", ctx.dat_body.str()},
        {"WELD_DATA_DECLS", weld_dat_decls},
    };

    std::string rendered_src;
    if (const auto rc = render_placeholders(
            bundle.golden_src, bundle.allowed_placeholders, values, rendered_src, error_message);
        rc != ErrorCode::OK) {
        return rc;
    }

    std::string rendered_dat;
    if (const auto rc = render_placeholders(
            bundle.golden_dat, bundle.allowed_placeholders, values, rendered_dat, error_message);
        rc != ErrorCode::OK) {
        return rc;
    }

    out_pkg.program_name = job_ir.program_name;
    out_pkg.template_id = std::move(bundle.template_id);
    out_pkg.template_verified_on_krc = bundle.verified_on_krc;
    out_pkg.dry_run = job_ir.dry_run;
    out_pkg.wdat_ref = wdat_name;
    out_pkg.declared_wdats = std::move(bundle.declared_wdats);
    out_pkg.src_content = utils::to_crlf(rendered_src);
    out_pkg.dat_content = utils::to_crlf(rendered_dat);
    out_pkg.manifest_json = "{}";
    return ErrorCode::OK;
}
