#include "template_engine.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <variant>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nlohmann/json.hpp>

namespace {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

std::string default_templates_root() {
    try {
        const auto share_dir =
            ament_index_cpp::get_package_share_directory("kuka_arctech_adapter");
        return share_dir + "/templates";
    } catch (const std::exception &) {
        return "templates";
    }
}

std::string resolve_recipes_config_path(
    const std::string &templates_root,
    const std::string &explicit_path) {
    namespace fs = std::filesystem;
    if (!explicit_path.empty()) {
        return explicit_path;
    }
    if (!templates_root.empty()) {
        const fs::path sibling_cfg =
            fs::path(templates_root).parent_path() / "config" / "weld_recipes.json";
        if (fs::exists(sibling_cfg)) {
            return sibling_cfg.string();
        }
    }
    try {
        const auto share_dir =
            ament_index_cpp::get_package_share_directory("kuka_arctech_adapter");
        return share_dir + "/config/weld_recipes.json";
    } catch (const std::exception &) {
        return "config/weld_recipes.json";
    }
}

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

std::string fmt_num(double v, int precision = 3) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(precision) << v;
    return oss.str();
}

// 格式化 KRL 浮点数字面量：保留最多 4 位小数并去除多余尾零，至少保留 1 位小数（如 150.0、0.01）
std::string fmt_krl_real(double v) {
    if (std::abs(v) < 1e-12) {
        v = 0.0;
    }
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4) << v;
    std::string s = oss.str();
    const std::size_t dot = s.find('.');
    if (dot != std::string::npos) {
        while (s.size() > dot + 2 && s.back() == '0') {
            s.pop_back();
        }
    }
    return s;
}

struct AsAwParams {
    int64_t job_mode_id{0};
    int64_t param_set_id{1};
    double velocity{0.01};
    double channel1{150.0};
    double channel2{18.0};
};

struct AcParams {
    int64_t job_mode_id{0};
    int64_t param_set_id{1};
    double crater_time{0.5};
    double channel1{100.0};
    double channel2{15.0};
};

struct WvParams {
    std::string pattern{"#Triangle"};
    double length{3.0};
    double amplitude{2.0};
    double angle{0.0};
};

struct WeldRecipeBundle {
    AsAwParams as_wdat;
    AsAwParams aw_wdat;
    AcParams ac_wdat;
    WvParams wv_wdat;
};

struct WeldRecipesConfig {
    std::unordered_map<std::string, WeldRecipeBundle> recipes;
    std::unordered_map<std::string, AsAwParams> start_overrides;
    std::unordered_map<std::string, AcParams> crater_overrides;
};

bool parse_req_int(
    const nlohmann::json &obj,
    const char *key,
    const std::string &ctx,
    int64_t &out,
    std::string &err) {
    if (!obj.contains(key) || !obj.at(key).is_number_integer()) {
        err = ctx + " 缺少整数参数 '" + key + "'。";
        return false;
    }
    out = obj.at(key).get<int64_t>();
    return true;
}

bool parse_req_real(
    const nlohmann::json &obj,
    const char *key,
    const std::string &ctx,
    double &out,
    std::string &err) {
    if (!obj.contains(key) || !obj.at(key).is_number()) {
        err = ctx + " 缺少数值参数 '" + key + "'。";
        return false;
    }
    out = obj.at(key).get<double>();
    if (!std::isfinite(out)) {
        err = ctx + " 参数 '" + key + "' 不能为 NaN 或 Inf。";
        return false;
    }
    return true;
}

bool is_valid_krl_enum_literal(const std::string &s) {
    if (s.size() < 2 || s.front() != '#') {
        return false;
    }
    if (!std::isalpha(static_cast<unsigned char>(s[1]))) {
        return false;
    }
    return std::all_of(s.begin() + 1, s.end(), [](unsigned char c) {
        return std::isalnum(c) || c == '_';
    });
}

bool parse_as_aw_params(
    const nlohmann::json &obj,
    const std::string &ctx,
    AsAwParams &out,
    std::string &err) {
    if (!obj.is_object()) {
        err = ctx + " 必须为 JSON 对象。";
        return false;
    }
    return parse_req_int(obj, "JobModeId", ctx, out.job_mode_id, err) &&
           parse_req_int(obj, "ParamSetId", ctx, out.param_set_id, err) &&
           parse_req_real(obj, "Velocity", ctx, out.velocity, err) &&
           parse_req_real(obj, "Channel1", ctx, out.channel1, err) &&
           parse_req_real(obj, "Channel2", ctx, out.channel2, err);
}

bool parse_ac_params(
    const nlohmann::json &obj,
    const std::string &ctx,
    AcParams &out,
    std::string &err) {
    if (!obj.is_object()) {
        err = ctx + " 必须为 JSON 对象。";
        return false;
    }
    return parse_req_int(obj, "JobModeId", ctx, out.job_mode_id, err) &&
           parse_req_int(obj, "ParamSetId", ctx, out.param_set_id, err) &&
           parse_req_real(obj, "CraterTime", ctx, out.crater_time, err) &&
           parse_req_real(obj, "Channel1", ctx, out.channel1, err) &&
           parse_req_real(obj, "Channel2", ctx, out.channel2, err);
}

bool parse_wv_params(
    const nlohmann::json &obj,
    const std::string &ctx,
    WvParams &out,
    std::string &err) {
    if (!obj.is_object()) {
        err = ctx + " 必须为 JSON 对象。";
        return false;
    }
    if (!obj.contains("Pattern") || !obj.at("Pattern").is_string()) {
        err = ctx + " 缺少字符串参数 'Pattern'。";
        return false;
    }
    out.pattern = obj.at("Pattern").get<std::string>();
    if (!is_valid_krl_enum_literal(out.pattern)) {
        err = ctx + " 参数 'Pattern' 必须为合法 KRL 枚举字面量（如 #Triangle）。";
        return false;
    }
    return parse_req_real(obj, "Length", ctx, out.length, err) &&
           parse_req_real(obj, "Amplitude", ctx, out.amplitude, err) &&
           parse_req_real(obj, "Angle", ctx, out.angle, err);
}

bool load_weld_recipes_config(
    const std::filesystem::path &cfg_path,
    WeldRecipesConfig &out,
    std::string &error_message) {
    std::string raw;
    if (!read_text_file(cfg_path, raw)) {
        error_message = "读取焊接工艺参数配置文件失败: " + cfg_path.string();
        return false;
    }
    nlohmann::json doc;
    try {
        doc = nlohmann::json::parse(raw);
    } catch (const std::exception &e) {
        error_message = std::string("解析 weld_recipes.json 失败: ") + e.what();
        return false;
    }
    if (!doc.is_object() || !doc.contains("recipes") || !doc.at("recipes").is_object()) {
        error_message = "weld_recipes.json 缺少顶层 'recipes' 对象。";
        return false;
    }

    out = WeldRecipesConfig{};
    for (const auto &[name, entry] : doc.at("recipes").items()) {
        if (!entry.is_object() || !entry.contains("as_wdat") || !entry.contains("aw_wdat") ||
            !entry.contains("ac_wdat") || !entry.contains("wv_wdat")) {
            error_message =
                "weld_recipes.json 配方 '" + name +
                "' 必须同时包含 as_wdat、aw_wdat、ac_wdat、wv_wdat 四个对象。";
            return false;
        }
        WeldRecipeBundle bundle;
        if (!parse_as_aw_params(entry.at("as_wdat"), "recipes." + name + ".as_wdat", bundle.as_wdat, error_message) ||
            !parse_as_aw_params(entry.at("aw_wdat"), "recipes." + name + ".aw_wdat", bundle.aw_wdat, error_message) ||
            !parse_ac_params(entry.at("ac_wdat"), "recipes." + name + ".ac_wdat", bundle.ac_wdat, error_message) ||
            !parse_wv_params(entry.at("wv_wdat"), "recipes." + name + ".wv_wdat", bundle.wv_wdat, error_message)) {
            return false;
        }
        out.recipes[name] = std::move(bundle);
    }

    if (doc.contains("start_profile_overrides")) {
        if (!doc.at("start_profile_overrides").is_object()) {
            error_message = "weld_recipes.json 的 'start_profile_overrides' 必须为对象。";
            return false;
        }
        for (const auto &[name, entry] : doc.at("start_profile_overrides").items()) {
            AsAwParams p;
            if (!parse_as_aw_params(entry, "start_profile_overrides." + name, p, error_message)) {
                return false;
            }
            out.start_overrides[name] = p;
        }
    }

    if (doc.contains("crater_profile_overrides")) {
        if (!doc.at("crater_profile_overrides").is_object()) {
            error_message = "weld_recipes.json 的 'crater_profile_overrides' 必须为对象。";
            return false;
        }
        for (const auto &[name, entry] : doc.at("crater_profile_overrides").items()) {
            AcParams p;
            if (!parse_ac_params(entry, "crater_profile_overrides." + name, p, error_message)) {
                return false;
            }
            out.crater_overrides[name] = p;
        }
    }

    return true;
}

std::string to_crlf(const std::string &text) {
    std::string out;
    out.reserve(text.size() + 64);
    for (std::size_t i = 0; i < text.size(); ++i) {
        if (text[i] == '\r') {
            continue;
        }
        if (text[i] == '\n') {
            out += "\r\n";
        } else {
            out.push_back(text[i]);
        }
    }
    return out;
}

std::string sanitize_krl_comment_field(const std::string &s) {
    std::string out = s;
    for (char &ch : out) {
        if (ch == '\r' || ch == '\n') {
            ch = ' ';
        }
    }
    return out;
}

bool has_arc_step(const KukaArcTechJobIR &job_ir) {
    for (const auto &step : job_ir.steps) {
        if (std::holds_alternative<ArcStartStep>(step.payload) ||
            std::holds_alternative<ArcStopStep>(step.payload)) {
            return true;
        }
    }
    return false;
}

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

// 将 joint_names（如 A1..A6 / joint_1..joint_6 / j1..j6）映射到 KRL 轴槽位 0..5
bool resolve_krl_axis_values(
    const MoveJointStep &payload,
    std::array<double, 6> &out_deg,
    std::string &error_message) {
    std::array<bool, 6> filled{false, false, false, false, false, false};
    for (std::size_t idx = 0; idx < 6; ++idx) {
        std::string name = payload.joint_names[idx];
        std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) {
            return static_cast<char>(std::tolower(c));
        });
        int axis_slot = -1;
        if (name.size() == 2 && (name[0] == 'a' || name[0] == 'j') &&
            name[1] >= '1' && name[1] <= '6') {
            axis_slot = name[1] - '1';
        } else if (name.rfind("joint_", 0) == 0 && name.size() == 7 &&
                   name[6] >= '1' && name[6] <= '6') {
            axis_slot = name[6] - '1';
        } else if (name.rfind("joint", 0) == 0 && name.size() == 6 &&
                   name[5] >= '1' && name[5] <= '6') {
            axis_slot = name[5] - '1';
        }
        if (axis_slot < 0 || axis_slot >= 6) {
            error_message = "无法将关节名 '" + payload.joint_names[idx] +
                            "' 映射到 KUKA A1~A6（支持 A1..A6 / joint_1..joint_6 / j1..j6）。";
            return false;
        }
        if (filled[axis_slot]) {
            error_message = "joint_names 中存在重复映射到 A" + std::to_string(axis_slot + 1) + " 的关节名。";
            return false;
        }
        filled[axis_slot] = true;
        out_deg[axis_slot] = payload.target_rad[idx] * kRadToDeg;
    }
    return true;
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

TemplateEngine::TemplateEngine() : templates_root_(default_templates_root()) {}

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

    const fs::path manifest_path = tmpl_dir / "template_manifest.json";
    const fs::path src_path = tmpl_dir / "golden.src";
    const fs::path dat_path = tmpl_dir / "golden.dat";

    if (!fs::exists(manifest_path) || !fs::exists(src_path) || !fs::exists(dat_path)) {
        error_message = "找不到黄金模板目录或必需文件: " + tmpl_dir.string();
        return ErrorCode::KA_TEMPLATE_NOT_FOUND;
    }

    std::string manifest_raw;
    std::string golden_src;
    std::string golden_dat;
    if (!read_text_file(manifest_path, manifest_raw) ||
        !read_text_file(src_path, golden_src) ||
        !read_text_file(dat_path, golden_dat)) {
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

    std::unordered_set<std::string> allowed;
    for (const auto &entry : manifest_doc.at("allowed_placeholders")) {
        if (!entry.is_string()) {
            error_message = "template_manifest.json 的 allowed_placeholders 必须全为字符串。";
            return ErrorCode::KA_TEMPLATE_RENDER_FAILED;
        }
        allowed.insert(entry.get<std::string>());
    }

    std::vector<std::string> declared_wdats;
    if (manifest_doc.contains("declared_wdats") && manifest_doc.at("declared_wdats").is_array()) {
        for (const auto &entry : manifest_doc.at("declared_wdats")) {
            if (entry.is_string()) {
                declared_wdats.push_back(entry.get<std::string>());
            }
        }
    }

    const int tool_no = (job_ir.tool_id >= 0) ? job_ir.tool_id : 1;
    const int base_no = (job_ir.base_id >= 0) ? job_ir.base_id : 0;
    const std::string wdat_name = first_wdat_ref(job_ir);

    WeldRecipesConfig recipes_cfg;
    if (is_real_weld) {
        const fs::path recipes_path =
            resolve_recipes_config_path(templates_root_, recipes_config_path_);
        if (!load_weld_recipes_config(recipes_path, recipes_cfg, error_message)) {
            return ErrorCode::KA_TEMPLATE_RENDER_FAILED;
        }
    }

    struct SeamWeldDecl {
        int index{0};
        std::string wdat_ref;
        WeldRecipeBundle bundle;
    };
    std::vector<SeamWeldDecl> seam_decls;
    std::string active_wdat_ref;
    int open_seam_idx = 0;

    // 按真实 KSS 8.x (test1120) 风格生成各步运动指令与 .dat 声明
    std::ostringstream summary_oss;
    std::ostringstream src_body;
    std::ostringstream dat_body;

    summary_oss << "STEPS=" << job_ir.steps.size() << " [";
    int pt_idx = 0;
    int pdat_idx = 0;
    int ldat_idx = 0;

    bool render_step_failed = false;
    for (std::size_t i = 0; i < job_ir.steps.size(); ++i) {
        const auto &step = job_ir.steps[i];
        if (i > 0) {
            summary_oss << ", ";
        }
        summary_oss << step.index << ":" << sanitize_krl_comment_field(step.instruction_id);

        src_body << "; --- Step " << step.index
                 << " (" << sanitize_krl_comment_field(step.instruction_id)
                 << " / " << sanitize_krl_comment_field(step.instance_id) << ") ---\n";

        std::visit(
            [&](const auto &payload) {
                using T = std::decay_t<decltype(payload)>;

                if constexpr (std::is_same_v<T, MoveJointStep>) {
                    std::array<double, 6> axis_deg{};
                    if (!resolve_krl_axis_values(payload, axis_deg, error_message)) {
                        render_step_failed = true;
                        return;
                    }
                    ++pt_idx;
                    ++pdat_idx;
                    const std::string j_name = "J" + std::to_string(pt_idx);
                    const std::string pdat_name = "PDAT" + std::to_string(pdat_idx);
                    // 将 rad/s 与 rad/s^2 映射到 [1, 100]% 关节速度与加速度百分比
                    const double vel_pct = std::clamp(
                        (payload.max_velocity_rad_s / 3.14) * 100.0, 1.0, 100.0);
                    const double acc_pct = std::clamp(
                        (payload.max_acceleration_rad_s2 / 10.0) * 100.0, 1.0, 100.0);

                    dat_body << "DECL E6AXIS X" << j_name << "={"
                             << "A1 " << fmt_num(axis_deg[0])
                             << ",A2 " << fmt_num(axis_deg[1])
                             << ",A3 " << fmt_num(axis_deg[2])
                             << ",A4 " << fmt_num(axis_deg[3])
                             << ",A5 " << fmt_num(axis_deg[4])
                             << ",A6 " << fmt_num(axis_deg[5])
                             << ",E1 0.0,E2 0.0,E3 0.0,E4 0.0,E5 0.0,E6 0.0}\n";
                    dat_body << "DECL FDAT F" << j_name << "={TOOL_NO " << tool_no
                             << ",BASE_NO " << base_no
                             << ",IPO_FRAME #BASE,POINT2[] \" \"}\n";
                    dat_body << "DECL PDAT P" << pdat_name << "={VEL " << fmt_num(vel_pct)
                             << ",ACC " << fmt_num(acc_pct)
                             << ",APO_DIST 500.000,APO_MODE #CDIS,GEAR_JERK 100.000,EXAX_IGN 0}\n";

                    src_body << "SPTP X" << j_name
                             << " WITH $VEL_AXIS[1] = SVEL_JOINT(" << fmt_num(vel_pct, 1)
                             << "), $TOOL = STOOL2(F" << j_name
                             << "), $BASE = SBASE(F" << j_name << ".BASE_NO)"
                             << ", $IPO_MODE = SIPO_MODE(F" << j_name << ".IPO_FRAME)"
                             << ", $LOAD = SLOAD(F" << j_name << ".TOOL_NO)"
                             << ", $ACC_AXIS[1] = SACC_JOINT(P" << pdat_name
                             << "), $APO = SAPO_PTP(P" << pdat_name
                             << "), $GEAR_JERK[1] = SGEAR_JERK(P" << pdat_name
                             << "), $COLLMON_TOL_PRO[1] = USE_CM_PRO_VALUES(0)\n";
                } else if constexpr (std::is_same_v<T, MoveLinearStep>) {
                    ++pt_idx;
                    ++ldat_idx;
                    const std::string p_name = "P" + std::to_string(pt_idx);
                    const std::string ldat_name = "CPDAT" + std::to_string(ldat_idx);
                    const double vel = std::max(0.001, payload.speed_m_s);
                    const double acc_pct = std::clamp(
                        (payload.acceleration_m_s2 / 5.0) * 100.0, 1.0, 100.0);

                    dat_body << "DECL E6POS X" << p_name << "={"
                             << "X " << fmt_num(payload.target_pose.x)
                             << ",Y " << fmt_num(payload.target_pose.y)
                             << ",Z " << fmt_num(payload.target_pose.z)
                             << ",A " << fmt_num(payload.target_pose.a)
                             << ",B " << fmt_num(payload.target_pose.b)
                             << ",C " << fmt_num(payload.target_pose.c)
                             << ",E1 0.0,E2 0.0,E3 0.0,E4 0.0,E5 0.0,E6 0.0}\n";
                    dat_body << "DECL FDAT F" << p_name << "={TOOL_NO " << tool_no
                             << ",BASE_NO " << base_no
                             << ",IPO_FRAME #BASE,POINT2[] \" \"}\n";
                    dat_body << "DECL LDAT L" << ldat_name << "={VEL " << fmt_num(vel, 4)
                             << ",ACC " << fmt_num(acc_pct)
                             << ",APO_DIST 500.000,APO_FAC 50.0000,AXIS_VEL 100.000,"
                             << "AXIS_ACC " << fmt_num(acc_pct)
                             << ",ORI_TYP #VAR,CIRC_TYP #BASE,JERK_FAC 50.0000,"
                             << "GEAR_JERK 100.000,EXAX_IGN 0}\n";

                    src_body << "SLIN X" << p_name
                             << " WITH $VEL = SVEL_CP(" << fmt_num(vel, 4) << ", , L" << ldat_name
                             << "), $TOOL = STOOL2(F" << p_name
                             << "), $BASE = SBASE(F" << p_name << ".BASE_NO)"
                             << ", $IPO_MODE = SIPO_MODE(F" << p_name << ".IPO_FRAME)"
                             << ", $LOAD = SLOAD(F" << p_name << ".TOOL_NO)"
                             << ", $ACC = SACC_CP(L" << ldat_name
                             << "), $ORI_TYPE = SORI_TYP(L" << ldat_name
                             << "), $APO = SAPO(L" << ldat_name
                             << "), $JERK = SJERK(L" << ldat_name
                             << "), $COLLMON_TOL_PRO[1] = USE_CM_PRO_VALUES(0)\n";
                } else if constexpr (std::is_same_v<T, FollowPathStep>) {
                    ++ldat_idx;
                    const std::string ldat_name = "CPDAT" + std::to_string(ldat_idx);
                    const double vel = std::max(0.001, payload.speed_m_s);

                    dat_body << "DECL LDAT L" << ldat_name << "={VEL " << fmt_num(vel, 4)
                             << ",ACC 100.000,APO_DIST 500.000,APO_FAC 50.0000,AXIS_VEL 100.000,"
                             << "AXIS_ACC 100.000,ORI_TYP #VAR,CIRC_TYP #BASE,JERK_FAC 50.0000,"
                             << "GEAR_JERK 100.000,EXAX_IGN 0}\n";

                    for (const auto &wp : payload.waypoints) {
                        ++pt_idx;
                        const std::string p_name = "P" + std::to_string(pt_idx);
                        dat_body << "DECL E6POS X" << p_name << "={"
                                 << "X " << fmt_num(wp.x)
                                 << ",Y " << fmt_num(wp.y)
                                 << ",Z " << fmt_num(wp.z)
                                 << ",A " << fmt_num(wp.a)
                                 << ",B " << fmt_num(wp.b)
                                 << ",C " << fmt_num(wp.c)
                                 << ",E1 0.0,E2 0.0,E3 0.0,E4 0.0,E5 0.0,E6 0.0}\n";
                        dat_body << "DECL FDAT F" << p_name << "={TOOL_NO " << tool_no
                                 << ",BASE_NO " << base_no
                                 << ",IPO_FRAME #BASE,POINT2[] \" \"}\n";

                        src_body << "SLIN X" << p_name
                                 << " WITH $VEL = SVEL_CP(" << fmt_num(vel, 4) << ", , L" << ldat_name
                                 << "), $TOOL = STOOL2(F" << p_name
                                 << "), $BASE = SBASE(F" << p_name << ".BASE_NO)"
                                 << ", $IPO_MODE = SIPO_MODE(F" << p_name << ".IPO_FRAME)"
                                 << ", $LOAD = SLOAD(F" << p_name << ".TOOL_NO)"
                                 << ", $ACC = SACC_CP(L" << ldat_name
                                 << "), $ORI_TYPE = SORI_TYP(L" << ldat_name
                                 << "), $APO = SAPO(L" << ldat_name
                                 << "), $JERK = SJERK(L" << ldat_name
                                 << "), $COLLMON_TOL_PRO[1] = USE_CM_PRO_VALUES(0)\n";
                    }
                } else if constexpr (std::is_same_v<T, RecipeSelectStep>) {
                    active_wdat_ref = payload.weld_data_ref;
                    src_body << "; WLD-003 SelectWeldProgram program_id="
                             << sanitize_krl_comment_field(payload.program_id)
                             << " -> WDAT=" << sanitize_krl_comment_field(payload.weld_data_ref)
                             << "\n";
                } else if constexpr (std::is_same_v<T, ArcStartStep>) {
                    if (is_real_weld) {
                        if (open_seam_idx != 0) {
                            error_message =
                                "模板渲染失败：前一次引弧尚未收弧（Arc_On 不能重复嵌套）。";
                            render_step_failed = true;
                            return;
                        }
                        if (active_wdat_ref.empty()) {
                            error_message =
                                "模板渲染失败：引弧步骤前缺少有效的焊接配方选择（WLD-003）。";
                            render_step_failed = true;
                            return;
                        }
                        const auto r_it = recipes_cfg.recipes.find(active_wdat_ref);
                        if (r_it == recipes_cfg.recipes.end()) {
                            error_message = "weld_recipes.json 中未找到配方 '" +
                                            active_wdat_ref + "' 的焊接参数组。";
                            render_step_failed = true;
                            return;
                        }
                        WeldRecipeBundle bundle = r_it->second;
                        if (!payload.start_profile_id.empty()) {
                            const auto ov_it =
                                recipes_cfg.start_overrides.find(payload.start_profile_id);
                            if (ov_it != recipes_cfg.start_overrides.end()) {
                                bundle.as_wdat = ov_it->second;
                            }
                        }
                        const int cur_seam = static_cast<int>(seam_decls.size()) + 1;
                        seam_decls.push_back(
                            SeamWeldDecl{cur_seam, active_wdat_ref, std::move(bundle)});
                        open_seam_idx = cur_seam;

                        src_body << "; WLD-015 StartArc profile="
                                 << sanitize_krl_comment_field(payload.start_profile_id)
                                 << " wdat=" << sanitize_krl_comment_field(active_wdat_ref)
                                 << " seam_id=" << job_ir.seam_id
                                 << " lease_ms=" << payload.lease_ms << "\n";
                        src_body << "Arc_On(1, AS_WDAT" << cur_seam
                                 << ", ATBg_StartErrSetField[" << cur_seam
                                 << "], AW_WDAT" << cur_seam
                                 << ", WV_WDAT" << cur_seam
                                 << ", ATBg_WeldErrSetField[" << cur_seam
                                 << "], #StdArcOn, \"\")\n";
                    } else {
                        src_body << "; DRY_RUN: arc ignition suppressed (WLD-015 profile="
                                 << sanitize_krl_comment_field(payload.start_profile_id) << ")\n";
                    }
                } else if constexpr (std::is_same_v<T, ArcStopStep>) {
                    if (is_real_weld) {
                        if (open_seam_idx <= 0 ||
                            static_cast<std::size_t>(open_seam_idx) > seam_decls.size()) {
                            error_message =
                                "模板渲染失败：收弧步骤（Arc_Off）缺少前置配对的引弧步骤。";
                            render_step_failed = true;
                            return;
                        }
                        auto &seam_decl = seam_decls[static_cast<std::size_t>(open_seam_idx - 1)];
                        if (!payload.crater_profile_id.empty()) {
                            const auto ov_it =
                                recipes_cfg.crater_overrides.find(payload.crater_profile_id);
                            if (ov_it != recipes_cfg.crater_overrides.end()) {
                                seam_decl.bundle.ac_wdat = ov_it->second;
                            }
                        }
                        src_body << "; WLD-016 StopArc crater_profile="
                                 << sanitize_krl_comment_field(payload.crater_profile_id) << "\n";
                        src_body << "Arc_Off(1, AC_WDAT" << open_seam_idx << ")\n";
                        open_seam_idx = 0;
                    } else {
                        src_body << "; DRY_RUN: arc stop suppressed (WLD-016 crater="
                                 << sanitize_krl_comment_field(payload.crater_profile_id) << ")\n";
                    }
                } else if constexpr (std::is_same_v<T, MeasureProcessStep>) {
                    src_body << "; WLD-024 GetWeldMeasurements channels=";
                    for (std::size_t c = 0; c < payload.channels.size(); ++c) {
                        if (c > 0) {
                            src_body << ",";
                        }
                        src_body << sanitize_krl_comment_field(payload.channels[c]);
                    }
                    src_body << "\n";
                }
            },
            step.payload);
        if (render_step_failed) {
            return ErrorCode::KA_TEMPLATE_RENDER_FAILED;
        }
    }
    summary_oss << "]";

    if (is_real_weld && open_seam_idx != 0) {
        error_message = "模板渲染失败：引弧步骤（Arc_On）缺少配对的收弧步骤（Arc_Off）。";
        return ErrorCode::KA_TEMPLATE_RENDER_FAILED;
    }

    std::ostringstream weld_dat_body;
    if (is_real_weld && !seam_decls.empty()) {
        for (std::size_t s = 0; s < seam_decls.size(); ++s) {
            if (s > 0) {
                weld_dat_body << "\n";
            }
            const auto &sd = seam_decls[s];
            const auto &as = sd.bundle.as_wdat;
            const auto &aw = sd.bundle.aw_wdat;
            const auto &ac = sd.bundle.ac_wdat;
            const auto &wv = sd.bundle.wv_wdat;

            weld_dat_body << "DECL AS_WDAT AS_WDAT" << sd.index
                          << "={JobModeId " << as.job_mode_id
                          << ", ParamSetId " << as.param_set_id
                          << ", Velocity " << fmt_krl_real(as.velocity)
                          << ", Channel1 " << fmt_krl_real(as.channel1)
                          << ", Channel2 " << fmt_krl_real(as.channel2) << "}\n";
            weld_dat_body << "DECL AW_WDAT AW_WDAT" << sd.index
                          << "={JobModeId " << aw.job_mode_id
                          << ", ParamSetId " << aw.param_set_id
                          << ", Velocity " << fmt_krl_real(aw.velocity)
                          << ", Channel1 " << fmt_krl_real(aw.channel1)
                          << ", Channel2 " << fmt_krl_real(aw.channel2) << "}\n";
            weld_dat_body << "DECL AC_WDAT AC_WDAT" << sd.index
                          << "={JobModeId " << ac.job_mode_id
                          << ", ParamSetId " << ac.param_set_id
                          << ", CraterTime " << fmt_krl_real(ac.crater_time)
                          << ", Channel1 " << fmt_krl_real(ac.channel1)
                          << ", Channel2 " << fmt_krl_real(ac.channel2) << "}\n";
            weld_dat_body << "DECL WV_WDAT WV_WDAT" << sd.index
                          << "={Pattern " << wv.pattern
                          << ", Length " << fmt_krl_real(wv.length)
                          << ", Amplitude " << fmt_krl_real(wv.amplitude)
                          << ", Angle " << fmt_krl_real(wv.angle) << "}\n";
        }
        weld_dat_body << "\nDECL ATBg_ErrSetField ATBg_StartErrSetField["
                      << seam_decls.size() << "]\n";
        weld_dat_body << "DECL ATBg_ErrSetField ATBg_WeldErrSetField["
                      << seam_decls.size() << "]";
    }

    const std::unordered_map<std::string, std::string> values{
        {"PROGRAM_NAME", sanitize_krl_comment_field(job_ir.program_name)},
        {"JOB_ID", sanitize_krl_comment_field(job_ir.job_id)},
        {"TRACE_ID", sanitize_krl_comment_field(job_ir.trace_id)},
        {"TOOL_ID", std::to_string(tool_no)},
        {"BASE_ID", std::to_string(base_no)},
        {"WDAT_NAME", wdat_name.empty() ? "NONE" : sanitize_krl_comment_field(wdat_name)},
        {"SEAM_ID", std::to_string(job_ir.seam_id)},
        {"STEP_SUMMARY", summary_oss.str()},
        {"MOTION_STATEMENTS", src_body.str()},
        {"DATA_DECLS", dat_body.str()},
        {"WELD_DATA_DECLS", weld_dat_body.str()},
    };

    std::string rendered_src;
    if (const auto rc =
            render_placeholders(golden_src, allowed, values, rendered_src, error_message);
        rc != ErrorCode::OK) {
        return rc;
    }

    std::string rendered_dat;
    if (const auto rc =
            render_placeholders(golden_dat, allowed, values, rendered_dat, error_message);
        rc != ErrorCode::OK) {
        return rc;
    }

    out_pkg.program_name = job_ir.program_name;
    out_pkg.template_id = manifest_doc.at("template_id").get<std::string>();
    out_pkg.template_verified_on_krc = manifest_doc.value("verified_on_krc", false);
    out_pkg.dry_run = job_ir.dry_run;
    out_pkg.wdat_ref = wdat_name;
    out_pkg.declared_wdats = std::move(declared_wdats);
    out_pkg.src_content = to_crlf(rendered_src);
    out_pkg.dat_content = to_crlf(rendered_dat);
    out_pkg.manifest_json = "{}";
    return ErrorCode::OK;
}
