// 本文件负责解析并校验 config/weld_recipes.json 焊接工艺参数配置，
// 并按 KSS 8.x / ArcTech Basic 3.8 语法格式化生成 .dat 中的 AS/AW/AC/WV_WDAT 与错误集声明。

#include "compiler/weld_recipe_loader.h"

#include "utils/krl_utils.h"
#include "utils/package_path.h"

#include <cmath>
#include <fstream>
#include <sstream>
#include <utility>

#include <nlohmann/json.hpp>

namespace {

// 读取并校验必填整数参数（如 JobModeId / ParamSetId）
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

// 读取并校验必填浮点参数，拒绝 NaN / Inf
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

// 解析引弧（as_wdat）或焊接（aw_wdat）参数对象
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

// 解析收弧填弧坑（ac_wdat）参数对象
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

// 解析摆焊（wv_wdat）参数对象，其中 Pattern 必须为合法 KRL 枚举字面量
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
    if (!utils::is_valid_krl_enum_literal(out.pattern)) {
        err = ctx + " 参数 'Pattern' 必须为合法 KRL 枚举字面量（如 #Triangle）。";
        return false;
    }
    return parse_req_real(obj, "Length", ctx, out.length, err) &&
           parse_req_real(obj, "Amplitude", ctx, out.amplitude, err) &&
           parse_req_real(obj, "Angle", ctx, out.angle, err);
}

}  // namespace

std::filesystem::path resolve_weld_recipes_config_path(
    const std::string &templates_root,
    const std::string &explicit_path) {
    namespace fs = std::filesystem;
    if (!explicit_path.empty()) {
        return fs::path(explicit_path);
    }
    if (!templates_root.empty()) {
        const fs::path sibling_cfg =
            fs::path(templates_root).parent_path() / "config" / "weld_recipes.json";
        if (fs::exists(sibling_cfg)) {
            return sibling_cfg;
        }
    }
    return utils::resolve_package_share_path(fs::path("config") / "weld_recipes.json");
}

bool load_weld_recipes_config(
    const std::filesystem::path &cfg_path,
    WeldRecipesConfig &out,
    std::string &error_message) {
    std::ifstream ifs(cfg_path, std::ios::binary);
    if (!ifs.is_open()) {
        error_message = "读取焊接工艺参数配置文件失败: " + cfg_path.string();
        return false;
    }
    std::ostringstream raw_oss;
    raw_oss << ifs.rdbuf();

    nlohmann::json doc;
    try {
        doc = nlohmann::json::parse(raw_oss.str(), nullptr, true, true);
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
        if (name.rfind("_comment", 0) == 0) {
            continue;
        }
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
            if (name.rfind("_comment", 0) == 0) {
                continue;
            }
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
            if (name.rfind("_comment", 0) == 0) {
                continue;
            }
            AcParams p;
            if (!parse_ac_params(entry, "crater_profile_overrides." + name, p, error_message)) {
                return false;
            }
            out.crater_overrides[name] = p;
        }
    }

    return true;
}

std::string format_weld_data_decls(const std::vector<SeamWeldDecl> &seam_decls) {
    if (seam_decls.empty()) {
        return "";
    }

    std::ostringstream oss;
    for (std::size_t s = 0; s < seam_decls.size(); ++s) {
        if (s > 0) {
            oss << "\n";
        }
        const auto &sd = seam_decls[s];
        const auto &as = sd.bundle.as_wdat;
        const auto &aw = sd.bundle.aw_wdat;
        const auto &ac = sd.bundle.ac_wdat;
        const auto &wv = sd.bundle.wv_wdat;

        oss << "DECL AS_WDAT AS_WDAT" << sd.index
            << "={JobModeId " << as.job_mode_id
            << ", ParamSetId " << as.param_set_id
            << ", Velocity " << utils::format_krl_real(as.velocity)
            << ", Channel1 " << utils::format_krl_real(as.channel1)
            << ", Channel2 " << utils::format_krl_real(as.channel2) << "}\n";
        oss << "DECL AW_WDAT AW_WDAT" << sd.index
            << "={JobModeId " << aw.job_mode_id
            << ", ParamSetId " << aw.param_set_id
            << ", Velocity " << utils::format_krl_real(aw.velocity)
            << ", Channel1 " << utils::format_krl_real(aw.channel1)
            << ", Channel2 " << utils::format_krl_real(aw.channel2) << "}\n";
        oss << "DECL AC_WDAT AC_WDAT" << sd.index
            << "={JobModeId " << ac.job_mode_id
            << ", ParamSetId " << ac.param_set_id
            << ", CraterTime " << utils::format_krl_real(ac.crater_time)
            << ", Channel1 " << utils::format_krl_real(ac.channel1)
            << ", Channel2 " << utils::format_krl_real(ac.channel2) << "}\n";
        oss << "DECL WV_WDAT WV_WDAT" << sd.index
            << "={Pattern " << wv.pattern
            << ", Length " << utils::format_krl_real(wv.length)
            << ", Amplitude " << utils::format_krl_real(wv.amplitude)
            << ", Angle " << utils::format_krl_real(wv.angle) << "}\n";
    }
    oss << "\nDECL ATBg_ErrSetField ATBg_StartErrSetField[" << seam_decls.size() << "]\n";
    oss << "DECL ATBg_ErrSetField ATBg_WeldErrSetField[" << seam_decls.size() << "]";
    return oss.str();
}
