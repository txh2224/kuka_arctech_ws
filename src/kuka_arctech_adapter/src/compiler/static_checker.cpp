// 本文件实现 StaticChecker：对渲染产出的 .src / .dat 执行部署前静态安全门检查，
// 包括 DEF/DEFDAT 与 END/ENDDAT 结构、占位符残留、Arc_On/Arc_Off 配对、WDAT 白名单和未验证模板拦截，
// 校验通过后计算 SHA-256 摘要并组装 artifact_manifest.json。

#include "compiler/static_checker.h"
#include "utils/krl_utils.h"
#include "utils/sha256.h"

#include <algorithm>
#include <cctype>
#include <sstream>
#include <utility>

#include <nlohmann/json.hpp>

namespace {

// 检查非注释代码行中是否存在匹配的 DEF / DEFDAT 头声明（兼容 1 个或多个空白符及 KRL 大小写不敏感）
bool has_krl_header_decl(
    const std::string &content,
    const std::string &keyword_upper,
    const std::string &program_name) {
    const std::string target_prog = utils::to_upper_ascii(program_name);
    std::istringstream iss(content);
    std::string raw_line;
    while (std::getline(iss, raw_line)) {
        const std::string code = utils::to_upper_ascii(utils::strip_krl_comment(raw_line));
        if (code.rfind(keyword_upper, 0) != 0) {
            continue;
        }
        std::size_t pos = keyword_upper.size();
        if (pos >= code.size() || (code[pos] != ' ' && code[pos] != '\t')) {
            continue;
        }
        while (pos < code.size() && (code[pos] == ' ' || code[pos] == '\t')) {
            ++pos;
        }
        if (code.compare(pos, target_prog.size(), target_prog) != 0) {
            continue;
        }
        const std::size_t after = pos + target_prog.size();
        if (after == code.size() || code[after] == ' ' || code[after] == '\t' ||
            code[after] == '(') {
            return true;
        }
    }
    return false;
}

// 在已转为大写的非注释 KRL 代码中按标识符边界查找关键字（避免将 #StdArcOn 误判为独立 ARCON）
bool contains_krl_token(const std::string &upper_code, const std::string &token) {
    std::size_t pos = 0;
    while ((pos = upper_code.find(token, pos)) != std::string::npos) {
        bool left_ok = (pos == 0);
        if (!left_ok) {
            const auto prev = static_cast<unsigned char>(upper_code[pos - 1]);
            left_ok = !std::isalnum(prev) && prev != '_' && prev != '#';
        }
        const std::size_t end = pos + token.size();
        bool right_ok = (end >= upper_code.size());
        if (!right_ok) {
            const auto next = static_cast<unsigned char>(upper_code[end]);
            right_ok = !std::isalnum(next) && next != '_';
        }
        if (left_ok && right_ok) {
            return true;
        }
        pos += token.size();
    }
    return false;
}

// 提取文本中最后一个非空白行（用于检查末尾是否为 END / ENDDAT）
std::string last_non_empty_line(const std::string &content) {
    std::istringstream iss(content);
    std::string line;
    std::string last;
    while (std::getline(iss, line)) {
        const std::string t = utils::trim_krl_line(line);
        if (!t.empty()) {
            last = t;
        }
    }
    return last;
}

}  // namespace

StaticChecker::StaticChecker(const vali_config &config)
    : max_program_name_length_(config.max_program_name_length),
      wdat_allowlist_(config.wdat_allowlist) {}

StaticChecker::StaticChecker()
    : StaticChecker(load_validator_config(default_validator_config_path())) {}

StaticChecker::StaticChecker(const std::string &validator_config_path)
    : StaticChecker(load_validator_config(validator_config_path)) {}

bool StaticChecker::is_wdat_allowed(
    const std::string &wdat,
    const ProgramPackage &pkg,
    std::string &error_message) const {
    if (wdat.empty()) {
        return true;
    }
    if (wdat_allowlist_.find(wdat) == wdat_allowlist_.end()) {
        error_message = "静态检查失败：WDAT '" + wdat + "' 不在 validator.json 白名单中。";
        return false;
    }
    if (std::find(pkg.declared_wdats.begin(), pkg.declared_wdats.end(), wdat) ==
        pkg.declared_wdats.end()) {
        error_message = "静态检查失败：WDAT '" + wdat + "' 未在模板 manifest 中声明。";
        return false;
    }
    return true;
}

std::string StaticChecker::sha256_hex(const std::string &data) {
    return utils::sha256_hex(data);
}

ErrorCode StaticChecker::check_and_build_manifest(
    const KukaArcTechJobIR &job_ir,
    const std::string &transport_mode,
    ProgramPackage &pkg,
    std::string &error_message) const {
    // 1. 程序名规范检查
    if (!utils::is_valid_krl_program_name(pkg.program_name, max_program_name_length_)) {
        error_message = "静态检查失败：KRL 程序名 '" + pkg.program_name + "' 不合法。";
        return ErrorCode::KA_STATIC_CHECK_FAILED;
    }

    // 2. SRC / DAT 基础结构检查
    if (pkg.src_content.empty() || pkg.dat_content.empty()) {
        error_message = "静态检查失败：生成的 .src 或 .dat 内容为空。";
        return ErrorCode::KA_STATIC_CHECK_FAILED;
    }

    if (!has_krl_header_decl(pkg.src_content, "DEF", pkg.program_name)) {
        error_message = "静态检查失败：.src 缺少匹配的 DEF " + pkg.program_name + " 定义。";
        return ErrorCode::KA_STATIC_CHECK_FAILED;
    }
    if (!has_krl_header_decl(pkg.dat_content, "DEFDAT", pkg.program_name)) {
        error_message = "静态检查失败：.dat 缺少匹配的 DEFDAT " + pkg.program_name + " 定义。";
        return ErrorCode::KA_STATIC_CHECK_FAILED;
    }

    // 检查尾行 END / ENDDAT
    if (last_non_empty_line(pkg.src_content) != "END") {
        error_message = "静态检查失败：.src 未以 END 结束。";
        return ErrorCode::KA_STATIC_CHECK_FAILED;
    }
    if (last_non_empty_line(pkg.dat_content) != "ENDDAT") {
        error_message = "静态检查失败：.dat 未以 ENDDAT 结束。";
        return ErrorCode::KA_STATIC_CHECK_FAILED;
    }

    // 3. 禁止残留未替换占位符
    if (pkg.src_content.find("{{") != std::string::npos ||
        pkg.src_content.find("}}") != std::string::npos ||
        pkg.dat_content.find("{{") != std::string::npos ||
        pkg.dat_content.find("}}") != std::string::npos) {
        error_message = "静态检查失败：生成产物中存在未替换的模板占位符（{{ / }}）。";
        return ErrorCode::KA_STATIC_CHECK_FAILED;
    }

    // 4. 非注释代码行中的引弧 / 收弧成对与顺序检查（以及 dry_run 防误引弧）
    int arc_depth = 0;
    std::size_t arc_on_count = 0;
    std::size_t arc_off_count = 0;
    {
        std::istringstream iss(pkg.src_content);
        std::string raw_line;
        while (std::getline(iss, raw_line)) {
            const std::string code = utils::to_upper_ascii(utils::strip_krl_comment(raw_line));
            if (code.empty()) {
                continue;
            }
            const bool is_on =
                contains_krl_token(code, "ARC_ON") || contains_krl_token(code, "ARCON");
            const bool is_off =
                contains_krl_token(code, "ARC_OFF") || contains_krl_token(code, "ARCOFF");
            if (is_on) {
                ++arc_on_count;
                ++arc_depth;
            }
            if (is_off) {
                ++arc_off_count;
                --arc_depth;
                if (arc_depth < 0) {
                    error_message = "静态检查失败：.src 中出现未先引弧的收弧指令（ARC_OFF/ARCOFF 顺序错误）。";
                    return ErrorCode::KA_STATIC_CHECK_FAILED;
                }
            }
        }
    }
    if (arc_on_count != arc_off_count || arc_depth != 0) {
        error_message = "静态检查失败：.src 中非注释引弧(ARC_ON/ARCON)与收弧(ARC_OFF/ARCOFF)不成对。";
        return ErrorCode::KA_STATIC_CHECK_FAILED;
    }
    if (job_ir.dry_run && arc_on_count > 0) {
        error_message = "静态检查失败：dry_run=true 时禁止在 .src 中包含引弧指令。";
        return ErrorCode::KA_STATIC_CHECK_FAILED;
    }

    // 5. WDAT 白名单与模板 manifest 一致性检查（覆盖主 wdat_ref 及作业内所有配方步骤）
    if (!is_wdat_allowed(pkg.wdat_ref, pkg, error_message)) {
        return ErrorCode::KA_STATIC_CHECK_FAILED;
    }
    for (const auto &step : job_ir.steps) {
        if (const auto *recipe = std::get_if<RecipeSelectStep>(&step.payload)) {
            if (!is_wdat_allowed(recipe->weld_data_ref, pkg, error_message)) {
                return ErrorCode::KA_STATIC_CHECK_FAILED;
            }
        }
    }

    // 6. 未在真机验证过的占位模板禁止在非 MOCK 模式下导出或部署
    if (transport_mode != to_transport_mode_string(TransportMode::MOCK) &&
        !pkg.template_verified_on_krc) {
        error_message = "静态检查失败：模板 '" + pkg.template_id +
                        "' 尚未在真实 KRC 示教器上验证（verified_on_krc=false），禁止在 " +
                        transport_mode + " 模式下导出或部署。";
        return ErrorCode::KA_STATIC_CHECK_FAILED;
    }

    // 7. 产物清单将这次作业、模板与生成文件的摘要关联起来。
    // 摘要覆盖渲染后的完整 SRC/DAT 字节（含 CRLF 换行），供导出或传输后核对。
    const std::string src_hash = sha256_hex(pkg.src_content);
    const std::string dat_hash = sha256_hex(pkg.dat_content);

    nlohmann::json manifest{
        {"job_id", job_ir.job_id},
        {"trace_id", job_ir.trace_id},
        {"backend", "kuka_arctech"},
        {"template_id", pkg.template_id},
        {"template_verified_on_krc", pkg.template_verified_on_krc},
        {"program_name", pkg.program_name},
        {"src_sha256", src_hash},
        {"dat_sha256", dat_hash},
        {"wdat_ref", pkg.wdat_ref},
        {"dry_run", job_ir.dry_run},
    };
    if (!job_ir.active_external_axes.empty() || !job_ir.external_axis_binding_version.empty()) {
        manifest["external_axis_binding_version"] = job_ir.external_axis_binding_version;
        nlohmann::json ext_axes_manifest = nlohmann::json::array();
        for (const auto &spec : job_ir.active_external_axes) {
            ext_axes_manifest.push_back(nlohmann::json{
                {"axis_id", spec.axis_id},
                {"krl_axis", spec.krl_axis},
                {"type", spec.type == ExternalAxisType::PRISMATIC ? "prismatic" : "revolute"},
                {"unit", utils::external_axis_krl_unit(spec.type)},
                {"direction", spec.direction},
                {"offset", spec.offset},
            });
        }
        manifest["external_axes"] = std::move(ext_axes_manifest);
    }
    pkg.manifest_json = manifest.dump();
    return ErrorCode::OK;
}
