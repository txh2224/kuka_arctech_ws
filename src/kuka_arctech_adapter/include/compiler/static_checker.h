#ifndef STATIC_CHECKER_H
#define STATIC_CHECKER_H

// 这个头文件声明了部署前 KRL 程序包静态检查器（StaticChecker），
// 负责拦截语法结构缺失、未替换占位符、起收弧不成对、空跑误引弧及未验证模板，并生成 SHA-256 清单。

#include <string>
#include <unordered_set>

#include "common/error_code.h"
#include "common/job_ir.h"
#include "runtime/krc_transport.h"

// 规格书第 8 节：KRL 程序包静态校验 + SHA-256 摘要 + artifact_manifest.json 生成
class StaticChecker {
public:
    StaticChecker();
    explicit StaticChecker(const std::string &validator_config_path);

    // 校验 ProgramPackage 并填充 pkg.manifest_json；未通过返回 KA_STATIC_CHECK_FAILED
    ErrorCode check_and_build_manifest(
        const KukaArcTechJobIR &job_ir,
        const std::string &transport_mode,
        ProgramPackage &pkg,
        std::string &error_message) const;

    // 摘要计算的兼容入口，供现有调用方与产物清单中的哈希值比对。
    static std::string sha256_hex(const std::string &data);

private:
    void load_config(const std::string &config_path);
    bool is_wdat_allowed(
        const std::string &wdat,
        const ProgramPackage &pkg,
        std::string &error_message) const;

    std::size_t max_program_name_length_{24};
    std::unordered_set<std::string> wdat_allowlist_{"WDAT_DEMO_01", "WDAT_DEMO_02"};
};

#endif  // STATIC_CHECKER_H
