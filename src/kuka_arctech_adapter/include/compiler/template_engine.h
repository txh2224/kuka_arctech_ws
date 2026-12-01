#ifndef TEMPLATE_ENGINE_H
#define TEMPLATE_ENGINE_H

// 这个头文件声明了 KRL 黄金模板渲染引擎（TemplateEngine），
// 负责根据 IR 选择空跑或实焊模板，并用白名单占位符实例化出完整的 .src 与 .dat 程序包。

#include <string>

#include "common/error_code.h"
#include "common/job_ir.h"
#include "runtime/krc_transport.h"

// 规格书第 6、8 节：黄金模板选择与白名单占位符实例化引擎
class TemplateEngine {
public:
    TemplateEngine();
    explicit TemplateEngine(
        const std::string &templates_root,
        const std::string &recipes_config_path = "");

    // 根据 IR 选择模板并用白名单占位符渲染出 .src / .dat 程序包
    ErrorCode render(
        const KukaArcTechJobIR &job_ir,
        ProgramPackage &out_pkg,
        std::string &error_message) const;

private:
    std::string templates_root_;
    std::string recipes_config_path_;
};

#endif  // TEMPLATE_ENGINE_H
