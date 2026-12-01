#ifndef WELD_RECIPE_LOADER_H
#define WELD_RECIPE_LOADER_H

// 这个头文件负责定义焊接工艺配方（config/weld_recipes.json）的数据结构与加载接口，
// 将业务层配方名及引弧/收弧覆盖参数转换为 KRL .dat 中的 *_WDAT 与错误集声明。

#include <cstdint>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>

// 引弧阶段（AS_WDAT）与焊接阶段（AW_WDAT）共用的工艺参数结构
struct AsAwParams {
    int64_t job_mode_id{0};
    int64_t param_set_id{1};
    double velocity{0.01};
    double channel1{150.0};
    double channel2{18.0};
};

// 收弧填弧坑阶段（AC_WDAT）工艺参数结构
struct AcParams {
    int64_t job_mode_id{0};
    int64_t param_set_id{1};
    double crater_time{0.5};
    double channel1{100.0};
    double channel2{15.0};
};

// 摆焊阶段（WV_WDAT）波形与几何参数结构
struct WvParams {
    std::string pattern{"#Triangle"};
    double length{3.0};
    double amplitude{2.0};
    double angle{0.0};
};

// 单条焊接配方对应的完整 ArcTech 四段参数包
struct WeldRecipeBundle {
    AsAwParams as_wdat;
    AsAwParams aw_wdat;
    AcParams ac_wdat;
    WvParams wv_wdat;
};

// weld_recipes.json 解析后的完整配置（基础配方表 + 引弧/收弧可选覆盖表）
struct WeldRecipesConfig {
    std::unordered_map<std::string, WeldRecipeBundle> recipes;
    std::unordered_map<std::string, AsAwParams> start_overrides;
    std::unordered_map<std::string, AcParams> crater_overrides;
};

// 单段焊缝（对应一对 Arc_On / Arc_Off）待写入 .dat 的焊接参数声明信息
struct SeamWeldDecl {
    int index{0};
    std::string wdat_ref;
    WeldRecipeBundle bundle;
};

// 解析焊接工艺参数配置文件路径：优先使用显式路径，其次查找模板目录同级 config/weld_recipes.json，最后回退包默认配置。
std::filesystem::path resolve_weld_recipes_config_path(
    const std::string &templates_root,
    const std::string &explicit_path);

// 从 weld_recipes.json 动态加载并校验焊接工艺参数组与起收弧覆盖表。
bool load_weld_recipes_config(
    const std::filesystem::path &cfg_path,
    WeldRecipesConfig &out,
    std::string &error_message);

// 将焊缝参数组列表格式化为 KRL .dat 中的 *_WDAT 与 ATBg_*ErrSetField 声明块。
std::string format_weld_data_decls(const std::vector<SeamWeldDecl> &seam_decls);

#endif  // WELD_RECIPE_LOADER_H
