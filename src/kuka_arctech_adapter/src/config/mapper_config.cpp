// 本文件实现 mapper.json 的加载：逐字段严格读取，映射表中的非法项一律报错，不再静默跳过。

#include "config/mapper_config.h"

#include <filesystem>
#include <utility>

#include "utils/json_config.h"
#include "utils/krl_utils.h"
#include "utils/package_path.h"

namespace {

void check_non_negative_ids(
    const utils::ConfigNode &root,
    const char *key,
    const std::unordered_map<std::string, int> &ids) {
    for (const auto &[name, id] : ids) {
        if (id < 0) {
            root.fail(std::string(key) + "." + name, "编号不能为负数。");
        }
    }
}

// joint_axis_map：值为 A1~A6 / E1~E6（大小写不敏感）或整数 1~6（表示 A1~A6）；
// 关节名统一转小写，仅大小写不同的两个键若映射到不同轴则报错
std::unordered_map<std::string, std::string> read_joint_axis_map(utils::ConfigNode axes) {
    std::unordered_map<std::string, std::string> out;
    for (const auto &name : axes.keys()) {
        if (name.empty()) {
            axes.fail(name, "关节名不能为空。");
        }
        const nlohmann::json *value = axes.raw(name);
        std::string axis;
        if (value->is_string()) {
            axis = utils::to_upper_ascii(value->get<std::string>());
        } else if (value->is_number_unsigned() && value->get<uint64_t>() >= 1 &&
                   value->get<uint64_t>() <= utils::kKrlBaseAxisCount) {
            axis = "A" + std::to_string(value->get<uint64_t>());
        }
        if (utils::parse_canonical_krl_axis_slot(axis) < 0) {
            axes.fail(name, "的目标轴非法（仅支持 A1~A6 / E1~E6，或整数 1~6）。");
        }
        const auto [it, inserted] = out.emplace(utils::to_lower_ascii(name), axis);
        if (!inserted && it->second != axis) {
            axes.fail(name, "与另一个仅大小写不同的关节名映射到不同的轴（" + it->second +
                                " / " + axis + "）。");
        }
    }
    axes.finish();
    return out;
}

}  // namespace

std::string default_mapper_config_path() {
    return utils::resolve_package_share_path(std::filesystem::path("config") / "mapper.json")
        .string();
}

MapperConfig load_mapper_config(const std::string &config_path) {
    utils::ConfigNode root = utils::ConfigNode::load_file(config_path);
    MapperConfig c;

    root.read("program_name_prefix", c.program_name_prefix);
    root.read("max_program_name_length", c.max_program_name_length);
    root.read("default_seam_id", c.default_seam_id);
    root.read("tool_id_map", c.tool_id_map);
    root.read("frame_id_map", c.frame_id_map);
    root.read("recipe_wdat_map", c.recipe_wdat_map);
    if (root.has("joint_axis_map")) {
        c.joint_axis_map = read_joint_axis_map(root.section("joint_axis_map"));
    }
    root.finish();

    if (c.max_program_name_length == 0) {
        root.fail("max_program_name_length", "必须大于 0。");
    }
    check_non_negative_ids(root, "tool_id_map", c.tool_id_map);
    check_non_negative_ids(root, "frame_id_map", c.frame_id_map);
    for (const auto &[recipe, wdat] : c.recipe_wdat_map) {
        if (wdat.empty()) {
            root.fail("recipe_wdat_map." + recipe, "的 WDAT 名不能为空。");
        }
    }
    return c;
}
