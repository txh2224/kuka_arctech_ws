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

// joint_axis_map：仅管本体轴，值为 A1~A6（大小写不敏感）或整数 1~6（表示 A1~A6）；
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
        const int slot = utils::parse_canonical_krl_axis_slot(axis);
        if (slot < 0 || slot >= static_cast<int>(utils::kKrlBaseAxisCount)) {
            axes.fail(name,
                      "的目标轴非法（joint_axis_map 仅支持本体轴 A1~A6 或整数 1~6；外部轴请配置在 external_joint_map）。");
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

// external_joint_map：外部轴逻辑名 -> E1~E6（大小写不敏感规范化为大写 E1~E6），严格一一对应
std::unordered_map<std::string, std::string> read_external_joint_map(utils::ConfigNode ext_joints) {
    std::unordered_map<std::string, std::string> out;
    std::unordered_map<std::string, std::string> lower_to_original;
    std::unordered_map<std::string, std::string> axis_to_id;

    for (const auto &axis_id : ext_joints.keys()) {
        if (axis_id.empty()) {
            ext_joints.fail(axis_id, "外部轴逻辑名不能为空。");
        }
        const nlohmann::json *value = ext_joints.raw(axis_id);
        if (!value->is_string()) {
            ext_joints.fail(axis_id, "的目标轴应为字符串（E1~E6）。");
        }
        const std::string krl_axis = utils::to_upper_ascii(value->get<std::string>());
        const int slot = utils::parse_canonical_krl_axis_slot(krl_axis);
        if (slot < static_cast<int>(utils::kKrlBaseAxisCount) ||
            slot >= static_cast<int>(utils::kMaxKrlE6AxisSlots)) {
            ext_joints.fail(axis_id, "的目标轴非法（external_joint_map 仅支持 E1~E6）。");
        }

        const std::string lower_id = utils::to_lower_ascii(axis_id);
        const auto [case_it, case_inserted] = lower_to_original.emplace(lower_id, axis_id);
        if (!case_inserted) {
            ext_joints.fail(axis_id, "与另一个仅大小写不同的外部轴名 '" + case_it->second + "' 冲突。");
        }

        const auto [phys_it, phys_inserted] = axis_to_id.emplace(krl_axis, axis_id);
        if (!phys_inserted) {
            ext_joints.fail(axis_id, "与 '" + phys_it->second + "' 重复映射到同一外部物理轴 " +
                                         krl_axis + "（外部轴必须一一对应）。");
        }

        out.emplace(axis_id, krl_axis);
    }
    ext_joints.finish();
    return out;
}

// external_axis_map：E1~E6 -> { type, direction, offset }
std::unordered_map<std::string, ExternalAxisSpec> read_external_axis_map(
    utils::ConfigNode ext_axes) {
    std::unordered_map<std::string, ExternalAxisSpec> out;

    for (const auto &raw_axis : ext_axes.keys()) {
        const int slot = utils::parse_canonical_krl_axis_slot(raw_axis);
        if (slot < static_cast<int>(utils::kKrlBaseAxisCount) ||
            slot >= static_cast<int>(utils::kMaxKrlE6AxisSlots)) {
            ext_axes.fail(raw_axis, "不是合法的 KUKA 外部物理轴名（仅支持 E1~E6）。");
        }
        const std::string krl_axis = utils::krl_axis_slot_name(slot);
        if (out.find(krl_axis) != out.end()) {
            ext_axes.fail(raw_axis, "与另一个仅大小写不同的外部物理轴键重复（" + krl_axis + "）。");
        }

        utils::ConfigNode item = ext_axes.section(raw_axis);
        ExternalAxisSpec spec;
        spec.krl_axis = krl_axis;

        std::string type_str;
        if (!item.read("type", type_str)) {
            item.fail("type", "为必填字段（仅支持 revolute 或 prismatic）。");
        }
        if (type_str == "revolute") {
            spec.type = ExternalAxisType::REVOLUTE;
        } else if (type_str == "prismatic") {
            spec.type = ExternalAxisType::PRISMATIC;
        } else {
            item.fail("type", "取值非法（仅支持 'revolute' 或 'prismatic'）。");
        }

        if (!item.read("direction", spec.direction)) {
            item.fail("direction", "为必填字段（仅支持 1 或 -1）。");
        }
        if (spec.direction != 1 && spec.direction != -1) {
            item.fail("direction", "取值非法（仅允许 1 或 -1）。");
        }

        if (!item.read("offset", spec.offset)) {
            item.fail("offset", "为必填字段（KUKA 原生单位：旋转轴 deg，直线轴 mm）。");
        }

        item.finish();
        out.emplace(krl_axis, std::move(spec));
    }
    ext_axes.finish();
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

    const bool has_program_name_prefix =
        root.read("program_name_prefix", c.program_name_prefix);
    const bool has_default_seam_id =
        root.read("default_seam_id", c.default_seam_id);
    const bool has_tool_id_map =
        root.read("tool_id_map", c.tool_id_map);
    const bool has_frame_id_map =
        root.read("frame_id_map", c.frame_id_map);
    const bool has_recipe_wdat_map =
        root.read("recipe_wdat_map", c.recipe_wdat_map);
    const bool has_joint_axis_map = root.has("joint_axis_map");
    if (has_joint_axis_map) {
        c.joint_axis_map = read_joint_axis_map(root.section("joint_axis_map"));
    }
    root.read("external_axis_binding_version", c.external_axis_binding_version);
    if (root.has("external_joint_map")) {
        c.external_joint_map = read_external_joint_map(root.section("external_joint_map"));
    }
    if (root.has("external_axis_map")) {
        c.external_axis_map = read_external_axis_map(root.section("external_axis_map"));
    }
    // 先拦截拼错的未知字段，再校验核心必填字段
    root.finish();

    if (!has_program_name_prefix) {
        root.fail("program_name_prefix", "为必填字段。");
    }
    if (!has_default_seam_id) {
        root.fail("default_seam_id", "为必填字段。");
    }
    if (!has_tool_id_map) {
        root.fail("tool_id_map", "为必填字段。");
    }
    if (!has_frame_id_map) {
        root.fail("frame_id_map", "为必填字段。");
    }
    if (!has_recipe_wdat_map) {
        root.fail("recipe_wdat_map", "为必填字段。");
    }
    if (!has_joint_axis_map) {
        root.fail("joint_axis_map", "为必填字段。");
    }

    check_non_negative_ids(root, "tool_id_map", c.tool_id_map);
    check_non_negative_ids(root, "frame_id_map", c.frame_id_map);
    for (const auto &[recipe, wdat] : c.recipe_wdat_map) {
        if (wdat.empty()) {
            root.fail("recipe_wdat_map." + recipe, "的 WDAT 名不能为空。");
        }
    }

    // 校验本体关节名与外部轴名不重名，且 external_joint_map 与 external_axis_map 严格一一配对
    for (const auto &[axis_id, krl_axis] : c.external_joint_map) {
        if (c.joint_axis_map.find(utils::to_lower_ascii(axis_id)) != c.joint_axis_map.end()) {
            root.fail("external_joint_map." + axis_id, "与 joint_axis_map 中的本体关节名冲突。");
        }
        const auto spec_it = c.external_axis_map.find(krl_axis);
        if (spec_it == c.external_axis_map.end()) {
            root.fail("external_joint_map." + axis_id,
                      "指向的外部物理轴 " + krl_axis + " 未在 external_axis_map 中定义物理参数。");
        }
        spec_it->second.axis_id = axis_id;
    }
    for (const auto &[krl_axis, spec] : c.external_axis_map) {
        if (spec.axis_id.empty()) {
            root.fail("external_axis_map." + krl_axis,
                      "未在 external_joint_map 中绑定对应的外部轴逻辑名。");
        }
    }
    if (!c.external_axis_map.empty() && c.external_axis_binding_version.empty()) {
        root.fail("external_axis_binding_version", "配置了外部轴时不能为空。");
    }
    if (c.external_axis_map.empty() && !c.external_axis_binding_version.empty()) {
        root.fail("external_axis_binding_version", "未配置外部轴时必须为空字符串（或省略）。");
    }
    return c;
}
