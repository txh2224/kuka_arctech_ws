#ifndef UTILS_JSON_CONFIG_H
#define UTILS_JSON_CONFIG_H

// 这个头文件提供与业务无关的 JSON 配置严格读取层，供 config/ 下各配置模块复用。
// 文件缺失、解析失败、字段类型错误、未知字段一律抛 ConfigError，让节点在启动阶段就失败。
//
// 用法：
//   utils::ConfigNode root = utils::ConfigNode::load_file(path);
//   root.read("max_tool_id", cfg.max_tool_id);        // 键缺省时保留 cfg 原值，类型不符抛异常
//   root.read("wdat_allowlist", cfg.wdat_allowlist);  // 容器逐元素检查
//   if (root.has("joint_axis_map")) {
//       utils::ConfigNode axes = root.section("joint_axis_map");  // 进入子对象
//       for (const auto &key : axes.keys()) { ... axes.raw(key) ... }
//   }
//   root.finish();                                    // 本层存在未读取的键 -> ConfigError
//
// 以 _comment 开头的键视为说明字段，读取与未知字段检查时都会跳过。

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <nlohmann/json.hpp>

namespace utils {

class ConfigError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

bool is_config_comment_key(const std::string &key);

// 抛出统一格式的错误："配置文件 <file>：字段 '<key_path>' <detail>"
[[noreturn]] void throw_config_error(
    const std::string &file,
    const std::string &key_path,
    const std::string &detail);

// 单个配置值的类型检查与转换。未特化的类型会在编译期报错。
template <typename T, typename Enable = void>
struct ConfigValue;

template <>
struct ConfigValue<bool> {
    static void parse(const nlohmann::json &j, bool &out, const std::string &file,
                      const std::string &key_path) {
        if (!j.is_boolean()) {
            throw_config_error(file, key_path, "应为布尔值。");
        }
        out = j.get<bool>();
    }
};

template <typename T>
struct ConfigValue<T, std::enable_if_t<std::is_integral_v<T> && !std::is_same_v<T, bool>>> {
    static void parse(const nlohmann::json &j, T &out, const std::string &file,
                      const std::string &key_path) {
        bool in_range = false;
        if (j.is_number_unsigned()) {
            in_range = j.get<uint64_t>() <= static_cast<uint64_t>(std::numeric_limits<T>::max());
        } else if (j.is_number_integer() && std::is_signed_v<T>) {
            const int64_t v = j.get<int64_t>();
            in_range = v >= static_cast<int64_t>(std::numeric_limits<T>::min()) &&
                       v <= static_cast<int64_t>(std::numeric_limits<T>::max());
        }
        if (!in_range) {
            throw_config_error(
                file, key_path,
                "应为 " + std::to_string(std::numeric_limits<T>::min()) + " ~ " +
                    std::to_string(std::numeric_limits<T>::max()) + " 的整数。");
        }
        out = j.get<T>();
    }
};

template <>
struct ConfigValue<double> {
    static void parse(const nlohmann::json &j, double &out, const std::string &file,
                      const std::string &key_path) {
        if (!j.is_number() || !std::isfinite(j.get<double>())) {
            throw_config_error(file, key_path, "应为有限数值。");
        }
        out = j.get<double>();
    }
};

template <>
struct ConfigValue<std::string> {
    static void parse(const nlohmann::json &j, std::string &out, const std::string &file,
                      const std::string &key_path) {
        if (!j.is_string()) {
            throw_config_error(file, key_path, "应为字符串。");
        }
        out = j.get<std::string>();
    }
};

template <typename T>
struct ConfigValue<std::vector<T>> {
    static void parse(const nlohmann::json &j, std::vector<T> &out, const std::string &file,
                      const std::string &key_path) {
        if (!j.is_array()) {
            throw_config_error(file, key_path, "应为数组。");
        }
        std::vector<T> values;
        values.reserve(j.size());
        for (std::size_t i = 0; i < j.size(); ++i) {
            T item{};
            ConfigValue<T>::parse(j[i], item, file, key_path + "[" + std::to_string(i) + "]");
            values.push_back(std::move(item));
        }
        out = std::move(values);
    }
};

template <typename T>
struct ConfigValue<std::unordered_set<T>> {
    static void parse(const nlohmann::json &j, std::unordered_set<T> &out,
                      const std::string &file, const std::string &key_path) {
        std::vector<T> items;
        ConfigValue<std::vector<T>>::parse(j, items, file, key_path);
        out = std::unordered_set<T>(items.begin(), items.end());
    }
};

// 名称 -> 值 的映射表；_comment* 键跳过，空键名报错
template <typename T>
struct ConfigValue<std::unordered_map<std::string, T>> {
    static void parse(const nlohmann::json &j, std::unordered_map<std::string, T> &out,
                      const std::string &file, const std::string &key_path) {
        if (!j.is_object()) {
            throw_config_error(file, key_path, "应为对象。");
        }
        std::unordered_map<std::string, T> values;
        for (const auto &[k, v] : j.items()) {
            if (is_config_comment_key(k)) {
                continue;
            }
            if (k.empty()) {
                throw_config_error(file, key_path, "存在空键名。");
            }
            T item{};
            ConfigValue<T>::parse(v, item, file, key_path + "." + k);
            values.emplace(k, std::move(item));
        }
        out = std::move(values);
    }
};

// 指向配置文件中某一层 JSON 对象的读取器；记录读过的键，finish() 时报告未知键
class ConfigNode {
public:
    // 读取并解析配置文件（允许 // 与 /* */ 注释），顶层必须为对象
    static ConfigNode load_file(const std::string &path);

    bool has(const std::string &key) const;

    // 键存在时按 T 的类型规则解析并覆盖 target，返回 true；键不存在时不改动 target，返回 false
    template <typename T>
    bool read(const std::string &key, T &target) {
        const nlohmann::json *value = raw(key);
        if (value == nullptr) {
            return false;
        }
        T parsed{};
        ConfigValue<T>::parse(*value, parsed, file_, key_path(key));
        target = std::move(parsed);
        return true;
    }

    // 取原始 JSON 值供调用方自定义解析，并把键记为已读；键不存在时返回 nullptr
    const nlohmann::json *raw(const std::string &key);

    // 进入子对象；键必须存在且为对象
    ConfigNode section(const std::string &key);

    // 本层所有非 _comment 键
    std::vector<std::string> keys() const;

    [[noreturn]] void fail(const std::string &key, const std::string &detail) const;

    // 本层存在未读取过的非 _comment 键时抛 ConfigError（多半是键名拼错）
    void finish() const;

    const std::string &file() const { return file_; }

private:
    ConfigNode(std::shared_ptr<const nlohmann::json> root, const nlohmann::json *obj,
               std::string file, std::string prefix);

    std::string key_path(const std::string &key) const { return prefix_ + key; }

    std::shared_ptr<const nlohmann::json> root_;  // 持有整份文档，子节点共享
    const nlohmann::json *obj_;
    std::string file_;
    std::string prefix_;  // 子节点的键路径前缀，例如 "joint_axis_map."
    std::unordered_set<std::string> read_keys_;
};

}  // namespace utils

#endif  // UTILS_JSON_CONFIG_H
