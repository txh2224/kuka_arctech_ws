// 本文件实现与业务无关的 JSON 配置严格读取层（见 utils/json_config.h）。

#include "utils/json_config.h"

#include <filesystem>
#include <fstream>
#include <utility>

namespace utils {

bool is_config_comment_key(const std::string &key) {
    return key.rfind("_comment", 0) == 0;
}

void throw_config_error(
    const std::string &file,
    const std::string &key_path,
    const std::string &detail) {
    throw ConfigError("配置文件 " + file + "：字段 '" + key_path + "' " + detail);
}

ConfigNode ConfigNode::load_file(const std::string &path) {
    if (!std::filesystem::exists(path)) {
        throw ConfigError("配置文件不存在：" + path);
    }
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        throw ConfigError("无法打开配置文件：" + path);
    }
    auto doc = std::make_shared<nlohmann::json>();
    try {
        // ignore_comments=true：兼容 // 与 /* */ 注释
        *doc = nlohmann::json::parse(ifs, nullptr, true, true);
    } catch (const std::exception &e) {
        throw ConfigError("解析配置文件失败：" + path + "：" + e.what());
    }
    if (!doc->is_object()) {
        throw ConfigError("配置文件顶层必须为 JSON 对象：" + path);
    }
    const nlohmann::json *obj = doc.get();
    return ConfigNode(std::move(doc), obj, path, "");
}

ConfigNode::ConfigNode(
    std::shared_ptr<const nlohmann::json> root,
    const nlohmann::json *obj,
    std::string file,
    std::string prefix)
    : root_(std::move(root)), obj_(obj), file_(std::move(file)), prefix_(std::move(prefix)) {}

bool ConfigNode::has(const std::string &key) const {
    return obj_->contains(key);
}

const nlohmann::json *ConfigNode::raw(const std::string &key) {
    read_keys_.insert(key);
    const auto it = obj_->find(key);
    return it == obj_->end() ? nullptr : &*it;
}

ConfigNode ConfigNode::section(const std::string &key) {
    const nlohmann::json *value = raw(key);
    if (value == nullptr) {
        fail(key, "缺失。");
    }
    if (!value->is_object()) {
        fail(key, "应为对象。");
    }
    return ConfigNode(root_, value, file_, key_path(key) + ".");
}

std::vector<std::string> ConfigNode::keys() const {
    std::vector<std::string> out;
    for (const auto &[k, v] : obj_->items()) {
        (void)v;
        if (!is_config_comment_key(k)) {
            out.push_back(k);
        }
    }
    return out;
}

void ConfigNode::fail(const std::string &key, const std::string &detail) const {
    throw_config_error(file_, key_path(key), detail);
}

void ConfigNode::finish() const {
    for (const auto &[k, v] : obj_->items()) {
        (void)v;
        if (!is_config_comment_key(k) && read_keys_.count(k) == 0) {
            fail(k, "是未知字段（键名是否拼错？说明字段请以 _comment 开头）。");
        }
    }
}

}  // namespace utils
