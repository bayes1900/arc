#pragma once

#include <base/iarc.h>
#include <yaml-cpp/yaml.h>

namespace arc {

class YamlReader {
public:
    YamlReader(const YAML::Node& node, std::string path)
        : node_(node)
        , path_(std::move(path))
    {
        if (node_ && !node_.IsNull() && !node_.IsMap()) {
            throw std::runtime_error(context_("") + "expected a mapping");
        }
    }
    bool valid() const {
        return node_ && !node_.IsNull();
    }
    const std::string& path() const {
        return path_;
    }
    template<typename T> void read(const std::string& key, T& target) const {
        used_.insert(key);
        if (!valid()) {
            return;
        }
        const YAML::Node child = node_[key];
        if (!child || child.IsNull()) {
            return;
        }
        try {
            target = child.as<T>();
        } catch (const YAML::Exception& error) {
            throw std::runtime_error(context_(key) + ": " + error.what());
        }
    }
    void readVec3(const std::string& key, Vec3d& target) const {
        double values[3];
        if (readDoubleArray_(key, values, 3)) {
            target = Vec3d(values[0], values[1], values[2]);
        }
    }
    void readVec4(const std::string& key, Vec4d& target) const {
        double values[4];
        if (readDoubleArray_(key, values, 4)) {
            target = Vec4d(values[0], values[1], values[2], values[3]);
        }
    }
    void readStringList(const std::string& key, std::vector<std::string>& target, size_t expectedSize) const {
        used_.insert(key);
        if (!valid()) {
            return;
        }
        const YAML::Node child = node_[key];
        if (!child || child.IsNull()) {
            return;
        }
        try {
            std::vector<std::string> values = child.as<std::vector<std::string>>();
            if (expectedSize > 0 && values.size() != expectedSize) {
                throw std::runtime_error(context_(key) + ": expected " + std::to_string(expectedSize) + " entries");
            }
            target = std::move(values);
        } catch (const YAML::Exception& error) {
            throw std::runtime_error(context_(key) + ": " + error.what());
        }
    }
    YAML::Node readRaw(const std::string& key) const {
        used_.insert(key);
        if (!valid()) {
            return YAML::Node();
        }
        const YAML::Node child = node_[key];
        if (!child || child.IsNull()) {
            return YAML::Node();
        }
        return child;
    }
    YamlReader section(const std::string& key) const {
        used_.insert(key);
        if (!valid()) {
            return YamlReader(YAML::Node(), context_(key));
        }
        const YAML::Node child = node_[key];
        if (!child || child.IsNull()) {
            return YamlReader(YAML::Node(), context_(key));
        }
        return YamlReader(child, context_(key));
    }
    void rejectUnknown() const {
        if (!valid()) {
            return;
        }
        for (auto it = node_.begin(); it != node_.end(); ++ it) {
            const std::string key = it->first.as<std::string>();
            if (used_.count(key) == 0) {
                throw std::runtime_error(context_(key) + ": unknown key");
            }
        }
    }

private:
    bool readDoubleArray_(const std::string& key, double* values, size_t size) const {
        used_.insert(key);
        if (!valid()) {
            return false;
        }
        const YAML::Node child = node_[key];
        if (!child || child.IsNull()) {
            return false;
        }
        try {
            const std::vector<double> parsed = child.as<std::vector<double>>();
            if (parsed.size() != size) {
                throw std::runtime_error(context_(key) + ": expected " + std::to_string(size) + " numbers");
            }
            for (size_t i = 0; i < size; ++ i) {
                values[i] = parsed[i];
            }
        } catch (const YAML::Exception& error) {
            throw std::runtime_error(context_(key) + ": " + error.what());
        }
        return true;
    }
    std::string context_(const std::string& key) const {
        if (path_.empty()) {
            return key.empty() ? "" : key + ": ";
        }
        if (key.empty()) {
            return path_ + ": ";
        }
        return path_ + "." + key + ": ";
    }

private:
    YAML::Node node_;
    std::string path_;
    mutable std::set<std::string> used_;
};

} // arc
