#pragma once

#include <base/iarc.h>
#include <manipulation/config/controller.h>
#include <manipulation/config/mpc.h>
#include <manipulation/config/robot.h>
#include <manipulation/config/run.h>
#include <manipulation/config/safety.h>
#include <manipulation/config/tasks.h>
#include <manipulation/config/wrench.h>

namespace arc {

struct ManipulationConfig {
    RunConfig run;
    RobotConfig robot;
    ControllerConfig controller;
    MpcConfig mpc;
    TasksConfig tasks;
    SafetyConfig safety;
    WrenchConfig wrench;

    static ManipulationConfig loadFile(const std::string& path) {
        try {
            std::set<std::string> stack;
            const YAML::Node merged = loadMergedFile_(std::filesystem::path(path), stack);
            return fromYaml(merged);
        } catch (const std::exception& error) {
            throw std::runtime_error("manipulation config " + path + ": " + error.what());
        }
    }
    static ManipulationConfig fromYaml(const YAML::Node& root) {
        if (!root || root.IsNull() || !root.IsMap()) {
            throw std::runtime_error("top level must be a mapping");
        }
        if (root["extends"]) {
            throw std::runtime_error("extends is only supported by loadFile");
        }
        if (root["grasp_node"]) {
            throw std::runtime_error("legacy ros__parameters file detected; use the nested schema (see bringup/config/grasp.yaml)");
        }
        ManipulationConfig config;
        YamlReader reader(root, "");
        config.run.readYaml(reader.section("run"));
        config.robot.readYaml(reader.section("robot"));
        config.controller.readYaml(reader.section("controller"));
        config.mpc.readYaml(reader.section("mpc"));
        config.tasks.readYaml(reader.section("tasks"));
        config.safety.readYaml(reader.section("safety"));
        config.wrench.readYaml(reader.section("wrench"));
        reader.rejectUnknown();
        config.validate();
        return config;
    }
    static ManipulationConfig loadText(const std::string& text) {
        try {
            return fromYaml(YAML::Load(text));
        } catch (const YAML::Exception& error) {
            throw std::runtime_error(std::string("manipulation config yaml: ") + error.what());
        } catch (const std::exception& error) {
            const std::string message = error.what();
            if (message.rfind("manipulation config", 0) == 0) {
                throw;
            }
            throw std::runtime_error("manipulation config: " + message);
        }
    }
    void validate() const {
        run.validate();
        robot.validate();
        controller.validate();
        mpc.validate();
        tasks.validate();
        safety.validate();
        wrench.validate();
    }
    std::string summary() const {
        std::ostringstream out;
        out << run.summary() << "\n"
            << robot.summary() << "\n"
            << controller.summary() << "\n"
            << mpc.summary() << "\n"
            << tasks.summary() << "\n"
            << safety.summary() << "\n"
            << wrench.summary();
        return out.str();
    }

private:
    static YAML::Node cloneNode_(const YAML::Node& node) {
        return !node || node.IsNull() ? YAML::Node() : YAML::Clone(node);
    }
    static YAML::Node mergeNodes_(const YAML::Node& base, const YAML::Node& overrideNode) {
        if (!base || base.IsNull()) {
            return cloneNode_(overrideNode);
        }
        if (!overrideNode || overrideNode.IsNull()) {
            return cloneNode_(base);
        }
        if (!base.IsMap() || !overrideNode.IsMap()) {
            return cloneNode_(overrideNode);
        }
        YAML::Node result = cloneNode_(base);
        for (auto it = overrideNode.begin(); it != overrideNode.end(); ++ it) {
            const std::string key = it->first.as<std::string>();
            const YAML::Node existing = result[key];
            if (existing && existing.IsMap() && it->second.IsMap()) {
                result[key] = mergeNodes_(existing, it->second);
            } else {
                result[key] = cloneNode_(it->second);
            }
        }
        return result;
    }
    static YAML::Node loadMergedFile_(const std::filesystem::path& path, std::set<std::string>& stack) {
        std::error_code error;
        const std::filesystem::path canonical = std::filesystem::weakly_canonical(path, error);
        const std::string key = error ? path.lexically_normal().string() : canonical.string();
        if (stack.count(key) > 0) {
            throw std::runtime_error("extends cycle detected at " + key);
        }
        std::ifstream stream(path);
        if (!stream.good()) {
            throw std::runtime_error("unable to open " + path.string());
        }
        YAML::Node root;
        try {
            root = YAML::Load(stream);
        } catch (const YAML::Exception& parseError) {
            throw std::runtime_error(path.string() + ": " + parseError.what());
        }
        if (!root || root.IsNull() || !root.IsMap()) {
            throw std::runtime_error(path.string() + ": top level must be a mapping");
        }
        stack.insert(key);
        YAML::Node merged(YAML::NodeType::Map);
        const YAML::Node extendsNode = root["extends"];
        if (extendsNode && !extendsNode.IsNull()) {
            std::vector<std::string> bases;
            if (extendsNode.IsScalar()) {
                bases.push_back(extendsNode.as<std::string>());
            } else if (extendsNode.IsSequence()) {
                try {
                    bases = extendsNode.as<std::vector<std::string>>();
                } catch (const YAML::Exception& extendsError) {
                    throw std::runtime_error(path.string() + ": invalid extends: " + extendsError.what());
                }
            } else {
                throw std::runtime_error(path.string() + ": extends must be a string or list");
            }
            for (const auto& baseName : bases) {
                const std::filesystem::path basePath = path.parent_path() / baseName;
                merged = mergeNodes_(merged, loadMergedFile_(basePath, stack));
            }
        }
        YAML::Node own(YAML::NodeType::Map);
        for (auto it = root.begin(); it != root.end(); ++ it) {
            const std::string ownKey = it->first.as<std::string>();
            if (ownKey == "extends") {
                continue;
            }
            own[ownKey] = cloneNode_(it->second);
        }
        stack.erase(key);
        return mergeNodes_(merged, own);
    }
};

} // arc
