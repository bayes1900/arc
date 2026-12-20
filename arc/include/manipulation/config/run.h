#pragma once

#include <base/iarc.h>
#include <base/yaml.h>

namespace arc {

struct RunConfig {
    double controlRate{100.0};
    double minTargetZ{0.3};
    std::string baseFrame{"base_link"};
    std::string worldFrame{"world"};
    std::string lioStatusTopic{""};
    std::string taskType{"grasp"};

    void readYaml(const YamlReader& section) {
        section.read("control_rate", controlRate);
        section.read("min_target_z", minTargetZ);
        section.read("base_frame", baseFrame);
        section.read("world_frame", worldFrame);
        section.read("lio_status_topic", lioStatusTopic);
        section.read("task_type", taskType);
        section.rejectUnknown();
    }
    void validate() const {
        misc::requireFinite(controlRate, "run.control_rate");
        misc::requireFinite(minTargetZ, "run.min_target_z");
        misc::require(controlRate >= 1.0, "run.control_rate must be >= 1");
        misc::require(std::isfinite(minTargetZ), "run.min_target_z must be finite");
        misc::require(!baseFrame.empty() && !worldFrame.empty(), "run frames must not be empty");
        misc::require(baseFrame != worldFrame, "run.base_frame and run.world_frame must differ");
        misc::require(taskType == "grasp" || taskType == "press_button"
            || taskType == "pull_lever" || taskType == "push_slider",
            "run.task_type must be grasp, press_button, pull_lever, or push_slider");
    }
    std::string summary() const {
        std::ostringstream out;
        out << "run: rate=" << controlRate
            << " min_target_z=" << minTargetZ
            << " frames=" << worldFrame << "<-" << baseFrame
            << " task_type=" << taskType;
        return out.str();
    }
};

} // arc
