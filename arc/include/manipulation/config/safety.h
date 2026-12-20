#pragma once

#include <base/iarc.h>
#include <base/yaml.h>

namespace arc {

struct SafetyConfig {
    double maxTilt{0.5};
    double odomTimeout{0.1};
    double jointTimeout{0.1};
    double maxSolveTimeMs{50.0};
    int solverHoldFailures{2};
    int maxSolverFailures{5};
    int maxRecoveryEpisodes{3};
    double lioStatusTimeout{0.5};
    double lioHoldTimeout{0.3};
    double lioAbortTimeout{5.0};
    double jointMargin{0.05};

    void readYaml(const YamlReader& section) {
        section.read("max_tilt", maxTilt);
        section.read("odom_timeout", odomTimeout);
        section.read("joint_timeout", jointTimeout);
        section.read("max_solve_time_ms", maxSolveTimeMs);
        section.read("solver_hold_failures", solverHoldFailures);
        section.read("max_solver_failures", maxSolverFailures);
        section.read("max_recovery_episodes", maxRecoveryEpisodes);
        section.read("lio_status_timeout", lioStatusTimeout);
        section.read("lio_hold_timeout", lioHoldTimeout);
        section.read("lio_abort_timeout", lioAbortTimeout);
        section.read("joint_margin", jointMargin);
        section.rejectUnknown();
    }
    void validate() const {
        for (const auto& item : std::initializer_list<std::pair<double, const char*>>{
                {maxTilt, "safety.max_tilt"}, {odomTimeout, "safety.odom_timeout"},
                {jointTimeout, "safety.joint_timeout"}, {maxSolveTimeMs, "safety.max_solve_time_ms"},
                {lioStatusTimeout, "safety.lio_status_timeout"},
                {lioHoldTimeout, "safety.lio_hold_timeout"},
                {lioAbortTimeout, "safety.lio_abort_timeout"},
                {jointMargin, "safety.joint_margin"}}) {
            misc::requireFinite(item.first, item.second);
        }
        misc::require(maxTilt > 0.0 && maxTilt < 0.5 * __pi__, "safety.max_tilt must be in (0, pi/2)");
        misc::require(odomTimeout > 0.0, "safety.odom_timeout must be > 0");
        misc::require(jointTimeout > 0.0, "safety.joint_timeout must be > 0");
        misc::require(maxSolveTimeMs > 0.0, "safety.max_solve_time_ms must be > 0");
        misc::require(solverHoldFailures >= 1, "safety.solver_hold_failures must be >= 1");
        misc::require(maxSolverFailures >= solverHoldFailures,
            "safety.max_solver_failures must be >= solver_hold_failures");
        misc::require(maxRecoveryEpisodes >= 1, "safety.max_recovery_episodes must be >= 1");
        misc::require(lioStatusTimeout > 0.0, "safety.lio_status_timeout must be > 0");
        misc::require(lioHoldTimeout >= 0.0, "safety.lio_hold_timeout must be >= 0");
        misc::require(lioAbortTimeout >= lioHoldTimeout,
            "safety.lio_abort_timeout must be >= safety.lio_hold_timeout");
        misc::require(jointMargin >= 0.0, "safety.joint_margin must be >= 0");
    }
    std::string summary() const {
        std::ostringstream out;
        out << "safety: tilt=" << maxTilt << " odom=" << odomTimeout
            << " joint=" << jointTimeout << " solve_ms=" << maxSolveTimeMs
            << " failures=" << solverHoldFailures << "/" << maxSolverFailures
            << "/" << maxRecoveryEpisodes;
        return out.str();
    }
};

} // arc