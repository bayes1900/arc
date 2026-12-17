#pragma once

#include <base/iarc.h>

namespace arc {

struct GraspTaskParams {
    double targetStableDuration{0.3};
    double targetLostTimeout{0.5};
    double approachTimeout{10.0};
    double alignTimeout{5.0};
    double alignStableDuration{0.2};
    double closeTimeout{1.0};
    double liftDuration{1.0};
    double minLiftDuration{0.3};
    double verifyTimeout{1.5};
    double placeDuration{1.0};
    double retreatDuration{1.0};
    double liftHeight{0.05};
    int maxRetries{3};
    bool preGrasp{true};
};

struct ToolTaskParams {
    double reachOffset{0.25};
    double reachStableDuration{0.15};
    double reachTimeout{10.0};
    double contactDepth{0.02};
    double contactDuration{0.5};
    double contactStableDuration{0.1};
    double contactHoldDuration{0.4};
    double contactTimeout{6.0};
    double contactAlongTolerance{0.006};
    double contactLateralTolerance{0.025};
    double contactRotationTolerance{0.1};
    bool contactUseTaskSuccess{false};
    double retreatDistance{0.25};
    double retreatDuration{1.0};
    double targetLostTimeout{0.5};
    Vec3d pullLeverStartOffset{0.0, 0.10, -0.09};
    Vec3d pullLeverDirection{0.0, -1.0, -0.4};
    double pullLeverDistance{0.30};
    double pullLeverDuration{3.0};
    double pullLeverTimeout{12.0};
    Vec3d pushSliderStartOffset{0.057, 0.0, -0.01};
    Vec3d pushSliderDirection{-1.0, 0.0, 0.0};
    double pushSliderDistance{1.02};
    double pushSliderDuration{7.0};
    double pushSliderTimeout{15.0};
};

struct TaskParams {
    double gripperOpen{1.0};
    double gripperClosed{0.0};
    double gripperClosedPosition{0.01};
    GraspTaskParams grasp;
    ToolTaskParams tool;
    Vec3d toolIntegralAxis{0.0, 0.0, -1.0};
    Vec3d pushSliderIntegralAxis{-1.0, 0.0, 0.0};
};

} // arc