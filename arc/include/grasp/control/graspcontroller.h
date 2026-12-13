#pragma once

#include <base/iarc.h>
#include <grasp/control/attitudecontroller.h>
#include <grasp/control/graspgoalbuilder.h>
#include <grasp/control/mpcreferenceadapter.h>
#include <grasp/core/obstaclefield.h>
#include <grasp/mission/mocktasktrajectory.h>
#include <grasp/mission/tasktrajectory.h>
#include <grasp/mpc/eemodel.h>
#include <grasp/mpc/fullyact.h>
#include <grasp/mpc/underact.h>
#include <grasp/mpc/mpcbackend.h>
#include <grasp/perception/targettracker.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace arc {

struct GraspControllerConfig {
    GraspParams grasp;
    TargetTrackerParams tracker;
    FullyActOptions fullyAct;
    double mass{4.3};
    Vec3d gravity{0.0, 0.0, -9.81};
    Vec3d hoverHome{0.0, 0.0, 0.0};
    bool hoverHomeEnabled{false};
    double minBaseHeight{0.3};
    Eigen::Isometry3d graspOffset{Eigen::Isometry3d::Identity()};
    MpcBackendKind mpcBackend{MpcBackendKind::FullyAct};
    UnderactOptions underact;
    int mpcRetryLimit{20};
    double recoveryTimeout{3.0};
    double hoverPositionGain{4.0};
    double hoverVelocityGain{2.0};
    double hoverMaxAcceleration{6.0};
    double hoverThrustScale{1.0};
    double hoverAttitudeGain{4.0};
    double hoverRateGain{3.0};
    bool hoverHoldHome{false};
    double attitudeKi{2.0};
    double attitudeIntegralLimit{2.0};
    Vec3d torqueBias{0.0, 0.0, 0.0};
    Vec4d jointBias{Vec4d::Zero()};
    Vec3d comOffset{-0.0144, 0.0, -0.0438};
    double preGraspOffset{0.12};
    double alignPositionTolerance{0.015};
    double alignRotationTolerance{0.035};
    double approachPositionTolerance{0.06};
    double approachRotationTolerance{0.2};
    double alignVerticalTolerance{0.02};
    double approachVerticalTolerance{1.0};
    double jointSpeedScale{1.0};
    double latchTargetFollowRate{0.1};
    bool lockTargetYaw{false};
    double maxTargetAge{0.15};
    double baseFilterTau{0.0};
    bool obstacleAvoidanceEnabled{false};
    double avoidanceClearance{0.35};
    double avoidanceBand{1.5};
    double avoidanceReplanMargin{0.25};
    double avoidanceBaseOffsetLimit{0.3};
    double avoidanceExclusionRadius{0.35};
    MockTaskTrajectoryParams taskTrajectory;
};

class GraspController {
public:
    explicit GraspController(const GraspControllerConfig& config = GraspControllerConfig())
        : config_(config)
        , kinematics_(config.grasp)
        , goalBuilder_(goalBuilderParams_(config), config.grasp)
        , taskBuilder_(config.taskTrajectory)
        , referenceAdapter_(config.grasp)
        , tracker_(config.tracker)
    {
        esdfSampler_.setBand(config_.avoidanceBand);
        if (config_.mpcBackend == MpcBackendKind::UnderAct) {
            mpc_ = std::make_unique<UnderAct>(config_.underact);
        } else {
            mpc_ = std::make_unique<FullyAct>(config_.fullyAct);
        }
    }

    void setObstacleField(const ObstacleField* field) {
        esdfSampler_.setField(field);
    }

    void setAvoidanceEnabled(bool enabled) {
        config_.obstacleAvoidanceEnabled = enabled;
    }

    bool initialize() {
        return mpc_ != nullptr && mpc_->initialize();
    }

    void reset() {
        tracker_.reset();
        targetFrame_ = TargetFrame::WORLD;
        filteredBaseTarget_ = GraspTarget();
        baseTargetValid_ = false;
        baseFilterInitialized_ = false;
        hasCommittedTarget_ = false;
        holdActive_ = false;
        holdEe_ = EeState();
        holdJoint_.setZero();
        holdBase_.setZero();
        holdYaw_ = 0.0;
        lastUpdateNow_ = -1.0;
        hasHoverReference_ = false;
        hoverPosition_.setZero();
        attitudeIntegral_.setZero();
        hoverDebugTicks_ = 0;
        consecutiveMpcFailures_ = 0;
        recoveryActive_ = false;
        recoveryPosition_.setZero();
        recoveryStartTime_ = -1.0;
        hasLastGood_ = false;
        lastGoodPosition_.setZero();
        jointRamp_.setZero();
        hasJointRamp_ = false;
        lastDebugTime_ = -1.0;
        lastJointDebugTime_ = -1.0;
        lastConvergedDebug_ = -1000.0;
        preSolveMs_ = 0.0;
        updateMs_ = 0.0;
        lastSequence_ = MpcReferenceSequence{};
        hasLastSequence_ = false;
        disturbance_ = WrenchEstimate();
        esdfSampler_.clearExclusion();
        minClearance_ = std::numeric_limits<double>::infinity();
        minHorizonClearance_ = std::numeric_limits<double>::infinity();
        clearanceValid_ = false;
        avoidanceReplanRequested_ = false;
        if (mpc_) {
            mpc_->reset();
        }
    }

    bool setTarget(const GraspTarget& target, double now) {
        targetFrame_ = TargetFrame::WORLD;
        return tracker_.update(target, now);
    }

    bool setTargetBase(const GraspTarget& target) {
        targetFrame_ = TargetFrame::BASE;
        if (!target.valid) {
            baseTargetValid_ = false;
            return false;
        }
        if (!baseFilterInitialized_) {
            filteredBaseTarget_ = target;
            baseFilterInitialized_ = true;
        } else {
            if (target.stamp <= filteredBaseTarget_.stamp) {
                return false;
            }
            const double dt = target.stamp - filteredBaseTarget_.stamp;
            if (config_.baseFilterTau > 0.0) {
                const double alpha = dt / (config_.baseFilterTau + dt);
                filteredBaseTarget_.pose.translation() += alpha * (
                    target.pose.translation() - filteredBaseTarget_.pose.translation());
                const Eigen::Quaterniond oldQ(filteredBaseTarget_.pose.linear());
                const Eigen::Quaterniond newQ(target.pose.linear());
                filteredBaseTarget_.pose.linear() =
                    oldQ.slerp(alpha, newQ).normalized().toRotationMatrix();
            } else {
                filteredBaseTarget_.pose = target.pose;
            }
            filteredBaseTarget_.stamp = target.stamp;
        }
        filteredBaseTarget_.targetId = target.targetId;
        filteredBaseTarget_.valid = true;
        filteredBaseTarget_.age = target.age;
        filteredBaseTarget_.linearVelocity.setZero();
        filteredBaseTarget_.angularVelocity.setZero();
        baseTargetValid_ = true;
        return true;
    }

    bool warmUp(const UamState& state, double dt) {
        if (mpc_ == nullptr || !stateValid(state)) {
            return false;
        }
        const EeState ee = kinematics_.forwardKinematics(state, false);
        MpcReference reference;
        reference.eePosition = ee.position;
        reference.eeOrientation = ee.orientation;
        reference.joint = state.jointPosition;
        reference.basePosition = state.position;
        reference.baseVelocity = state.velocity;
        reference.baseYaw = misc::rpyFromQuaternion(state.orientation)[2];
        reference.baseYawRate = 0.0;
        double modelMass = config_.mass;
        Vec3d modelTauExt = Vec3d::Zero();
        modelParameters_(state, modelMass, modelTauExt);
        mpc_->setMeasuredDt(dt);
        mpc_->setModelParameters(modelMass, modelTauExt, config_.jointBias);
        mpc_->setVehicleParameters(modelMass, config_.comOffset);
        mpc_->setDisturbanceEstimate(disturbance_);
        MpcReferenceSequence sequence;
        sequence.fill(reference);
        applyAvoidance_(sequence, state, ee);
        UamCommand command;
        return mpc_->warmUp(state, sequence[0], command);
    }

    void setPayload(double mass, const Vec3d& comBody) {
        payloadMass_ = std::max(0.0, mass);
        payloadComBody_ = comBody;
        payloadAttached_ = true;
    }

    void setDisturbanceEstimate(const WrenchEstimate& estimate) {
        disturbance_ = estimate;
    }

    void clearPayload() {
        payloadMass_ = 0.0;
        payloadComBody_ = Vec3d::Zero();
        payloadAttached_ = false;
    }

    bool update(
        const UamState& state,
        double now,
        double dt,
        double gripperCommand,
        bool preGrasp,
        const Vec3d& eeOffset,
        GraspState phase,
        UamCommand& command
    ) {
        lastUpdateNow_ = now;
        if (!stateValid(state)) {
            std::fprintf(stderr,
                "STATE_INVALID update pos=(%.3f,%.3f,%.3f) vel=%.3f w=%.3f\n",
                state.position.x(), state.position.y(), state.position.z(),
                state.velocity.norm(), state.angularVelocity.norm());
            command = hoverCommand(state, dt);
            command.gripper = gripperCommand;
            return false;
        }

        const double cosTilt = std::clamp(
            state.orientation.toRotationMatrix()(2, 2), -1.0, 1.0);
        const double tilt = std::acos(cosTilt);
        const double rateNorm = state.angularVelocity.norm();
        const bool attitudeUnsafe = tilt > config_.underact.maxTilt
            || rateNorm > config_.underact.maxAngularVelocity;

        if (attitudeUnsafe || recoveryActive_) {
            if (!recoveryActive_) {
                recoveryActive_ = true;
                recoveryStartTime_ = now;
                recoveryPosition_ = state.position;
                consecutiveMpcFailures_ = 0;
                if (mpc_ != nullptr) {
                    mpc_->reset();
                }
                std::fprintf(stderr,
                    "RECOVERY enter tilt=%.3f rate=%.3f pos=(%.3f,%.3f,%.3f)\n",
                    tilt, rateNorm,
                    state.position.x(), state.position.y(), state.position.z());
            }
            command = hoverCommand(state, dt, &recoveryPosition_);
            command.gripper = gripperCommand;
            const bool attitudeSafe = tilt < 0.5 * config_.underact.maxTilt
                && rateNorm < 0.5 * config_.underact.maxAngularVelocity;
            if (attitudeSafe) {
                recoveryActive_ = false;
                recoveryStartTime_ = -1.0;
                std::fprintf(stderr,
                    "RECOVERY exit tilt=%.3f rate=%.3f\n", tilt, rateNorm);
            } else if (config_.recoveryTimeout > 0.0
                && now - recoveryStartTime_ > config_.recoveryTimeout) {
                std::fprintf(stderr,
                    "RECOVERY timeout tilt=%.3f rate=%.3f\n", tilt, rateNorm);
                return false;
            }
            return true;
        }

        GraspTarget target;
        bool tracked = false;
        const bool latchTarget = phase == GraspState::CLOSE
            || phase == GraspState::LIFT
            || phase == GraspState::VERIFY
            || phase == GraspState::PLACE
            || phase == GraspState::RETREAT;

        if (latchTarget && hasCommittedTarget_) {
            if (phase == GraspState::CLOSE && dt > 0.0) {
                GraspTarget measured;
                if (tracker_.predicted(now, measured) && measured.valid) {
                    const Vec3d delta =
                        measured.pose.translation()
                        - committedTarget_.pose.translation();
                    const double maxStep =
                        std::max(0.0, config_.latchTargetFollowRate) * dt;
                    if (delta.norm() <= maxStep) {
                        committedTarget_.pose.translation() =
                            measured.pose.translation();
                    } else if (maxStep > 0.0) {
                        committedTarget_.pose.translation() +=
                            delta.normalized() * maxStep;
                    }
                }
            }
            target = committedTarget_;
            tracked = true;
        } else if (targetFrame_ == TargetFrame::BASE) {
            if (!baseTargetValid_
                || now - filteredBaseTarget_.stamp > config_.maxTargetAge) {
                std::fprintf(stderr,
                    "TARGET_BASE stale valid=%d age=%.3f\n",
                    baseTargetValid_ ? 1 : 0,
                    baseTargetValid_ ? now - filteredBaseTarget_.stamp : -1.0);
                command = hoverCommand(state, dt, &state.position);
                command.gripper = gripperCommand;
                return false;
            }
            target = baseToWorldTarget_(filteredBaseTarget_, state, now);
            tracked = true;
        } else {
            tracked = tracker_.predicted(now, target);
            if (!tracked && !hasCommittedTarget_) {
                command = hoverCommand(state, dt, &state.position);
                command.gripper = gripperCommand;
                return false;
            }
            if (!tracked) {
                target = committedTarget_;
            }
        }

        if (!latchTarget) {
            hasCommittedTarget_ = false;
        } else if (!hasCommittedTarget_) {
            committedTarget_ = target;
            committedTarget_.linearVelocity.setZero();
            committedTarget_.angularVelocity.setZero();
            hasCommittedTarget_ = true;
        }
        const GraspTarget& activeTarget = hasCommittedTarget_ ? committedTarget_ : target;
        const auto updateStart = std::chrono::steady_clock::now();

        const EeState ee = kinematics_.forwardKinematics(state, false);
        const EeState toolNow = kinematics_.forwardKinematics(state, true);
        const double baseYawNow = misc::rpyFromQuaternion(
            state.orientation)[2];
        const Vec3d worldAngularVelocity =
            state.orientation * state.angularVelocity;

        GraspGoal goal;
        if (!goalBuilder_.buildGoal(
                activeTarget, preGrasp, eeOffset, baseYawNow, goal)) {
            command = hoverCommand(state, dt);
            command.gripper = gripperCommand;
            return false;
        }

        const Eigen::Isometry3d desired = goalBuilder_.desiredEePose(
            activeTarget, preGrasp, eeOffset, baseYawNow);

        TaskTrajectoryInput input;
        input.startToolPosition = toolNow.position;
        input.startToolOrientation = toolNow.orientation;
        input.startToolVelocity = toolVelocity_(state, toolNow);
        input.startBasePosition = state.position;
        input.startBaseVelocity = state.velocity;
        input.startBaseYaw = baseYawNow;
        input.startBaseYawRate = worldAngularVelocity.z();
        input.goal = goal;
        input.phase = phase;
        input.nodeTimes = mpc_->nodeTimes();
        const TaskTrajectory trajectory = taskBuilder_.build(input);
        MpcReferenceSequence sequence =
            referenceAdapter_.buildSequence(trajectory, config_.grasp.defaultJoint);
        esdfSampler_.setExclusion(
            activeTarget.pose.translation(), config_.avoidanceExclusionRadius);
        applyAvoidance_(sequence, state, ee);
        const MpcReference& reference = sequence[0];
        const Vec3d basePositionReference = reference.basePosition;

        if (now - lastDebugTime_ > 0.5) {
            lastDebugTime_ = now;
            const Vec3d zAxis = desired.linear().col(2);
            const double posError = (desired.translation() - ee.position).norm();
            const double baseYaw = misc::rpyFromQuaternion(state.orientation)[2];
            const double eeYaw = misc::rpyFromQuaternion(ee.orientation)[2];
            const double desiredYaw = misc::rpyFromQuaternion(
                Eigen::Quaterniond(desired.linear()))[2];
            const EeState eeTool = kinematics_.forwardKinematics(state, true);
            std::fprintf(stderr,
                "DESIRED t=%.3f pre=%d desired=(%.3f,%.3f,%.3f) z=(%.2f,%.2f,%.2f) ref=(%.3f,%.3f,%.3f) actual=(%.3f,%.3f,%.3f) err=%.3f refJump=%.3f baseRef=(%.3f,%.3f,%.3f) baseActual=(%.3f,%.3f,%.3f) yaw=(%.2f,%.2f,%.2f) jointRef=(%.2f,%.2f,%.2f,%.2f) jointActual=(%.2f,%.2f,%.2f,%.2f) tipNow=(%.3f,%.3f,%.3f) baseQ=(%.3f,%.3f,%.3f,%.3f)\n",
                now,
                preGrasp ? 1 : 0,
                desired.translation().x(), desired.translation().y(), desired.translation().z(),
                zAxis.x(), zAxis.y(), zAxis.z(),
                reference.eePosition.x(), reference.eePosition.y(), reference.eePosition.z(),
                ee.position.x(), ee.position.y(), ee.position.z(),
                posError,
                (desired.translation() - reference.eePosition).norm(),
                basePositionReference.x(), basePositionReference.y(), basePositionReference.z(),
                state.position.x(), state.position.y(), state.position.z(),
                baseYaw, eeYaw, desiredYaw,
                reference.joint[0], reference.joint[1], reference.joint[2], reference.joint[3],
                state.jointPosition[0], state.jointPosition[1],
                state.jointPosition[2], state.jointPosition[3],
                eeTool.position.x(), eeTool.position.y(), eeTool.position.z(),
                state.orientation.w(), state.orientation.x(),
                state.orientation.y(), state.orientation.z());
            const ToolWaypoint& first = trajectory.toolWaypoints[0];
            const ToolWaypoint& middle = trajectory.toolWaypoints[kMpcHorizon / 2];
            const ToolWaypoint& last = trajectory.toolWaypoints[kMpcHorizon];
            std::fprintf(stderr,
                "REF_SEQ phase=%d count=%d first=(%.3f,%.3f,%.3f) "
                "mid=(%.3f,%.3f,%.3f) last=(%.3f,%.3f,%.3f) "
                "baseV=(%.3f,%.3f,%.3f) eeV=(%.3f,%.3f,%.3f) "
                "target=(%.3f,%.3f,%.3f)\n",
                static_cast<int>(first.phase), trajectory.count,
                first.toolPosition.x(), first.toolPosition.y(), first.toolPosition.z(),
                middle.toolPosition.x(), middle.toolPosition.y(), middle.toolPosition.z(),
                last.toolPosition.x(), last.toolPosition.y(), last.toolPosition.z(),
                reference.baseVelocity.x(), reference.baseVelocity.y(), reference.baseVelocity.z(),
                reference.eeVelocity.x(), reference.eeVelocity.y(), reference.eeVelocity.z(),
                activeTarget.pose.translation().x(),
                activeTarget.pose.translation().y(),
                activeTarget.pose.translation().z());
        }

        double modelMass = config_.mass;
        Vec3d modelTauExt = config_.torqueBias;
        modelParameters_(state, modelMass, modelTauExt);
        if (mpc_ != nullptr) {
            mpc_->setMeasuredDt(dt);
            mpc_->setModelParameters(
                modelMass, modelTauExt, config_.jointBias);
            mpc_->setVehicleParameters(modelMass, config_.comOffset);
            mpc_->setDisturbanceEstimate(disturbance_);
        }

        preSolveMs_ = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - updateStart).count();
        if (mpc_ == nullptr || !mpc_->solve(state, sequence, command)) {
            std::fprintf(stderr,
                "MPC_FAIL status=%d time=%.2f eeRef=(%.3f,%.3f,%.3f) "
                "eeQuat=(%.3f,%.3f,%.3f,%.3f) jointRef=(%.3f,%.3f,%.3f,%.3f) "
                "base=(%.3f,%.3f,%.3f) vel=(%.3f,%.3f,%.3f) w=(%.3f,%.3f,%.3f) "
                "baseRef=(%.3f,%.3f,%.3f) joint=(%.3f,%.3f,%.3f,%.3f)\n",
                mpc_ ? mpc_->lastStatus() : -1, mpc_ ? mpc_->solveTimeMs() : 0.0,
                reference.eePosition.x(), reference.eePosition.y(), reference.eePosition.z(),
                reference.eeOrientation.w(), reference.eeOrientation.x(),
                reference.eeOrientation.y(), reference.eeOrientation.z(),
                reference.joint[0], reference.joint[1], reference.joint[2], reference.joint[3],
                state.position.x(), state.position.y(), state.position.z(),
                state.velocity.x(), state.velocity.y(), state.velocity.z(),
                state.angularVelocity.x(), state.angularVelocity.y(), state.angularVelocity.z(),
                basePositionReference.x(), basePositionReference.y(), basePositionReference.z(),
                state.jointPosition[0], state.jointPosition[1],
                state.jointPosition[2], state.jointPosition[3]);
            command = hoverCommand(state, dt, &state.position);
            command.gripper = gripperCommand;
            ++ consecutiveMpcFailures_;
            if (consecutiveMpcFailures_ >= config_.mpcRetryLimit) {
                std::fprintf(stderr,
                    "MPC_RETRY_EXHAUSTED count=%d\n", consecutiveMpcFailures_);
                return false;
            }
            return true;
        }
        consecutiveMpcFailures_ = 0;
        lastGoodPosition_ = state.position;
        hasLastGood_ = true;
        hasHoverReference_ = false;
        holdActive_ = false;
        lastSequence_ = sequence;
        hasLastSequence_ = true;
        shapeCommand_(state, dt, command);
        command.gripper = gripperCommand;
        if (now - lastJointDebugTime_ > 0.5) {
            lastJointDebugTime_ = now;
            std::fprintf(stderr,
                "JRAMP dt=%.4f ramp=(%.2f,%.2f,%.2f,%.2f) ref=(%.2f,%.2f,%.2f,%.2f) cmd=(%.2f,%.2f,%.2f,%.2f)\n",
                dt,
                jointRamp_[0], jointRamp_[1], jointRamp_[2], jointRamp_[3],
                reference.joint[0], reference.joint[1], reference.joint[2], reference.joint[3],
                command.joint[0], command.joint[1], command.joint[2], command.joint[3]);
        }
        updateMs_ = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - updateStart).count();
        return true;
    }

    bool hold(const UamState& state, double dt, double gripper, UamCommand& command) {
        if (mpc_ == nullptr || !mpc_->initialized()) {
            return false;
        }
        if (!stateValid(state)) {
            return false;
        }
        if (!holdActive_) {
            holdEe_ = kinematics_.forwardKinematics(state, false);
            holdJoint_ = state.jointPosition;
            holdBase_ = state.position;
            holdYaw_ = misc::rpyFromQuaternion(state.orientation)[2];
            holdActive_ = true;
        }
        esdfSampler_.setExclusion(
            holdEe_.position, config_.avoidanceExclusionRadius);
        MpcReference reference;
        reference.eePosition = holdEe_.position;
        reference.eeOrientation = holdEe_.orientation;
        reference.joint = holdJoint_;
        reference.basePosition = holdBase_;
        reference.baseVelocity.setZero();
        reference.baseYaw = holdYaw_;
        reference.baseYawRate = 0.0;
        double modelMass = config_.mass;
        Vec3d modelTauExt = Vec3d::Zero();
        modelParameters_(state, modelMass, modelTauExt);
        mpc_->setMeasuredDt(dt);
        mpc_->setModelParameters(modelMass, modelTauExt, config_.jointBias);
        mpc_->setVehicleParameters(modelMass, config_.comOffset);
        mpc_->setDisturbanceEstimate(disturbance_);
        MpcReferenceSequence sequence;
        sequence.fill(reference);
        const EeState ee = kinematics_.forwardKinematics(state, false);
        applyAvoidance_(sequence, state, ee);
        const bool solved = mpc_->solve(state, sequence, command);
        if (solved) {
            shapeCommand_(state, dt, command);
            command.gripper = gripper;
            lastGoodPosition_ = state.position;
            hasLastGood_ = true;
            hasHoverReference_ = false;
        }
        return solved;
    }

    bool converged(const UamState& state, const GraspTarget& target, bool preGrasp = false) const {
        const EeState ee = kinematics_.forwardKinematics(state, false);
        const GraspTarget worldTarget = targetFrame_ == TargetFrame::BASE
            ? baseToWorldTarget_(target, state, lastUpdateNow_) : target;
        const GraspTarget& activeTarget =
            (!preGrasp && hasCommittedTarget_) ? committedTarget_ : worldTarget;
        const double baseYawNow = misc::rpyFromQuaternion(
            state.orientation)[2];
        const Eigen::Isometry3d desiredTool = goalBuilder_.desiredToolPose(
            activeTarget, preGrasp, Vec3d::Zero(), baseYawNow);
        const Eigen::Isometry3d desired = goalBuilder_.desiredEePose(
            activeTarget, preGrasp, Vec3d::Zero(), baseYawNow);

        Vec3d tipNow = ee.position
            + ee.orientation.toRotationMatrix() * config_.grasp.toolOffset;
        const Vec3d desiredTip = desiredTool.translation();
        const double horizontalError = std::hypot(
            tipNow.x() - desiredTip.x(), tipNow.y() - desiredTip.y());
        const double verticalError = std::abs(tipNow.z() - desiredTip.z());
        const double positionError = preGrasp
            ? (tipNow - desiredTip).norm() : horizontalError;
        const double rotationErrorValue = misc::rotationError(
            desired.linear(), ee.orientation.toRotationMatrix()).norm();
        const double positionTolerance = preGrasp
            ? config_.approachPositionTolerance : config_.alignPositionTolerance;
        const double rotationTolerance = preGrasp
            ? config_.approachRotationTolerance : config_.alignRotationTolerance;
        const double verticalTolerance = preGrasp
            ? config_.approachVerticalTolerance : config_.alignVerticalTolerance;
        const bool currentReached = positionError <= positionTolerance
            && verticalError <= verticalTolerance
            && rotationErrorValue <= rotationTolerance;
        bool predictedReached = false;
        if (hasLastSequence_) {
            const int stage = std::min(5, kMpcHorizon);
            const MpcReference& future = lastSequence_[stage];
            const Vec3d futureTip = future.eePosition
                + future.eeOrientation.toRotationMatrix() * config_.grasp.toolOffset;
            const double futureHorizontal = std::hypot(
                futureTip.x() - desiredTip.x(), futureTip.y() - desiredTip.y());
            const double futureVertical = std::abs(futureTip.z() - desiredTip.z());
            const double futurePosition = preGrasp
                ? (futureTip - desiredTip).norm() : futureHorizontal;
            const double futureRotation = misc::rotationError(
                desired.linear(), future.eeOrientation.toRotationMatrix()).norm();
            predictedReached = futurePosition <= positionTolerance
                && futureVertical <= verticalTolerance
                && futureRotation <= rotationTolerance;
        }
        const bool currentNearby = positionError <= 3.0 * positionTolerance
            && verticalError <= 3.0 * verticalTolerance
            && rotationErrorValue <= 3.0 * rotationTolerance;
        if (lastUpdateNow_ - lastConvergedDebug_ > 0.5) {
            lastConvergedDebug_ = lastUpdateNow_;
            std::fprintf(stderr,
                "CONVERGED pos=%.3f vert=%.3f rot=%.3f tol=(%.3f,%.3f,%.3f) ok=%d pred=%d"
                " frame=%d target=(%.3f,%.3f,%.3f) world=(%.3f,%.3f,%.3f)"
                " tip=(%.3f,%.3f,%.3f) desiredTip=(%.3f,%.3f,%.3f)\n",
                positionError, verticalError, rotationErrorValue,
                positionTolerance, verticalTolerance, rotationTolerance,
                currentReached ? 1 : 0, predictedReached ? 1 : 0,
                static_cast<int>(targetFrame_),
                target.pose.translation().x(), target.pose.translation().y(),
                target.pose.translation().z(),
                activeTarget.pose.translation().x(), activeTarget.pose.translation().y(),
                activeTarget.pose.translation().z(),
                tipNow.x(), tipNow.y(), tipNow.z(),
                desiredTip.x(), desiredTip.y(), desiredTip.z());
        }
        return currentReached || (predictedReached && currentNearby);
    }

    UamCommand hoverCommand(
        const UamState& state,
        double dt = 0.0,
        const Vec3d* position = nullptr
    ) {
        UamCommand command;
        command.torque.setZero();
        command.joint = config_.hoverHoldHome
            ? config_.grasp.defaultJoint
            : (state.jointPosition.allFinite()
                ? state.jointPosition : Vec4d::Zero());
        command.gripper = std::isfinite(state.gripper) ? state.gripper : 1.0;
        command.mode = 0;
        command.backend = MpcBackendKind::FullyAct;

        if (!state.position.allFinite() || !state.velocity.allFinite()) {
            command.force = -config_.mass * config_.gravity;
            if (config_.hoverThrustScale > 0.0) {
                command.force *= config_.hoverThrustScale;
            }
            return command;
        }

        if (position != nullptr && position->allFinite()) {
            hoverPosition_ = *position;
            hasHoverReference_ = true;
        } else if (!hasHoverReference_) {
            if (config_.hoverHomeEnabled) {
                hoverPosition_ = config_.hoverHome;
            } else if (hasLastGood_) {
                hoverPosition_ = lastGoodPosition_;
            } else {
                hoverPosition_ = state.position.allFinite()
                    ? state.position : Vec3d::Zero();
            }
            hasHoverReference_ = true;
        }

        Vec3d acceleration = config_.hoverPositionGain * (hoverPosition_ - state.position)
            - config_.hoverVelocityGain * state.velocity;
        const double maxAcceleration = std::max(0.0, config_.hoverMaxAcceleration);
        if (acceleration.norm() > maxAcceleration) {
            acceleration = acceleration.normalized() * maxAcceleration;
        }

        command.force = (config_.mass + (payloadAttached_ ? payloadMass_ : 0.0))
            * (acceleration - config_.gravity);
        if (config_.hoverThrustScale > 0.0) {
            command.force *= config_.hoverThrustScale;
        }
        if (state.orientation.coeffs().allFinite() && command.force.norm() > 1e-6) {
            const Eigen::Quaterniond orientation = state.orientation.normalized();
            const Vec3d rpy = misc::rpyFromQuaternion(orientation);
            const Vec3d bodyZ = command.force.normalized();
            const Vec3d heading = Eigen::AngleAxisd(
                rpy[2], Vec3d::UnitZ()) * Vec3d::UnitX();
            Vec3d bodyY = bodyZ.cross(heading);
            if (bodyY.norm() < 1e-6) {
                bodyY = bodyZ.cross(Vec3d::UnitX());
            }
            bodyY.normalize();
            const Vec3d bodyX = bodyY.cross(bodyZ).normalized();
            Eigen::Matrix3d rotation;
            rotation.col(0) = bodyX;
            rotation.col(1) = bodyY;
            rotation.col(2) = bodyZ;
            const Eigen::Quaterniond desired(rotation);
            Eigen::Quaterniond error = orientation.conjugate() * desired;
            if (error.w() < 0.0) {
                error.coeffs() *= -1.0;
            }
            const Vec3d attitudeErrorValue = 2.0 * error.vec();
            const Vec3d rate = state.angularVelocity.allFinite()
                ? state.angularVelocity : Vec3d::Zero();
            const double hoverDt = dt > 0.0 ? dt : config_.underact.controlDt;
            attitudeIntegral_ += config_.attitudeKi * error.vec() * hoverDt;
            attitudeIntegral_ = attitudeIntegral_.cwiseMax(
                Vec3d::Constant(-config_.attitudeIntegralLimit)).cwiseMin(
                Vec3d::Constant(config_.attitudeIntegralLimit));
            command.torque = config_.hoverAttitudeGain * attitudeErrorValue
                + attitudeIntegral_
                - config_.hoverRateGain * rate;
        }
        const double torqueLimit = std::max(0.0, config_.underact.maxTorque);
        command.torque = command.torque.cwiseMax(
            Vec3d::Constant(-torqueLimit)).cwiseMin(
            Vec3d::Constant(torqueLimit));
        if ((++ hoverDebugTicks_ % 100) == 0) {
            std::fprintf(stderr,
                "HOVER pos=(%.3f,%.3f,%.3f) hover=(%.3f,%.3f,%.3f) "
                "vel=(%.3f,%.3f,%.3f) acc=(%.3f,%.3f,%.3f) "
                "force=(%.2f,%.2f,%.2f) torque=(%.2f,%.2f,%.2f) "
                "gain=(%.2f,%.2f) back=%d\n",
                state.position.x(), state.position.y(), state.position.z(),
                hoverPosition_.x(), hoverPosition_.y(), hoverPosition_.z(),
                state.velocity.x(), state.velocity.y(), state.velocity.z(),
                acceleration.x(), acceleration.y(), acceleration.z(),
                command.force.x(), command.force.y(), command.force.z(),
                command.torque.x(), command.torque.y(), command.torque.z(),
                config_.hoverPositionGain, config_.hoverVelocityGain,
                static_cast<int>(command.backend));
        }
        return command;
    }

    bool initialized() const {
        return mpc_ != nullptr && mpc_->initialized();
    }

    double solveTimeMs() const {
        return mpc_ != nullptr ? mpc_->solveTimeMs() : 0.0;
    }

    double preSolveMs() const {
        return preSolveMs_;
    }

    double updateMs() const {
        return updateMs_;
    }

    int solverStatus() const {
        return mpc_ != nullptr ? mpc_->lastStatus() : -1;
    }

    const UamKinematics& kinematics() const {
        return kinematics_;
    }

    const GraspGoalBuilder& goalBuilder() const {
        return goalBuilder_;
    }

    const MpcReferenceSequence& lastSequence() const {
        return lastSequence_;
    }

    double minClearance() const {
        return minClearance_;
    }

    double minHorizonClearance() const {
        return minHorizonClearance_;
    }

    bool clearanceValid() const {
        return clearanceValid_;
    }

    bool avoidanceReplanRequested() const {
        return avoidanceReplanRequested_;
    }

private:
    static GraspGoalBuilderParams goalBuilderParams_(const GraspControllerConfig& config) {
        GraspGoalBuilderParams params;
        params.graspOffset = config.graspOffset;
        params.minBaseHeight = config.minBaseHeight;
        params.preGraspOffset = config.preGraspOffset;
        params.lockTargetYaw = config.lockTargetYaw;
        params.graspReadyJoint = config.grasp.defaultJoint;
        return params;
    }

    GraspTarget baseToWorldTarget_(const GraspTarget& baseTarget, const UamState& state, double now) const {
        const Mat3d rotation = state.orientation.toRotationMatrix();
        GraspTarget target = baseTarget;
        target.pose.translation() =
            state.position + rotation * baseTarget.pose.translation();
        target.pose.linear() = rotation * baseTarget.pose.linear();
        target.age = std::max(0.0, now - baseTarget.stamp);
        target.linearVelocity.setZero();
        target.angularVelocity.setZero();
        target.valid = true;
        return target;
    }

    bool stateValid(const UamState& state) const {
        return state.position.allFinite()
            && state.velocity.allFinite()
            && state.angularVelocity.allFinite()
            && state.jointPosition.allFinite()
            && state.jointVelocity.allFinite()
            && std::isfinite(state.gripper)
            && state.orientation.coeffs().allFinite()
            && state.orientation.squaredNorm() > 0.5
            && state.velocity.norm() < 20.0
            && state.angularVelocity.norm() < 20.0
            && state.jointPosition.cwiseAbs().maxCoeff() < 2.0 * __pi__;
    }

    void modelParameters_(
        const UamState& state,
        double& mass,
        Vec3d& tauExt
    ) const {
        mass = config_.mass + (payloadAttached_ ? payloadMass_ : 0.0);
        const bool modelBias =
            config_.mpcBackend == MpcBackendKind::UnderAct;
        tauExt = modelBias ? Vec3d(-config_.torqueBias) : Vec3d::Zero();
        if (payloadAttached_ && payloadMass_ > 0.0) {
            const Vec3d gravityBody =
                state.orientation.conjugate() * config_.gravity;
            tauExt += payloadComBody_.cross(payloadMass_ * gravityBody);
        }
    }

    Vec3d toolVelocity_(const UamState& state, const EeState& tool) const {
        const Vec3d worldAngular = state.orientation * state.angularVelocity;
        const Vec3d lever = tool.position - state.position;
        const Eigen::Matrix<double, 6, 4> jacobian = kinematics_.jacobian(
            state, true);
        return state.velocity + worldAngular.cross(lever)
            + jacobian.block<3, 4>(0, 0) * state.jointVelocity;
    }

    void applyAvoidance_(
        MpcReferenceSequence& sequence,
        const UamState& state,
        const EeState& ee
    ) {
        const Vec4d freeLinearization(config_.avoidanceBand, 0.0, 0.0, 0.0);
        minClearance_ = std::numeric_limits<double>::infinity();
        minHorizonClearance_ = std::numeric_limits<double>::infinity();
        clearanceValid_ = false;
        avoidanceReplanRequested_ = false;
        if (!config_.obstacleAvoidanceEnabled || !esdfSampler_.enabled()) {
            for (auto& reference : sequence) {
                reference.baseEsdf = freeLinearization;
                reference.eeEsdf = freeLinearization;
                reference.avoidanceClearance = 0.0;
            }
            return;
        }

        const double clearance = std::max(0.0, config_.avoidanceClearance);
        const double replanClearance = std::min(
            config_.avoidanceBand,
            clearance + std::max(0.0, config_.avoidanceReplanMargin));
        const double maxOffset = std::max(0.0, config_.avoidanceBaseOffsetLimit);
        const double maxStageStep = maxOffset > 0.0 ? maxOffset / 8.0 : 0.0;
        Vec3d previousShift = Vec3d::Zero();
        for (int i = 0; i <= kMpcHorizon; ++ i) {
            MpcReference& reference = sequence[i];
            Vec4d baseLinearization;
            Vec4d eeLinearization;
            double baseDistance = 0.0;
            double eeDistance = 0.0;
            const bool baseValid = esdfSampler_.sample(
                reference.basePosition, baseLinearization, baseDistance);
            const bool eeValid = esdfSampler_.sample(
                reference.eePosition, eeLinearization, eeDistance);
            if (baseValid) {
                minHorizonClearance_ = std::min(
                    minHorizonClearance_, baseDistance);
                if (baseDistance < replanClearance) {
                    avoidanceReplanRequested_ = true;
                }
                Vec3d shift = previousShift;
                const Vec3d gradient(
                    baseLinearization[1], baseLinearization[2], baseLinearization[3]);
                if (baseDistance < clearance && gradient.norm() > 1e-3
                    && maxOffset > 0.0) {
                    const Vec3d desired = gradient.normalized()
                        * std::min(clearance - baseDistance, maxOffset);
                    Vec3d delta = desired - shift;
                    if (delta.norm() > maxStageStep) {
                        delta = delta.normalized() * maxStageStep;
                    }
                    shift += delta;
                    if (shift.norm() > maxOffset) {
                        shift = shift.normalized() * maxOffset;
                    }
                }
                if (maxOffset > 0.0 && shift.norm() > 1e-6) {
                    Vec3d candidate = reference.basePosition + shift;
                    candidate.z() = std::max(candidate.z(), config_.minBaseHeight);
                    Vec4d candidateLinearization;
                    double candidateDistance = 0.0;
                    if (esdfSampler_.sample(
                            candidate, candidateLinearization, candidateDistance)
                        && candidateDistance > baseDistance + 1e-3) {
                        reference.basePosition = candidate;
                        baseLinearization = candidateLinearization;
                        baseDistance = candidateDistance;
                    } else {
                        shift = previousShift;
                    }
                }
                previousShift = shift;
            }
            if (eeValid) {
                minHorizonClearance_ = std::min(
                    minHorizonClearance_, eeDistance);
                if (eeDistance < replanClearance) {
                    avoidanceReplanRequested_ = true;
                }
            }
            reference.baseEsdf = baseValid
                ? baseLinearization : freeLinearization;
            reference.eeEsdf = eeValid
                ? eeLinearization : freeLinearization;
            reference.avoidanceClearance = clearance;
        }

        Vec4d linearization;
        double distance = 0.0;
        if (esdfSampler_.sample(state.position, linearization, distance)) {
            minClearance_ = std::min(minClearance_, distance);
            clearanceValid_ = true;
        }
        if (esdfSampler_.sample(ee.position, linearization, distance)) {
            minClearance_ = std::min(minClearance_, distance);
            clearanceValid_ = true;
        }
    }

    void shapeCommand_(const UamState& state, double dt, UamCommand& command) {
        const double dtSafe = std::max(dt, 0.0);
        if (config_.mpcBackend != MpcBackendKind::UnderAct) {
            command.torque += config_.torqueBias;
        }
        const double torqueLimit = std::max(0.0, config_.underact.maxTorque);
        command.torque = command.torque.cwiseMax(
            Vec3d::Constant(-torqueLimit)).cwiseMin(
            Vec3d::Constant(torqueLimit));
        if (!hasJointRamp_) {
            jointRamp_ = state.jointPosition;
            hasJointRamp_ = true;
        }
        const double maxStep = config_.grasp.jointVelMax.minCoeff()
            * config_.jointSpeedScale * dtSafe;
        const Vec4d jointError = command.joint - jointRamp_;
        jointRamp_ += jointError.cwiseMax(Vec4d::Constant(-maxStep)).cwiseMin(
            Vec4d::Constant(maxStep));
        command.joint = jointRamp_;
        if (mpc_ != nullptr) {
            mpc_->setAppliedCommand(command);
        }
    }

    GraspControllerConfig config_;
    UamKinematics kinematics_;
    GraspGoalBuilder goalBuilder_;
    MockTaskTrajectoryBuilder taskBuilder_;
    MpcReferenceAdapter referenceAdapter_;
    TargetTracker tracker_;
    EsdfSampler esdfSampler_;
    std::unique_ptr<MpcBackend> mpc_;
    bool holdActive_{false};
    EeState holdEe_;
    Vec4d holdJoint_{Vec4d::Zero()};
    Vec3d holdBase_{Vec3d::Zero()};
    double holdYaw_{0.0};
    bool hasHoverReference_{false};
    Vec3d hoverPosition_{Vec3d::Zero()};
    Vec3d attitudeIntegral_{Vec3d::Zero()};
    int hoverDebugTicks_{0};
    int consecutiveMpcFailures_{0};
    bool recoveryActive_{false};
    Vec3d recoveryPosition_{Vec3d::Zero()};
    double recoveryStartTime_{-1.0};
    GraspTarget committedTarget_;
    bool hasCommittedTarget_{false};
    TargetFrame targetFrame_{TargetFrame::WORLD};
    GraspTarget filteredBaseTarget_;
    bool baseTargetValid_{false};
    bool baseFilterInitialized_{false};
    double lastUpdateNow_{-1.0};
    bool hasLastGood_{false};
    Vec3d lastGoodPosition_{Vec3d::Zero()};
    double lastDebugTime_{-1.0};
    double lastJointDebugTime_{-1.0};
    double preSolveMs_{0.0};
    double updateMs_{0.0};
    Vec4d jointRamp_{Vec4d::Zero()};
    bool hasJointRamp_{false};
    mutable MpcReferenceSequence lastSequence_{};
    mutable bool hasLastSequence_{false};
    mutable double lastConvergedDebug_{-1000.0};
    double payloadMass_{0.0};
    Vec3d payloadComBody_{Vec3d::Zero()};
    bool payloadAttached_{false};
    WrenchEstimate disturbance_;
    double minClearance_{std::numeric_limits<double>::infinity()};
    double minHorizonClearance_{std::numeric_limits<double>::infinity()};
    bool clearanceValid_{false};
    bool avoidanceReplanRequested_{false};
};

} // arc