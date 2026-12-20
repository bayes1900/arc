#pragma once

#include <base/iarc.h>
#include <manipulation/control/goal.h>
#include <manipulation/control/hover.h>
#include <manipulation/control/reference.h>
#include <manipulation/control/pdtrajectory.h>
#include <manipulation/core/robotmodel.h>
#include <manipulation/mpc/fullyact.h>
#include <manipulation/mpc/underact.h>
#include <manipulation/mpc/backend.h>
#include <manipulation/core/dynamics.h>
#include <manipulation/config/manipulation.h>
#include <manipulation/core/tracker.h>
#include <manipulation/wrench/iterm.h>

namespace arc {

class TaskControllerBase {
public:
    virtual ~TaskControllerBase() = default;
    virtual bool initialize() = 0;
    virtual void reset() = 0;
    virtual bool setTarget(const TaskTarget& target, double now) = 0;
    virtual bool setTargetBase(const TaskTarget& target) = 0;
    virtual bool warmUp(const UamState& state, double dt) = 0;
    virtual void setPayload(double mass) = 0;
    virtual void setDisturbanceEstimate(const WrenchEstimate& estimate) = 0;
    virtual WrenchCommand hoverCommand(const UamState& state, double dt, const Vec3d* position=nullptr) = 0;
    virtual bool update(const UamState& state, double now, double dt, const TaskCommand& task, WrenchCommand& command) = 0;
    virtual Vec3d armReactionTorque(const UamState& state) const = 0;
    virtual bool converged(const UamState& state, double now, const TaskCommand& task) const = 0;
    virtual bool hasLatchedTarget() const = 0;
    virtual void clearCycleStatus() = 0;
    virtual double solveTimeMs() const = 0;
    virtual int solverStatus() const = 0;
    virtual const RobotModel& robotModel() const = 0;
};

template <typename BackendT>
class TaskControllerT : public TaskControllerBase {
public:
    TaskControllerT(const ManipulationConfig& config)
        : config_(config)
        , model_(config.robot.descriptionFile)
        , armDynamics_(model_)
        , goalBuilder_(model_, config.robot.arm.homeJoint, config.controller.goal.minBaseHeight)
        , taskBuilder_(config.controller.trajectory)
        , referenceAdapter_(model_.eeToTool())
        , tracker_(config.controller.tracker, config.controller.goal.maxTargetAge)
        , baseTracker_(config.controller.goal.maxTargetAge)
        , hover_(config.controller.hover, config.robot.gravity, config.mpc.constraints.maxTorque)
        , iterm_(config.mpc.iterm)
        , mpc_(config_, model_)
    {}
    bool initialize() override {
        return mpc_.initialize();
    }
    void reset() override {
        tracker_.reset();
        baseTracker_.reset();
        hover_.reset();
        targetFrame_ = TargetFrame::WORLD;
        hasCommittedTarget_ = false;
        payloadMass_ = 0.0;
        armDynamics_.clearPayload();
        recoveryActive_ = false;
        recoveryPosition_.setZero();
        recoveryStartTime_ = -1.0;
        jointRamp_.setZero();
        hasJointRamp_ = false;
        lastSequence_ = MpcReferenceSequence{};
        disturbance_ = WrenchEstimate();
        iterm_.reset();
        lastMpcSolveStamp_ = 0.0;
        hasLastMpcSolve_ = false;
        cycleSolverStatus_ = 0;
        cycleSolveTimeMs_ = 0.0;
        mpc_.reset();
    }
    bool setTarget(const TaskTarget& target, double now) override {
        const bool accepted = tracker_.update(target, now);
        if (accepted) {
            targetFrame_ = TargetFrame::WORLD;
        }
        return accepted;
    }
    bool setTargetBase(const TaskTarget& target) override {
        const bool accepted = baseTracker_.update(target);
        if (accepted) {
            targetFrame_ = TargetFrame::BASE;
        }
        return accepted;
    }
    bool warmUp(const UamState& state, double dt) override {
        if (!stateValid_(state)) {
            clearCycleStatus();
            return false;
        }
        const Pose ee = model_.forwardKinematics(state, false);
        MpcReference reference = makeReference_(ee, state.jointPosition, state.position, state.velocity, misc::rpyFromQuaternion(state.orientation)[2]);
        const WholeBodyKinematics body = model_.wholeBodyKinematics(
            state.jointPosition, payloadMass_);
        prepareMpc_(state, dt, body);
        MpcReferenceSequence sequence;
        sequence.fill(reference);
        WrenchCommand command;
        const bool warmed = mpc_.warmUp(state, sequence, command);
        lastMpcSolveStamp_ = 0.0;
        hasLastMpcSolve_ = false;
        cycleSolverStatus_ = mpc_.lastStatus();
        cycleSolveTimeMs_ = 0.0;
        return warmed;
    }
    void setPayload(double mass) override {
        const double clamped = std::isfinite(mass) ? std::max(0.0, mass) : 0.0;
        if (std::abs(clamped - payloadMass_) > 1e-12) {
            iterm_.reset();
        }
        payloadMass_ = clamped;
        armDynamics_.setPayload(payloadMass_);
    }
    void setDisturbanceEstimate(const WrenchEstimate& estimate) override {
        disturbance_ = estimate;
    }
    Vec3d armReactionTorque(const UamState& state) const override {
        const WholeBodyParameters model = model_.wholeBodyParameters(
            state.jointPosition, payloadMass_);
        return armReactionTorque_(state, model.com);
    }
    bool update(
        const UamState& inputState,
        double now,
        double dt,
        const TaskCommand& task,
        WrenchCommand& command
    ) override {
        cycleSolverStatus_ = 0;
        cycleSolveTimeMs_ = 0.0;
        if (!stateValid_(inputState)) {
            return fallbackHover_(inputState, dt, task.gripper, nullptr, command);
        }
        UamState state = inputState;
        state.orientation.normalize();
        const double rateNorm = state.angularVelocity.norm();
        const bool attitudeUnsafe = rateNorm > config_.mpc.recoveryAngularVelocity;

        if (attitudeUnsafe || recoveryActive_) {
            if (!recoveryActive_) {
                recoveryActive_ = true;
                recoveryStartTime_ = now;
                recoveryPosition_ = state.position;
                mpc_.reset();
                iterm_.reset();
                lastMpcSolveStamp_ = 0.0;
                hasLastMpcSolve_ = false;
                lastSequence_ = MpcReferenceSequence{};
            }
            command = hoverCommand(state, dt, &recoveryPosition_);
            command.gripper = task.gripper;
            const bool attitudeSafe = rateNorm < 0.5 * config_.mpc.recoveryAngularVelocity;
            if (attitudeSafe) {
                recoveryActive_ = false;
                recoveryStartTime_ = -1.0;
            } else if (config_.mpc.recoveryTimeout > 0.0 && now - recoveryStartTime_ > config_.mpc.recoveryTimeout) {
                cycleSolverStatus_ = 1;
                return false;
            }
            return true;
        }

        TaskTarget measuredTarget;
        const bool measuredTracked = measureTarget_(state, now, measuredTarget);
        TaskTarget target;
        if (task.latch == TargetLatchMode::HOLD) {
            if (!hasCommittedTarget_) {
                if (!measuredTracked) {
                    return fallbackHover_(state, dt, task.gripper, nullptr, command);
                }
                committedTarget_ = measuredTarget;
                committedTarget_.linearVelocity.setZero();
                committedTarget_.angularVelocity.setZero();
                hasCommittedTarget_ = true;
            }
            target = committedTarget_;
        } else {
            hasCommittedTarget_ = false;
            if (!measuredTracked) {
                return fallbackHover_(state, dt, task.gripper, nullptr, command);
            }
            target = measuredTarget;
        }
        const Pose toolNow = model_.forwardKinematics(state, true);
        const double baseYawNow = misc::rpyFromQuaternion(state.orientation)[2];
        const Vec3d worldAngularVelocity = state.orientation * state.angularVelocity;

        TaskGoal goal;
        const bool goalOk = goalBuilder_.buildGoal(target, task, baseYawNow, goal);
        if (!goalOk) {
            return fallbackHover_(state, dt, task.gripper, nullptr, command);
        }
        TaskTrajectoryInput input;
        input.startToolPose = toolNow;
        input.startToolVelocity = toolVelocity_(state, toolNow);
        input.startBasePosition = state.position;
        input.startBaseVelocity = state.velocity;
        input.startBaseYaw = baseYawNow;
        input.startBaseYawRate = worldAngularVelocity.z();
        input.goal = goal;
        input.nodeTimes = mpc_.nodeTimes();
        const TaskTrajectory trajectory = taskBuilder_.build(input);
        MpcReferenceSequence sequence = referenceAdapter_.buildSequence(trajectory, config_.robot.arm.homeJoint);
        if (!solveSequence_(state, dt, sequence, task.gripper, command)) {
            return fallbackHover_(state, dt, task.gripper, nullptr, command);
        }
        hover_.markGoodPosition(state.position);
        lastSequence_ = sequence;
        return true;
    }
    bool converged(const UamState& state, double now, const TaskCommand& task) const override {
        if (task.latch == TargetLatchMode::HOLD && hasCommittedTarget_) {
            return convergedTarget_(state, committedTarget_, task);
        }
        TaskTarget measuredTarget;
        if (!measureTarget_(state, now, measuredTarget)) {
            return false;
        }
        return convergedTarget_(state, measuredTarget, task);
    }
    bool hasLatchedTarget() const override {
        return hasCommittedTarget_;
    }
    void clearCycleStatus() override {
        cycleSolverStatus_ = 0;
        cycleSolveTimeMs_ = 0.0;
    }
    WrenchCommand hoverCommand(const UamState& state, double dt, const Vec3d* position=nullptr) override {
        hasJointRamp_ = false;
        return hover_.command(state, modelMass_(), dt, position);
    }
    double solveTimeMs() const override {
        return cycleSolveTimeMs_;
    }
    int solverStatus() const override {
        return cycleSolverStatus_;
    }
    const RobotModel& robotModel() const override {
        return model_;
    }
    const GoalBuilder& goalBuilder() const {
        return goalBuilder_;
    }
    const MpcReferenceSequence& lastSequence() const {
        return lastSequence_;
    }

private:
    static constexpr double MAX_STATE_SPEED = 20.0;
    static constexpr double MAX_JOINT_ANGLE = 2.0 * __pi__;
    bool fallbackHover_(const UamState& state, double dt, double gripper, const Vec3d* position, WrenchCommand& command) {
        command = hoverCommand(state, dt, position);
        command.gripper = gripper;
        return false;
    }
    static MpcReference makeReference_(const Pose& ee, const Vec4d& joint, const Vec3d& basePosition, const Vec3d& baseVelocity, double baseYaw) {
        MpcReference reference;
        reference.eePose = ee;
        reference.joint = joint;
        reference.basePosition = basePosition;
        reference.baseVelocity = baseVelocity;
        reference.baseOrientation = misc::quaternionFromRpy(0.0, 0.0, baseYaw);
        return reference;
    }
    bool measureTarget_(const UamState& state, double now, TaskTarget& target) const {
        if (targetFrame_ == TargetFrame::BASE) {
            if (!baseTracker_.predicted(now, target)) {
                return false;
            }
            const Mat3d rotation = state.orientation.toRotationMatrix();
            const Vec3d angularVelocityWorld = rotation * state.angularVelocity;
            target = TaskTarget::fromBaseFrame(target, state.position, rotation,
                state.velocity, angularVelocityWorld, now);
            return true;
        }
        return tracker_.predicted(now, target);
    }
    bool solveSequence_(const UamState& state, double dt, MpcReferenceSequence& sequence, double gripper, WrenchCommand& command) {
        const WholeBodyKinematics body = model_.wholeBodyKinematics(
            state.jointPosition, payloadMass_);
        const WrenchIntegralTerm itermBackup = iterm_;
        if (config_.mpc.iterm.enabled) {
            Vec3d targetPosition;
            Eigen::Quaterniond targetOrientation;
            double elapsed = dt;
            bool validElapsed = !hasLastMpcSolve_;
            if (hasLastMpcSolve_ && state.stamp > lastMpcSolveStamp_) {
                const double measured = state.stamp - lastMpcSolveStamp_;
                if (std::isfinite(measured) && measured > 0.0
                    && measured <= mpc_.nodeTimes()[kMpcHorizon]) {
                    elapsed = measured;
                    validElapsed = true;
                }
            }
            if (validElapsed
                && mpc_.samplePredictedComPose(elapsed, targetPosition, targetOrientation)) {
                const Vec3d currentPosition = state.position + state.orientation * body.parameters.com;
                iterm_.update(targetPosition, targetOrientation, currentPosition, state.orientation, dt);
            }
        }
        prepareMpc_(state, dt, body);
        const bool solved = mpc_.solve(state, sequence, command);
        cycleSolverStatus_ = mpc_.lastStatus();
        cycleSolveTimeMs_ = mpc_.solveTimeMs();
        if (!solved) {
            iterm_ = itermBackup;
            return false;
        }
        hasLastMpcSolve_ = true;
        lastMpcSolveStamp_ = state.stamp;
        shapeCommand_(state, dt, command);
        command.gripper = gripper;
        return true;
    }
    bool convergedTarget_(const UamState& state, const TaskTarget& activeTarget, const TaskCommand& task) const {
        const Pose toolNow = model_.forwardKinematics(state, true);
        const double baseYawNow = misc::rpyFromQuaternion(state.orientation)[2];
        const Eigen::Isometry3d desiredTool = goalBuilder_.desiredToolPose(activeTarget, task, baseYawNow);
        const GoalTolerance& tolerance = task.approach ? task.goal.approachTolerance : task.goal.alignTolerance;
        const Vec3d delta = toolNow.position - desiredTool.translation();
        const double positionError = delta.norm();
        const double rotationError = misc::rotationError(desiredTool.linear(), toolNow.orientation.toRotationMatrix()).norm();
        return positionError <= tolerance.position && rotationError <= tolerance.rotation;
    }
    void prepareMpc_(const UamState& state, double dt, const WholeBodyKinematics& body) {
        mpc_.setMeasuredDt(dt);
        mpc_.setModelParameters(body.parameters.mass, body.parameters.com, body.parameters.inertia);
        mpc_.setComJacobian(body.comJacobian);
        mpc_.setComVelocityBody(body.comJacobian * state.jointVelocity);
        mpc_.setDisturbanceEstimate(disturbance_);
        mpc_.setModelErrorWrench(iterm_.forceWorld(), iterm_.torqueBody());
        mpc_.setArmReactionTorque(armReactionTorque_(state, body.parameters.com));
    }
    bool stateValid_(const UamState& state) const {
        return state.position.allFinite() && state.velocity.allFinite()
            && state.angularVelocity.allFinite() && state.jointPosition.allFinite()
            && state.jointVelocity.allFinite() && std::isfinite(state.gripper)
            && state.orientation.coeffs().allFinite() && state.orientation.squaredNorm() > 0.5
            && state.velocity.norm() < MAX_STATE_SPEED
            && state.angularVelocity.norm() < MAX_STATE_SPEED
            && state.jointPosition.cwiseAbs().maxCoeff() < MAX_JOINT_ANGLE;
    }
    Vec3d armReactionTorque_(const UamState& state, const Vec3d& com) const {
        if (!config_.robot.arm.reactionEnabled || config_.robot.arm.reactionGain == 0.0) {
            return Vec3d::Zero();
        }
        const Vec3d gravityBase = state.orientation.normalized().conjugate() * config_.robot.gravity;
        Vec4d jointAcceleration = Vec4d::Zero();
        if (hasJointRamp_) {
            jointAcceleration = config_.robot.arm.commandAcceleration(jointRamp_, state.jointPosition, state.jointVelocity);
        }
        const Eigen::Matrix<double, 6, 1> dynamicWrench = armDynamics_.reactionWrench(state.jointPosition, state.jointVelocity, jointAcceleration, gravityBase);
        const Eigen::Matrix<double, 6, 1> staticWrench = armDynamics_.reactionWrench(state.jointPosition, Vec4d::Zero(), Vec4d::Zero(), gravityBase);
        const Vec3d dynamicForce = dynamicWrench.head<3>() - staticWrench.head<3>();
        const Vec3d dynamicTorque = dynamicWrench.tail<3>() - staticWrench.tail<3>();
        return config_.robot.arm.reactionGain * (dynamicTorque - com.cross(dynamicForce));
    }
    double modelMass_() const {
        return model_.totalMass() + payloadMass_;
    }
    Vec3d toolVelocity_(const UamState& state, const Pose& tool) const {
        const Mat3d rotation = state.orientation.normalized().toRotationMatrix();
        const Vec3d worldAngular = rotation * state.angularVelocity;
        const Vec3d lever = tool.position - state.position;
        const Eigen::Matrix<double, 6, 4> jacobian = model_.jacobian(state, true);
        return state.velocity + worldAngular.cross(lever) + jacobian.block<3, 4>(0, 0) * state.jointVelocity;
    }
    void shapeCommand_(const UamState& state, double dt, WrenchCommand& command) {
        const double torqueLimit = std::max(0.0, config_.mpc.constraints.maxTorque);
        command.torque = command.torque.cwiseMax(Vec3d::Constant(-torqueLimit)).cwiseMin(Vec3d::Constant(torqueLimit));
        if (!hasJointRamp_) {
            jointRamp_ = state.jointPosition;
            hasJointRamp_ = true;
        }
        const double stepDt = std::isfinite(dt) && dt > 0.0 ? dt : 0.0;
        const double maxStep = model_.jointVelocityLimits().minCoeff() * stepDt;
        const Vec4d jointError = command.joint - jointRamp_;
        jointRamp_ += jointError.cwiseMax(Vec4d::Constant(-maxStep)).cwiseMin(Vec4d::Constant(maxStep));
        command.joint = jointRamp_;
        mpc_.setAppliedCommand(command);
    }

private:
    ManipulationConfig config_;
    RobotModel model_;
    ArmDynamics armDynamics_;
    GoalBuilder goalBuilder_;
    PdTaskTrajectoryBuilder taskBuilder_;
    MpcReferenceAdapter referenceAdapter_;
    TargetTracker tracker_;
    BaseTargetTracker baseTracker_;
    HoverController hover_;
    WrenchIntegralTerm iterm_;
    BackendT mpc_;
    bool recoveryActive_{false};
    Vec3d recoveryPosition_{Vec3d::Zero()};
    double recoveryStartTime_{-1.0};
    TaskTarget committedTarget_;
    bool hasCommittedTarget_{false};
    TargetFrame targetFrame_{TargetFrame::WORLD};
    Vec4d jointRamp_{Vec4d::Zero()};
    bool hasJointRamp_{false};
    MpcReferenceSequence lastSequence_{};
    double lastMpcSolveStamp_{0.0};
    bool hasLastMpcSolve_{false};
    double payloadMass_{0.0};
    WrenchEstimate disturbance_;
    int cycleSolverStatus_{0};
    double cycleSolveTimeMs_{0.0};
};

using UnderActController = TaskControllerT<UnderAct>;
using FullyActController = TaskControllerT<FullyAct>;

} // arc
