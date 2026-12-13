#!/usr/bin/env python3

import glob
import os
import re
import shutil

import casadi as ca
import numpy as np
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver


PI = np.pi
GRAVITY = np.array([0.0, 0.0, -9.81])


def rotX(angle):
    c, s = ca.cos(angle), ca.sin(angle)
    return ca.vertcat(
        ca.horzcat(1, 0, 0),
        ca.horzcat(0, c, -s),
        ca.horzcat(0, s, c),
    )


def rotY(angle):
    c, s = ca.cos(angle), ca.sin(angle)
    return ca.vertcat(
        ca.horzcat(c, 0, s),
        ca.horzcat(0, 1, 0),
        ca.horzcat(-s, 0, c),
    )


def rotZ(angle):
    c, s = ca.cos(angle), ca.sin(angle)
    return ca.vertcat(
        ca.horzcat(c, -s, 0),
        ca.horzcat(s, c, 0),
        ca.horzcat(0, 0, 1),
    )


def rpyToRot(rpy):
    return rotZ(rpy[2]) @ rotY(rpy[1]) @ rotX(rpy[0])


def quatFromRot(rotation):
    qw = 0.5 * ca.sqrt(ca.fmax(1e-8, 1 + rotation[0, 0] + rotation[1, 1] + rotation[2, 2]))
    qx = 0.5 * ca.sqrt(ca.fmax(1e-8, 1 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]))
    qy = 0.5 * ca.sqrt(ca.fmax(1e-8, 1 - rotation[0, 0] + rotation[1, 1] - rotation[2, 2]))
    qz = 0.5 * ca.sqrt(ca.fmax(1e-8, 1 - rotation[0, 0] - rotation[1, 1] + rotation[2, 2]))
    qx = ca.if_else((rotation[2, 1] - rotation[1, 2]) < 0, -qx, qx)
    qy = ca.if_else((rotation[0, 2] - rotation[2, 0]) < 0, -qy, qy)
    qz = ca.if_else((rotation[1, 0] - rotation[0, 1]) < 0, -qz, qz)
    return ca.vertcat(qw, qx, qy, qz)


def quatToRot(quat):
    w, x, y, z = quat[0], quat[1], quat[2], quat[3]
    return ca.vertcat(
        ca.horzcat(1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
        ca.horzcat(2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
        ca.horzcat(2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)),
    )


def quatToRpy(quat):
    w, x, y, z = quat[0], quat[1], quat[2], quat[3]
    roll = ca.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = ca.asin(ca.fmax(-1.0, ca.fmin(1.0, 2 * (w * y - z * x))))
    yaw = ca.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return ca.vertcat(roll, pitch, yaw)


def quatMul(a, b):
    aw, ax, ay, az = a[0], a[1], a[2], a[3]
    bw, bx, by, bz = b[0], b[1], b[2], b[3]
    return ca.vertcat(
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quatConj(quat):
    return ca.vertcat(quat[0], -quat[1], -quat[2], -quat[3])


def wrapAngle(angle):
    return ca.atan2(ca.sin(angle), ca.cos(angle))


def smoothRelu(value, epsilon=1e-3):
    return 0.5 * (value + ca.sqrt(value * value + epsilon * epsilon))


def smoothHinge(value, beta=5.0):
    # Softplus hinge: ~max(0, value) away from zero and smooth at the boundary.
    arg = ca.fmin(beta * value, 20.0)
    return ca.log(1.0 + ca.exp(arg)) / beta


def armForwardKinematics(basePosition, baseQuat, joint):
    rotation = quatToRot(baseQuat)
    position = basePosition

    position = position + rotation @ ca.DM([0.1, 0.0, -0.053])

    jointChain = [
        (ca.DM([0.000601722, 0.0, -0.036]), ca.DM([0.0, 0.0, 0.5 * PI])),
        (ca.DM([-0.019, 0.0, -0.0405]), ca.DM([0.5 * PI, 0.0, 0.5 * PI])),
        (ca.DM([-0.024, -0.128, 0.038]), ca.DM([-PI, 0.0, 0.5 * PI])),
        (ca.DM([0.0, -0.124, 0.0381]), ca.DM([-PI, 0.0, 0.0])),
    ]
    for index, (translation, originRpy) in enumerate(jointChain):
        position = position + rotation @ translation
        rotation = rotation @ rpyToRot(originRpy)
        rotation = rotation @ rotZ(joint[index])

    eeTranslation = ca.DM([-0.032, 0.028, 0.008])
    eeRpy = ca.DM([0.5 * PI, -0.5 * PI, 0.0])
    position = position + rotation @ eeTranslation
    rotation = rotation @ rpyToRot(eeRpy)
    return position, quatFromRot(rotation)


def buildOcp():
    mass = 4.4069
    inertia = np.array([0.07511, 0.09237, 0.12653])  # system inertia from Isaac Lab
    maxThrust = 92.0
    maxTorque = 2.5
    maxTilt = 0.45
    comOffset = np.array([-0.0144, 0.0, -0.0438])  # system CoM in base_link (FLU)
    kpJoint = 100.0
    kdJoint = 20.0

    model = AcadosModel()
    x = ca.MX.sym("x", 21)
    u = ca.MX.sym("u", 8)
    uPrev = ca.MX.sym("u_prev", 8)
    eePosRef = ca.MX.sym("ee_pos_ref", 3)
    eeQuatRef = ca.MX.sym("ee_quat_ref", 4)
    eeVelRef = ca.MX.sym("ee_vel_ref", 3)
    armRef = ca.MX.sym("arm_ref", 4)
    basePosRef = ca.MX.sym("base_pos_ref", 3)
    yawRef = ca.MX.sym("yaw_ref", 1)
    tauExt = ca.MX.sym("tau_ext", 3)
    qBias = ca.MX.sym("q_bias", 4)
    massParam = ca.MX.sym("mass", 1)
    comParam = ca.MX.sym("com_offset", 3)
    fExtW = ca.MX.sym("f_ext_w", 3)
    esdfBase = ca.MX.sym("esdf_base", 4)
    esdfEe = ca.MX.sym("esdf_ee", 4)
    clearance = ca.MX.sym("clearance", 1)
    parameter = ca.vertcat(
        eePosRef, eeQuatRef, eeVelRef, armRef, uPrev, basePosRef, yawRef,
        tauExt, qBias, massParam, comParam, fExtW, esdfBase, esdfEe,
        clearance,
    )

    basePosition = x[0:3]
    velocity = x[3:6]
    baseQuat = x[6:10]
    angularVelocity = x[10:13]
    joint = x[13:17]
    jointVelocity = x[17:21]

    thrust = u[0]
    torque = u[1:4]
    jointCommand = u[4:8]

    baseQuatNorm = ca.fmax(
        ca.sqrt(baseQuat[0] ** 2 + baseQuat[1] ** 2
                + baseQuat[2] ** 2 + baseQuat[3] ** 2),
        1e-6)
    baseQuatUnit = baseQuat / baseQuatNorm
    rotation = quatToRot(baseQuatUnit)
    forceWorld = rotation @ ca.vertcat(0.0, 0.0, thrust) + fExtW
    quatDot = 0.5 * quatMul(baseQuat, ca.vertcat(0.0, angularVelocity))
    inertiaTorque = ca.vertcat(
        angularVelocity[1] * inertia[2] * angularVelocity[2]
        - angularVelocity[2] * inertia[1] * angularVelocity[1],
        angularVelocity[2] * inertia[0] * angularVelocity[0]
        - angularVelocity[0] * inertia[2] * angularVelocity[2],
        angularVelocity[0] * inertia[1] * angularVelocity[1]
        - angularVelocity[1] * inertia[0] * angularVelocity[0],
    )
    gravityBody = rotation.T @ ca.DM([0.0, 0.0, -9.81])
    tauGravity = ca.cross(comParam, massParam * gravityBody)
    omegaDot = (
        torque + tauExt + tauGravity - inertiaTorque) / ca.DM(inertia)
    jointAcceleration = (
        kpJoint * (jointCommand - joint - qBias)
        - kdJoint * jointVelocity)

    xDot = ca.vertcat(
        velocity,
        forceWorld / massParam + ca.DM(GRAVITY),
        quatDot,
        omegaDot,
        jointVelocity,
        jointAcceleration,
    )

    model.x = x
    model.u = u
    model.p = parameter
    model.xdot = ca.MX.sym("x_dot", 21)
    model.f_expl_expr = xDot
    model.f_impl_expr = model.xdot - xDot
    model.name = "uam_mpc_underactuated"

    eePosition, eeQuat = armForwardKinematics(
        basePosition, baseQuatUnit, joint)
    eeQuatNorm = ca.fmax(
        ca.sqrt(eeQuat[0] ** 2 + eeQuat[1] ** 2
                + eeQuat[2] ** 2 + eeQuat[3] ** 2),
        1e-6)
    eeQuatNormalized = eeQuat / eeQuatNorm
    eeJacobian = ca.jacobian(eePosition, x)[:, 13:17]
    eeVelocity = ca.mtimes(eeJacobian, jointVelocity)
    quatError = quatMul(quatConj(eeQuatNormalized), eeQuatRef)
    quatSign = ca.if_else(quatError[0] < 0, -1.0, 1.0)
    quatError = quatSign * quatError
    eeRotationError = quatError[1:4]

    baseYaw = quatToRpy(baseQuatUnit)[2]
    yawError = wrapAngle(baseYaw - yawRef)
    baseTilt = ca.vertcat(baseQuatUnit[1], baseQuatUnit[2])

    eePositionError = eePosition - eePosRef
    eeVelocityError = eeVelocity - eeVelRef
    # Soft base feedforward anchor; base velocity and yaw rate are damped to zero.
    basePositionError = basePosition - basePosRef
    deltaU = u - uPrev

    # Soft posture prior with a deadband so extreme grasp poses remain reachable.
    postureDeadband = 0.2
    jointLimitMargin = 0.15
    armMin = np.array([-0.5 * PI, -2.6, -2.6, -2.6])
    armMax = np.array([0.5 * PI, 2.6, 2.6, 2.6])
    jointPostureError = ca.vertcat(*[
        smoothRelu(joint[i] - armRef[i] - postureDeadband)
        + smoothRelu(armRef[i] - joint[i] - postureDeadband)
        for i in range(4)
    ])
    jointLimitError = ca.vertcat(*[
        smoothRelu(joint[i] - (armMax[i] - jointLimitMargin))
        + smoothRelu((armMin[i] + jointLimitMargin) - joint[i])
        for i in range(4)
    ])

    # First-order ESDF clearance, linearised at the base/EE reference.
    baseDistance = esdfBase[0] + ca.dot(
        esdfBase[1:4], basePosition - basePosRef)
    eeDistance = esdfEe[0] + ca.dot(
        esdfEe[1:4], eePosition - eePosRef)
    baseAvoidError = smoothHinge(clearance[0] - baseDistance)
    eeAvoidError = smoothHinge(clearance[0] - eeDistance)

    costY = ca.vertcat(
        eePositionError,
        eeRotationError,
        eeVelocityError,
        velocity,
        yawError,
        angularVelocity,
        jointPostureError,
        jointVelocity,
        basePositionError,
        baseTilt,
        u,
        deltaU,
        jointLimitError,
        baseAvoidError,
        eeAvoidError,
    )
    costYe = ca.vertcat(
        eePositionError,
        eeRotationError,
        eeVelocityError,
        velocity,
        yawError,
        angularVelocity,
        jointPostureError,
        jointVelocity,
        basePositionError,
        baseTilt,
        jointLimitError,
        baseAvoidError,
        eeAvoidError,
    )

    model.cost_y_expr = costY
    model.cost_y_expr_e = costYe

    horizon = 0.64
    firstTimeStep = 0.01
    stageCount = 32
    timeSteps = np.concatenate((
        np.array([firstTimeStep]),
        np.full(stageCount - 1, (horizon - firstTimeStep) / (stageCount - 1)),
    ))
    ocp = AcadosOcp()
    ocp.model = model
    ocp.solver_options.N_horizon = stageCount
    ocp.solver_options.tf = horizon
    ocp.solver_options.time_steps = timeSteps
    ocp.cost.cost_type = "NONLINEAR_LS"
    ocp.cost.cost_type_e = "NONLINEAR_LS"

    qPosition = np.full(3, 300.0)
    qRotation = np.full(3, 60.0)
    qEEVelocity = np.full(3, 50.0)
    qVelocity = np.full(3, 10.0)
    qYaw = np.full(1, 2.0)
    qAngularVelocity = np.full(3, 8.0)
    qJoint = np.full(4, 2.0)
    qJointVelocity = np.full(4, 2.0)
    qBasePosition = np.full(3, 30.0)
    qBaseTilt = np.full(2, 10.0)
    rControl = np.array([0.1, 0.1, 0.1, 0.1, 0.0, 0.0, 0.0, 0.0])
    rDelta = np.array([0.2, 0.2, 0.2, 0.2, 0.5, 0.5, 0.5, 0.5])
    qJointLimitMargin = np.full(4, 100.0)
    qAvoid = np.full(2, 100.0)

    W = np.diag(np.concatenate([
        qPosition, qRotation, qEEVelocity, qVelocity, qYaw,
        qAngularVelocity, qJoint, qJointVelocity, qBasePosition,
        qBaseTilt, rControl, rDelta, qJointLimitMargin, qAvoid,
    ]))
    We = np.diag(np.concatenate([
        10.0 * qPosition, 10.0 * qRotation, 10.0 * qEEVelocity,
        10.0 * qVelocity, 10.0 * qYaw, 10.0 * qAngularVelocity,
        qJoint, qJointVelocity, 10.0 * qBasePosition,
        10.0 * qBaseTilt, qJointLimitMargin, 10.0 * qAvoid,
    ]))
    ocp.cost.W = W
    ocp.cost.W_e = We
    ocp.cost.yref = np.zeros(W.shape[0])
    ocp.cost.yref_e = np.zeros(We.shape[0])
    ocp.dims.np = parameter.shape[0]
    ocp.parameter_values = np.zeros(parameter.shape[0])

    positionMin = np.array([-100.0, -100.0, -100.0])
    positionMax = np.array([100.0, 100.0, 100.0])
    velocityMin = np.array([-3.0, -3.0, -3.0])
    velocityMax = np.array([3.0, 3.0, 3.0])
    quatMin = np.array([-1.0, -1.0, -1.0, -1.0])
    quatMax = np.array([1.0, 1.0, 1.0, 1.0])
    angularVelocityMin = np.array([-2.0, -2.0, -2.0])
    angularVelocityMax = np.array([2.0, 2.0, 2.0])
    jointStateMin = np.array([-PI, -2.0 * PI, -2.0 * PI, -2.0 * PI])
    jointStateMax = np.array([PI, 2.0 * PI, 2.0 * PI, 2.0 * PI])
    jointVelocityMin = np.array([-3.0, -3.0, -3.0, -3.0])
    jointVelocityMax = np.array([3.0, 3.0, 3.0, 3.0])
    jointControlMin = np.array([-0.5 * PI, -2.6, -2.6, -2.6])
    jointControlMax = np.array([0.5 * PI, 2.6, 2.6, 2.6])

    xMin = np.concatenate([
        positionMin, velocityMin, quatMin, angularVelocityMin,
        jointStateMin, jointVelocityMin])
    xMax = np.concatenate([
        positionMax, velocityMax, quatMax, angularVelocityMax,
        jointStateMax, jointVelocityMax])
    thrustMin = np.array([0.0])
    thrustMax = np.array([maxThrust])
    torqueMin = np.array([-maxTorque, -maxTorque, -maxTorque])
    torqueMax = np.array([maxTorque, maxTorque, maxTorque])
    uMin = np.concatenate([thrustMin, torqueMin, jointControlMin])
    uMax = np.concatenate([thrustMax, torqueMax, jointControlMax])

    ocp.constraints.lbx = xMin
    ocp.constraints.ubx = xMax
    ocp.constraints.idxbx = np.arange(21)
    ocp.constraints.lbu = uMin
    ocp.constraints.ubu = uMax
    ocp.constraints.idxbu = np.arange(8)
    ocp.constraints.x0 = np.zeros(21)

    tiltExpression = (
        1.0 - 2.0 * (baseQuatUnit[1] ** 2 + baseQuatUnit[2] ** 2)) - np.cos(maxTilt)
    clearanceExpression = ca.vertcat(
        baseDistance - clearance[0],
        eeDistance - clearance[0],
    )
    model.con_h_expr = ca.vertcat(tiltExpression, clearanceExpression)
    model.con_h_expr_e = ca.vertcat(tiltExpression, clearanceExpression)
    ocp.constraints.lh = np.array([0.0, 0.0, 0.0])
    ocp.constraints.uh = np.array([1e9, 1e9, 1e9])
    ocp.constraints.lh_e = np.array([0.0, 0.0, 0.0])
    ocp.constraints.uh_e = np.array([1e9, 1e9, 1e9])
    # Soft clearance constraints: the QP stays feasible when the current state or
    # reference already violates the margin; slack penalties keep them near-hard.
    avoidSlackPenalty = 1e4
    ocp.constraints.idxsh = np.array([1, 2])
    ocp.cost.Zl = avoidSlackPenalty * np.ones(2)
    ocp.cost.Zu = avoidSlackPenalty * np.ones(2)
    ocp.cost.zl = np.zeros(2)
    ocp.cost.zu = np.zeros(2)
    ocp.constraints.idxsh_e = np.array([1, 2])
    ocp.cost.Zl_e = avoidSlackPenalty * np.ones(2)
    ocp.cost.Zu_e = avoidSlackPenalty * np.ones(2)
    ocp.cost.zl_e = np.zeros(2)
    ocp.cost.zu_e = np.zeros(2)

    ocp.solver_options.qp_solver = "PARTIAL_CONDENSING_HPIPM"
    ocp.solver_options.hessian_approx = "GAUSS_NEWTON"
    ocp.solver_options.integrator_type = "ERK"
    ocp.solver_options.nlp_solver_type = "SQP_RTI"
    ocp.solver_options.qp_solver_iter_max = 1000
    ocp.solver_options.nlp_solver_max_iter = 20
    ocp.solver_options.qp_solver_tol_stat = 1e-6
    ocp.solver_options.qp_solver_tol_eq = 1e-6
    ocp.solver_options.qp_solver_tol_ineq = 1e-6
    ocp.solver_options.qp_solver_tol_comp = 1e-6
    ocp.solver_options.qp_solver_warm_start = 1
    ocp.solver_options.print_level = 0

    return ocp


def updateWrapperHash(outputDirectory):
    headers = glob.glob(os.path.join(
        outputDirectory, "acados_solver_ocp_uam_mpc_underactuated_*.h"))
    if not headers:
        return
    match = re.search(r"_([0-9a-f]{8})\.h$", headers[0])
    if not match:
        return
    newHash = match.group(1)
    wrapperPath = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "include", "grasp", "mpc", "underact.h",
    )
    with open(wrapperPath, "r") as handle:
        text = handle.read()
    oldMatch = re.search(
        r"acados_solver_ocp_uam_mpc_underactuated_([0-9a-f]{8})\.h", text)
    if not oldMatch or oldMatch.group(1) == newHash:
        return
    oldHash = oldMatch.group(1)
    text = text.replace(oldHash, newHash).replace(
        oldHash.upper(), newHash.upper())
    with open(wrapperPath, "w") as handle:
        handle.write(text)


def main():
    outputDirectory = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "third_party", "acados_generated", "uam_mpc_underactuated",
    )
    if os.path.isdir(outputDirectory):
        shutil.rmtree(outputDirectory)
    os.makedirs(outputDirectory, exist_ok=True)

    ocp = buildOcp()
    ocp.code_gen_options.code_export_directory = outputDirectory
    ocp.code_gen_options.json_file = os.path.join(outputDirectory, "uam_mpc_underactuated.json")
    AcadosOcpSolver(ocp, generate=True, build=True)
    updateWrapperHash(outputDirectory)
    print("generated uam_mpc_underactuated in", outputDirectory)


if __name__ == "__main__":
    main()
