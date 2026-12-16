#!/usr/bin/env python3

import os
import shutil

import casadi as ca
import numpy as np
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver


DEG = np.pi / 180.0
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


def quatToRpy(quat):
    w, x, y, z = quat[0], quat[1], quat[2], quat[3]
    roll = ca.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = ca.asin(ca.fmax(-1.0, ca.fmin(1.0, 2 * (w * y - z * x))))
    yaw = ca.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return ca.vertcat(roll, pitch, yaw)


def wrapAngle(angle):
    return ca.atan2(ca.sin(angle), ca.cos(angle))


def armForwardKinematics(basePosition, baseEuler, joint):
    rotation = rpyToRot(baseEuler)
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
    inertia = np.array([0.10, 0.11, 0.18])

    model = AcadosModel()
    x = ca.MX.sym("x", 16)
    u = ca.MX.sym("u", 10)
    uPrev = ca.MX.sym("u_prev", 10)
    eePosRef = ca.MX.sym("ee_pos_ref", 3)
    eeQuatRef = ca.MX.sym("ee_quat_ref", 4)
    armRef = ca.MX.sym("arm_ref", 4)
    basePosRef = ca.MX.sym("base_pos_ref", 3)
    massParam = ca.MX.sym("mass", 1)
    inertiaParam = ca.MX.sym("inertia", 3)
    comParam = ca.MX.sym("com", 3)
    fExtW = ca.MX.sym("f_ext_w", 3)
    tauExtB = ca.MX.sym("tau_ext_b", 3)
    parameter = ca.vertcat(
        eePosRef, eeQuatRef, armRef, uPrev, basePosRef,
        massParam, inertiaParam, comParam, fExtW, tauExtB)

    basePosition = x[0:3]
    velocity = x[3:6]
    baseEuler = x[6:9]
    angularVelocity = x[9:12]
    joint = x[12:16]

    force = u[0:3]
    torque = u[3:6]
    jointCommand = u[6:10]

    rotation = rpyToRot(baseEuler)
    gravityBody = rotation.T @ ca.DM(GRAVITY)
    tauGravity = ca.cross(comParam, massParam * gravityBody)
    xDot = ca.vertcat(
        velocity,
        (force + fExtW) / massParam + ca.DM(GRAVITY),
        angularVelocity,
        (torque + tauExtB + tauGravity) / inertiaParam,
        (jointCommand - joint) * 12.0,
    )

    model.x = x
    model.u = u
    model.p = parameter
    model.xdot = ca.MX.sym("x_dot", 16)
    model.f_expl_expr = xDot
    model.f_impl_expr = model.xdot - xDot
    model.name = "uam_mpc"

    eePosition, eeQuat = armForwardKinematics(basePosition, baseEuler, joint)
    eeEuler = quatToRpy(eeQuat)
    eeEulerRef = quatToRpy(eeQuatRef)

    eePositionError = eePosition - eePosRef
    eeRollError = wrapAngle(eeEuler[0] - eeEulerRef[0])
    eePitchError = wrapAngle(eeEuler[1] - eeEulerRef[1])
    eeYawError = wrapAngle(eeEuler[2] - eeEulerRef[2])
    basePositionError = basePosition - basePosRef
    terminalArmError = joint - armRef
    deltaU = u - uPrev

    costY = ca.vertcat(
        eePositionError,
        eeRollError,
        eePitchError,
        eeYawError,
        velocity,
        baseEuler,
        angularVelocity,
        joint,
        basePositionError,
        u,
        deltaU,
        terminalArmError,
    )
    costYe = ca.vertcat(
        eePositionError,
        eeRollError,
        eePitchError,
        eeYawError,
        velocity,
        baseEuler,
        angularVelocity,
        joint,
        basePositionError,
        terminalArmError,
    )

    model.cost_y_expr = costY
    model.cost_y_expr_e = costYe

    ocp = AcadosOcp()
    ocp.model = model
    ocp.solver_options.N_horizon = 32
    ocp.solver_options.tf = 0.64
    ocp.cost.cost_type = "NONLINEAR_LS"
    ocp.cost.cost_type_e = "NONLINEAR_LS"

    qPosition = np.full(3, 120.0)
    qRotation = np.full(3, 60.0)
    qVelocity = np.full(3, 10.0)
    qEuler = np.full(3, 5.0)
    qAngularVelocity = np.full(3, 5.0)
    qJoint = np.full(4, 1.0)
    qBasePosition = np.full(3, 20.0)
    rControl = np.array([0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.0, 0.0, 0.0, 0.0])
    rDelta = np.array([0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 5.0, 5.0, 5.0, 5.0])
    qTerminalArm = np.full(4, 1.0)

    W = np.diag(np.concatenate([
        qPosition, qRotation, qVelocity, qEuler, qAngularVelocity,
        qJoint, qBasePosition, rControl, rDelta, qTerminalArm,
    ]))
    We = np.diag(np.concatenate([
        10.0 * qPosition, 10.0 * qRotation, 10.0 * qVelocity,
        10.0 * qEuler, 10.0 * qAngularVelocity, qJoint,
        10.0 * qBasePosition, qTerminalArm,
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
    eulerMin = np.array([-0.5, -0.5, -PI])
    eulerMax = np.array([0.5, 0.5, PI])
    angularVelocityMin = np.array([-2.0, -2.0, -2.0])
    angularVelocityMax = np.array([2.0, 2.0, 2.0])
    jointMin = np.array([-PI, -2.0 * PI, -2.0 * PI, -2.0 * PI])
    jointMax = np.array([PI, 2.0 * PI, 2.0 * PI, 2.0 * PI])

    xMin = np.concatenate([positionMin, velocityMin, eulerMin, angularVelocityMin, jointMin])
    xMax = np.concatenate([positionMax, velocityMax, eulerMax, angularVelocityMax, jointMax])
    forceMin = np.array([-2.0 * mass * 9.81, -2.0 * mass * 9.81, -2.0 * mass * 9.81])
    forceMax = np.array([2.0 * mass * 9.81, 2.0 * mass * 9.81, 2.0 * mass * 9.81])
    torqueMin = np.array([-10.0, -10.0, -10.0])
    torqueMax = np.array([10.0, 10.0, 10.0])
    uMin = np.concatenate([forceMin, torqueMin, jointMin])
    uMax = np.concatenate([forceMax, torqueMax, jointMax])

    ocp.constraints.lbx = xMin
    ocp.constraints.ubx = xMax
    ocp.constraints.idxbx = np.arange(16)
    ocp.constraints.lbu = uMin
    ocp.constraints.ubu = uMax
    ocp.constraints.idxbu = np.arange(10)
    ocp.constraints.x0 = np.zeros(16)

    ocp.solver_options.qp_solver = "PARTIAL_CONDENSING_HPIPM"
    ocp.solver_options.hessian_approx = "GAUSS_NEWTON"
    ocp.solver_options.integrator_type = "ERK"
    ocp.solver_options.nlp_solver_type = "SQP_RTI"
    ocp.solver_options.qp_solver_iter_max = 1000
    ocp.solver_options.nlp_solver_max_iter = 100
    ocp.solver_options.qp_solver_tol_stat = 1e-6
    ocp.solver_options.qp_solver_tol_eq = 1e-6
    ocp.solver_options.qp_solver_tol_ineq = 1e-6
    ocp.solver_options.qp_solver_tol_comp = 1e-6
    ocp.solver_options.qp_solver_warm_start = 1
    ocp.solver_options.print_level = 0

    return ocp


def main():
    outputDirectory = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "third_party", "acados_generated", "uam_mpc",
    )
    if os.path.isdir(outputDirectory):
        shutil.rmtree(outputDirectory)
    os.makedirs(outputDirectory, exist_ok=True)

    ocp = buildOcp()
    ocp.code_gen_options.code_export_directory = outputDirectory
    ocp.code_gen_options.json_file = os.path.join(outputDirectory, "uam_mpc.json")
    AcadosOcpSolver(ocp, generate=True, build=True)
    print("generated uam_mpc in", outputDirectory)


if __name__ == "__main__":
    main()
