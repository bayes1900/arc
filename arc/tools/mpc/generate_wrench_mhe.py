#!/usr/bin/env python3

import glob
import os
import re
import shutil

import casadi as ca
import numpy as np
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver


HORIZON = 0.2
STAGE_COUNT = 20
STAGE_TIME = HORIZON / STAGE_COUNT



def buildOcp():
    model = AcadosModel()
    x = ca.MX.sym("x", 17)
    u = ca.MX.sym("u", 6)
    tauRotor = ca.MX.sym("tau_rotor", 3)
    tauArm = ca.MX.sym("tau_arm", 3)
    jointAcceleration = ca.MX.sym("joint_acceleration", 4)
    inertiaParam = ca.MX.sym("inertia", 9)
    parameter = ca.vertcat(tauRotor, tauArm, jointAcceleration, inertiaParam)

    omega = x[0:3]
    forceDisturbance = x[3:6]
    torqueDisturbance = x[6:9]
    joint = x[9:13]
    jointVelocity = x[13:17]

    inertiaMatrix = ca.vertcat(
        ca.horzcat(inertiaParam[0], inertiaParam[1], inertiaParam[2]),
        ca.horzcat(inertiaParam[3], inertiaParam[4], inertiaParam[5]),
        ca.horzcat(inertiaParam[6], inertiaParam[7], inertiaParam[8]),
    )
    omegaDot = ca.solve(
        inertiaMatrix,
        tauRotor + tauArm + torqueDisturbance - ca.cross(omega, inertiaMatrix @ omega),
    )

    xDot = ca.vertcat(
        omegaDot,
        u[0:3],
        u[3:6],
        jointVelocity,
        jointAcceleration,
    )

    model.x = x
    model.u = u
    model.p = parameter
    model.xdot = ca.MX.sym("x_dot", 17)
    model.f_expl_expr = xDot
    model.f_impl_expr = model.xdot - xDot
    model.name = "wrench_mhe"

    measurement = ca.vertcat(forceDisturbance, omega, joint, jointVelocity)
    noise = ca.vertcat(u[0:3], u[3:6])
    model.cost_y_expr_0 = ca.vertcat(measurement, noise, x)
    model.cost_y_expr = ca.vertcat(measurement, noise)
    model.cost_y_expr_e = measurement

    ocp = AcadosOcp()
    ocp.model = model
    ocp.solver_options.N_horizon = STAGE_COUNT
    ocp.solver_options.tf = HORIZON
    ocp.cost.cost_type_0 = "NONLINEAR_LS"
    ocp.cost.cost_type = "NONLINEAR_LS"
    ocp.cost.cost_type_e = "NONLINEAR_LS"

    rForce = 10.0
    rOmega = 10.0
    rJoint = 100.0
    qForce = 1.0
    qTorque = 0.1
    pOmega = 0.1
    pForce = 50.0
    pTorque = 0.1
    pJoint = 1.0
    pJointVelocity = 1.0
    R = np.diag(np.concatenate([
        np.full(3, rForce), np.full(3, rOmega),
        np.full(4, rJoint), np.full(4, rJoint),
    ]))
    Q = np.diag(np.concatenate([np.full(3, qForce), np.full(3, qTorque)]))
    P = np.diag(np.concatenate([
        np.full(3, pOmega), np.full(3, pForce), np.full(3, pTorque),
        np.full(4, pJoint), np.full(4, pJointVelocity),
    ]))
    W0 = np.zeros((37, 37))
    W0[:14, :14] = R
    W0[14:20, 14:20] = Q
    W0[20:, 20:] = P
    W = np.zeros((20, 20))
    W[:14, :14] = R
    W[14:, 14:] = Q
    We = R
    ocp.cost.W_0 = W0
    ocp.cost.W = W
    ocp.cost.W_e = We
    ocp.cost.yref_0 = np.zeros(37)
    ocp.cost.yref = np.zeros(20)
    ocp.cost.yref_e = np.zeros(14)

    ocp.dims.np = 19
    ocp.parameter_values = np.zeros(19)

    xMin = np.concatenate([
        np.full(3, -20.0), np.full(3, -100.0), np.full(3, -20.0),
        np.full(4, -3.5), np.full(4, -10.0),
    ])
    xMax = np.concatenate([
        np.full(3, 20.0), np.full(3, 100.0), np.full(3, 20.0),
        np.full(4, 3.5), np.full(4, 10.0),
    ])
    uMin = np.full(6, -1e3)
    uMax = np.full(6, 1e3)
    ocp.constraints.lbx = xMin
    ocp.constraints.ubx = xMax
    ocp.constraints.idxbx = np.arange(17)
    ocp.constraints.lbu = uMin
    ocp.constraints.ubu = uMax
    ocp.constraints.idxbu = np.arange(6)

    ocp.solver_options.qp_solver = "PARTIAL_CONDENSING_HPIPM"
    ocp.solver_options.hessian_approx = "GAUSS_NEWTON"
    ocp.solver_options.integrator_type = "ERK"
    ocp.solver_options.nlp_solver_type = "SQP_RTI"
    ocp.solver_options.time_steps = np.full(STAGE_COUNT, STAGE_TIME)
    ocp.solver_options.qp_solver_iter_max = 200
    ocp.solver_options.nlp_solver_max_iter = 1
    ocp.solver_options.qp_solver_warm_start = 1
    ocp.solver_options.print_level = 0

    return ocp


def updateWrapperHash(outputDirectory):
    headers = glob.glob(os.path.join(
        outputDirectory, "acados_solver_ocp_wrench_mhe_*.h"))
    if not headers:
        return
    match = re.search(r"_([0-9a-f]{8})\.h$", headers[0])
    if not match:
        return
    newHash = match.group(1)
    wrapperPath = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "include", "manipulation", "wrench", "mhe.h",
    )
    if not os.path.exists(wrapperPath):
        return
    with open(wrapperPath, "r") as handle:
        text = handle.read()
    oldMatch = re.search(r"acados_solver_ocp_wrench_mhe_([0-9a-f]{8})\.h", text)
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
        "third_party", "acados_generated", "wrench_mhe",
    )
    if os.path.isdir(outputDirectory):
        shutil.rmtree(outputDirectory)
    os.makedirs(outputDirectory, exist_ok=True)

    ocp = buildOcp()
    ocp.code_gen_options.code_export_directory = outputDirectory
    ocp.code_gen_options.json_file = os.path.join(outputDirectory, "wrench_mhe.json")
    AcadosOcpSolver(ocp, generate=True, build=True)
    updateWrapperHash(outputDirectory)
    print("generated wrench_mhe in", outputDirectory)


if __name__ == "__main__":
    main()