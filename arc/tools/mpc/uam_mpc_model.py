#!/usr/bin/env python3

import os
import sys

import casadi as ca
import numpy as np
from acados_template import AcadosModel, AcadosOcp

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from urdf_model import CasadiRobot, RobotDescription

HORIZON_STEPS = 32
HORIZON_TIME = 0.64
DEFAULT_URDF = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../bringup/urdf/ua_quad.urdf"))

COMMON_PARAM_SPECS = [
    ("eePosRef", 3),
    ("eeQuatRef", 4),
    ("eeVelRef", 3),
    ("jointRef", 4),
    ("basePosRef", 3),
    ("baseVelRef", 3),
    ("baseQuatRef", 4),
    ("baseOmegaRef", 3),
    ("mass", 1),
    ("com", 3),
    ("inertia", 9),
    ("gravity", 3),
    ("jointKp", 4),
    ("jointKd", 4),
    ("fdpW", 3),
    ("tauDpB", 3),
    ("armTorqueExt", 3),
    ("actuatorTimeConstant", 1),
    ("comJacobian", 12),
]
U_PREV_START = sum(size for _, size in COMMON_PARAM_SPECS)
UNDERACT_NU = 8
FULLYACT_NU = 10
UNDERACT_NX = 31
FULLYACT_NX = 33
UNDERACT_NP = U_PREV_START + UNDERACT_NU
FULLYACT_NP = U_PREV_START + FULLYACT_NU


def smoothRelu(value, epsilon=1e-3):
    return 0.5 * (value + ca.sqrt(value * value + epsilon * epsilon))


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


def quatFromRot(rotation):
    qw = 0.5 * ca.sqrt(ca.fmax(1e-8, 1 + rotation[0, 0] + rotation[1, 1] + rotation[2, 2]))
    qx = 0.5 * ca.sqrt(ca.fmax(1e-8, 1 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]))
    qy = 0.5 * ca.sqrt(ca.fmax(1e-8, 1 - rotation[0, 0] + rotation[1, 1] - rotation[2, 2]))
    qz = 0.5 * ca.sqrt(ca.fmax(1e-8, 1 - rotation[0, 0] - rotation[1, 1] + rotation[2, 2]))
    qx = ca.if_else((rotation[2, 1] - rotation[1, 2]) < 0, -qx, qx)
    qy = ca.if_else((rotation[0, 2] - rotation[2, 0]) < 0, -qy, qy)
    qz = ca.if_else((rotation[1, 0] - rotation[0, 1]) < 0, -qz, qz)
    quat = ca.vertcat(qw, qx, qy, qz)
    norm = ca.sqrt(ca.dot(quat, quat) + 1e-9)
    return quat / norm


def quatErrorVec(current, reference):
    error = quatMul(quatConj(current), reference)
    sign = ca.if_else(error[0] < 0, -1.0, 1.0)
    return sign * error[1:4]


class UamMpcModel:
    def __init__(self, kind, urdfPath=None):
        if kind not in ("underactuated", "fullyact"):
            raise ValueError("unknown MPC kind: " + kind)
        self.kind = kind
        self.urdfPath = urdfPath or DEFAULT_URDF
        self.description = RobotDescription(self.urdfPath)
        self.robot = CasadiRobot(self.description)
        self.nx = UNDERACT_NX if kind == "underactuated" else FULLYACT_NX
        self.nu = UNDERACT_NU if kind == "underactuated" else FULLYACT_NU
        self.np = UNDERACT_NP if kind == "underactuated" else FULLYACT_NP
        self.paramOffsets = {}
        self.buildParamOffsets()

    def buildParamOffsets(self):
        offset = 0
        for name, size in COMMON_PARAM_SPECS:
            self.paramOffsets[name] = (offset, offset + size)
            offset += size
        self.paramOffsets["uPrev"] = (offset, offset + self.nu)
        offset += self.nu
        if offset != self.np:
            raise RuntimeError("parameter layout size mismatch")

    def makeParamSymbols(self):
        symbols = {}
        parts = []
        for name, size in COMMON_PARAM_SPECS:
            if size == 1:
                symbol = ca.MX.sym(name, 1)
            else:
                symbol = ca.MX.sym(name, size)
            symbols[name] = symbol
            parts.append(symbol)
        symbols["uPrev"] = ca.MX.sym("u_prev", self.nu)
        parts.append(symbols["uPrev"])
        return symbols, ca.vertcat(*parts)

    def inertiaMatrix(self, inertiaVector):
        return ca.vertcat(
            ca.horzcat(inertiaVector[0], inertiaVector[1], inertiaVector[2]),
            ca.horzcat(inertiaVector[3], inertiaVector[4], inertiaVector[5]),
            ca.horzcat(inertiaVector[6], inertiaVector[7], inertiaVector[8]),
        )

    def jointAcceleration(self, params, joint, jointVelocity, jointCommand):
        kp = params["jointKp"]
        kd = params["jointKd"]
        return ca.vertcat(*[
            kp[i] * (jointCommand[i] - joint[i]) - kd[i] * jointVelocity[i]
            for i in range(4)
        ])

    def buildDynamics(self, state, x, u, params):
        p = state["pos"]
        vWorld = state["vel"]
        quat = state["quat"]
        omega = state["omega"]
        joint = state["joint"]
        jointVelocity = state["jointVel"]
        fdsW = state["fds"]
        tauDsB = state["tds"]
        actuatorState = state["actuator"]
        rotation = CasadiRobot.quatToRot(quat)
        gravityWorld = params["gravity"]
        mass = params["mass"]
        com = params["com"]
        inertia = self.inertiaMatrix(params["inertia"])
        tAct = ca.fmax(params["actuatorTimeConstant"], 1e-4)
        if self.kind == "underactuated":
            rotorCommand = u[0:4]
            jointCommand = u[4:8]
            actualRotorThrust = actuatorState
            qddPd = self.jointAcceleration(params, joint, jointVelocity, jointCommand)
            rotorForce, rotorTorque = self.robot.rotorWrench(actualRotorThrust, com)
            actuatorRate = (rotorCommand - actualRotorThrust) / tAct
            velDot = (rotation @ rotorForce + fdsW + params["fdpW"]) / mass + gravityWorld
            torqueBody = rotorTorque + tauDsB + params["tauDpB"] + params["armTorqueExt"]
            omegaDot = ca.solve(inertia, torqueBody - ca.cross(omega, inertia @ omega))
            qdd = qddPd
        else:
            forceCommand = u[0:3]
            torqueCommand = u[3:6]
            jointCommand = u[6:10]
            actualForce = actuatorState[0:3]
            actualTorque = actuatorState[3:6]
            qddPd = self.jointAcceleration(params, joint, jointVelocity, jointCommand)
            actuatorRate = ca.vertcat(
                (forceCommand - actualForce) / tAct,
                (torqueCommand - actualTorque) / tAct,
            )
            forceWorld = actualForce + fdsW + params["fdpW"]
            velDot = forceWorld / mass + gravityWorld
            torqueBody = actualTorque + tauDsB + params["tauDpB"] + params["armTorqueExt"]
            omegaDot = ca.solve(inertia, torqueBody - ca.cross(omega, inertia @ omega))
            qdd = qddPd
        quatDot = CasadiRobot.quatDerivative(quat, omega)
        xDot = ca.vertcat(
            vWorld,
            velDot,
            quatDot,
            omegaDot,
            jointVelocity,
            qdd,
            ca.MX.zeros(6, 1),
            actuatorRate,
        )
        return xDot

    def buildCost(self, state, x, u, params, stage):
        p = state["pos"]
        vWorld = state["vel"]
        quat = state["quat"]
        omega = state["omega"]
        joint = state["joint"]
        jointVelocity = state["jointVel"]
        rotation = CasadiRobot.quatToRot(quat)
        frames = self.robot.buildKinematics(joint)
        eeFrame = frames["ee_link"]
        eePosBase = eeFrame[0:3, 3]
        eeRotBase = eeFrame[0:3, 0:3]
        eePosition = p + rotation @ (eePosBase - params["com"])
        eeRotation = rotation @ eeRotBase
        eeQuat = quatFromRot(eeRotation)
        eeJacobian = ca.jacobian(eePosBase, joint)
        comJacobianVec = params["comJacobian"]
        comJacobian = ca.horzcat(
            comJacobianVec[0:3], comJacobianVec[3:6],
            comJacobianVec[6:9], comJacobianVec[9:12])
        omegaWorld = rotation @ omega
        eeVelocity = vWorld + ca.cross(omegaWorld, eePosition - p) \
            + rotation @ ((eeJacobian - comJacobian) @ jointVelocity)
        eePositionError = eePosition - params["eePosRef"]
        eeRotationError = quatErrorVec(eeQuat, params["eeQuatRef"])
        eeVelocityError = eeVelocity - params["eeVelRef"]
        basePositionError = p - params["basePosRef"]
        baseVelocityError = vWorld - params["baseVelRef"]
        baseOrientationError = quatErrorVec(quat, params["baseQuatRef"])
        baseOmegaError = omega - params["baseOmegaRef"]
        deadband = 0.2
        jointPostureError = ca.vertcat(*[
            smoothRelu(joint[i] - params["jointRef"][i] - deadband)
            + smoothRelu(params["jointRef"][i] - joint[i] - deadband)
            for i in range(4)
        ])
        limits = []
        for name in self.description.jointNames:
            for jointInfo in self.description.joints:
                if jointInfo["name"] == name:
                    limits.append(jointInfo["limits"])
                    break
        margin = 0.15
        jointLimitError = ca.vertcat(*[
            smoothRelu(joint[i] - (limits[i]["upper"] - margin))
            + smoothRelu((limits[i]["lower"] + margin) - joint[i])
            for i in range(4)
        ])
        parts = [
            eePositionError,
            eeRotationError,
            eeVelocityError,
            basePositionError,
            baseVelocityError,
            baseOrientationError,
            baseOmegaError,
            jointPostureError,
            jointVelocity,
        ]
        if stage:
            deltaU = u - params["uPrev"]
            parts.extend([u, deltaU, jointLimitError])
        else:
            parts.append(jointLimitError)
        return ca.vertcat(*parts)

    def buildWeights(self, stage):
        qEePos = np.full(3, 150.0)
        qEeRot = np.full(3, 60.0)
        qEeVel = np.full(3, 40.0)
        qBasePos = np.full(3, 25.0)
        qBaseVel = np.full(3, 8.0)
        qBaseOri = np.full(3, 5.0)
        qBaseOmega = np.full(3, 5.0)
        qJointPosture = np.full(4, 1.5)
        qJointVel = np.full(4, 1.0)
        rJointLimit = np.full(4, 100.0)
        if self.kind == "underactuated":
            rU = np.array([0.02, 0.02, 0.02, 0.02, 0.0, 0.0, 0.0, 0.0])
            rDelta = np.array([0.2, 0.2, 0.2, 0.2, 0.5, 0.5, 0.5, 0.5])
        else:
            rU = np.array([0.02, 0.02, 0.02, 0.02, 0.02, 0.02, 0.0, 0.0, 0.0, 0.0])
            rDelta = np.array([0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 5.0, 5.0, 5.0, 5.0])
        if stage:
            return np.concatenate([
                qEePos, qEeRot, qEeVel, qBasePos, qBaseVel, qBaseOri, qBaseOmega,
                qJointPosture, qJointVel, rU, rDelta, rJointLimit,
            ])
        return np.concatenate([
            10.0 * qEePos, 10.0 * qEeRot, 10.0 * qEeVel,
            10.0 * qBasePos, 10.0 * qBaseVel, 10.0 * qBaseOri, 10.0 * qBaseOmega,
            qJointPosture, qJointVel, rJointLimit,
        ])

    def buildBounds(self):
        jointLimits = []
        for name in self.description.jointNames:
            for jointInfo in self.description.joints:
                if jointInfo["name"] == name:
                    jointLimits.append(jointInfo["limits"])
                    break
        lower = np.array([item["lower"] for item in jointLimits], dtype=float)
        upper = np.array([item["upper"] for item in jointLimits], dtype=float)
        # Policy limits are applied from ManipulationConfig by the C++ wrappers.
        placeholder = 1e6
        if self.kind == "underactuated":
            rotorMax = [rotor["maxThrust"] for rotor in self.description.rotors]
            xMin = np.concatenate([
                np.full(3, -100.0), np.full(3, -placeholder),
                np.full(4, -1.5), np.full(3, -placeholder),
                lower, np.full(4, -placeholder),
                np.full(3, -100.0), np.full(3, -20.0),
                np.zeros(4),
            ])
            xMax = np.concatenate([
                np.full(3, 100.0), np.full(3, placeholder),
                np.full(4, 1.5), np.full(3, placeholder),
                upper, np.full(4, placeholder),
                np.full(3, 100.0), np.full(3, 20.0),
                np.array(rotorMax, dtype=float),
            ])
            uMin = np.concatenate([np.zeros(4), lower])
            uMax = np.concatenate([np.array(rotorMax, dtype=float), upper])
        else:
            xMin = np.concatenate([
                np.full(3, -100.0), np.full(3, -placeholder),
                np.full(4, -1.5), np.full(3, -placeholder),
                lower, np.full(4, -placeholder),
                np.full(3, -100.0), np.full(3, -20.0),
                np.full(3, -placeholder), np.full(3, -placeholder),
            ])
            xMax = np.concatenate([
                np.full(3, 100.0), np.full(3, placeholder),
                np.full(4, 1.5), np.full(3, placeholder),
                upper, np.full(4, placeholder),
                np.full(3, 100.0), np.full(3, 20.0),
                np.full(3, placeholder), np.full(3, placeholder),
            ])
            uMin = np.concatenate([np.full(3, -placeholder), np.full(3, -placeholder), lower])
            uMax = np.concatenate([np.full(3, placeholder), np.full(3, placeholder), upper])
        return xMin, xMax, uMin, uMax

    def buildOcp(self):
        model = AcadosModel()
        state = {
            "pos": ca.MX.sym("pos", 3),
            "vel": ca.MX.sym("vel", 3),
            "quat": ca.MX.sym("quat", 4),
            "omega": ca.MX.sym("omega", 3),
            "joint": ca.MX.sym("joint", 4),
            "jointVel": ca.MX.sym("jointVel", 4),
            "fds": ca.MX.sym("fds", 3),
            "tds": ca.MX.sym("tds", 3),
            "actuator": ca.MX.sym("actuator", self.nx - 27),
        }
        x = ca.vertcat(*[state[key] for key in (
            "pos", "vel", "quat", "omega", "joint", "jointVel", "fds", "tds", "actuator")])
        u = ca.MX.sym("u", self.nu)
        params, parameter = self.makeParamSymbols()
        xDot = self.buildDynamics(state, x, u, params)
        model.x = x
        model.u = u
        model.p = parameter
        model.xdot = ca.MX.sym("x_dot", self.nx)
        model.f_expl_expr = xDot
        model.f_impl_expr = model.xdot - xDot
        model.name = "uam_mpc_underactuated" if self.kind == "underactuated" else "uam_mpc"
        costY = self.buildCost(state, x, u, params, True)
        costYe = self.buildCost(state, x, u, params, False)
        model.cost_y_expr = costY
        model.cost_y_expr_e = costYe
        ocp = AcadosOcp()
        ocp.model = model
        ocp.solver_options.N_horizon = HORIZON_STEPS
        ocp.solver_options.tf = HORIZON_TIME
        if self.kind == "underactuated":
            firstStep = 0.01
            timeSteps = np.concatenate((
                np.array([firstStep]),
                np.full(HORIZON_STEPS - 1, (HORIZON_TIME - firstStep) / (HORIZON_STEPS - 1)),
            ))
            ocp.solver_options.time_steps = timeSteps
        ocp.cost.cost_type = "NONLINEAR_LS"
        ocp.cost.cost_type_e = "NONLINEAR_LS"
        W = np.diag(self.buildWeights(True))
        We = np.diag(self.buildWeights(False))
        ocp.cost.W = W
        ocp.cost.W_e = We
        ocp.cost.yref = np.zeros(W.shape[0])
        ocp.cost.yref_e = np.zeros(We.shape[0])
        ocp.dims.np = parameter.shape[0]
        ocp.parameter_values = np.zeros(parameter.shape[0])
        xMin, xMax, uMin, uMax = self.buildBounds()
        ocp.constraints.lbx = xMin
        ocp.constraints.ubx = xMax
        ocp.constraints.idxbx = np.arange(self.nx)
        ocp.constraints.lbu = uMin
        ocp.constraints.ubu = uMax
        ocp.constraints.idxbu = np.arange(self.nu)
        ocp.constraints.x0 = np.zeros(self.nx)
        if self.kind == "underactuated":
            rotorCommand = u[0:4]
            _, rotorTorque = self.robot.rotorWrench(rotorCommand, params["com"])
            ocp.model.con_h_expr = rotorTorque
            ocp.model.con_h_expr_0 = rotorTorque
            placeholder = 1e6
            ocp.constraints.lh = np.full(3, -placeholder)
            ocp.constraints.uh = np.full(3, placeholder)
            ocp.constraints.lh_0 = np.full(3, -placeholder)
            ocp.constraints.uh_0 = np.full(3, placeholder)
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
