#!/usr/bin/env python3

"""Standalone Isaac Lab plant for the AM-Bench UA-Quad asset.

Loads the quad-scorpion USD directly, applies the UDP wrench/joint command,
and streams base/arm state to isaac_uam_bridge.py. Grasping is contact-only:
the object is never attached to the tool.
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from common.cleanup_stale_experiment import cleanupStaleExperiment
from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser(description="UA-Quad Isaac Lab plant bridge")
parser.add_argument("--usd", type=str, default="")
parser.add_argument("--duration", type=float, default=0.0)
parser.add_argument("--realtime", action="store_true", default=True)
parser.add_argument("--no-realtime", dest="realtime", action="store_false")
parser.add_argument("--realtime_factor", type=float, default=1.0)
parser.add_argument("--wait-for-command", action="store_true", default=True)
parser.add_argument("--no-wait-for-command", dest="wait_for_command",
                    action="store_false")
parser.add_argument("--state_port", type=int, default=46000)
parser.add_argument("--command_port", type=int, default=46001)
parser.add_argument("--ros_host", type=str, default="127.0.0.1")
parser.add_argument("--mass", type=float, default=4.4069)
parser.add_argument("--command_timeout", type=float, default=0.2)
parser.add_argument("--stabilize", action="store_true", default=True)
parser.add_argument("--no-stabilize", dest="stabilize", action="store_false")
parser.add_argument("--kR", type=float, default=10.0)
parser.add_argument("--kD", type=float, default=3.0)
parser.add_argument("--ki", type=float, default=2.0)
parser.add_argument("--integral_limit", type=float, default=2.0)
parser.add_argument("--torque_limit", type=float, default=10.0)
parser.add_argument("--altitude-hold", action="store_true", default=True)
parser.add_argument("--no-altitude-hold", dest="altitude_hold", action="store_false")
parser.add_argument("--target_z", type=float, default=1.0)
parser.add_argument("--kZ", type=float, default=4.0)
parser.add_argument("--kDZ", type=float, default=2.0)
parser.add_argument("--use-command-torque", action="store_true", default=False)
parser.add_argument("--test-torque", type=float, default=0.0)
parser.add_argument("--test-torque-y", type=float, default=0.0)
parser.add_argument("--test-torque-z", type=float, default=0.0)
parser.add_argument("--lock-attitude", action="store_true", default=False)
parser.add_argument("--no-lock-attitude", dest="lock_attitude", action="store_false")
parser.add_argument("--lock-base", action="store_true", default=False)
parser.add_argument("--no-object", action="store_true", default=False)
parser.add_argument("--no-table", action="store_true", default=False)
parser.add_argument("--cycle-grasp", action="store_true", default=False)
parser.add_argument("--gripper-ramp", type=float, default=0.01)
parser.add_argument(
    "--force-point",
    choices=["system-com", "base-origin", "base-com"],
    default="system-com")
add_launcher_args(parser)
args = parser.parse_args()
cleanupStaleExperiment("plant", commandPort=args.command_port)

import numpy as np
import torch
import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import Articulation, ArticulationCfg, RigidObject, RigidObjectCfg
from isaaclab.sim import SimulationCfg, SimulationContext

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
from udp.isaac_uam_side import IsaacUamSide

OBJECT_POS = (0.7, -0.0111, 0.743)
TABLE_TOP = 0.693
DEFAULT_USD = (
    "/sandbox/ame/workspace/drone/playground/ambench/"
    "source/ambench/ambench/assets/robots/quad_scorpion_finger_tip.usd"
)
ARM_JOINTS = [
    "arm_link1_yaw_joint",
    "arm_link2_pitch_joint",
    "arm_link3_pitch_joint",
    "arm_link4_pitch_joint",
]
GRIPPER_JOINTS = ["arm_lfinger_joint", "arm_rfinger_joint"]


def quatMul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]


def quatXyzwToWxyz(q):
    return [q[3], q[0], q[1], q[2]]


def quatConj(q):
    return [q[0], -q[1], -q[2], -q[3]]


def quatToMatrix(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])




def attitudeError(qCurrentWxyz, qDesiredWxyz):
    error = quatMul(quatConj(qCurrentWxyz), qDesiredWxyz)
    if error[0] < 0.0:
        error = [-v for v in error]
    return np.asarray(error[1:])


def buildRobotCfg(usdPath):
    return ArticulationCfg(
        prim_path="/World/Robot",
        spawn=sim_utils.UsdFileCfg(
            usd_path=usdPath,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False,
                max_depenetration_velocity=1.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=12,
                solver_velocity_iteration_count=4,
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, 1.0),
            rot=(0.0, 0.0, 0.0, 1.0),
            joint_pos={
                "arm_link1_yaw_joint": 0.0,
                "arm_link2_pitch_joint": 1.4,
                "arm_link3_pitch_joint": 1.3,
                "arm_link4_pitch_joint": 1.4,
                "arm_lfinger_joint": 0.001,
                "arm_rfinger_joint": 0.001,
            },
        ),
        actuators={
            "arm": ImplicitActuatorCfg(
                joint_names_expr=ARM_JOINTS,
                stiffness=100.0,
                damping=5.0,
                effort_limit_sim=1000.0,
                velocity_limit_sim=5.0,
            ),
            "gripper": ImplicitActuatorCfg(
                joint_names_expr=GRIPPER_JOINTS,
                stiffness=1500.0,
                damping=15.0,
                effort_limit_sim=1000.0,
                velocity_limit_sim=5.0,
            ),
        },
    )


def buildObjectSpawnCfg():
    return sim_utils.CylinderCfg(
        radius=0.035,
        height=0.10,
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.8, 0.15, 0.1)),
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            max_depenetration_velocity=1.0),
        mass_props=sim_utils.MassPropertiesCfg(mass=0.05),
        collision_props=sim_utils.UsdPhysicsCollisionCfg(collision_enabled=True),
        physics_material=sim_utils.RigidBodyMaterialCfg(
            static_friction=1.0, dynamic_friction=0.8),
    )


# ee_link -> finger tip midpoint, calibrated from USD mesh bbox at q=0
TIP_OFFSET_EE = np.array([0.0110, -0.0321, -0.1855])
TIP_GAP_ZERO = 0.0338


def main():
    usdPath = args.usd or DEFAULT_USD
    simCfg = SimulationCfg(dt=0.005, device=args.device, gravity=(0.0, 0.0, -9.81))
    with launch_simulation(simCfg, args):
        sim = SimulationContext(simCfg)
        groundCfg = sim_utils.CuboidCfg(
            size=(12.0, 12.0, 0.1),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.3, 0.3, 0.3)),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(collision_enabled=True),
        )
        groundCfg.func("/World/Ground", groundCfg, translation=(0.0, 0.0, -0.05))
        lightCfg = sim_utils.DomeLightCfg(intensity=1500.0, color=(1.0, 1.0, 1.0))
        lightCfg.func("/World/Light", lightCfg)

        object = None
        if not args.no_object:
            object = RigidObject(RigidObjectCfg(
                prim_path="/World/Object",
                spawn=buildObjectSpawnCfg(),
                init_state=RigidObjectCfg.InitialStateCfg(pos=OBJECT_POS),
            ))
        if not args.no_table:
            tableCfg = sim_utils.CuboidCfg(
                size=(0.16, 0.16, 0.05),
                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.4, 0.4, 0.45)),
                collision_props=sim_utils.UsdPhysicsCollisionCfg(collision_enabled=True),
            )
            tableCfg.func(
                "/World/Table", tableCfg,
                translation=(OBJECT_POS[0], OBJECT_POS[1], TABLE_TOP - 0.025))
        robot = Articulation(buildRobotCfg(usdPath))
        sim.reset()
        sim.set_camera_view(eye=(1.25, -0.75, 1.25), target=(0.62, -0.01, 0.82))

        baseBody = robot.body_names.index("base_link")
        eeBody = robot.body_names.index("ee_link")
        print("BODY_NAMES", robot.body_names, "BASE", baseBody, "NUM", robot.num_bodies, flush=True)
        armJoints = [robot.joint_names.index(name) for name in ARM_JOINTS]
        gripperJoints = [robot.joint_names.index(name) for name in GRIPPER_JOINTS]
        print("JOINT_NAMES", robot.joint_names, "ARM", armJoints,
              "GRIP", gripperJoints, "HAS_ORDER", robot.data.has_joint_ordering, flush=True)
        print("GRIP_LIMITS", robot.data.soft_joint_pos_limits[0, gripperJoints].cpu().tolist(),
              "ACTUATORS", list(robot.actuators.keys()), flush=True)
        print("JOINT_GAINS",
              robot.data.joint_stiffness.torch[0].cpu().tolist(),
              robot.data.joint_damping.torch[0].cpu().tolist(),
              robot.data.joint_effort_limits.torch[0].cpu().tolist(), flush=True)
        device = robot.device
        dt = sim.get_physics_dt()
        homeJoint = torch.tensor(
            [[0.0, 1.4, 1.3, 1.4]], device=device, dtype=torch.float32)
        jointPos = robot.data.joint_pos.clone()
        jointPos[:, armJoints] = homeJoint
        robot.write_joint_state_to_sim(jointPos, torch.zeros_like(jointPos))
        robot.write_data_to_sim()
        for _ in range(100):
            robot.write_joint_position_to_sim_index(
                position=torch.full((1, 2), 0.05, device=device, dtype=torch.float32),
                joint_ids=gripperJoints,
                env_ids=[0],
            )
            robot.actuators.target_command.set_position_index(
                value=homeJoint,
                joint_ids=armJoints,
                env_ids=[0],
            )
            robot.write_data_to_sim()
            sim.step()
            robot.update(dt)
            robot.write_root_velocity_to_sim(
                torch.zeros(1, 6, device=device, dtype=torch.float32))
        print("HOME_APPLIED pos=%s target=%s" % (
            [round(v, 4) for v in robot.data.joint_pos[0, armJoints].cpu().tolist()],
            [round(v, 4) for v in robot.data.joint_pos_target.torch[0, armJoints].cpu().tolist()]),
            flush=True)
        baseHome = robot.data.root_pos_w[0].cpu().tolist()
        gripperCommand = 1.0
        graspCycleArmed = False
        graspCycleResetAt = 0.0

        def resetObject():
            if object is None:
                return
            objectPose = torch.tensor(
                [[OBJECT_POS[0], OBJECT_POS[1], OBJECT_POS[2],
                  0.0, 0.0, 0.0, 1.0]],
                device=device, dtype=torch.float32)
            object.write_root_pose_to_sim(objectPose)
            object.write_root_velocity_to_sim(
                torch.zeros(1, 6, device=device, dtype=torch.float32))
            object.update(dt)

        side = IsaacUamSide(
            rosHost=args.ros_host,
            statePort=args.state_port,
            commandPort=args.command_port,
        )
        side.pollCommand()

        command = None
        commandKind = "wrench"
        prevQuat = None
        prevStep = -1
        commandTime = 0.0
        attitudeIntegral = np.zeros(3)
        startTime = time.monotonic()
        step = 0

        def sendStateSnapshot():
            side.sendState(
                stamp=step * dt,
                position=robot.data.root_pos_w[0].cpu().tolist(),
                orientation=quatXyzwToWxyz(
                    robot.data.root_quat_w[0].cpu().tolist()),
                linearVelocity=robot.data.root_lin_vel_w[0].cpu().tolist(),
                angularVelocity=robot.data.root_link_ang_vel_b[0].cpu().tolist(),
                jointPosition=robot.data.joint_pos[0, armJoints + gripperJoints].cpu().tolist(),
                jointVelocity=robot.data.joint_vel[0, armJoints + gripperJoints].cpu().tolist(),
                gripper=float(robot.data.joint_pos[0, gripperJoints].mean().item()),
                objectPose=None,
            )

        try:
            while True:
                if args.duration > 0.0 and step * dt >= args.duration:
                    break
                now = time.monotonic()
                incoming = side.pollCommand()
                if incoming is not None:
                    command = incoming
                    commandKind = incoming.get("kind", "wrench")
                    commandTime = now
                    if step % 100 == 0:
                        print("UDP_CMD kind=%s joint=%s" % (
                            commandKind,
                            np.round(incoming.get("joint", []), 3).tolist()),
                            flush=True)
                if args.wait_for_command and command is None:
                    sendStateSnapshot()
                    time.sleep(0.01)
                    continue
                if command is None or now - commandTime > args.command_timeout:
                    jointHold = robot.data.joint_pos[0, armJoints].cpu().tolist()
                    if commandKind == "attitude":
                        command = {
                            "kind": "attitude",
                            "orientation": [1.0, 0.0, 0.0, 0.0],
                            "torque": [0.0, 0.0, 0.0],
                            "thrust": args.mass * 9.81,
                            "joint": jointHold,
                            "gripper": 1.0,
                        }
                    else:
                        command = {
                            "kind": "wrench",
                            "force": [0.0, 0.0, args.mass * 9.81],
                            "torque": [0.0, 0.0, 0.0],
                            "joint": jointHold,
                            "gripper": 1.0,
                        }

                rootQuatRaw = robot.data.root_quat_w[0].cpu().tolist()
                rootQuat = quatXyzwToWxyz(rootQuatRaw)
                angularVelocity = robot.data.root_link_ang_vel_b[0].cpu().numpy()

                if commandKind == "attitude":
                    desiredQuat = command.get("orientation", [1.0, 0.0, 0.0, 0.0])
                    thrust = float(command.get("thrust", args.mass * 9.81))
                    bodyZ = quatToMatrix(rootQuat)[:, 2]
                    forceCommand = thrust * bodyZ
                    if int(command.get("mode", 1)) == 3:
                        attitudeIntegral[:] = 0.0
                        torqueCommand = np.asarray(
                            command["torque"], dtype=np.float64)
                        torqueCommand = np.clip(
                            torqueCommand, -args.torque_limit, args.torque_limit)
                    else:
                        # A quadrotor is underactuated: roll/pitch torque from the MPC
                        # model conflicts with the tilt required to realize the force.
                        # Only the yaw component is an independent attitude input.
                        torqueFeedforward = np.asarray(
                            command["torque"], dtype=np.float64)
                        torqueFeedforward[:2] = 0.0
                        attitudeErrorValue = attitudeError(rootQuat, desiredQuat)
                        attitudeIntegral += args.ki * attitudeErrorValue * dt
                        attitudeIntegral = np.clip(
                            attitudeIntegral,
                            -args.integral_limit, args.integral_limit)
                        torqueCommand = (torqueFeedforward
                            + args.kR * attitudeErrorValue
                            + attitudeIntegral
                            - args.kD * angularVelocity)
                        torqueCommand = np.clip(
                            torqueCommand, -args.torque_limit, args.torque_limit)
                else:
                    torqueCommand = np.asarray(command["torque"], dtype=np.float64) if args.use_command_torque else np.zeros(3)
                    if args.stabilize:
                        attitudeErrorValue = attitudeError(
                            rootQuat, [1.0, 0.0, 0.0, 0.0])
                        attitudeIntegral += args.ki * attitudeErrorValue * dt
                        attitudeIntegral = np.clip(
                            attitudeIntegral,
                            -args.integral_limit, args.integral_limit)
                        torqueCommand = (torqueCommand
                            + args.kR * attitudeErrorValue
                            + attitudeIntegral
                            - args.kD * angularVelocity)
                        torqueCommand = np.clip(torqueCommand, -args.torque_limit, args.torque_limit)

                    forceCommand = np.asarray(command["force"], dtype=np.float64)
                    if args.altitude_hold:
                        position = robot.data.root_pos_w[0].cpu().numpy()
                        velocity = robot.data.root_lin_vel_w[0].cpu().numpy()
                        forceCommand[0] += -args.kZ * (position[0] - baseHome[0]) - args.kDZ * velocity[0]
                        forceCommand[1] += -args.kZ * (position[1] - baseHome[1]) - args.kDZ * velocity[1]
                        forceCommand[2] += -args.kZ * (position[2] - args.target_z) - args.kDZ * velocity[2]

                if args.test_torque != 0.0 or args.test_torque_y != 0.0 or args.test_torque_z != 0.0:
                    torqueCommand = np.array([
                        args.test_torque, args.test_torque_y, args.test_torque_z])
                force = torch.tensor(
                    forceCommand, device=device, dtype=torch.float32).reshape(1, 1, 3)
                torque = torch.tensor(
                    torqueCommand, device=device, dtype=torch.float32).reshape(1, 1, 3)
                positions = None
                point = None
                if args.force_point == "system-com":
                    masses = robot.data.body_mass[0].cpu().numpy()
                    coms = robot.data.body_com_pos_w[0].cpu().numpy()
                    point = (masses[:, None] * coms).sum(axis=0) / masses.sum()
                elif args.force_point == "base-origin":
                    point = robot.data.root_link_pos_w[0].cpu().numpy()
                elif args.force_point == "base-com":
                    point = robot.data.body_com_pos_w[0, baseBody].cpu().numpy()
                if point is not None:
                    positions = torch.tensor(
                        [[point]], device=device, dtype=torch.float32)
                composer = robot.permanent_wrench_composer
                composer.reset()
                composer.add_forces_and_torques_index(
                    force, None, positions, body_ids=[baseBody], env_ids=[0], is_global=True)
                composer.add_forces_and_torques_index(
                    None, torque, body_ids=[baseBody], env_ids=[0], is_global=False)

                if object is not None and step % 100 == 0:
                    objectPos = object.data.root_pos_w[0].cpu().numpy()
                    eePos = robot.data.body_link_pos_w[0, eeBody].cpu().numpy()
                    eeQuat = quatXyzwToWxyz(
                        robot.data.body_link_quat_w[0, eeBody].cpu().numpy().tolist())
                    tipMid = eePos + quatToMatrix(eeQuat) @ TIP_OFFSET_EE
                    fingerPos = robot.data.joint_pos[0, gripperJoints].cpu().numpy()
                    leftPos = robot.data.body_link_pos_w[
                        0, robot.body_names.index("manipulation_lfinger_link")].cpu().numpy()
                    rightPos = robot.data.body_link_pos_w[
                        0, robot.body_names.index("manipulation_rfinger_link")].cpu().numpy()
                    tipGap = TIP_GAP_ZERO + float(fingerPos[0]) + float(fingerPos[1])
                    print(
                        "GRASP tool=(%.3f,%.3f,%.3f) obj=(%.3f,%.3f,%.3f) "
                        "rel=(%.3f,%.3f,%.3f) tipGap=%.4f fingerGap=%.4f grip=%.2f" % (
                            tipMid[0], tipMid[1], tipMid[2],
                            objectPos[0], objectPos[1], objectPos[2],
                            tipMid[0] - objectPos[0], tipMid[1] - objectPos[1],
                            tipMid[2] - objectPos[2], tipGap,
                            float(np.linalg.norm(leftPos - rightPos)),
                            float(command["gripper"])), flush=True)

                armTargets = torch.tensor(
                    [command["joint"]], device=device, dtype=torch.float32)
                if step % 100 == 0:
                    print("JOINT_CMD age=%.3f cmd=%s act=%s" % (
                        now - commandTime,
                        np.round(command["joint"], 3).tolist(),
                        np.round(robot.data.joint_pos[0, armJoints].cpu().numpy(), 3).tolist()),
                        flush=True)
                limits = robot.data.soft_joint_pos_limits[0, gripperJoints]
                targetGripper = float(command["gripper"])
                gripperCommand += max(-args.gripper_ramp, min(args.gripper_ramp, targetGripper - gripperCommand))
                if args.cycle_grasp and object is not None:
                    objNow = object.data.root_pos_w[0].cpu().numpy()
                    if (objNow[2] < 0.3
                            or abs(objNow[0] - OBJECT_POS[0]) > 0.5
                            or abs(objNow[1] - OBJECT_POS[1]) > 0.5):
                        resetObject()
                        graspCycleArmed = False
                        graspCycleResetAt = 0.0
                        print("CYCLE_RECOVER_OBJECT", flush=True)
                    if gripperCommand < 0.5:
                        graspCycleArmed = True
                        graspCycleResetAt = 0.0
                    elif graspCycleArmed and gripperCommand > 0.9:
                        graspCycleArmed = False
                        graspCycleResetAt = now + 2.0
                    if graspCycleResetAt > 0.0 and now >= graspCycleResetAt:
                        resetObject()
                        graspCycleResetAt = 0.0
                        print("CYCLE_RESET_OBJECT", flush=True)
                gripperTargets = limits[:, 0] + gripperCommand * (
                    limits[:, 1] - limits[:, 0])
                if gripperCommand > 0.9:
                    fingerWrite = torch.full(
                        (1, 2), 0.05, device=device, dtype=torch.float32)
                else:
                    fingerWrite = gripperTargets.reshape(1, -1)
                robot.actuators.target_command.set_position_index(
                    value=fingerWrite,
                    joint_ids=gripperJoints,
                    env_ids=[0],
                )
                robot.actuators.target_command.set_position_index(
                    value=armTargets,
                    joint_ids=armJoints,
                    env_ids=[0],
                )

                robot.write_data_to_sim()
                sim.step()
                robot.update(dt)
                if object is not None:
                    object.update(dt)
                step += 1
                if args.realtime and args.realtime_factor > 0.0:
                    targetTime = startTime + step * dt / args.realtime_factor
                    lag = targetTime - time.monotonic()
                    if lag > 0.0:
                        time.sleep(lag)
                if step % 250 == 0:
                    p = robot.data.root_pos_w[0].cpu().tolist()
                    v = robot.data.root_lin_vel_w[0].cpu().tolist()
                    q = robot.data.root_quat_w[0].cpu().tolist()
                    w = robot.data.root_link_ang_vel_b[0].cpu().tolist()
                    objectInfo = ""
                    if object is not None:
                        op = object.data.root_pos_w[0].cpu().tolist()
                        ov = object.data.root_lin_vel_w[0].cpu().tolist()
                        ow = object.data.root_ang_vel_w[0].cpu().tolist()
                        objectInfo = (f" obj=({op[0]:.3f},{op[1]:.3f},{op[2]:.3f})"
                                      f" ov=({ov[0]:.2f},{ov[1]:.2f},{ov[2]:.2f})"
                                      f" ow=({ow[0]:.2f},{ow[1]:.2f},{ow[2]:.2f})")
                    print(f"PROBE step={step} z={p[2]:.3f} vz={v[2]:.3f} f=({forceCommand[0]:.2f},{forceCommand[1]:.2f},{forceCommand[2]:.2f}) q_xyzw={[round(x,3) for x in q]} w={[round(x,3) for x in w]} tau={[round(x,3) for x in torqueCommand]}{objectInfo}", flush=True)

                if args.lock_base:
                    rootPose = torch.tensor(
                        [[baseHome[0], baseHome[1], baseHome[2], 0.0, 0.0, 0.0, 1.0]],
                        device=device, dtype=torch.float32)
                    robot.write_root_pose_to_sim(rootPose)
                    robot.write_root_velocity_to_sim(torch.zeros(1, 6, device=device))
                elif args.lock_attitude:
                    pose = robot.data.root_pos_w[0].cpu().tolist()
                    rootPose = torch.tensor(
                        [[pose[0], pose[1], pose[2], 0.0, 0.0, 0.0, 1.0]],
                        device=device, dtype=torch.float32)
                    linear = robot.data.root_lin_vel_w[0].cpu().tolist()
                    rootVel = torch.tensor(
                        [[linear[0], linear[1], linear[2], 0.0, 0.0, 0.0]],
                        device=device, dtype=torch.float32)
                    robot.write_root_pose_to_sim(rootPose)
                    robot.write_root_velocity_to_sim(rootVel)

                rootPos = robot.data.root_pos_w[0]
                rootQuat = quatXyzwToWxyz(robot.data.root_quat_w[0].cpu().tolist())
                rootLinVel = robot.data.root_lin_vel_w[0]
                rootAngVel = robot.data.root_link_ang_vel_b[0]
                if prevQuat is not None and step % 100 == 0:
                    dq = quatMul(quatConj(prevQuat), rootQuat)
                    if dq[0] < 0.0:
                        dq = [-v for v in dq]
                    span = max(1e-9, (step - prevStep) * dt)
                    omegaNum = [2.0 * dq[1] / span, 2.0 * dq[2] / span, 2.0 * dq[3] / span]
                    print(
                        "ANGVEL link_b=", [round(v, 3) for v in robot.data.root_link_ang_vel_b[0].cpu().tolist()],
                        "com_b=", [round(v, 3) for v in robot.data.root_ang_vel_b[0].cpu().tolist()],
                        "world=", [round(v, 3) for v in robot.data.root_ang_vel_w[0].cpu().tolist()],
                        "num_body=", [round(v, 3) for v in omegaNum],
                        flush=True)
                prevQuat = rootQuat
                prevStep = step
                objectPose = None
                if object is not None:
                    objectPos = object.data.root_pos_w[0].cpu().numpy()
                    objectQuat = quatXyzwToWxyz(
                        object.data.root_quat_w[0].cpu().numpy().tolist())
                    objectPose = {
                        "position": objectPos.tolist(),
                        "orientation": objectQuat,
                    }
                eePos = robot.data.body_link_pos_w[0, eeBody].cpu().numpy()
                eeQuat = quatXyzwToWxyz(
                    robot.data.body_link_quat_w[0, eeBody].cpu().numpy().tolist())
                tipPosition = eePos + quatToMatrix(eeQuat) @ TIP_OFFSET_EE
                side.sendState(
                    stamp=step * dt,
                    position=rootPos.cpu().tolist(),
                    orientation=rootQuat,
                    linearVelocity=rootLinVel.cpu().tolist(),
                    angularVelocity=rootAngVel.cpu().tolist(),
                    jointPosition=robot.data.joint_pos[0, armJoints + gripperJoints].cpu().tolist(),
                    jointVelocity=robot.data.joint_vel[0, armJoints + gripperJoints].cpu().tolist(),
                    gripper=float(robot.data.joint_pos[0, gripperJoints].mean().item()),
                    objectPose=objectPose,
                    tipPosition=tipPosition.tolist(),
                )
        finally:
            side.close()
            print("UAQuad plant stopped after %.2fs" % ((time.monotonic() - startTime)))


if __name__ == "__main__":
    main()
