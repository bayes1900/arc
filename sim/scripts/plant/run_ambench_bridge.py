#!/usr/bin/env python3

"""Isaac Lab / AM-Bench plant adapter for the ARC grasp stack.

Run this inside the Isaac Lab Python environment. It exposes the UA-Quad plant
over UDP and applies the force/torque/joint command produced by grasp_node.
"""

import argparse
import dataclasses
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from common.ambench_goal import AmbenchGoal
from common.ambench_vision import AmbenchVision

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="AM-Bench UA-Quad UDP plant bridge")
parser.add_argument("--task", type=str, default="PressButton-Am-UAQuad-Abs-PID-Direct-v0")
parser.add_argument("--num_envs", type=int, default=1)
parser.add_argument("--state_port", type=int, default=46000)
parser.add_argument("--command_port", type=int, default=46001)
parser.add_argument("--ros_host", type=str, default="127.0.0.1")
parser.add_argument("--mass", type=float, default=4.4069)
parser.add_argument("--imu-rate", type=float, default=100.0)
parser.add_argument("--command_timeout", type=float, default=0.2)
parser.add_argument("--goal-offset", type=float, nargs=3, default=None)
parser.add_argument("--goal-frame", type=str, choices=["world", "base_link"], default="world")
parser.add_argument("--target-source", type=str, choices=["privileged", "vision"], default="privileged")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
taskKey = AmbenchGoal.resolveTask(args.task)
args.enable_cameras = args.target_source == "vision"
app_launcher = AppLauncher(args)
simulation_app = app_launcher.app

import types

import gymnasium as gym
import torch
import isaaclab_tasks  # noqa: F401
from isaaclab_tasks.utils import parse_env_cfg

from ambench.robots.robot_io import RobotCommand

from udp.isaac_uam_side import IsaacUamSide


def installControllerStub():
    try:
        import ambench.controllers.pyroki_ik_ctrl  # noqa: F401
        return
    except ImportError:
        pass
    module = types.ModuleType("ambench.controllers.pyroki_ik_ctrl")

    class PyrokiIKControllerConfig:
        def __init__(self, **kwargs):
            self.__dict__.update(kwargs)

    class PyrokiIKController:
        def __init__(self, *args, **kwargs):
            raise RuntimeError("pyroki is not installed")

    def ikCompute(*args, **kwargs):
        raise RuntimeError("pyroki is not installed")

    module.PyrokiIKControllerConfig = PyrokiIKControllerConfig
    module.PyrokiIKController = PyrokiIKController
    module.ik_compute = ikCompute
    sys.modules["ambench.controllers.pyroki_ik_ctrl"] = module


def installSceneCompat():
    from isaaclab.scene import InteractiveScene
    from isaaclab.utils.warp import ProxyArray

    if not hasattr(InteractiveScene, "clone_environments"):
        def cloneEnvironments(self, copy_from_source=False):
            if self.num_envs > 1:
                raise RuntimeError("AM-Bench bridge supports a single environment on this Isaac Lab")

        InteractiveScene.clone_environments = cloneEnvironments

    import warp as wp

    def proxyGetItem(self, key):
        if isinstance(key, wp.array):
            key = wp.to_torch(key)
        return self.torch[key]

    def proxySetItem(self, key, value):
        if isinstance(key, wp.array):
            key = wp.to_torch(key)
        self.torch[key] = value

    ProxyArray.__getitem__ = proxyGetItem
    ProxyArray.__setitem__ = proxySetItem


installControllerStub()
installSceneCompat()
import ambench.tasks  # noqa: E402,F401
import ambench.tasks.base  # noqa: E402,F401
from ambench.controllers.control_pipeline import ControlPipeline  # noqa: E402


class BridgeControlPipeline(ControlPipeline):
    def __init__(self, env, cfg):
        self.env = env
        self.cfg = cfg
        self.controller = None
        self.ik_controller = None
        self.is_first_step = torch.ones(env.num_envs, dtype=torch.bool, device=env.device)
        self.ee_cmd_pos_w = torch.zeros((env.num_envs, 3), device=env.device)
        self.ee_cmd_quat_w = torch.zeros((env.num_envs, 4), device=env.device)
        self.ee_cmd_quat_w[:, 0] = 1.0
        self.last_output = None
        self.last_command = None

    def process(self, actions):
        raise RuntimeError("AM-Bench control pipeline is disabled in the ARC bridge")

    def reset(self, default_root_state, env_ids):
        self.is_first_step[env_ids] = True
        eeLinkIdx = self.env.robot_io.ee_link_idx
        if eeLinkIdx is not None:
            eeStateW = self.env.robot.data.body_link_state_w[env_ids, eeLinkIdx, :]
            self.ee_cmd_pos_w[env_ids] = eeStateW[:, :3]
            self.ee_cmd_quat_w[env_ids] = self.env.robot_io.link_to_command_quat(eeStateW[:, 3:7])


def quatToMatrix(quat):
    w, x, y, z = quat
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def convertWxyzToXyzw(quat):
    if isinstance(quat, (tuple, list)) and len(quat) == 4:
        return (quat[1], quat[2], quat[3], quat[0])
    return quat


def prepareEnvCfg(cfg):
    seen = set()

    def visit(value):
        if value is None or isinstance(value, (str, bytes, int, float, bool)):
            return
        if id(value) in seen:
            return
        seen.add(id(value))
        primPath = getattr(value, "prim_path", None)
        if isinstance(primPath, str):
            value.prim_path = primPath.replace("/World/envs/env_.*", "/World/envs/env_0")
        initState = getattr(value, "init_state", None)
        if initState is not None and hasattr(initState, "rot"):
            initState.rot = convertWxyzToXyzw(initState.rot)
        if dataclasses.is_dataclass(value) and not isinstance(value, type):
            for field in dataclasses.fields(value):
                visit(getattr(value, field.name, None))
        elif isinstance(value, dict):
            for item in value.values():
                visit(item)
        elif isinstance(value, (list, tuple, set)):
            for item in value:
                visit(item)

    visit(cfg)


def scalarBool(value):
    if hasattr(value, "tolist"):
        value = value.tolist()
    if isinstance(value, (list, tuple)):
        return bool(value[0]) if value else False
    return bool(value)


def readTaskStatus(envUnwrapped, task):
    successTensor, criteriaTensors = envUnwrapped._get_success()
    success = scalarBool(successTensor)
    criteria = {}
    for name, value in (criteriaTensors or {}).items():
        criteria[str(name)] = scalarBool(value)
    truncated = bool(
        int(envUnwrapped.episode_length_buf[0].item())
        >= int(envUnwrapped.max_episode_length) - 1)
    progress = (
        sum(1.0 for value in criteria.values() if value) / len(criteria)
        if criteria else (1.0 if success else 0.0))
    return {
        "task": task,
        "success": success,
        "done": success or truncated,
        "criteria": criteria,
        "progress": progress,
    }


def proxyToNumpy(proxy):
    tensor = getattr(proxy, "torch", None)
    if tensor is not None:
        return tensor.detach().cpu().numpy()
    if hasattr(proxy, "detach"):
        return proxy.detach().cpu().numpy()
    return np.asarray(proxy)


def captureVisionTarget(envUnwrapped, taskKey):
    sensor = getattr(envUnwrapped, "base_camera", None)
    if sensor is None:
        return None
    data = sensor.data
    output = data.output or {}
    depthProxy = output.get("distance_to_image_plane", output.get("depth"))
    if depthProxy is None:
        return None
    depth = np.asarray(proxyToNumpy(depthProxy), dtype=float).squeeze()
    positionW = proxyToNumpy(data.pos_w).reshape(-1)[:3]
    quatXyzw = proxyToNumpy(data.quat_w_ros).reshape(-1)[:4]
    quatWxyz = np.array([
        quatXyzw[3], quatXyzw[0], quatXyzw[1], quatXyzw[2]])
    matrix = proxyToNumpy(data.intrinsic_matrices).reshape(3, 3)
    intrinsics = {
        "fx": float(matrix[0, 0]),
        "fy": float(matrix[1, 1]),
        "cx": float(matrix[0, 2]),
        "cy": float(matrix[1, 2]),
        "width": int(depth.shape[1]),
        "height": int(depth.shape[0]),
    }
    return AmbenchVision.detect(
        taskKey, depth, intrinsics,
        [float(v) for v in positionW], quatWxyz)


def suppressAutoReset(envUnwrapped):
    def getDones():
        zeros = torch.zeros(
            envUnwrapped.num_envs,
            dtype=torch.bool,
            device=envUnwrapped.device)
        return zeros, zeros.clone()

    envUnwrapped._get_dones = getDones


def main():
    env_cfg = parse_env_cfg(args.task, device=args.device, num_envs=args.num_envs, use_fabric=True)
    visionMode = args.target_source == "vision"
    if getattr(env_cfg, "robot_profile", None) is not None:
        env_cfg.robot_profile.control.class_type = BridgeControlPipeline
        env_cfg.robot_profile.control.ik = None
        env_cfg.robot_profile.ee_camera = None
        if visionMode:
            baseCamera = env_cfg.robot_profile.base_camera
            if baseCamera is None:
                raise RuntimeError("vision target source requires a base camera")
            baseCamera.data_types = ["rgb", "depth"]
        else:
            env_cfg.robot_profile.base_camera = None
    env_cfg.scene_camera_cfg = None
    env_cfg.spawn_ground_plane = False
    env_cfg.events = None
    robotProfile = getattr(env_cfg, "robot_profile", None)
    if robotProfile is not None:
        asset = getattr(robotProfile.robot, "asset", None)
        actuators = getattr(asset, "actuators", None)
        if isinstance(actuators, dict):
            for name, actuator in actuators.items():
                if "finger" in name:
                    actuator.stiffness = 1500.0
                    actuator.damping = 15.0
                else:
                    actuator.stiffness = 100.0
                    actuator.damping = 5.0
    prepareEnvCfg(env_cfg)
    env = gym.make(args.task, cfg=env_cfg)
    env_unwrapped = env.unwrapped
    robot = env_unwrapped.robot
    robot_io = env_unwrapped.robot_io
    env.reset()
    suppressAutoReset(env_unwrapped)
    baseLinkIdx = robot_io.base_link_idx
    controlBodyIdx = robot_io.control_body_idx
    armJoints = list(robot_io.arm_joint_ids)
    gripperJoints = list(robot_io.gripper_joint_ids)
    stateJoints = armJoints + gripperJoints
    homeJoint = torch.tensor(
        [[0.0, 0.0, 0.0, 0.0]], device=robot.device, dtype=torch.float32)
    homeGripper = torch.full(
        (1, len(gripperJoints)), 0.05, device=robot.device,
        dtype=torch.float32)
    settling = True
    jointPos = robot.data.joint_pos.clone()
    jointPos[:, armJoints] = homeJoint
    jointPos[:, gripperJoints] = homeGripper
    robot.write_joint_state_to_sim(jointPos, torch.zeros_like(jointPos))
    robot.write_data_to_sim()

    side = IsaacUamSide(
        rosHost=args.ros_host,
        statePort=args.state_port,
        commandPort=args.command_port,
    )

    command = None
    commandTime = 0.0
    stateSeq = 0
    imuSeq = 0
    imuPeriod = 1.0 / max(args.imu_rate, 1.0)
    nextImuTime = 0.0
    prevImuTime = None
    prevImuComPosition = None
    prevImuComVelocity = None
    visionTarget = None

    def applyAction():
        nonlocal command, commandTime, stateSeq, settling
        nonlocal imuSeq, nextImuTime, prevImuTime, prevImuComPosition, prevImuComVelocity
        if settling:
            basePose = torch.tensor(
                [[0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]],
                device=robot.device, dtype=torch.float32)
            robot.write_root_pose_to_sim(basePose)
            robot.write_root_velocity_to_sim(
                torch.zeros(1, 6, device=robot.device, dtype=torch.float32))
            robot.set_joint_position_target(homeJoint, joint_ids=armJoints)
            robot.set_joint_position_target(homeGripper, joint_ids=gripperJoints)
            robot.permanent_wrench_composer.reset()
            robot.write_data_to_sim()
            return

        now = time.monotonic()
        incoming = side.pollCommand()
        if incoming is not None:
            command = incoming
            commandTime = now

        armHold = robot.data.joint_pos[0, armJoints].cpu().tolist()
        if command is None or now - commandTime > args.command_timeout:
            command = {
                "force": [0.0, 0.0, args.mass * 9.81],
                "torque": [0.0, 0.0, 0.0],
                "joint": armHold,
                "gripper": 1.0,
            }

        baseState = robot.data.body_link_state_w[0, baseLinkIdx]
        baseQuatXyzw = baseState[3:7].cpu().tolist()
        baseQuatWxyz = [
            baseQuatXyzw[3], baseQuatXyzw[0], baseQuatXyzw[1], baseQuatXyzw[2]]
        rotation = quatToMatrix(baseQuatWxyz)
        forceWorld = np.asarray(command["force"], dtype=np.float64)
        torqueCommand = np.asarray(command["torque"], dtype=np.float64)

        armTargets = torch.tensor(
            [command["joint"]], device=robot.device, dtype=torch.float32)
        gripperAction = torch.tensor(
            [[2.0 * float(command["gripper"]) - 1.0]],
            device=robot.device, dtype=torch.float32,
        )
        gripperTargets = robot_io.compute_gripper_targets(gripperAction)
        masses = robot.data.body_mass.torch[0]
        coms = robot.data.body_com_pos_w[0]
        systemComWorld = (masses[:, None] * coms).sum(dim=0) / masses.sum()
        composer = robot.permanent_wrench_composer
        composer.reset()
        composer.add_forces_and_torques_index(
            forces=torch.tensor(
                forceWorld, device=robot.device, dtype=torch.float32).reshape(1, 1, 3),
            positions=systemComWorld.reshape(1, 1, 3),
            body_ids=[controlBodyIdx],
            env_ids=[0],
            is_global=True,
        )
        composer.add_forces_and_torques_index(
            torques=torch.tensor(
                torqueCommand, device=robot.device, dtype=torch.float32).reshape(1, 1, 3),
            body_ids=[controlBodyIdx],
            env_ids=[0],
            is_global=False,
        )
        robot.set_joint_position_target(armTargets, joint_ids=armJoints)
        robot.set_joint_position_target(gripperTargets, joint_ids=gripperJoints)
        robot.write_data_to_sim()

        state = robot.data.body_link_state_w[0, baseLinkIdx]
        stateQuatXyzw = state[3:7].cpu().tolist()
        stateQuat = [stateQuatXyzw[3], stateQuatXyzw[0], stateQuatXyzw[1], stateQuatXyzw[2]]
        angularVelBody = (
            rotation.T @ np.asarray(state[10:13].cpu().tolist(), dtype=np.float64)).tolist()
        objectPose = None
        if visionTarget is not None:
            objectPose = {
                "position": visionTarget["position"],
                "orientation": visionTarget["orientation"],
                "frame": "world",
            }
        elif not visionMode:
            goal = AmbenchGoal.compute(
                env_unwrapped, args.task, args.goal_offset, args.goal_frame)
            objectPose = {
                "position": goal["position"],
                "orientation": goal["orientation"],
                "frame": args.goal_frame,
            }
        stateSeq += 1
        simStamp = float(env_unwrapped.common_step_counter) * float(env_unwrapped.step_dt)
        side.sendState(
            stamp=simStamp,
            position=state[0:3].cpu().tolist(),
            orientation=stateQuat,
            linearVelocity=state[7:10].cpu().tolist(),
            angularVelocity=angularVelBody,
            jointPosition=robot.data.joint_pos[0, stateJoints].cpu().tolist(),
            jointVelocity=robot.data.joint_vel[0, stateJoints].cpu().tolist(),
            gripper=float(robot.data.joint_pos[0, gripperJoints].mean().item()),
            objectPose=objectPose,
            seq=stateSeq,
        )
        if args.imu_rate > 0.0 and simStamp + 1e-9 >= nextImuTime:
            bodyMasses = robot.data.body_mass.torch[0].detach().cpu().numpy()
            bodyComs = proxyToNumpy(robot.data.body_com_pos_w[0])
            massTotal = max(float(bodyMasses.sum()), 1e-9)
            comWorld = (bodyMasses[:, None] * bodyComs).sum(axis=0) / massTotal
            bodyLinVel = None
            bodyLinVelData = getattr(robot.data, "body_lin_vel_w", None)
            if bodyLinVelData is not None:
                candidate = proxyToNumpy(bodyLinVelData[0])
                if candidate.shape == bodyComs.shape:
                    bodyLinVel = candidate
            if bodyLinVel is not None:
                comVelocity = (bodyMasses[:, None] * bodyLinVel).sum(axis=0) / massTotal
            elif prevImuComPosition is not None and prevImuTime is not None:
                span = max(simStamp - prevImuTime, 1e-9)
                comVelocity = (comWorld - prevImuComPosition) / span
            else:
                comVelocity = np.zeros(3)
            if prevImuComVelocity is None or prevImuTime is None:
                accelWorld = np.zeros(3)
            else:
                span = max(simStamp - prevImuTime, 1e-9)
                accelWorld = (comVelocity - prevImuComVelocity) / span
            prevImuTime = simStamp
            prevImuComPosition = comWorld
            prevImuComVelocity = comVelocity
            accelBody = rotation.T @ (accelWorld - np.array([0.0, 0.0, -9.81]))
            imuSeq += 1
            side.sendImu(simStamp, accelBody, angularVelBody, imuSeq)
            nextImuTime += imuPeriod
        status = readTaskStatus(env_unwrapped, taskKey)
        side.sendTaskStatus(stamp=simStamp, seq=stateSeq, **status)
    def ignoreActions(actions):
        return None

    env_unwrapped._pre_physics_step = ignoreActions
    env_unwrapped._apply_action = applyAction
    action = torch.zeros(env.action_space.shape, device=env_unwrapped.device)

    try:
        with torch.inference_mode():
            for _ in range(10):
                env.step(action)
            if visionMode:
                for _ in range(30):
                    env.step(action)
                    visionTarget = captureVisionTarget(env_unwrapped, taskKey)
                    if visionTarget is not None:
                        break
                if visionTarget is None:
                    raise RuntimeError("vision target detection failed")
                env_unwrapped.base_camera.cfg.update_period = 1.0e9
                env_unwrapped.render_enabled = False
                env_unwrapped.sim.set_setting("/isaaclab/render/rtx_sensors", False)
                print("AM_BENCH_VISION_TARGET position=%s orientation=%s "
                      "wall_normal=%s fit=%s pixels=%d components=%d" % (
                          [round(float(v), 4) for v in visionTarget["position"]],
                          [round(float(v), 4) for v in visionTarget["orientation"]],
                          [round(float(v), 4) for v in visionTarget["wallNormal"]],
                          visionTarget.get("fit"), visionTarget.get("objectPixels", 0),
                          visionTarget.get("componentCount", 0)), flush=True)
        settling = False
        print("AM_BENCH_READY baseLinkIdx=%d armJoints=%s gripperJoints=%s" % (
            baseLinkIdx, armJoints, gripperJoints), flush=True)
        while simulation_app.is_running():
            with torch.inference_mode():
                env.step(action)
    finally:
        side.close()
        env.close()
        simulation_app.close()


if __name__ == "__main__":
    main()
