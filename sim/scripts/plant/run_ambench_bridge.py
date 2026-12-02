#!/usr/bin/env python3

"""Isaac Lab / AM-Bench plant adapter for the ARC grasp stack.

Run this inside the Isaac Lab Python environment. It exposes the UA-Quad plant
over UDP and applies the force/torque/joint command produced by grasp_node.
"""

import argparse
import os
import sys
import time

import numpy as np

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="AM-Bench UA-Quad UDP plant bridge")
parser.add_argument("--task", type=str, default="PressButton-Am-UAQuad-Abs-PID-Direct-v0")
parser.add_argument("--num_envs", type=int, default=1)
parser.add_argument("--state_port", type=int, default=46000)
parser.add_argument("--command_port", type=int, default=46001)
parser.add_argument("--ros_host", type=str, default="127.0.0.1")
parser.add_argument("--mass", type=float, default=4.3)
parser.add_argument("--command_timeout", type=float, default=0.2)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
args.enable_cameras = False
app_launcher = AppLauncher(args)
simulation_app = app_launcher.app

import gymnasium as gym
import torch
import isaaclab_tasks  # noqa: F401
import ambench.tasks  # noqa: F401
from isaaclab_tasks.utils import parse_env_cfg

from ambench.robots.robot_io import RobotCommand

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from udp.isaac_uam_side import IsaacUamSide


def quatToMatrix(quat):
    w, x, y, z = quat
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def main():
    env_cfg = parse_env_cfg(args.task, device=args.device, num_envs=args.num_envs, use_fabric=True)
    env = gym.make(args.task, cfg=env_cfg)
    env_unwrapped = env.unwrapped
    robot = env_unwrapped.robot
    robot_io = env_unwrapped.robot_io
    env.reset()

    side = IsaacUamSide(
        rosHost=args.ros_host,
        statePort=args.state_port,
        commandPort=args.command_port,
    )

    command = None
    commandTime = 0.0

    def applyAction():
        nonlocal command, commandTime
        now = time.monotonic()
        incoming = side.pollCommand()
        if incoming is not None:
            command = incoming
            commandTime = now

        if command is None or now - commandTime > args.command_timeout:
            command = {
                "force": [0.0, 0.0, args.mass * 9.81],
                "torque": [0.0, 0.0, 0.0],
                "joint": robot.data.joint_pos[0, robot_io.arm_joint_ids].cpu().tolist(),
                "gripper": 1.0,
            }

        baseState = robot.data.body_link_state_w[0, robot_io.base_link_idx]
        rotation = quatToMatrix(baseState[3:7].cpu().tolist())
        forceWorld = np.asarray(command["force"], dtype=np.float64)
        forceBody = rotation.T @ forceWorld

        armTargets = torch.tensor(
            [command["joint"]], device=robot.device, dtype=torch.float32)
        gripperAction = torch.tensor(
            [[2.0 * float(command["gripper"]) - 1.0]],
            device=robot.device,
            dtype=torch.float32,
        )
        gripperTargets = robot_io.compute_gripper_targets(gripperAction)
        robot_io.apply(RobotCommand(
            force_b=torch.tensor([forceBody], device=robot.device, dtype=torch.float32),
            torque_b=torch.tensor([command["torque"]], device=robot.device, dtype=torch.float32),
            arm_position_targets=armTargets,
            gripper_position_targets=gripperTargets,
        ))

        state = robot.data.body_link_state_w[0, robot_io.base_link_idx]
        stateQuatXyzw = state[3:7].cpu().tolist()
        stateQuat = [stateQuatXyzw[3], stateQuatXyzw[0], stateQuatXyzw[1], stateQuatXyzw[2]]
        side.sendState(
            stamp=float(env_unwrapped.common_step_counter) * float(env_unwrapped.step_dt),
            position=state[0:3].cpu().tolist(),
            orientation=stateQuat,
            linearVelocity=state[7:10].cpu().tolist(),
            angularVelocity=state[10:13].cpu().tolist(),
            jointPosition=robot.data.joint_pos[0, robot_io.arm_joint_ids].cpu().tolist(),
            jointVelocity=robot.data.joint_vel[0, robot_io.arm_joint_ids].cpu().tolist(),
            gripper=float(robot.data.joint_pos[0, robot_io.gripper_joint_ids].mean().item()),
        )

    env_unwrapped._apply_action = applyAction
    action = torch.zeros(env.action_space.shape, device=env_unwrapped.device)

    try:
        while simulation_app.is_running():
            with torch.inference_mode():
                env.step(action)
    finally:
        side.close()
        env.close()
        simulation_app.close()


if __name__ == "__main__":
    main()
