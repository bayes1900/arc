import os
import re
import signal
import subprocess
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def cleanupStaleExperiment():
    # 清理上一次实验遗留的进程；排除当前 launch 及其祖先，避免自杀。
    excludePids = set()
    pid = os.getpid()
    while pid > 1:
        excludePids.add(pid)
        try:
            with open(f"/proc/{pid}/stat", "r") as handle:
                fields = handle.read().split()
            pid = int(fields[3])
        except (OSError, ValueError, IndexError):
            break

    psOutput = subprocess.run(
        ["ps", "-eo", "pid=,comm=,args="],
        capture_output=True, text=True).stdout
    killed = 0
    for line in psOutput.splitlines():
        parts = line.strip().split(None, 2)
        if len(parts) < 2:
            continue
        try:
            processPid = int(parts[0])
        except ValueError:
            continue
        comm = parts[1]
        args = parts[2] if len(parts) > 2 else ""
        if processPid in excludePids:
            continue
        isLaunch = comm == "ros2" and "isaac_grasp.launch.py" in args
        isBridge = comm.startswith("isaac_uam_bridg") or comm.startswith("isaac_ros_targe")
        isGraspNode = comm == "grasp_node"
        isPlantOrProbe = comm.startswith("python") and (
            "run_ua_quad_plant.py" in args or "grasp_probe.py" in args)
        if not (isLaunch or isBridge or isGraspNode or isPlantOrProbe):
            continue
        try:
            os.kill(processPid, signal.SIGKILL)
            killed += 1
            print(
                f"[grasp-cleanup] killed pid={processPid} comm={comm} args={args[:100]}",
                flush=True)
        except ProcessLookupError:
            pass

    subprocess.run("rm -f /dev/shm/sem.fastrtps_*", shell=True)
    try:
        subprocess.run(["ros2", "daemon", "stop"], timeout=5, capture_output=True)
    except (subprocess.TimeoutExpired, OSError):
        pass

    # UDP 端口还有残留占用时，按 ss 的 pid 再补一次。
    deadline = time.time() + 5.0
    while time.time() < deadline:
        ssOutput = subprocess.run(
            ["ss", "-lunp"], capture_output=True, text=True).stdout
        busyLines = [
            line for line in ssOutput.splitlines()
            if ":46000 " in line or ":46001 " in line
        ]
        if not busyLines:
            break
        for line in busyLines:
            match = re.search(r"pid=(\d+)", line)
            if match is None:
                continue
            processPid = int(match.group(1))
            if processPid in excludePids:
                continue
            try:
                os.kill(processPid, signal.SIGKILL)
                killed += 1
                print(
                    f"[grasp-cleanup] killed port owner pid={processPid}",
                    flush=True)
            except ProcessLookupError:
                pass
        time.sleep(0.2)
    print(f"[grasp-cleanup] done, killed={killed}", flush=True)


def generate_launch_description():
    cleanupStaleExperiment()

    configFile = LaunchConfiguration('config')
    useSimTime = LaunchConfiguration('use_sim_time')
    statePort = LaunchConfiguration('state_port')
    commandPort = LaunchConfiguration('command_port')
    isaacHost = LaunchConfiguration('isaac_host')
    commandSource = LaunchConfiguration('command_source')
    mpcBackend = LaunchConfiguration('mpc_backend')

    defaultConfig = PathJoinSubstitution([
        FindPackageShare('arc_bringup'), 'config', 'grasp.yaml'
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'config',
            default_value=defaultConfig,
            description='Grasp node parameter file'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock'
        ),
        DeclareLaunchArgument('state_port', default_value='46000'),
        DeclareLaunchArgument('command_port', default_value='46001'),
        DeclareLaunchArgument('isaac_host', default_value='127.0.0.1'),
        DeclareLaunchArgument(
            'command_source',
            default_value='attitude',
            description='Bridge command source: attitude or wrench'
        ),
        DeclareLaunchArgument(
            'mpc_backend',
            default_value='underact',
            description='MPC backend: fullyact or underact'
        ),
        DeclareLaunchArgument(
            'target_bridge',
            default_value='true',
            description='Forward Isaac object detections to perception/object_pose'
        ),
        Node(
            package='arc_sim',
            executable='isaac_uam_bridge.py',
            name='isaac_uam_bridge',
            output='screen',
            parameters=[{
                'state_port': ParameterValue(statePort, value_type=int),
                'command_port': ParameterValue(commandPort, value_type=int),
                'isaac_host': isaacHost,
                'command_source': commandSource,
                'use_sim_time': ParameterValue(useSimTime, value_type=bool),
            }],
        ),
        Node(
            package='arc_sim',
            executable='isaac_ros_target_bridge.py',
            name='target_pose_bridge',
            output='screen',
            condition=IfCondition(LaunchConfiguration('target_bridge')),
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare('arc_bringup'), 'config', 'perception.yaml'
                ])
            ],
        ),
        Node(
            package='arc_sim',
            executable='grasp_node',
            name='grasp_node',
            output='screen',
            parameters=[configFile, {
                'mpc_backend': mpcBackend,
                'use_sim_time': ParameterValue(useSimTime, value_type=bool),
            }],
        ),
    ])
