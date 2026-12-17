import os
import re
import signal
import subprocess
import time

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    TimerAction,
)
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
            "run_ua_quad_plant.py" in args or "run_ambench_bridge.py" in args
            or "grasp_probe.py" in args)
        isPx4Bridge = "px4_alloc_bridge" in args
        isPx4Agent = comm.startswith("MicroXRCEAgent")
        isPx4 = comm == "px4" and "etc/init.d-posix/rcS" in args
        if not (isLaunch or isBridge or isGraspNode or isPlantOrProbe
                or isPx4Bridge or isPx4Agent or isPx4):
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


def launchLio(context):
    if context.launch_configurations.get('odom_source', 'truth') != 'lio':
        return []
    rawPose = context.launch_configurations.get('lio_initial_pose', '')
    values = [float(value) for value in rawPose.split(',') if value.strip()]
    useSimTime = context.launch_configurations.get('use_sim_time', 'false')
    parameters = {
        'config_file': context.launch_configurations['lio_config'],
        'lidar_topic': '/sensor/lidar_1',
        'imu_topic': '/sensor/imu_1',
        'world_frame': 'world',
        'body_frame': 'base_link',
        'publish_tf': context.launch_configurations.get(
            'lio_publish_tf', 'true').lower() == 'true',
        'velocity_filter_alpha': float(context.launch_configurations.get(
            'lio_velocity_filter_alpha', '1.0')),
        'velocity_filter_degraded_alpha': float(
            context.launch_configurations.get(
                'lio_velocity_filter_degraded_alpha', '0.0')),
        'degraded_effective_points': int(context.launch_configurations.get(
            'lio_degraded_effective_points', '0')),
        'degraded_match_residual': float(context.launch_configurations.get(
            'lio_degraded_match_residual', '1e9')),
        'publish_cloud': True,
        'use_sim_time': useSimTime.lower() == 'true',
    }
    if len(values) >= 3:
        parameters['initial_pose'] = values
    return [Node(
        package='arc_sim',
        executable='lio_node',
        name='lio_node',
        output='screen',
        parameters=[parameters],
        remappings=[
            ('odom', context.launch_configurations['lio_odom_topic']),
            ('status', '/lio/status'),
        ],
    )]


def generate_launch_description():
    cleanupStaleExperiment()

    configFile = LaunchConfiguration('config')
    useSimTime = LaunchConfiguration('use_sim_time')
    statePort = LaunchConfiguration('state_port')
    commandPort = LaunchConfiguration('command_port')
    isaacHost = LaunchConfiguration('isaac_host')
    commandSource = LaunchConfiguration('command_source')
    mpcBackend = LaunchConfiguration('mpc_backend')
    usePx4 = LaunchConfiguration('use_px4')
    px4SetpointPort = LaunchConfiguration('px4_setpoint_port')
    px4PublishRate = LaunchConfiguration('px4_publish_rate')
    publishOdom = LaunchConfiguration('publish_odom')
    publishSensors = LaunchConfiguration('publish_sensors')
    truthOdomTopic = LaunchConfiguration('truth_odom_topic')
    lidarDropStart = LaunchConfiguration('sensor_drop_lidar_start')
    lidarDropDuration = LaunchConfiguration('sensor_drop_lidar_duration')
    imuDropStart = LaunchConfiguration('sensor_drop_imu_start')
    imuDropDuration = LaunchConfiguration('sensor_drop_imu_duration')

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
        DeclareLaunchArgument('detection_delay', default_value='0.0'),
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
            'use_px4',
            default_value='false',
            description='Start MicroXRCEAgent and the PX4 allocation bridge'
        ),
        DeclareLaunchArgument(
            'px4_setpoint_port',
            default_value='45670',
            description='UDP port for normalized wrench setpoints'
        ),
        DeclareLaunchArgument(
            'px4_publish_rate',
            default_value='100.0',
            description='PX4 setpoint publish rate'
        ),
        DeclareLaunchArgument(
            'px4_agent_port',
            default_value='8888',
            description='MicroXRCEAgent UDP port'
        ),
        DeclareLaunchArgument(
            'target_bridge',
            default_value='true',
            description='Forward Isaac object detections to perception/object_pose'
        ),
        DeclareLaunchArgument(
            'target_frame',
            default_value='base_link',
            description='Frame expected by target_pose_bridge'
        ),
        DeclareLaunchArgument(
            'task_type',
            default_value='grasp',
            description='Task skill sequence: grasp, press_button, pull_lever, push_slider'
        ),
        DeclareLaunchArgument(
            'odom_source',
            default_value='truth',
            description='Odometry source feeding odom_world: truth or lio'
        ),
        DeclareLaunchArgument(
            'publish_odom',
            default_value='true',
            description='Publish the plant ground-truth odometry and TF'
        ),
        DeclareLaunchArgument(
            'publish_sensors',
            default_value='true',
            description='Publish LiDAR/IMU sensor streams from the plant'
        ),
        DeclareLaunchArgument(
            'lio_config',
            default_value=PathJoinSubstitution([
                FindPackageShare('arc_bringup'), 'config', 'lio_grasp.yaml'
            ]),
            description='LIO parameter file'
        ),
        DeclareLaunchArgument(
            'lio_initial_pose',
            default_value='',
            description='LIO initial pose: x,y,z[,roll,pitch,yaw]'
        ),
        DeclareLaunchArgument(
            'lio_odom_topic',
            default_value='odom_world',
            description='LIO odometry output topic'
        ),
        DeclareLaunchArgument(
            'lio_publish_tf',
            default_value='true',
            description='Broadcast the LIO world -> base transform'
        ),
        DeclareLaunchArgument(
            'lio_velocity_filter_alpha',
            default_value='1.0',
            description='LIO linear twist low-pass alpha (1.0 disables)'
        ),
        DeclareLaunchArgument(
            'lio_velocity_filter_degraded_alpha',
            default_value='0.0',
            description='LIO linear twist alpha while scan matching is degraded'
        ),
        DeclareLaunchArgument(
            'lio_degraded_effective_points',
            default_value='0',
            description='Effective scan points below which LIO is degraded'
        ),
        DeclareLaunchArgument(
            'lio_degraded_match_residual',
            default_value='1e9',
            description='Mean scan residual above which LIO is degraded'
        ),
        DeclareLaunchArgument(
            'grasp_lio_status_topic',
            default_value='',
            description='LIO health topic consumed by the grasp safety monitor'
        ),
        DeclareLaunchArgument(
            'done_mpc_hold',
            default_value='false',
            description='Keep running MPC hold after the mission reaches DONE'
        ),
        DeclareLaunchArgument(
            'truth_odom_topic',
            default_value='',
            description='Optional extra ground-truth odometry topic'
        ),
        DeclareLaunchArgument(
            'sensor_drop_lidar_start',
            default_value='-1.0',
            description='Sim time to start dropping LiDAR frames'
        ),
        DeclareLaunchArgument(
            'sensor_drop_lidar_duration',
            default_value='0.0',
            description='Seconds of LiDAR frame loss'
        ),
        DeclareLaunchArgument(
            'sensor_drop_imu_start',
            default_value='-1.0',
            description='Sim time to start dropping IMU samples'
        ),
        DeclareLaunchArgument(
            'sensor_drop_imu_duration',
            default_value='0.0',
            description='Seconds of IMU loss'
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
                'use_sim_time': False,
                'publish_sim_stamp': ParameterValue(useSimTime, value_type=bool),
                'publish_odom': ParameterValue(publishOdom, value_type=bool),
                'publish_sensors': ParameterValue(publishSensors, value_type=bool),
                'truth_odom_topic': truthOdomTopic,
                'lidar_drop_start': ParameterValue(
                    lidarDropStart, value_type=float),
                'lidar_drop_duration': ParameterValue(
                    lidarDropDuration, value_type=float),
                'imu_drop_start': ParameterValue(
                    imuDropStart, value_type=float),
                'imu_drop_duration': ParameterValue(
                    imuDropDuration, value_type=float),
            }],
        ),
        OpaqueFunction(function=launchLio),
        Node(
            package='arc_sim',
            executable='isaac_ros_target_bridge.py',
            name='target_pose_bridge',
            output='screen',
            condition=IfCondition(LaunchConfiguration('target_bridge')),
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare('arc_bringup'), 'config', 'perception.yaml'
                ]),
                {'use_sim_time': ParameterValue(useSimTime, value_type=bool),
                 'target_frame': LaunchConfiguration('target_frame'),
                 'detection_delay': ParameterValue(
                     LaunchConfiguration('detection_delay'),
                     value_type=float)},
            ],
        ),
        ExecuteProcess(
            cmd=['MicroXRCEAgent', 'udp4', '-p', LaunchConfiguration('px4_agent_port')],
            condition=IfCondition(usePx4),
            output='screen',
        ),
        TimerAction(
            period=30.0,
            actions=[
                Node(
                    package='arc_sim',
                    executable='px4_alloc_bridge.py',
                    name='px4_alloc_bridge',
                    output='screen',
                    condition=IfCondition(usePx4),
                    parameters=[{
                        'setpointPort': ParameterValue(px4SetpointPort, value_type=int),
                        'recvHost': '127.0.0.1',
                        'publishRate': ParameterValue(px4PublishRate, value_type=float),
                        'poseTopic': '/fmu/out/vehicle_attitude',
                    }],
                ),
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
                'done_mpc_hold': ParameterValue(
                    LaunchConfiguration('done_mpc_hold'), value_type=bool),
                'lio_status_topic': LaunchConfiguration('grasp_lio_status_topic'),
                'task_type': LaunchConfiguration('task_type'),
            }],
        ),
    ])
