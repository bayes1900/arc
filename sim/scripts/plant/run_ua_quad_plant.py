#!/usr/bin/env python3

"""Standalone Isaac Lab plant for the AM-Bench UA-Quad asset.

Loads the quad-scorpion USD directly, applies the UDP wrench/joint command,
and streams base/arm state to isaac_uam_bridge.py. Grasping is contact-only:
the object is never attached to the tool.
"""

import argparse
import math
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
parser.add_argument(
    "--base-pos", type=float, nargs=3, default=None,
    help="initial base position in world; held during arm settling")
parser.add_argument("--command_timeout", type=float, default=0.2)
parser.add_argument("--stabilize", action="store_true", default=False)
parser.add_argument("--no-stabilize", dest="stabilize", action="store_false")
parser.add_argument("--kR", type=float, default=10.0)
parser.add_argument("--kD", type=float, default=3.0)
parser.add_argument("--ki", type=float, default=2.0)
parser.add_argument("--integral_limit", type=float, default=2.0)
parser.add_argument("--torque_limit", type=float, default=10.0)
parser.add_argument("--altitude-hold", action="store_true", default=False)
parser.add_argument("--no-altitude-hold", dest="altitude_hold", action="store_false")
parser.add_argument("--target_z", type=float, default=1.0)
parser.add_argument("--kZ", type=float, default=4.0)
parser.add_argument("--kDZ", type=float, default=2.0)
parser.add_argument("--use-command-torque", action="store_true", default=True)
parser.add_argument("--test-torque", type=float, default=0.0)
parser.add_argument("--test-torque-y", type=float, default=0.0)
parser.add_argument("--test-torque-z", type=float, default=0.0)
parser.add_argument("--disturbance-force", type=float, nargs=3,
                    default=[0.0, 0.0, 0.0])
parser.add_argument("--disturbance-torque", type=float, nargs=3,
                    default=[0.0, 0.0, 0.0])
parser.add_argument("--disturbance-start", type=float, default=0.0)
parser.add_argument("--disturbance-duration", type=float, default=0.0)
parser.add_argument("--disturbance-mode",
                    choices=["constant", "step", "sine"], default="constant")
parser.add_argument("--disturbance-sine-hz", type=float, default=0.5)
parser.add_argument("--lock-attitude", action="store_true", default=False)
parser.add_argument("--no-lock-attitude", dest="lock_attitude", action="store_false")
parser.add_argument("--lock-base", action="store_true", default=False)
parser.add_argument("--no-object", action="store_true", default=False)
parser.add_argument("--no-table", action="store_true", default=False)
parser.add_argument(
    "--scene-usd", type=str, default="",
    help="optional static environment USD (e.g. amg warehouse scene)")
parser.add_argument(
    "--workspace-x", type=float, default=0.596,
    help="world x of the grasp workspace origin (base x)")
parser.add_argument(
    "--workspace-y", type=float, default=-0.011,
    help="world y of the grasp workspace origin (base y)")
parser.add_argument("--lidar", action="store_true", default=False,
                    help="enable the MultiMeshRayCaster LiDAR and sensor UDP stream")
parser.add_argument("--lidar-preset", choices=["fast", "balanced", "high", "grasp"],
                    default="fast")
parser.add_argument("--sensor-port", type=int, default=46002)
parser.add_argument("--imu-rate", type=float, default=100.0)
parser.add_argument("--seed", type=int, default=0)
parser.add_argument("--cycle-grasp", action="store_true", default=False)
parser.add_argument(
    "--arm-swing", type=float, default=0.0,
    help="test hook: oscillate arm pitch at this amplitude (rad)")
parser.add_argument(
    "--lidar-near-debug", action="store_true", default=False,
    help="print near-range LiDAR point counts")
parser.add_argument("--gripper-ramp", type=float, default=0.01)
parser.add_argument("--px4", action="store_true", default=False,
                    help="route wrench through a live PX4 allocator over uXRCE-DDS")
parser.add_argument("--px4-local", action="store_true", default=False,
                    help="route wrench through a local Px4Allocation replica only")
parser.add_argument("--vehicle", type=str, default="")
parser.add_argument("--px4-setpoint-port", type=int, default=45670)
parser.add_argument("--px4-motor-port", type=int, default=45671)
parser.add_argument("--px4-motor-timeout", type=float, default=0.01)
parser.add_argument(
    "--px4-build-dir",
    type=str,
    default="/sandbox/ame/workspace/drone/PX4-Autopilot/build/px4_sitl_default")
parser.add_argument("--px4-airframe", type=str, default="none_quad_scorpion")
parser.add_argument("--px4-hil-port", type=int, default=4560)
parser.add_argument("--px4-gcs-port", type=int, default=14550)
parser.add_argument("--px4-arm-delay", type=float, default=3.0)
parser.add_argument(
    "--hold-until-px4", action="store_true", default=False,
    help="hold the base at its initial pose until PX4 enters offboard; "
         "required for HIL because the aircraft starts airborne")
parser.add_argument(
    "--no-hold-until-px4", dest="hold_until_px4", action="store_false")
parser.add_argument("--px4-autolaunch", action="store_true", default=True)
parser.add_argument(
    "--no-px4-autolaunch", dest="px4_autolaunch", action="store_false")
parser.add_argument("--px4-log", type=str, default="/tmp/px4_hil.log")
parser.add_argument("--rotor-tau", type=float, default=0.02)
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
from udp.px4_udp_transport import UdpPx4Transport
from common.px4_transform import FrameConvention
from common.vehicle import VehicleConfig
from px4_hil_bridge import Px4HilBridge

OBJECT_POS = (0.7, -0.0111, 0.743)
TABLE_TOP = 0.693
LIDAR_PRESETS = {
    "fast": {"channels": 8, "horizontalRes": 6.0, "maxDistance": 8.0, "fps": 2.0},
    "balanced": {"channels": 16, "horizontalRes": 2.0, "maxDistance": 12.0, "fps": 5.0},
    "high": {"channels": 32, "horizontalRes": 1.0, "maxDistance": 40.0, "fps": 10.0},
    # Downward-biased pattern for table-top grasp scenes; the Livox-style
    # (-7, 52) pattern only sees the ground beyond the preset max distance.
    "grasp": {
        "channels": 16,
        "horizontalRes": 3.0,
        "maxDistance": 5.0,
        "fps": 5.0,
        "verticalFov": (-80.0, 25.0),
    },
}
DEFAULT_USD = (
    "/sandbox/ame/workspace/drone/playground/ambench/"
    "source/ambench/ambench/assets/robots/quad_scorpion_finger_tip.usd"
)
DEFAULT_VEHICLE = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.realpath(__file__))))),
    "bringup", "config", "vehicle.yaml")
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


class PlantHilState:
    def __init__(self, robot, device):
        self.robot = robot
        self.device = device

    def getBasePose(self):
        position = self.robot.data.root_pos_w[0].cpu().numpy()
        quat = quatXyzwToWxyz(
            self.robot.data.root_quat_w[0].cpu().tolist())
        return position, np.asarray(quat)

    def getBaseVelocity(self):
        linearWorld = self.robot.data.root_lin_vel_w[0].cpu().numpy()
        quat = quatXyzwToWxyz(
            self.robot.data.root_quat_w[0].cpu().tolist())
        linearBody = quatToMatrix(quat).T @ linearWorld
        angularBody = self.robot.data.root_link_ang_vel_b[0].cpu().numpy()
        return linearWorld, linearBody, angularBody


def buildRobotCfg(usdPath, basePos=(0.0, 0.0, 1.0)):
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
            pos=tuple(basePos),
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


def installMeshBvh():
    # The merged warehouse mesh has ~19M faces; Warp's default LBVH makes ray
    # queries pathological. CUB-accelerated construction keeps them sub-ms.
    import warp as wp

    import isaaclab.sensors.ray_caster.base_multi_mesh_ray_caster as multiMeshModule

    def convert(points, indices, device):
        pointsWp = wp.array(points.astype(np.float32), dtype=wp.vec3, device=device)
        indicesWp = wp.array(indices.astype(np.int32).flatten(), dtype=wp.int32, device=device)
        try:
            return wp.Mesh(points=pointsWp, indices=indicesWp, bvh_constructor="cubql")
        except Exception:
            return wp.Mesh(points=pointsWp, indices=indicesWp)

    multiMeshModule.convert_to_warp_mesh = convert


def buildLidarSensor(presetName, meshPrimPaths):
    from isaaclab.sensors import MultiMeshRayCaster, MultiMeshRayCasterCfg, patterns

    installMeshBvh()
    preset = LIDAR_PRESETS[presetName]
    pattern = patterns.LidarPatternCfg(
        channels=preset["channels"],
        vertical_fov_range=tuple(preset.get("verticalFov", (-7.0, 52.0))),
        horizontal_fov_range=(-180.0, 180.0),
        horizontal_res=preset["horizontalRes"],
    )
    lidarCfg = MultiMeshRayCasterCfg(
        prim_path="/World/Robot/base_link",
        update_period=1.0 / preset["fps"],
        mesh_prim_paths=meshPrimPaths,
        pattern_cfg=pattern,
        max_distance=preset["maxDistance"],
        ray_alignment="base",
        offset=MultiMeshRayCasterCfg.OffsetCfg(pos=(0.0, 0.0, 0.0)),
    )
    return MultiMeshRayCaster(lidarCfg)


def lidarPointsBody(lidar, simTime=0.0):
    hits = lidar.data.ray_hits_w.torch[0].detach().cpu().numpy()
    origin = lidar.data.pos_w.torch[0].detach().cpu().numpy()
    quat = lidar.data.quat_w.torch[0].detach().cpu().numpy()
    rotation = quatToMatrix([quat[3], quat[0], quat[1], quat[2]])
    valid = np.isfinite(hits).all(axis=1)
    local = (hits[valid] - origin) @ rotation
    if args.lidar_near_debug and local.shape[0] > 0:
        radius = np.linalg.norm(local, axis=1)
        print("LIDAR_NEAR t=%.3f total=%d near08=%d near04=%d min=%.3f" % (
            simTime, local.shape[0],
            int(np.count_nonzero(radius < 0.8)),
            int(np.count_nonzero(radius < 0.4)),
            float(radius.min())), flush=True)
    # RayCaster scans are instantaneous; a 1 ms span keeps LIO's scan end
    # time aligned with the measurement instead of one full scan period late.
    meta = np.empty((local.shape[0], 2))
    meta[:, 0] = 0.0
    meta[:, 1] = 0.001
    return np.hstack([local, meta])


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


def seedSimulation(seed):
    import random
    random.seed(seed)
    np.random.seed(seed % (2 ** 32))
    torch.manual_seed(seed)
    try:
        from isaaclab.utils.seed import configure_seed
        configure_seed(seed)
    except ImportError:
        pass


def main():
    seedSimulation(args.seed)
    usdPath = args.usd or DEFAULT_USD
    workspaceX = float(args.workspace_x)
    workspaceY = float(args.workspace_y)
    objectPos = (workspaceX + (OBJECT_POS[0] - 0.596),
                 workspaceY + (OBJECT_POS[1] + 0.011), OBJECT_POS[2])
    simCfg = SimulationCfg(dt=0.005, device=args.device, gravity=(0.0, 0.0, -9.81))
    with launch_simulation(simCfg, args):
        sim = SimulationContext(simCfg)
        if args.scene_usd:
            sceneCfg = sim_utils.UsdFileCfg(usd_path=args.scene_usd)
            sceneCfg.func("/World/Warehouse", sceneCfg)
        groundCfg = sim_utils.CuboidCfg(
            size=(12.0, 12.0, 0.1),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.3, 0.3, 0.3)),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(collision_enabled=True),
        )
        groundCfg.func("/World/Ground", groundCfg,
                       translation=(workspaceX, workspaceY, -0.05))
        lightCfg = sim_utils.DomeLightCfg(intensity=1500.0, color=(1.0, 1.0, 1.0))
        lightCfg.func("/World/Light", lightCfg)

        object = None
        if not args.no_object:
            object = RigidObject(RigidObjectCfg(
                prim_path="/World/Object",
                spawn=buildObjectSpawnCfg(),
                init_state=RigidObjectCfg.InitialStateCfg(pos=objectPos),
            ))
        if not args.no_table:
            tableCfg = sim_utils.CuboidCfg(
                size=(0.16, 0.16, 0.05),
                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.4, 0.4, 0.45)),
                collision_props=sim_utils.UsdPhysicsCollisionCfg(collision_enabled=True),
            )
            tableCfg.func(
                "/World/Table", tableCfg,
                translation=(objectPos[0], objectPos[1], TABLE_TOP - 0.025))
        basePos = tuple(args.base_pos) if args.base_pos is not None else (
            workspaceX, workspaceY, 1.146)
        robot = Articulation(buildRobotCfg(usdPath, basePos))
        lidar = None
        if args.lidar:
            meshPaths = ["/World/Ground"]
            if args.scene_usd:
                meshPaths.append("/World/Warehouse")
            if not args.no_table:
                meshPaths.append("/World/Table")
            lidar = buildLidarSensor(args.lidar_preset, meshPaths)
            print("LIDAR preset=%s meshes=%s" % (
                args.lidar_preset, meshPaths), flush=True)
        sim.reset()
        sim.set_camera_view(
            eye=(workspaceX + 0.65, workspaceY - 0.75, 1.25),
            target=(workspaceX + 0.07, workspaceY, 0.82))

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
        basePose = torch.tensor(
            [[basePos[0], basePos[1], basePos[2], 0.0, 0.0, 0.0, 1.0]],
            device=device, dtype=torch.float32)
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
            robot.write_root_pose_to_sim(basePose)
            robot.write_root_velocity_to_sim(
                torch.zeros(1, 6, device=device, dtype=torch.float32))
        print("HOME_APPLIED pos=%s target=%s" % (
            [round(v, 4) for v in robot.data.joint_pos[0, armJoints].cpu().tolist()],
            [round(v, 4) for v in robot.data.joint_pos_target.torch[0, armJoints].cpu().tolist()]),
            flush=True)
        baseHome = robot.data.root_pos_w[0].cpu().tolist()
        masses = robot.data.body_mass[0].cpu().numpy()
        coms = robot.data.body_com_pos_w[0].cpu().numpy()
        systemComWorld = (masses[:, None] * coms).sum(axis=0) / masses.sum()
        rootQuatHome = quatXyzwToWxyz(
            robot.data.root_quat_w[0].cpu().tolist())
        systemComBase = quatToMatrix(rootQuatHome).T @ (
            systemComWorld - robot.data.root_pos_w[0].cpu().numpy())
        print("SYSTEM_COM base=%s world=%s mass=%.4f" % (
            np.round(systemComBase, 4).tolist(),
            np.round(systemComWorld, 4).tolist(),
            masses.sum()), flush=True)
        bodyInertia = robot.data.body_inertia[0].cpu().numpy().reshape(-1, 3, 3)
        rel = coms - systemComWorld
        systemInertia = np.zeros((3, 3))
        for index in range(len(masses)):
            systemInertia += bodyInertia[index] + masses[index] * (
                np.dot(rel[index], rel[index]) * np.eye(3)
                - np.outer(rel[index], rel[index]))
        print("SYSTEM_INERTIA com=%s diag=%s" % (
            np.round(systemInertia, 5).tolist(),
            np.round(np.diag(systemInertia), 5).tolist()), flush=True)
        gripperCommand = 1.0
        graspCycleArmed = False
        graspCycleResetAt = 0.0

        px4Mode = args.px4 or args.px4_local
        vehiclePath = args.vehicle or DEFAULT_VEHICLE
        vehicle = VehicleConfig(vehiclePath)
        allocation = vehicle.buildAllocation()
        motorState = np.zeros(len(vehicle.rotorNames))
        px4Transport = None
        px4Hil = None
        hilState = None
        if px4Mode:
            hilState = PlantHilState(robot, device)
            if args.px4:
                px4Transport = UdpPx4Transport(
                    sendPort=args.px4_setpoint_port,
                    sendHost="127.0.0.1",
                )
                px4Hil = Px4HilBridge(
                    px4BuildDir=args.px4_build_dir,
                    airframe=args.px4_airframe,
                    hilPort=args.px4_hil_port,
                    gcsPort=args.px4_gcs_port,
                    autolaunch=args.px4_autolaunch,
                    sensorConfig={"imu": {"update_rate": 200.0}},
                    logPath=args.px4_log,
                    armDelay=args.px4_arm_delay,
                )
                px4Hil.start()
                print("PX4_HIL airframe=%s build=%s" % (
                    args.px4_airframe, args.px4_build_dir), flush=True)
            print("PX4_ALLOC vehicle=%s rotors=%d" % (
                vehicle.name, len(vehicle.rotorNames)), flush=True)
            print("PX4_HOLD hold_until_offboard=%s base=(%.3f,%.3f,%.3f)" % (
                args.hold_until_px4, basePos[0], basePos[1], basePos[2]),
                flush=True)

        def resetObject():
            if object is None:
                return
            objectPose = torch.tensor(
                [[objectPos[0], objectPos[1], objectPos[2],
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

        lidarSeq = 0
        imuSeq = 0
        lidarPeriod = 1.0 / LIDAR_PRESETS[args.lidar_preset]["fps"]
        imuPeriod = 1.0 / max(args.imu_rate, 1.0)
        nextLidarTime = lidarPeriod - 1e-9
        nextImuTime = 0.0
        prevImuTime = None
        prevImuComPosition = None
        prevImuComVelocity = None

        def publishSensors(simTime, locked=False):
            nonlocal lidarSeq, imuSeq, nextLidarTime, nextImuTime
            nonlocal prevImuTime, prevImuComPosition, prevImuComVelocity
            if args.lidar and lidar is not None:
                lidar.update(dt)
                if simTime + 1e-9 >= nextLidarTime:
                    points = lidarPointsBody(lidar, simTime)
                    lidarSeq += 1
                    side.sendLidar(simTime, points, lidarSeq)
                    nextLidarTime += lidarPeriod
                    if lidarSeq % 20 == 0:
                        print("LIDAR seq=%d t=%.3f points=%d" % (
                            lidarSeq, simTime, len(points)), flush=True)
            if args.imu_rate > 0.0 and simTime + 1e-9 >= nextImuTime:
                masses = robot.data.body_mass[0].cpu().numpy()
                coms = robot.data.body_com_pos_w[0].cpu().numpy()
                massTotal = max(float(masses.sum()), 1e-9)
                comWorld = (masses[:, None] * coms).sum(axis=0) / massTotal
                bodyLinVelData = getattr(robot.data, "body_lin_vel_w", None)
                bodyLinVel = None
                if bodyLinVelData is not None:
                    candidate = bodyLinVelData[0].cpu().numpy()
                    if candidate.shape == coms.shape:
                        bodyLinVel = candidate
                if bodyLinVel is not None:
                    comVelocity = (masses[:, None] * bodyLinVel).sum(axis=0) / massTotal
                elif prevImuComPosition is not None and prevImuTime is not None:
                    span = max(simTime - prevImuTime, 1e-9)
                    comVelocity = (comWorld - prevImuComPosition) / span
                else:
                    comVelocity = np.zeros(3)
                if locked:
                    accelWorld = np.zeros(3)
                    comVelocity = np.zeros(3)
                elif prevImuComVelocity is None or prevImuTime is None:
                    accelWorld = np.zeros(3)
                else:
                    span = max(simTime - prevImuTime, 1e-9)
                    accelWorld = (comVelocity - prevImuComVelocity) / span
                prevImuTime = simTime
                prevImuComPosition = comWorld
                prevImuComVelocity = comVelocity
                rootQuat = quatXyzwToWxyz(robot.data.root_quat_w[0].cpu().tolist())
                rotation = quatToMatrix(rootQuat)
                accelBody = rotation.T @ (accelWorld - np.array([0.0, 0.0, -9.81]))
                gyro = robot.data.root_link_ang_vel_b[0].cpu().numpy()
                imuSeq += 1
                side.sendImu(simTime, accelBody, gyro, imuSeq)
                nextImuTime += imuPeriod

        command = None
        prevQuat = None
        prevStep = -1
        commandTime = 0.0
        attitudeIntegral = np.zeros(3)
        escState = {
            "stamp": 0.0,
            "seq": 0,
            "thrust": [0.0] * len(vehicle.rotorNames),
            "motor_norm": [0.0] * len(vehicle.rotorNames),
            "rpm": [0.0] * len(vehicle.rotorNames),
            "valid": True,
        }
        startTime = time.monotonic()
        step = 0
        latencyTrace = os.environ.get("LATENCY_TRACE") == "1"
        stateSeq = 0
        lastDisturbanceTruth = None

        def liveComState():
            rootPosNow = robot.data.root_pos_w[0].cpu().numpy()
            rootQuatNow = quatXyzwToWxyz(
                robot.data.root_quat_w[0].cpu().tolist())
            rotBodyNow = quatToMatrix(rootQuatNow)
            massesNow = robot.data.body_mass[0].cpu().numpy()
            comsNow = robot.data.body_com_pos_w[0].cpu().numpy()
            comWorldNow = (massesNow[:, None] * comsNow).sum(axis=0) / max(massesNow.sum(), 1e-9)
            comBaseFlu = rotBodyNow.T @ (comWorldNow - rootPosNow)
            return rootPosNow, rotBodyNow, comWorldNow, comBaseFlu

        def updateEscState(stamp, seq, motorStateNow, thrusts):
            rpm = []
            for index, thrust in enumerate(thrusts):
                ct = max(float(vehicle.rotorCt[index]), 1e-9)
                rpm.append(math.sqrt(max(float(thrust) / ct, 0.0)) * 60.0 / (2.0 * math.pi))
            escState["stamp"] = float(stamp)
            escState["seq"] = int(seq)
            escState["thrust"] = [float(v) for v in thrusts]
            escState["motor_norm"] = [float(v) for v in motorStateNow]
            escState["rpm"] = rpm
            escState["valid"] = True

        def sendStateSnapshot():
            nonlocal stateSeq
            stateSeq += 1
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
                seq=stateSeq,
                disturbanceTruth=lastDisturbanceTruth,
                esc=escState,
            )
            if latencyTrace and stateSeq % 10 == 0:
                print(
                    "LAT STATE_PLANT seq=%d t=%.9f step=%d"
                    % (stateSeq, time.monotonic(), step),
                    flush=True)

        try:
            while True:
                if args.duration > 0.0 and step * dt >= args.duration:
                    break
                now = time.monotonic()
                incoming = side.pollCommand()
                if incoming is not None:
                    command = incoming
                    commandTime = now
                    if latencyTrace:
                        commandSeq = int(incoming.get("seq", 0))
                        if commandSeq % 10 == 0:
                            print(
                                "LAT CMD_PLANT seq=%d t=%.9f"
                                % (commandSeq, time.monotonic()),
                                flush=True)
                    if step % 100 == 0:
                        print("UDP_CMD joint=%s" % (
                            np.round(incoming.get("joint", []), 3).tolist()),
                            flush=True)
                if args.wait_for_command and command is None:
                    if args.lidar:
                        robot.actuators.target_command.set_position_index(
                            value=homeJoint,
                            joint_ids=armJoints,
                            env_ids=[0],
                        )
                        robot.actuators.target_command.set_position_index(
                            value=torch.full(
                                (1, 2), 0.05, device=device,
                                dtype=torch.float32),
                            joint_ids=gripperJoints,
                            env_ids=[0],
                        )
                        robot.write_data_to_sim()
                        sim.step()
                        robot.update(dt)
                        robot.write_root_pose_to_sim(basePose)
                        robot.write_root_velocity_to_sim(
                            torch.zeros(1, 6, device=device,
                                        dtype=torch.float32))
                        if object is not None:
                            object.update(dt)
                        publishSensors((step + 1) * dt, locked=True)
                        step += 1
                    sendStateSnapshot()
                    if args.realtime and args.realtime_factor > 0.0:
                        time.sleep(dt / args.realtime_factor)
                    else:
                        time.sleep(0.01)
                    continue
                if command is None or now - commandTime > args.command_timeout:
                    jointHold = robot.data.joint_pos[0, armJoints].cpu().tolist()
                    if args.arm_swing > 0.0:
                        phase = 2.0 * np.pi * 0.4 * (step * dt)
                        jointHold = [0.0, 1.4 + args.arm_swing * np.sin(phase), 1.3, 1.4]
                    command = {
                        "force": [0.0, 0.0, args.mass * 9.81],
                        "torque": [0.0, 0.0, 0.0],
                        "joint": jointHold,
                        "gripper": 1.0,
                    }

                rootQuatRaw = robot.data.root_quat_w[0].cpu().tolist()
                rootQuat = quatXyzwToWxyz(rootQuatRaw)
                angularVelocity = robot.data.root_link_ang_vel_b[0].cpu().numpy()

                forceCommand = np.asarray(command["force"], dtype=np.float64)
                if px4Mode:
                    torqueCommand = np.asarray(
                        command["torque"], dtype=np.float64)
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

                    if args.altitude_hold:
                        position = robot.data.root_pos_w[0].cpu().numpy()
                        velocity = robot.data.root_lin_vel_w[0].cpu().numpy()
                        forceCommand[0] += -args.kZ * (position[0] - baseHome[0]) - args.kDZ * velocity[0]
                        forceCommand[1] += -args.kZ * (position[1] - baseHome[1]) - args.kDZ * velocity[1]
                        forceCommand[2] += -args.kZ * (position[2] - args.target_z) - args.kDZ * velocity[2]

                if args.test_torque != 0.0 or args.test_torque_y != 0.0 or args.test_torque_z != 0.0:
                    torqueCommand = np.array([
                        args.test_torque, args.test_torque_y, args.test_torque_z])
                if latencyTrace:
                    commandSeq = int(command.get("seq", 0))
                    if commandSeq % 10 == 0:
                        print(
                            "LAT CMD_APPLY seq=%d t=%.9f"
                            % (commandSeq, time.monotonic()),
                            flush=True)
                composer = robot.permanent_wrench_composer
                composer.reset()
                actuatorAlpha = 1.0 - math.exp(-dt / max(args.rotor_tau, 1e-6))
                if px4Mode:
                    rootPos = robot.data.root_pos_w[0].cpu().numpy()
                    rotBody = quatToMatrix(rootQuat)
                    masses = robot.data.body_mass[0].cpu().numpy()
                    coms = robot.data.body_com_pos_w[0].cpu().numpy()
                    systemComWorld = (masses[:, None] * coms).sum(axis=0) / masses.sum()
                    liveComBaseFlu = rotBody.T @ (systemComWorld - rootPos)
                    deltaComFlu = liveComBaseFlu - vehicle.comOffsetBaseFlu()
                    forceBodyFlu = rotBody.T @ forceCommand
                    torqueStaticBodyFlu = torqueCommand + np.cross(deltaComFlu, forceBodyFlu)
                    forceFrd = FrameConvention.forceEnuToBodyFrd(
                        forceCommand, rootQuat)
                    torqueFrd = FrameConvention.torqueFluToFrd(torqueStaticBodyFlu)
                    wrenchFrd = np.concatenate([torqueFrd, forceFrd])
                    setpoint = allocation.wrenchFrdToSetpoint(wrenchFrd)
                    motors = None
                    motorSource = "local"
                    rotorCount = len(vehicle.rotorNames)
                    if px4Transport is not None:
                        px4Transport.sendSetpoint(setpoint, simTime=step * dt)
                        if latencyTrace and px4Transport.sentSetpoints % 10 == 0:
                            print(
                                "LAT SETPOINT_SEND seq=%d t=%.9f"
                                % (px4Transport.sentSetpoints,
                                   time.monotonic()),
                                flush=True)
                    if (px4Hil is not None and px4Hil.offboardActive
                            and px4Hil.lastActuatorControls is not None):
                        candidate = np.asarray(
                            px4Hil.lastActuatorControls[0:rotorCount],
                            dtype=np.float64)
                        if np.all(np.isfinite(candidate)):
                            motors = candidate
                            motorSource = "px4"
                    if motors is None:
                        motors = allocation.motorCommands(wrenchFrd)
                    motorState += actuatorAlpha * (motors - motorState)
                    motorState = np.clip(motorState, 0.0, 1.0)
                    rotorPositionsCogFlu = vehicle.rotorPositionsFlu() - liveComBaseFlu
                    rotorAxesFlu = vehicle.rotorAxesFlu()
                    netForceWorld = np.zeros(3)
                    netTorqueBody = np.zeros(3)
                    thrusts = []
                    for rotorIndex in range(len(vehicle.rotorNames)):
                        thrust = (float(motorState[rotorIndex])
                                  * float(vehicle.rotorMaxThrusts[rotorIndex]))
                        thrusts.append(float(thrust))
                        axisFlu = rotorAxesFlu[rotorIndex]
                        forceBody = thrust * axisFlu
                        netForceWorld += rotBody @ forceBody
                        netTorqueBody += np.cross(
                            rotorPositionsCogFlu[rotorIndex], forceBody)
                        netTorqueBody += (-float(vehicle.rotorKm[rotorIndex])
                                          * thrust * axisFlu)
                    updateEscState((step + 1) * dt, step + 1, motorState, thrusts)
                    if step % 250 == 0:
                        print(
                            "PX4_WRENCH cmd_flu=%s cmd_frd=%s actual_flu=%s motors=%s"
                            % (np.round(torqueCommand, 4).tolist(),
                               np.round(torqueFrd, 4).tolist(),
                               np.round(netTorqueBody, 4).tolist(),
                               np.round(motors, 4).tolist()), flush=True)
                    composer.add_forces_and_torques_index(
                        torch.tensor(
                            netForceWorld, device=device,
                            dtype=torch.float32).reshape(1, 1, 3),
                        None,
                        torch.tensor(
                            [[systemComWorld]], device=device,
                            dtype=torch.float32),
                        body_ids=[baseBody], env_ids=[0], is_global=True)
                    composer.add_forces_and_torques_index(
                        None,
                        torch.tensor(
                            netTorqueBody, device=device,
                            dtype=torch.float32).reshape(1, 1, 3),
                        body_ids=[baseBody], env_ids=[0], is_global=False)
                    if step % 100 == 0:
                        outForce, outTorque, _ = composer.get_forces_and_torques()
                        print("PX4_MOTORS src=%s cmd=%s state=%s setpoint=%s force_b=%s" % (
                            motorSource,
                            np.round(motors, 3).tolist(),
                            np.round(motorState, 3).tolist(),
                            np.round(setpoint, 3).tolist(),
                            np.round(outForce.numpy()[0, baseBody], 3).tolist()), flush=True)
                else:
                    rootPos, rotBody, systemComWorld, liveComBaseFlu = liveComState()
                    forceBodyFlu = rotBody.T @ forceCommand
                    deltaComFlu = liveComBaseFlu - vehicle.comOffsetBaseFlu()
                    torqueStaticBodyFlu = torqueCommand + np.cross(deltaComFlu, forceBodyFlu)
                    forceFrd = FrameConvention.FLU_TO_FRD @ forceBodyFlu
                    torqueFrd = FrameConvention.FLU_TO_FRD @ torqueStaticBodyFlu
                    wrenchFrd = np.concatenate([torqueFrd, forceFrd])
                    motors = allocation.motorCommands(wrenchFrd)
                    motorState += actuatorAlpha * (motors - motorState)
                    motorState = np.clip(motorState, 0.0, 1.0)
                    rotorPositionsCogFlu = vehicle.rotorPositionsFlu() - liveComBaseFlu
                    rotorAxesFlu = vehicle.rotorAxesFlu()
                    netForceWorld = np.zeros(3)
                    netTorqueBodyFlu = np.zeros(3)
                    thrusts = []
                    for rotorIndex in range(len(vehicle.rotorNames)):
                        thrust = (float(motorState[rotorIndex])
                                  * float(vehicle.rotorMaxThrusts[rotorIndex]))
                        thrusts.append(float(thrust))
                        axisFlu = rotorAxesFlu[rotorIndex]
                        forceBody = thrust * axisFlu
                        netForceWorld += rotBody @ forceBody
                        netTorqueBodyFlu += np.cross(
                            rotorPositionsCogFlu[rotorIndex], forceBody)
                        netTorqueBodyFlu += (-float(vehicle.rotorKm[rotorIndex])
                                             * thrust * axisFlu)
                    point = None
                    if args.force_point == "system-com":
                        point = systemComWorld
                    elif args.force_point == "base-origin":
                        point = robot.data.root_link_pos_w[0].cpu().numpy()
                    elif args.force_point == "base-com":
                        point = robot.data.body_com_pos_w[0, baseBody].cpu().numpy()
                    appliedTorqueBody = netTorqueBodyFlu.copy()
                    if point is not None:
                        appliedTorqueBody += rotBody.T @ np.cross(
                            systemComWorld - point, netForceWorld)
                    force = torch.tensor(
                        netForceWorld, device=device, dtype=torch.float32).reshape(1, 1, 3)
                    torque = torch.tensor(
                        appliedTorqueBody, device=device, dtype=torch.float32).reshape(1, 1, 3)
                    positions = None
                    if point is not None:
                        positions = torch.tensor(
                            [[point]], device=device, dtype=torch.float32)
                    composer.add_forces_and_torques_index(
                        force, None, positions, body_ids=[baseBody], env_ids=[0], is_global=True)
                    composer.add_forces_and_torques_index(
                        None, torque, body_ids=[baseBody], env_ids=[0], is_global=False)
                    updateEscState((step + 1) * dt, step + 1, motorState, thrusts)

                lastDisturbanceTruth = None
                disturbanceForce = np.asarray(
                    args.disturbance_force, dtype=np.float64)
                disturbanceTorque = np.asarray(
                    args.disturbance_torque, dtype=np.float64)
                disturbanceActive = (
                    step * dt >= args.disturbance_start
                    and (args.disturbance_duration <= 0.0
                         or step * dt < args.disturbance_start + args.disturbance_duration))
                if disturbanceActive and (
                        np.linalg.norm(disturbanceForce) > 0.0
                        or np.linalg.norm(disturbanceTorque) > 0.0):
                    factor = 1.0
                    if args.disturbance_mode == "sine":
                        factor = math.sin(
                            2.0 * math.pi * args.disturbance_sine_hz
                            * (step * dt - args.disturbance_start))
                    force = disturbanceForce * factor
                    torque = disturbanceTorque * factor
                    composer.add_forces_and_torques_index(
                        torch.tensor(
                            force, device=device,
                            dtype=torch.float32).reshape(1, 1, 3),
                        None, None,
                        body_ids=[baseBody], env_ids=[0], is_global=True)
                    composer.add_forces_and_torques_index(
                        None,
                        torch.tensor(
                            torque, device=device,
                            dtype=torch.float32).reshape(1, 1, 3),
                        body_ids=[baseBody], env_ids=[0], is_global=False)
                    lastDisturbanceTruth = {
                        "force_world": force.tolist(),
                        "torque_body": torque.tolist(),
                    }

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
                    armPos = robot.data.joint_pos[0, armJoints].cpu().numpy()
                    rootStatePos = robot.data.root_pos_w[0].cpu().numpy()
                    print(
                        "GRASP t=%.3f tool=(%.3f,%.3f,%.3f) ee=(%.3f,%.3f,%.3f) "
                        "base=(%.3f,%.3f,%.3f) rootState=(%.3f,%.3f,%.3f) "
                        "arm=(%.3f,%.3f,%.3f,%.3f) "
                        "obj=(%.3f,%.3f,%.3f) "
                        "rel=(%.3f,%.3f,%.3f) tipGap=%.4f fingerGap=%.4f grip=%.2f" % (
                            step * dt,
                            tipMid[0], tipMid[1], tipMid[2],
                            eePos[0], eePos[1], eePos[2],
                            float(robot.data.root_link_pos_w[0][0]),
                            float(robot.data.root_link_pos_w[0][1]),
                            float(robot.data.root_link_pos_w[0][2]),
                            float(rootStatePos[0]), float(rootStatePos[1]),
                            float(rootStatePos[2]),
                            float(armPos[0]), float(armPos[1]),
                            float(armPos[2]), float(armPos[3]),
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
                            or abs(objNow[0] - objectPos[0]) > 0.5
                            or abs(objNow[1] - objectPos[1]) > 0.5):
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
                publishSensors(
                    (step + 1) * dt,
                    locked=(args.lock_base or (
                        args.hold_until_px4 and px4Hil is not None
                        and not px4Hil.offboardActive)))
                if px4Hil is not None:
                    px4Hil.update(hilState, dt)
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

                holdForPx4 = (args.hold_until_px4 and px4Hil is not None
                              and not px4Hil.offboardActive)
                if args.lock_base or holdForPx4:
                    robot.write_root_pose_to_sim(basePose)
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
                stateSeq += 1
                side.sendState(
                    stamp=step * dt,
                    position=rootPos.cpu().tolist(),
                    orientation=rootQuat,
                    linearVelocity=rootLinVel.cpu().tolist(),
                    angularVelocity=rootAngVel.cpu().tolist(),
                    jointPosition=robot.data.joint_pos[0, armJoints + gripperJoints].cpu().tolist(),
                    jointVelocity=robot.data.joint_vel[0, armJoints + gripperJoints].cpu().tolist(),
                    gripper=float(robot.data.joint_pos[0, gripperJoints].mean().item()),
                    objectPose=objectPose if not holdForPx4 else None,
                    seq=stateSeq,
                    disturbanceTruth=lastDisturbanceTruth,
                    esc=escState,
                )
                if latencyTrace and stateSeq % 10 == 0:
                    print(
                        "LAT STATE_PLANT seq=%d t=%.9f step=%d"
                        % (stateSeq, time.monotonic(), step),
                        flush=True)
        finally:
            if px4Hil is not None:
                px4Hil.stop()
            if px4Transport is not None:
                px4Transport.close()
            side.close()
            print("UAQuad plant stopped after %.2fs" % ((time.monotonic() - startTime)))


if __name__ == "__main__":
    main()
