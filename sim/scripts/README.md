# Isaac Sim / Isaac Lab UDP bridge

Isaac Lab runs in its own Python environment and cannot import the ROS 2
`rclpy` from Humble. The bridge therefore uses plain UDP:

```text
Isaac Lab (Python, no rclpy)
    -- state UDP :46000 -->  isaac_uam_bridge.py (ROS 2, /usr/bin/python3)
    <-- command UDP :46001 --  /control/uam_cmd
```

## Layout

```text
sim/scripts/
├── common/     cleanup_stale_experiment.py, __init__.py
├── udp/        uam_udp_protocol.py, isaac_uam_side.py, __init__.py
├── bridge/     isaac_uam_bridge.py, isaac_ros_target_bridge.py
├── plant/      run_ua_quad_plant.py, run_ambench_bridge.py
├── tools/      grasp_probe.py
└── README.md
```

## ROS 2 side

```bash
ros2 run arc_sim isaac_uam_bridge.py
```

Or with the grasp controller:

```bash
ros2 launch arc_bringup isaac_grasp.launch.py
```

Published topics:

- `odom_world` (`nav_msgs/Odometry`)
- `joint_states` (`sensor_msgs/JointState`)
- `actuator/wrench` (`arcmsgs/ActuatorWrench`) — actual rotor force (world) and
  torque (body) from the plant
- `sim/wrench_truth` (`arcmsgs/ActuatorWrench`) — injected disturbance truth
- TF `world -> base_link`

Subscribed topic:

- `control/uam_cmd` (`arcmsgs/UamCommand`)

## Isaac Lab side

Copy the whole `sim/scripts/udp/` directory into the Isaac Lab environment.
`isaac_uam_side.py` only uses standard Python sockets; `uam_udp_protocol.py`
must stay next to it.

Minimal loop:

```python
from udp.isaac_uam_side import IsaacUamSide

side = IsaacUamSide(rosHost="127.0.0.1", statePort=46000, commandPort=46001)
while simulation_app.is_running():
    command = side.pollCommand()
    if command is not None:
        robot_io.apply(RobotCommand(
            force_b=torch.tensor(command["force"], device=robot.device),
            torque_b=torch.tensor(command["torque"], device=robot.device),
            arm_position_targets=torch.tensor([command["joint"]], device=robot.device),
            gripper_position_targets=...,
        ))
    env.step(action)
    side.sendState(
        stamp=sim_time,
        position=base_position_w,
        orientation=base_quaternion_wxyz,
        linearVelocity=base_linear_velocity_w,
        angularVelocity=base_angular_velocity_b,
        jointPosition=arm_joint_positions,
        jointVelocity=arm_joint_velocities,
        gripper=gripper_position,
        actuatorWrench={
            "force_world": net_rotor_force_world,
            "torque_body": net_rotor_torque_body,
        },
        disturbanceTruth=injected_disturbance_or_None,
    )
```

Replace the placeholder state extraction with the AM-Bench `robot.data` fields.
The bridge is intentionally transport-only; grasp logic stays in `grasp_node`.

## AM-Bench adapter

`run_ambench_bridge.py` is a ready-to-run UA-Quad plant adapter:

```bash
python sim/scripts/plant/run_ambench_bridge.py \
  --task PressButton-Am-UAQuad-Abs-PID-Direct-v0 \
  --device cuda:0 \
  --state_port 46000 --command_port 46001
```

It creates the AM-Bench environment, overrides `_apply_action` with the UDP
command, and sends the base/arm state back to `isaac_uam_bridge.py`. The task
name can be replaced by any `*-Am-UAQuad-*-Direct-v0` task.

## Standalone UA-Quad plant

`run_ua_quad_plant.py` loads `quad_scorpion.usd` directly and needs no
AM-Bench task code:

```bash
python sim/scripts/plant/run_ua_quad_plant.py \
  --visualizer none --device cuda:0 \
  --state_port 46000 --command_port 46001 \
  --lock-base
```

`--lock-base` fixes the base pose while the arm and grasp commands run; this is
the current bring-up mode for validating the ROS/MPC/arm chain. Remove it to
exercise the free-flying base once the base attitude/altitude controller is
tuned.

The loop is real-time throttled by default (`--realtime`) so the 100 Hz ROS
controller and the 200 Hz physics plant stay in step. Use `--no-realtime` for
batch runs that do not need closed-loop timing.

The plant also waits for the first ROS command before stepping physics
(`--wait-for-command`). This prevents the drone from drifting while Isaac is
still loading; use `--no-wait-for-command` for open-loop plant-only runs.

The plant spawns a static table and a **dynamic** cylinder object (50 g) at
`(0.70, -0.0111, 0.743)`. The arm servo uses soft gains (stiffness=100,
damping=5, same as amg): the previous ultra-stiff values (100000/1000)
destabilized the floating articulation under TGS whenever a dynamic rigid body
was in the scene (phantom root angular velocity). See
`doc/grasp/08-bugs-and-pitfalls.md` fix 14 and `doc/isaac.md`.
The object always remains a dynamic rigid body; there is no kinematic attach.
Grasping is contact-only through the cropped fingertip collision meshes.
`--cycle-grasp` resets the object after a cycle or when it falls off the table,
so the livestream can loop. Object pose is streamed to ROS from the live
simulation state. Use `--no-object`/`--no-table` to isolate the robot.

## Perception bridge

`isaac_ros_target_bridge.py` consumes the Isaac ROS outputs:

- `/tracking/output`
- `/pose_estimation/output`

and publishes `arcmsgs/TargetPose` on `perception/object_pose` in `world` using
TF. It adds covariance, finite-difference velocity, age, and validity.

```bash
ros2 launch arc_bringup perception.launch.py
```

The Isaac ROS selector should use SAM2 masks only for the pose-estimation
(initialization/reset) frame; tracking does not need a mask.

For the current plant, `isaac_uam_bridge.py` also publishes a synthetic
`Detection3DArray` on `/tracking/output` from the object pose in the UDP state,
so the whole `Detection3DArray → TargetPose` path is exercised without
FoundationPose. `grasp_probe.py` can run with `publish_target:=false` so the
target comes from this perception path:

```bash
ros2 run arc_sim grasp_probe.py --ros-args -p publish_target:=false
```

## Batch regression

`run_regression.py` runs independent closed-loop trials and writes per-trial
JSON plus a summary:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
/usr/bin/python3 sim/scripts/tools/run_regression.py --trials 10
```

Use `/usr/bin/python3` explicitly when an Anaconda base environment shadows
`python3`; `rclpy` is installed for the system Python 3.10.

Each trial starts a fresh `isaac_grasp.launch.py`, a fresh plant, waits for
the base to settle, sends one `COMMAND_START`, and stops when the mission
reaches `DONE` or `ABORT`. Output goes to `sim/regression/<timestamp>/`
(`summary.json`, `summary.csv`, `summary.md`, and per-trial logs).

Useful options:

- `--config`: parameter file, default `bringup/config/grasp_baseline.yaml`
- `--run-seconds`: timeout after START, default 75 s
- `--startup-timeout`: timeout while waiting for the plant, default 240 s
- `--seed`: base seed, trial `i` uses `seed + i`

## Wrench estimation and disturbance regression

`grasp_node` can use the analytic estimator or the 17-state acados MHE. The MHE
is enabled with `wrench_est_backend: mhe` and falls back to the analytic
estimator when the solver is unavailable or keeps failing.

Monitoring topics:

- `grasp/wrench` (`arcmsgs/WrenchEstimate`) — applied estimate, `backend=0`
  analytic, `backend=1` MHE, plus solver time and validity
- `actuator/wrench` — measured rotor wrench used as the estimator input
- `sim/wrench_truth` — disturbance injected by the plant

Inject a step force (world frame) during regression:

```bash
/usr/bin/python3 sim/scripts/tools/run_regression.py --trials 3 \
  --config bringup/config/grasp_fast.yaml \
  --disturbance-force 4 0 -2 --disturbance-mode step \
  --disturbance-start 8 --disturbance-duration 12 \
  --wrench-est --wrench-force-rms-max 1.5
```

Inject a sine torque (body frame):

```bash
/usr/bin/python3 sim/scripts/tools/run_regression.py --trials 3 \
  --config bringup/config/grasp_fast.yaml \
  --disturbance-torque 0.3 0 0 --disturbance-mode sine \
  --disturbance-sine-hz 0.5 --disturbance-start 2 --disturbance-duration 20 \
  --wrench-est --wrench-torque-rms-max 0.2
```

Standard plant flags are `--disturbance-force FX FY FZ`,
`--disturbance-torque TX TY TZ`, `--disturbance-start`,
`--disturbance-duration`, `--disturbance-mode {constant,step,sine}` and
`--disturbance-sine-hz`. See `doc/wrench_estimation.md` for the full model,
arm parameters, covariance adaptation and hardware integration notes.

## Bag recording

`record_bag.sh` records odometry, joints, grasp state/commands, targets and TF:

```bash
sim/scripts/tools/record_bag.sh
sim/scripts/tools/record_bag.sh /tmp/my_bag
sim/scripts/tools/record_bag.sh /tmp/my_bag /odom_world /grasp/state
```

Stop with `Ctrl-C`; rosbag2 closes the bag cleanly.


