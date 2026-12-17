#!/usr/bin/python3

"""Batch closed-loop regression runner.

Runs N independent trials. Each trial starts a fresh ROS bringup, a fresh Isaac
plant and an internal probe, then records the grasp state and object height.
Results are written as per-trial JSON plus summary JSON/CSV/Markdown.

Example:
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    /usr/bin/python3 sim/scripts/tools/run_regression.py --trials 10

Use /usr/bin/python3 explicitly when an Anaconda base environment shadows
python3; rclpy is installed for the system Python 3.10.
"""

import argparse
import bisect
import json
import math
import os
import shlex
import shutil
import signal
import statistics
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

SCRIPT_PATH = Path(__file__).resolve()
REPO_ROOT = SCRIPT_PATH.parents[3]
sys.path.insert(0, str(REPO_ROOT / "sim" / "scripts"))

from common.ambench_goal import AmbenchGoal
from common.cleanup_stale_experiment import cleanupStaleExperiment

import rclpy
from arcmsgs.msg import (
    ActuatorWrench, GraspCommand, GraspState, TaskStatus, UamCommand,
    WrenchEstimate)
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from vision_msgs.msg import Detection3DArray


class TrialRecorder(Node):
    STATE_NAMES = {
        GraspState.STATE_IDLE: "IDLE",
        GraspState.STATE_SEARCH: "SEARCH",
        GraspState.STATE_TRACK: "TRACK",
        GraspState.STATE_APPROACH_GLOBAL: "APPROACH_GLOBAL",
        GraspState.STATE_APPROACH_VISUAL: "APPROACH_VISUAL",
        GraspState.STATE_ALIGN: "ALIGN",
        GraspState.STATE_CLOSE: "CLOSE",
        GraspState.STATE_LIFT: "LIFT",
        GraspState.STATE_VERIFY: "VERIFY",
        GraspState.STATE_PLACE: "PLACE",
        GraspState.STATE_RETREAT: "RETREAT",
        GraspState.STATE_DONE: "DONE",
        GraspState.STATE_ABORT: "ABORT",
        GraspState.STATE_RECOVER: "RECOVER",
    }
    TERMINAL_STATES = (GraspState.STATE_DONE, GraspState.STATE_ABORT)

    def __init__(self, nodeName, targetId, warmupSeconds, stableSpeed, stableDuration, minObjectRise, truthTopic):
        super().__init__(nodeName)
        self.targetId = int(targetId)
        self.warmupSeconds = float(warmupSeconds)
        self.stableSpeed = float(stableSpeed)
        self.stableDuration = float(stableDuration)
        self.minObjectRise = float(minObjectRise)

        self.firstOdomTime = None
        self.lastOdomTime = None
        self.stableSince = None
        self.started = False
        self.finished = False
        self.startTime = None
        self.startWall = None
        self.startStamp = None
        self.finalStamp = None
        self.maxSpeed = 0.0
        self.maxTilt = 0.0
        self.maxAcceleration = 0.0
        self.maxTorque = 0.0
        self.previousLinear = None
        self.previousOdomStamp = None
        self.baselineZ = None
        self.peakZ = None
        self.finalZ = None
        self.maxPositionError = 0.0
        self.maxOrientationError = 0.0
        self.lastState = None
        self.finalState = None
        self.finalDetail = ""
        self.finalResult = None
        self.timeout = False
        self.objectSamples = deque(maxlen=300)
        self.transitions = []
        self.truthStamps = []
        self.truthPoses = []
        self.wrenchSamples = deque(maxlen=8000)
        self.wrenchTruth = deque(maxlen=8000)
        self.taskStatusReceived = False
        self.taskName = ""
        self.taskEverSuccess = False
        self.taskEverDone = False
        self.taskLastSuccess = False
        self.taskLastDone = False
        self.taskProgress = 0.0
        self.taskProgressMax = 0.0
        self.taskCriteria = {}
        self.taskCriteriaReached = {}
        self.taskDetail = ""

        self.create_subscription(Odometry, "/odom_world", self.onOdom, 20)
        self.create_subscription(
            Odometry, truthTopic, self.onTruthOdom, 50)
        self.create_subscription(GraspState, "/grasp/state", self.onState, 10)
        self.create_subscription(
            UamCommand, "/control/uam_cmd", self.onCommand, 20)
        self.create_subscription(
            Detection3DArray, "/tracking/output", self.onDetection, 20)
        self.create_subscription(
            WrenchEstimate, "/grasp/wrench", self.onWrenchEstimate, 50)
        self.create_subscription(
            ActuatorWrench, "/sim/wrench_truth", self.onWrenchTruth, 50)
        self.create_subscription(
            TaskStatus, "/sim/task_status", self.onTaskStatus, 10)
        self.commandPublisher = self.create_publisher(
            GraspCommand, "/grasp/command", 10)
        self.create_timer(0.05, self.tick)

    def onWrenchEstimate(self, message):
        stamp = float(message.header.stamp.sec) + 1e-9 * float(
            message.header.stamp.nanosec)
        self.wrenchSamples.append((
            stamp,
            (float(message.force_world.x), float(message.force_world.y),
             float(message.force_world.z)),
            (float(message.torque_body.x), float(message.torque_body.y),
             float(message.torque_body.z)),
            bool(message.valid)))

    def onWrenchTruth(self, message):
        stamp = float(message.header.stamp.sec) + 1e-9 * float(
            message.header.stamp.nanosec)
        self.wrenchTruth.append((
            stamp,
            (float(message.force_world.x), float(message.force_world.y),
             float(message.force_world.z)),
            (float(message.torque_body.x), float(message.torque_body.y),
             float(message.torque_body.z))))

    def onOdom(self, message):
        now = time.monotonic()
        self.lastOdomTime = now
        if self.firstOdomTime is None:
            self.firstOdomTime = now
        linear = message.twist.twist.linear
        speed = math.sqrt(
            linear.x * linear.x + linear.y * linear.y + linear.z * linear.z)
        self.maxSpeed = max(self.maxSpeed, speed)
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if (self.started and self.previousLinear is not None
                and self.previousOdomStamp is not None
                and stamp > self.previousOdomStamp + 1e-4):
            dt = stamp - self.previousOdomStamp
            ax = (linear.x - self.previousLinear[0]) / dt
            ay = (linear.y - self.previousLinear[1]) / dt
            az = (linear.z - self.previousLinear[2]) / dt
            self.maxAcceleration = max(
                self.maxAcceleration, math.sqrt(ax * ax + ay * ay + az * az))
        self.previousLinear = (linear.x, linear.y, linear.z)
        if stamp > 0.0:
            self.previousOdomStamp = stamp
        orientation = message.pose.pose.orientation
        cosTilt = 1.0 - 2.0 * (
            orientation.x * orientation.x + orientation.y * orientation.y)
        self.maxTilt = max(self.maxTilt, math.acos(max(-1.0, min(1.0, cosTilt))))
        if speed < self.stableSpeed:
            if self.stableSince is None:
                self.stableSince = now
        else:
            self.stableSince = None

    def onCommand(self, message):
        if not self.started:
            return
        torque = message.torque
        norm = math.sqrt(
            torque.x * torque.x + torque.y * torque.y + torque.z * torque.z)
        self.maxTorque = max(self.maxTorque, norm)

    def onTruthOdom(self, message):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        pose = message.pose.pose
        self.truthStamps.append(stamp)
        self.truthPoses.append((
            pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.w, pose.orientation.x,
            pose.orientation.y, pose.orientation.z))
        if len(self.truthStamps) > 4000:
            del self.truthStamps[:2000]
            del self.truthPoses[:2000]

    @staticmethod
    def rotateByQuaternion(position, quaternion):
        w, x, y, z = quaternion
        cross = (
            y * position[2] - z * position[1],
            z * position[0] - x * position[2],
            x * position[1] - y * position[0],
        )
        second = (
            y * cross[2] - z * cross[1],
            z * cross[0] - x * cross[2],
            x * cross[1] - y * cross[0],
        )
        return tuple(
            position[axis] + 2.0 * (w * cross[axis] + second[axis])
            for axis in range(3))

    def recordObjectZ(self, worldZ):
        self.objectSamples.append(float(worldZ))
        if self.started:
            self.peakZ = max(self.peakZ, float(worldZ))
            self.finalZ = float(worldZ)

    def onDetection(self, message):
        if not message.detections:
            return
        position = message.detections[0].bbox.center.position
        if not all(map(math.isfinite, (position.x, position.y, position.z))):
            return
        if message.header.frame_id == "world":
            self.recordObjectZ(position.z)
            return
        if not self.truthStamps:
            return
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        index = bisect.bisect_left(self.truthStamps, stamp)
        candidates = [value for value in (index - 1, index)
                      if 0 <= value < len(self.truthStamps)]
        best = min(candidates,
                   key=lambda value: abs(self.truthStamps[value] - stamp))
        if abs(self.truthStamps[best] - stamp) > 0.1:
            return
        truth = self.truthPoses[best]
        rotated = self.rotateByQuaternion(
            (position.x, position.y, position.z), truth[3:7])
        self.recordObjectZ(truth[2] + rotated[2])

    def onState(self, message):
        now = time.monotonic()
        state = int(message.state)
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if stamp <= 0.0:
            stamp = None
        if self.started and self.startStamp is None and stamp is not None:
            self.startStamp = stamp
        if self.started and state != self.lastState:
            transition = {
                "t": round(now - self.startTime, 3),
                "state": state,
                "name": self.STATE_NAMES.get(state, str(state)),
                "result": int(message.result),
                "position_error": round(float(message.position_error), 5),
                "orientation_error": round(float(message.orientation_error), 5),
                "detail": str(message.detail),
            }
            if stamp is not None and self.startStamp is not None:
                transition["t_sim"] = round(stamp - self.startStamp, 3)
            self.transitions.append(transition)
            self.maxPositionError = max(
                self.maxPositionError, float(message.position_error))
            self.maxOrientationError = max(
                self.maxOrientationError, float(message.orientation_error))
            if state in self.TERMINAL_STATES:
                self.finished = True
                self.finalState = state
                self.finalDetail = str(message.detail)
                self.finalResult = int(message.result)
                if stamp is not None:
                    self.finalStamp = stamp
        self.lastState = state

    def onTaskStatus(self, message):
        self.taskStatusReceived = True
        self.taskName = str(message.task)
        success = bool(message.success)
        done = bool(message.done)
        self.taskEverSuccess = self.taskEverSuccess or success
        self.taskEverDone = self.taskEverDone or done
        self.taskLastSuccess = success
        self.taskLastDone = done
        progress = float(message.progress)
        self.taskProgress = progress
        self.taskProgressMax = max(self.taskProgressMax, progress)
        criteria = {}
        for index, name in enumerate(message.criteria_names):
            value = (
                bool(message.criteria_values[index])
                if index < len(message.criteria_values) else False)
            criteria[str(name)] = value
            self.taskCriteriaReached[str(name)] = (
                self.taskCriteriaReached.get(str(name), False) or value)
        self.taskCriteria = criteria
        self.taskDetail = str(message.detail)

    def tick(self):
        if self.started or self.finished:
            return
        now = time.monotonic()
        if self.firstOdomTime is None:
            return
        if now - self.firstOdomTime < self.warmupSeconds:
            return
        if self.stableSince is None or now - self.stableSince < self.stableDuration:
            return
        if len(self.objectSamples) < 20:
            return
        if self.lastState not in (None, GraspState.STATE_IDLE):
            return
        samples = list(self.objectSamples)[-20:]
        self.baselineZ = statistics.median(samples)
        self.peakZ = self.baselineZ
        self.finalZ = samples[-1]
        command = GraspCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.target_id = self.targetId
        command.command = GraspCommand.COMMAND_START
        self.maxSpeed = 0.0
        self.maxTilt = 0.0
        self.maxAcceleration = 0.0
        self.maxTorque = 0.0
        self.previousLinear = None
        self.previousOdomStamp = None
        self.commandPublisher.publish(command)
        self.started = True
        self.startTime = now
        self.startWall = time.time()
        self.get_logger().info(
            "START target_id=%d baseline_z=%.4f" % (
                self.targetId, self.baselineZ))

    def timedOut(self, runSeconds):
        return self.started and time.monotonic() - self.startTime > runSeconds

    def objectRise(self):
        if self.baselineZ is None or self.peakZ is None:
            return 0.0
        return self.peakZ - self.baselineZ

    def isSuccess(self):
        if self.taskStatusReceived:
            return bool(self.taskEverSuccess)
        if self.finalState != GraspState.STATE_DONE:
            return False
        return self.objectRise() >= self.minObjectRise

    def wrenchMetrics(self):
        samples = [item for item in self.wrenchSamples if item[3]]
        truths = sorted(self.wrenchTruth)
        if not samples or not truths:
            return {
                "wrench_samples": 0,
                "wrench_force_rms": None,
                "wrench_torque_rms": None,
                "wrench_max_force_error": None,
            }
        truthStamps = [item[0] for item in truths]
        forceErrors = []
        torqueErrors = []
        for stamp, force, torque, _ in samples:
            index = bisect.bisect_left(truthStamps, stamp)
            candidates = []
            if index < len(truths):
                candidates.append(truths[index])
            if index > 0:
                candidates.append(truths[index - 1])
            if not candidates:
                continue
            nearest = min(candidates, key=lambda item: abs(item[0] - stamp))
            if abs(nearest[0] - stamp) > 0.05:
                continue
            truthForce = nearest[1]
            truthTorque = nearest[2]
            forceNorm = math.sqrt(sum(value * value for value in truthForce))
            torqueNorm = math.sqrt(sum(value * value for value in truthTorque))
            if forceNorm < 0.2 and torqueNorm < 0.02:
                continue
            forceErrors.append(math.sqrt(sum(
                (force[i] - truthForce[i]) ** 2 for i in range(3))))
            torqueErrors.append(math.sqrt(sum(
                (torque[i] - truthTorque[i]) ** 2 for i in range(3))))
        if not forceErrors:
            return {
                "wrench_samples": 0,
                "wrench_force_rms": None,
                "wrench_torque_rms": None,
                "wrench_max_force_error": None,
            }
        return {
            "wrench_samples": len(forceErrors),
            "wrench_force_rms": math.sqrt(
                sum(value * value for value in forceErrors) / len(forceErrors)),
            "wrench_torque_rms": math.sqrt(
                sum(value * value for value in torqueErrors) / len(torqueErrors)),
            "wrench_max_force_error": max(forceErrors),
        }

    def summarize(self, reason):
        metrics = self.wrenchMetrics()
        return {
            "started": self.started,
            "finished": self.finished,
            "success": self.isSuccess(),
            "failure_reason": reason,
            "final_state": self.finalState,
            "final_state_name": self.STATE_NAMES.get(self.finalState, ""),
            "final_result": self.finalResult,
            "final_detail": self.finalDetail,
            "object_baseline_z": self.baselineZ,
            "object_peak_z": self.peakZ,
            "object_final_z": self.finalZ,
            "object_rise": self.objectRise(),
            "duration_s": (
                round(time.monotonic() - self.startTime, 3)
                if self.startTime is not None else None),
            "duration_sim": (
                round(self.finalStamp - self.startStamp, 3)
                if self.startStamp is not None and self.finalStamp is not None
                else None),
            "max_speed": round(self.maxSpeed, 4),
            "max_tilt": round(self.maxTilt, 4),
            "max_acceleration": round(self.maxAcceleration, 4),
            "max_torque": round(self.maxTorque, 4),
            "max_position_error": self.maxPositionError,
            "max_orientation_error": self.maxOrientationError,
            "task_name": self.taskName,
            "task_status_received": self.taskStatusReceived,
            "task_success": (
                bool(self.taskEverSuccess) if self.taskStatusReceived else None),
            "task_done": (
                bool(self.taskEverDone) if self.taskStatusReceived else None),
            "task_progress": round(self.taskProgressMax, 4),
            "task_criteria": dict(self.taskCriteriaReached),
            "task_criteria_last": dict(self.taskCriteria),
            "task_detail": self.taskDetail,
            "transitions": self.transitions,
            **metrics,
        }


class ManagedProcess:
    def __init__(self, name, command, logPath, env=None, cwd=None):
        self.name = name
        self.command = command
        self.logPath = Path(logPath)
        self.env = env
        self.cwd = cwd
        self.process = None
        self.logHandle = None

    def start(self):
        self.logHandle = open(self.logPath, "w", encoding="utf-8")
        self.process = subprocess.Popen(
            self.command,
            stdout=self.logHandle,
            stderr=subprocess.STDOUT,
            cwd=self.cwd,
            env=self.env,
            start_new_session=True,
        )
        return self

    def poll(self):
        return None if self.process is None else self.process.poll()

    def stop(self, timeoutSeconds=10.0):
        if self.process is None or self.process.poll() is not None:
            self.closeLog()
            return
        try:
            os.killpg(self.process.pid, signal.SIGINT)
        except ProcessLookupError:
            self.closeLog()
            return
        deadline = time.monotonic() + timeoutSeconds
        while time.monotonic() < deadline:
            if self.process.poll() is not None:
                self.closeLog()
                return
            time.sleep(0.1)
        try:
            os.killpg(self.process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        try:
            self.process.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            pass
        self.closeLog()

    def closeLog(self):
        if self.logHandle is not None:
            self.logHandle.close()
            self.logHandle = None

    def tail(self, lines=20):
        try:
            content = self.logPath.read_text(encoding="utf-8", errors="replace")
        except OSError:
            return ""
        return "\n".join(content.splitlines()[-lines:])


class TrialRunner:
    def __init__(self, config, trialIndex):
        self.config = config
        self.trialIndex = trialIndex
        self.trialDir = config.outputDir / ("trial_%02d" % trialIndex)
        self.trialDir.mkdir(parents=True, exist_ok=True)
        self.rosProcess = None
        self.plantProcess = None

    def buildRosCommand(self):
        command = [
            self.config.rosExecutable,
            "launch",
            "arc_bringup",
            "isaac_grasp.launch.py",
            "config:=" + str(self.config.configPath),
            "target_bridge:=true",
            "task_type:=" + self.config.task,
            "use_sim_time:=" + ("true" if self.config.useSimTime else "false"),
            "command_source:=" + self.config.commandSource,
            "odom_source:=" + self.config.odomSource,
            "detection_delay:=%.3f" % self.config.detectionDelay,
            "publish_odom:=" + (
                "false" if self.config.odomSource == "lio" else "true"),
        ]
        if self.config.plant == "ambench":
            command.append("target_frame:=world")
        if self.config.odomSource == "lio":
            if self.config.lioConfig:
                command.append("lio_config:=" + self.config.lioConfig)
            basePos = self.config.plantBasePos or [
                self.config.workspaceX if self.config.workspaceX is not None else 0.596,
                self.config.workspaceY if self.config.workspaceY is not None else -0.011,
                1.146,
            ]
            command.append("lio_initial_pose:=%.6f,%.6f,%.6f,0,0,0" % tuple(basePos))
            command.append("truth_odom_topic:=/odom_truth")
            command.append("grasp_lio_status_topic:=/lio/status")
        command.append("sensor_drop_lidar_start:=%.3f"
                       % self.config.sensorDropLidarStart)
        command.append("sensor_drop_lidar_duration:=%.3f"
                       % self.config.sensorDropLidarDuration)
        command.append("sensor_drop_imu_start:=%.3f"
                       % self.config.sensorDropImuStart)
        command.append("sensor_drop_imu_duration:=%.3f"
                       % self.config.sensorDropImuDuration)
        if self.config.usePx4:
            command.append("use_px4:=true")
            command.append(
                "px4_setpoint_port:=%d" % self.config.px4SetpointPort)
        return command

    def buildPlantShellCommand(self):
        if self.config.plant == "ambench":
            plantScript = REPO_ROOT / "sim" / "scripts" / "plant" / "run_ambench_bridge.py"
            plantArgs = [
                "--task", AmbenchGoal.taskId(self.config.task),
                "--device", self.config.device,
                "--num_envs", "1",
                "--goal-frame", "world",
                "--target-source", self.config.targetSource,
            ]
            plantArgs.extend(["--visualizer", self.config.visualizer])
            if self.config.livestream >= 0:
                plantArgs.extend(["--livestream", str(self.config.livestream)])
            quotedArgs = " ".join(shlex.quote(value) for value in plantArgs)
            pythonPath = os.pathsep.join([
                str(REPO_ROOT / "sim" / "scripts"),
                str(REPO_ROOT.parent / "playground" / "ambench" / "source" / "ambench"),
            ])
            parts = [
                "source /sandbox/ame/tools/anaconda3/etc/profile.d/conda.sh",
                "conda activate drone",
                "export PYTHONPATH=%s:$PYTHONPATH" % shlex.quote(pythonPath),
                "exec python %s %s" % (
                    shlex.quote(str(plantScript)), quotedArgs),
            ]
            return " && ".join(parts)
        plantScript = REPO_ROOT / "sim" / "scripts" / "plant" / "run_ua_quad_plant.py"
        plantArgs = [
            "--visualizer", self.config.visualizer,
            "--device", self.config.device,
            "--gripper-ramp", "0.006",
            "--duration", "0",
            "--seed", str(self.config.seed + self.trialIndex - 1),
        ]
        if self.config.livestream >= 0:
            plantArgs.extend(["--livestream", str(self.config.livestream)])
        if self.config.sceneUsd:
            plantArgs.extend(["--scene-usd", self.config.sceneUsd])
        if self.config.workspaceX is not None:
            plantArgs.extend(["--workspace-x", str(self.config.workspaceX)])
        if self.config.workspaceY is not None:
            plantArgs.extend(["--workspace-y", str(self.config.workspaceY)])
        if self.config.lidar:
            plantArgs.extend(["--lidar", "--lidar-preset", self.config.lidarPreset])
        if self.config.usePx4 or self.config.px4Local:
            if self.config.plantBasePos is not None:
                plantArgs.extend([
                    "--base-pos",
                    *[str(value) for value in self.config.plantBasePos],
                ])
            plantArgs.extend([
                "--hold-until-px4",
                "--vehicle", str(self.config.vehiclePath),
                "--px4-setpoint-port", str(self.config.px4SetpointPort),
                "--px4-motor-port", str(self.config.px4MotorPort),
                "--px4-build-dir", str(self.config.px4BuildDir),
                "--px4-airframe", self.config.px4Airframe,
                "--px4-arm-delay", str(self.config.px4ArmDelay),
                "--px4-log", str(self.config.px4Log),
            ])
            plantArgs.append("--px4" if self.config.usePx4 else "--px4-local")
        else:
            if self.config.plantBasePos is not None:
                plantArgs.extend([
                    "--base-pos",
                    *[str(value) for value in self.config.plantBasePos],
                ])
            plantArgs.extend([
                "--no-altitude-hold",
                "--use-command-torque",
                "--no-stabilize",
            ])
        if self.config.disturbanceForce is not None:
            plantArgs.extend([
                "--disturbance-force",
                *[str(value) for value in self.config.disturbanceForce],
                "--disturbance-torque",
                *[str(value) for value in self.config.disturbanceTorque],
                "--disturbance-start", str(self.config.disturbanceStart),
                "--disturbance-duration", str(self.config.disturbanceDuration),
                "--disturbance-mode", self.config.disturbanceMode,
                "--disturbance-sine-hz", str(self.config.disturbanceSineHz),
            ])
        quotedArgs = " ".join(shlex.quote(value) for value in plantArgs)
        parts = [
            "source /sandbox/ame/tools/anaconda3/etc/profile.d/conda.sh",
            "conda activate drone",
            "export PYTHONPATH=%s:$PYTHONPATH" % shlex.quote(
                str(REPO_ROOT / "sim" / "scripts")),
            "exec python %s %s" % (
                shlex.quote(str(plantScript)), quotedArgs),
        ]
        return " && ".join(parts)

    def buildRosEnv(self):
        env = os.environ.copy()
        if self.config.ldPreload and "LD_PRELOAD" not in env:
            env["LD_PRELOAD"] = self.config.ldPreload
        return env

    def start(self):
        rosLog = self.trialDir / "ros.log"
        plantLog = self.trialDir / "plant.log"
        self.rosProcess = ManagedProcess(
            "ros", self.buildRosCommand(), rosLog,
            env=self.buildRosEnv(), cwd=str(REPO_ROOT)).start()
        time.sleep(self.config.launchWarmup)
        self.plantProcess = ManagedProcess(
            "plant", ["bash", "-lc", self.buildPlantShellCommand()], plantLog,
            env=os.environ.copy(), cwd=str(REPO_ROOT)).start()

    def stop(self):
        if self.plantProcess is not None:
            self.plantProcess.stop()
        if self.rosProcess is not None:
            self.rosProcess.stop()
        cleanupStaleExperiment("all")

    def waitForFinish(self, recorder):
        deadline = time.monotonic() + self.config.startupTimeout
        executor = SingleThreadedExecutor()
        executor.add_node(recorder)
        spinThread = threading.Thread(target=executor.spin, daemon=True)
        spinThread.start()
        reason = None
        try:
            while rclpy.ok():
                if recorder.finished:
                    break
                if recorder.started and recorder.timedOut(self.config.runSeconds):
                    recorder.timeout = True
                    reason = "timeout"
                    break
                if not recorder.started and time.monotonic() > deadline:
                    reason = "startup_timeout"
                    break
                if self.plantProcess.poll() is not None:
                    reason = "plant_exited"
                    break
                if (recorder.started and self.config.plantStallSeconds > 0.0
                        and recorder.lastOdomTime is not None):
                    odomAge = time.monotonic() - recorder.lastOdomTime
                    if odomAge > self.config.plantStallSeconds:
                        print(
                            "[regression] plant stalled: no odom for %.1fs"
                            % odomAge, flush=True)
                        reason = "plant_stalled"
                        break
                if self.rosProcess.poll() is not None:
                    reason = "ros_launch_exited"
                    break
                time.sleep(0.05)
        finally:
            executor.shutdown()
        if reason is None:
            reason = "timeout" if recorder.timeout else None
        return reason

    def readSolveStats(self):
        avg = None
        peak = None
        path = self.trialDir / "ros.log"
        if not path.exists():
            return avg, peak
        for line in path.read_text(
                encoding="utf-8", errors="replace").splitlines():
            if "SAFETY action=" not in line:
                continue
            for token in line.split():
                if token.startswith("avg="):
                    try:
                        avg = float(token[4:].rstrip("ms"))
                    except ValueError:
                        pass
                elif token.startswith("max="):
                    try:
                        peak = float(token[4:].rstrip("ms"))
                    except ValueError:
                        pass
        return avg, peak

    def run(self):
        cleanupStaleExperiment("all")
        recorder = TrialRecorder(
            "regression_trial_%02d" % self.trialIndex,
            self.config.targetId,
            self.config.warmupSeconds,
            self.config.stableSpeed,
            self.config.stableDuration,
            self.config.minObjectRise,
            "/odom_truth" if self.config.odomSource == "lio" else "/odom_world")
        try:
            self.start()
            reason = self.waitForFinish(recorder)
            result = recorder.summarize(reason)
        finally:
            self.stop()
            recorder.destroy_node()

        result["trial"] = self.trialIndex
        result["seed"] = self.config.seed + self.trialIndex - 1
        result["solve_time_avg_ms"], result["solve_time_max_ms"] = \
            self.readSolveStats()
        if self.config.wrenchEst:
            forceRms = result.get("wrench_force_rms")
            torqueRms = result.get("wrench_torque_rms")
            result["estimation_pass"] = (
                forceRms is not None and torqueRms is not None
                and forceRms <= self.config.wrenchForceRmsMax
                and torqueRms <= self.config.wrenchTorqueRmsMax)
            result["success"] = bool(result["success"]) and result["estimation_pass"]
        result["plant_tail"] = (
            self.plantProcess.tail() if self.plantProcess is not None else "")
        result["ros_tail"] = (
            self.rosProcess.tail() if self.rosProcess is not None else "")
        (self.trialDir / "result.json").write_text(
            json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
        return result


class RegressionConfig:
    def __init__(self, args):
        self.trials = int(args.trials)
        self.seed = int(args.seed)
        self.plant = str(args.plant)
        self.task = str(args.task)
        self.targetSource = str(getattr(args, "target_source", "privileged"))
        if self.plant == "ambench" and self.task == "grasp":
            raise ValueError("--task press_button, pull_lever, or push_slider is required with --plant ambench")
        self.targetId = int(args.target_id)
        configPath = args.config
        if configPath is None:
            configName = "grasp_ambench.yaml" if self.plant == "ambench" else "grasp.yaml"
            configPath = REPO_ROOT / "bringup" / "config" / configName
        self.configPath = Path(configPath).resolve()
        self.outputDir = Path(args.output_dir).resolve()
        self.runSeconds = float(args.run_seconds)
        self.startupTimeout = float(args.startup_timeout)
        self.launchWarmup = float(args.launch_warmup)
        self.warmupSeconds = float(args.warmup)
        self.stableSpeed = float(args.stable_speed)
        self.stableDuration = float(args.stable_duration)
        self.minObjectRise = float(args.min_object_rise)
        self.plantStallSeconds = float(args.plant_stall_seconds)
        self.visualizer = str(args.visualizer)
        self.livestream = int(args.livestream)
        self.device = str(args.device)
        self.ldPreload = str(args.ld_preload)
        self.usePx4 = bool(args.use_px4)
        self.px4Local = bool(args.px4_local)
        self.useSimTime = str(args.use_sim_time).lower() != "false"
        self.commandSource = (
            "wrench" if (self.usePx4 or self.px4Local or args.plant == "ambench")
            else args.command_source)
        self.vehiclePath = Path(args.vehicle).resolve()
        self.plantBasePos = (
            [float(value) for value in args.plant_base_pos]
            if args.plant_base_pos is not None else None)
        self.sceneUsd = str(args.scene_usd)
        self.workspaceX = (
            float(args.workspace_x) if args.workspace_x is not None else None)
        self.workspaceY = (
            float(args.workspace_y) if args.workspace_y is not None else None)
        self.lidar = bool(args.lidar)
        self.lidarPreset = str(args.lidar_preset)
        self.odomSource = str(args.odom_source)
        self.lioConfig = str(args.lio_config)
        self.sensorDropLidarStart = float(args.sensor_drop_lidar_start)
        self.sensorDropLidarDuration = float(args.sensor_drop_lidar_duration)
        self.sensorDropImuStart = float(args.sensor_drop_imu_start)
        self.sensorDropImuDuration = float(args.sensor_drop_imu_duration)
        self.detectionDelay = float(args.detection_delay)
        self.disturbanceForce = (
            [float(value) for value in args.disturbance_force]
            if args.disturbance_force is not None else None)
        self.disturbanceTorque = (
            [float(value) for value in args.disturbance_torque]
            if args.disturbance_torque is not None else [0.0, 0.0, 0.0])
        self.disturbanceStart = float(args.disturbance_start)
        self.disturbanceDuration = float(args.disturbance_duration)
        self.disturbanceMode = str(args.disturbance_mode)
        self.disturbanceSineHz = float(args.disturbance_sine_hz)
        self.wrenchEst = bool(args.wrench_est)
        self.wrenchForceRmsMax = float(args.wrench_force_rms_max)
        self.wrenchTorqueRmsMax = float(args.wrench_torque_rms_max)
        self.px4SetpointPort = int(args.px4_setpoint_port)
        self.px4MotorPort = int(args.px4_motor_port)
        self.px4BuildDir = Path(args.px4_build_dir)
        self.px4Airframe = str(args.px4_airframe)
        self.px4ArmDelay = float(args.px4_arm_delay)
        self.px4Log = str(args.px4_log)
        self.rosExecutable = shutil.which("ros2") or ""
        if not self.rosExecutable:
            raise RuntimeError(
                "ros2 not found; source /opt/ros/humble/setup.bash first")


class RegressionRunner:
    def __init__(self, config):
        self.config = config
        self.runId = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.outputDir = config.outputDir / self.runId
        self.outputDir.mkdir(parents=True, exist_ok=True)
        config.outputDir = self.outputDir

    def run(self):
        rclpy.init()
        results = []
        try:
            for trialIndex in range(1, self.config.trials + 1):
                print(
                    "[regression] trial %d/%d" % (
                        trialIndex, self.config.trials), flush=True)
                runner = TrialRunner(self.config, trialIndex)
                result = runner.run()
                results.append(result)
                taskText = (
                    "-" if result.get("task_success") is None
                    else str(bool(result["task_success"])))
                print(
                    "[regression] trial %d success=%s task_success=%s "
                    "state=%s rise=%.4f duration=%s" % (
                        trialIndex, result["success"], taskText,
                        result["final_state_name"],
                        result["object_rise"],
                        result["duration_s"]), flush=True)
        finally:
            rclpy.shutdown()
        self.writeSummary(results)
        return results

    def writeSummary(self, results):
        successCount = sum(1 for item in results if item["success"])
        rises = [item["object_rise"] for item in results]
        durations = [
            item["duration_s"] for item in results
            if item["duration_s"] is not None]
        simDurations = [
            item["duration_sim"] for item in results
            if item["duration_sim"] is not None]
        maxSpeeds = [item["max_speed"] for item in results]
        maxTilts = [item["max_tilt"] for item in results]
        maxAccelerations = [item.get("max_acceleration", 0.0) for item in results]
        maxTorques = [item.get("max_torque", 0.0) for item in results]
        solveAvgs = [
            item["solve_time_avg_ms"] for item in results
            if item.get("solve_time_avg_ms") is not None]
        solveMaxes = [
            item["solve_time_max_ms"] for item in results
            if item.get("solve_time_max_ms") is not None]
        stageDurations = {}
        for item in results:
            transitions = item["transitions"]
            for index, transition in enumerate(transitions):
                if "t_sim" not in transition:
                    continue
                if (index + 1 < len(transitions)
                        and "t_sim" in transitions[index + 1]):
                    end = transitions[index + 1]["t_sim"]
                elif item["duration_sim"] is not None:
                    end = item["duration_sim"]
                else:
                    continue
                if end >= transition["t_sim"]:
                    stageDurations.setdefault(transition["name"], []).append(
                        round(end - transition["t_sim"], 3))
        stageMeans = {
            name: round(statistics.mean(values), 3)
            for name, values in stageDurations.items()}
        failureStates = {}
        for item in results:
            if item["success"]:
                continue
            key = item["final_state_name"] or item["failure_reason"] or "unknown"
            failureStates[key] = failureStates.get(key, 0) + 1
        taskValues = [
            item.get("task_success") for item in results
            if item.get("task_success") is not None]
        taskSuccessCount = sum(1 for value in taskValues if value)
        criteriaNames = sorted({
            name for item in results
            for name in item.get("task_criteria", {})})
        taskCriteria = {
            name: all(
                item.get("task_criteria", {}).get(name, False)
                for item in results)
            for name in criteriaNames}

        summary = {
            "run_id": self.runId,
            "config": str(self.config.configPath),
            "min_object_rise": self.config.minObjectRise,
            "trials": len(results),
            "success_count": successCount,
            "success_rate": successCount / max(1, len(results)),
            "failure_states": failureStates,
            "object_rise_mean": statistics.mean(rises) if rises else 0.0,
            "object_rise_median": (
                statistics.median(rises) if rises else 0.0),
            "object_rise_max": max(rises) if rises else 0.0,
            "duration_mean": (
                statistics.mean(durations) if durations else None),
            "duration_sim_mean": (
                statistics.mean(simDurations) if simDurations else None),
            "max_speed_max": max(maxSpeeds) if maxSpeeds else 0.0,
            "max_tilt_max": max(maxTilts) if maxTilts else 0.0,
            "max_acceleration_max": (
                max(maxAccelerations) if maxAccelerations else 0.0),
            "max_torque_max": max(maxTorques) if maxTorques else 0.0,
            "solve_time_avg_mean": (
                statistics.mean(solveAvgs) if solveAvgs else None),
            "solve_time_max_max": (
                max(solveMaxes) if solveMaxes else None),
            "task_success": (all(taskValues) if taskValues else None),
            "task_success_count": (
                taskSuccessCount if taskValues else None),
            "task_success_rate": (
                taskSuccessCount / max(1, len(results))
                if taskValues else None),
            "task_criteria": taskCriteria,
            "stage_durations": stageDurations,
            "stage_durations_mean": stageMeans,
            "results": results,
        }
        (self.outputDir / "summary.json").write_text(
            json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
        self.writeCsv(results)
        self.writeMarkdown(summary)
        print(
            "[regression] success %d/%d (%.1f%%), output=%s" % (
                successCount, len(results),
                100.0 * successCount / max(1, len(results)),
                self.outputDir), flush=True)

    def writeCsv(self, results):
        lines = [
            "trial,seed,success,final_state,rise_m,duration_s,duration_sim,"
            "max_speed,max_acceleration,max_tilt,max_torque,"
            "solve_avg_ms,solve_max_ms,detail,task_success"]
        for item in results:
            solveAvg = item.get("solve_time_avg_ms")
            solveMax = item.get("solve_time_max_ms")
            taskSuccess = item.get("task_success")
            taskText = (
                "" if taskSuccess is None
                else ("true" if taskSuccess else "false"))
            lines.append(
                "%d,%d,%s,%s,%.6f,%s,%s,%.4f,%.4f,%.4f,%.4f,%s,%s,%s,%s" % (
                    item["trial"], item["seed"], item["success"],
                    item["final_state_name"] or "",
                    item["object_rise"],
                    "" if item["duration_s"] is None else "%.3f" % item["duration_s"],
                    "" if item["duration_sim"] is None else "%.3f" % item["duration_sim"],
                    item["max_speed"], item.get("max_acceleration", 0.0),
                    item["max_tilt"], item.get("max_torque", 0.0),
                    "" if solveAvg is None else "%.3f" % solveAvg,
                    "" if solveMax is None else "%.3f" % solveMax,
                    (item["final_detail"] or "").replace(",", ";"),
                    taskText))
        (self.outputDir / "summary.csv").write_text(
            "\n".join(lines) + "\n", encoding="utf-8")

    def writeMarkdown(self, summary):
        lines = [
            "# 基线回归 %s" % summary["run_id"],
            "",
            "- 配置：`%s`" % summary["config"],
            "- 次数：%d" % summary["trials"],
            "- 成功：%d/%d（%.1f%%）" % (
                summary["success_count"], summary["trials"],
                100.0 * summary["success_rate"]),
            "- 物体平均上升：%.4f m" % summary["object_rise_mean"],
            "- 物体上升中位数：%.4f m" % summary["object_rise_median"],
            "- 平均 sim 用时：%s" % (
                "-" if summary["duration_sim_mean"] is None
                else "%.2f s" % summary["duration_sim_mean"]),
            "- 最大峰值速度：%.3f m/s" % summary["max_speed_max"],
            "- 最大峰值加速度：%.2f m/s²" % summary["max_acceleration_max"],
            "- 最大峰值倾角：%.3f rad" % summary["max_tilt_max"],
            "- 最大峰值力矩：%.2f N·m" % summary["max_torque_max"],
            "- MPC 平均求解：%s" % (
                "-" if summary["solve_time_avg_mean"] is None
                else "%.2f ms" % summary["solve_time_avg_mean"]),
            "- MPC 最大求解：%s" % (
                "-" if summary["solve_time_max_max"] is None
                else "%.2f ms" % summary["solve_time_max_max"]),
        ]
        if summary.get("task_success") is not None:
            lines.append("- 任务判据成功：%d/%d" % (
                summary["task_success_count"], summary["trials"]))
        if summary.get("task_criteria"):
            lines.append("- 任务子判据：%s" % ", ".join(
                "%s=%s" % (name, "PASS" if value else "FAIL")
                for name, value in summary["task_criteria"].items()))
        lines.extend([
            "",
            "## 逐次结果",
            "",
            "| Trial | Seed | 结果 | 终态 | 上升(m) | 用时(s) | sim用时(s) | 峰值速度(m/s) | 峰值加速度(m/s²) | 峰值倾角(rad) | 峰值力矩(N·m) | 求解max(ms) | Detail |",
            "|---|---|---|---|---|---|---|---|---|---|---|---|---|",
        ])
        for item in summary["results"]:
            solveMax = item.get("solve_time_max_ms")
            lines.append(
                "| %d | %d | %s | %s | %.4f | %s | %s | %.3f | %.2f | %.3f | %.2f | %s | %s |" % (
                    item["trial"], item["seed"],
                    "PASS" if item["success"] else "FAIL",
                    item["final_state_name"] or "-",
                    item["object_rise"],
                    "-" if item["duration_s"] is None else "%.1f" % item["duration_s"],
                    "-" if item["duration_sim"] is None else "%.2f" % item["duration_sim"],
                    item["max_speed"], item.get("max_acceleration", 0.0),
                    item["max_tilt"], item.get("max_torque", 0.0),
                    "-" if solveMax is None else "%.2f" % solveMax,
                    (item["final_detail"] or "-")))
        stageMeans = summary.get("stage_durations_mean", {})
        if stageMeans:
            lines.extend([
                "",
                "## 阶段耗时（sim time 均值）",
                "",
                "| 阶段 | 均值(s) |",
                "|---|---|",
            ])
            for name, value in stageMeans.items():
                lines.append("| %s | %.3f |" % (name, value))
        lines.append("")
        (self.outputDir / "summary.md").write_text(
            "\n".join(lines), encoding="utf-8")


def parseArgs():
    parser = argparse.ArgumentParser(
        description="Run closed-loop grasp regression trials")
    parser.add_argument("--trials", type=int, default=10)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--plant", choices=["isaac_grasp", "ambench"],
                        default="isaac_grasp")
    parser.add_argument("--task",
                        choices=["grasp", "press_button", "pull_lever", "push_slider"],
                        default="grasp")
    parser.add_argument("--target-source", choices=["privileged", "vision"],
                        default="privileged",
                        help="AM-Bench target source: privileged state or base-camera geometry fitting")
    parser.add_argument("--target-id", type=int, default=7)
    parser.add_argument(
        "--config",
        default=None,
        help="parameter file (default: grasp_ambench.yaml for --plant ambench, grasp.yaml otherwise)")
    parser.add_argument(
        "--output-dir",
        default=str(REPO_ROOT / "sim" / "regression"))
    parser.add_argument("--run-seconds", type=float, default=75.0)
    parser.add_argument("--startup-timeout", type=float, default=240.0)
    parser.add_argument("--launch-warmup", type=float, default=2.0)
    parser.add_argument("--warmup", type=float, default=3.0)
    parser.add_argument("--stable-speed", type=float, default=0.06)
    parser.add_argument("--stable-duration", type=float, default=1.0)
    parser.add_argument(
        "--min-object-rise", type=float, default=0.08,
        help="object must rise at least this much for a trial to count as success")
    parser.add_argument(
        "--plant-stall-seconds", type=float, default=0.0,
        help="abort a trial when odometry stops changing for this long; 0 disables")
    parser.add_argument("--visualizer", default="none")
    parser.add_argument("--livestream", type=int, default=-1, choices={-1, 0, 1, 2})
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument(
        "--ld-preload", default="/usr/lib/x86_64-linux-gnu/libstdc++.so.6")
    parser.add_argument(
        "--command-source",
        choices=["attitude", "wrench"],
        default="attitude")
    parser.add_argument(
        "--use-px4",
        action="store_true",
        default=False,
        help="start MicroXRCEAgent + px4_alloc_bridge and route the plant through PX4")
    parser.add_argument(
        "--use-sim-time",
        default="true",
        choices=["true", "false"],
        help="use the plant simulation clock for ROS time")
    parser.add_argument(
        "--px4-local",
        action="store_true",
        default=False,
        help="use a local Px4Allocation replica without a live PX4")
    parser.add_argument(
        "--vehicle",
        default=str(REPO_ROOT / "bringup" / "config" / "vehicle.yaml"))
    parser.add_argument(
        "--plant-base-pos",
        type=float,
        nargs=3,
        default=None,
        help="initial base position for the PX4 plant")
    parser.add_argument(
        "--scene-usd", default="",
        help="optional static environment USD (e.g. amg warehouse scene)")
    parser.add_argument(
        "--workspace-x", type=float, default=None,
        help="world x of the grasp workspace origin")
    parser.add_argument(
        "--workspace-y", type=float, default=None,
        help="world y of the grasp workspace origin")
    parser.add_argument("--lidar", action="store_true", default=False,
                        help="enable the plant LiDAR/IMU sensor stream")
    parser.add_argument("--lidar-preset", choices=["fast", "balanced", "high", "grasp"],
                        default="fast")
    parser.add_argument("--odom-source", choices=["truth", "lio"],
                        default="truth",
                        help="odometry source for the grasp controller")
    parser.add_argument("--lio-config", default="",
                        help="optional LIO parameter file override")
    parser.add_argument("--sensor-drop-lidar-start", type=float, default=-1.0,
                        help="sim time to start dropping LiDAR frames")
    parser.add_argument("--sensor-drop-lidar-duration", type=float, default=0.0,
                        help="seconds of LiDAR frame loss")
    parser.add_argument("--sensor-drop-imu-start", type=float, default=-1.0,
                        help="sim time to start dropping IMU samples")
    parser.add_argument("--sensor-drop-imu-duration", type=float, default=0.0,
                        help="seconds of IMU loss")
    parser.add_argument("--detection-delay", type=float, default=0.0,
                        help="SIM ONLY: delay target detections by seconds")
    parser.add_argument("--px4-setpoint-port", type=int, default=45670)
    parser.add_argument("--px4-motor-port", type=int, default=45671)
    parser.add_argument(
        "--px4-build-dir",
        default="/sandbox/ame/workspace/drone/PX4-Autopilot/build/px4_sitl_default")
    parser.add_argument("--px4-airframe", default="none_quad_scorpion")
    parser.add_argument("--px4-arm-delay", type=float, default=3.0)
    parser.add_argument("--px4-log", default="/tmp/px4_hil.log")
    parser.add_argument(
        "--disturbance-force", type=float, nargs=3, default=None,
        help="constant/step/sine external force in world frame")
    parser.add_argument(
        "--disturbance-torque", type=float, nargs=3, default=None,
        help="constant/step/sine external torque in body frame")
    parser.add_argument("--disturbance-start", type=float, default=0.0)
    parser.add_argument(
        "--disturbance-duration", type=float, default=0.0,
        help="disturbance duration in sim seconds; 0 means until the end")
    parser.add_argument(
        "--disturbance-mode", choices=["constant", "step", "sine"],
        default="step")
    parser.add_argument("--disturbance-sine-hz", type=float, default=0.5)
    parser.add_argument(
        "--wrench-est", action="store_true", default=False,
        help="require wrench estimate RMS to stay below the thresholds")
    parser.add_argument("--wrench-force-rms-max", type=float, default=1.5)
    parser.add_argument("--wrench-torque-rms-max", type=float, default=0.3)
    return parser.parse_args()


def main():
    args = parseArgs()
    config = RegressionConfig(args)
    runner = RegressionRunner(config)
    try:
        runner.run()
    except KeyboardInterrupt:
        cleanupStaleExperiment("all")
        raise SystemExit(130)


if __name__ == "__main__":
    main()