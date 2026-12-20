#!/usr/bin/python3

"""Fixed-target grasp probe for pre-hardware simulation.

Publishes a stationary object pose (identity orientation, i.e. object z axis
up) and a single START command. The probe never copies the current end
effector pose, so the controller has to align to the object on its own.
"""

import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from common.cleanup_stale_experiment import cleanupStaleExperiment

import rclpy
from arcmsgs.msg import GraspCommand, GraspState, TargetPose, UamCommand
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


class GraspProbe(Node):
    def __init__(self):
        super().__init__("grasp_probe")
        self.targetX = self.declare_parameter("target_x", 0.7).value
        self.targetY = self.declare_parameter("target_y", -0.0111).value
        self.targetZ = self.declare_parameter("target_z", 0.743).value
        self.targetId = self.declare_parameter("target_id", 7).value
        self.runSeconds = self.declare_parameter("run_seconds", 45.0).value
        self.startDelay = self.declare_parameter("start_delay", 2.0).value
        self.publishTargetEnabled = self.declare_parameter(
            "publish_target", True).value
        self.loop = self.declare_parameter("loop", False).value
        self.restartDelay = self.declare_parameter(
            "restart_delay", 2.0).value
        self.homeDelay = self.declare_parameter("home_delay", 0.5).value
        self.aircraftType = str(
            self.declare_parameter("aircraft_type", "quadrotor").value)

        self.latestEe = None
        self.baseX = None
        self.baseZ = None
        self.baseVz = None
        self.baseSpeed = 0.0
        self.baseYaw = 0.0
        self.stableSince = None
        self.baseRoll = 0.0
        self.basePitch = 0.0
        self.force = None
        self.torque = None
        self.missionState = None
        self.detail = ""
        self.ticks = 0
        self.startTries = 0
        self.startTime = None
        self.loopPhase = "start"
        self.loopDeadline = 0.0

        self.create_subscription(PoseStamped, "/grasp/ee_pose", self.onEe, 10)
        self.create_subscription(Odometry, "/odom_world", self.onOdom, 20)
        self.create_subscription(
            UamCommand, "/control/uam_cmd", self.onCommand, 20)
        self.create_subscription(GraspState, "/grasp/state", self.onState, 10)
        self.targetPublisher = self.create_publisher(
            TargetPose, "/perception/object_pose", 10)
        self.commandPublisher = self.create_publisher(
            GraspCommand, "/grasp/command", 10)
        self.create_timer(0.05, self.tick)
        self.create_timer(0.5, self.report)

    def onEe(self, message):
        self.latestEe = message

    def onOdom(self, message):
        position = message.pose.pose.position
        self.baseX = position.x
        self.baseZ = position.z
        linear = message.twist.twist.linear
        self.baseVz = linear.z
        self.baseSpeed = math.sqrt(
            linear.x * linear.x + linear.y * linear.y + linear.z * linear.z)
        if self.baseSpeed < 0.06:
            if self.stableSince is None:
                self.stableSince = time.time()
        else:
            self.stableSince = None
        q = message.pose.pose.orientation
        self.baseRoll = math.atan2(
            2.0 * (q.w * q.x + q.y * q.z),
            1.0 - 2.0 * (q.x * q.x + q.y * q.y))
        self.basePitch = math.asin(max(-1.0, min(1.0,
            2.0 * (q.w * q.y - q.z * q.x))))
        self.baseYaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if self.startTime is None:
            self.startTime = time.time()

    def onCommand(self, message):
        self.force = (message.force.x, message.force.y, message.force.z)
        self.torque = (message.torque.x, message.torque.y, message.torque.z)

    def onState(self, message):
        self.missionState = message.state
        self.detail = message.detail
        if (self.loop and self.loopPhase == "run"
                and message.state in (GraspState.STATE_DONE,
                                      GraspState.STATE_ABORT)):
            self.loopPhase = "wait"
            self.loopDeadline = time.time() + self.restartDelay
            self.get_logger().info(
                "loop state=%d, restart in %.1fs" % (
                    message.state, self.restartDelay))

    def makeTarget(self):
        target = TargetPose()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = "world"
        target.target_id = self.targetId
        target.class_id = "can"
        target.pose.position.x = self.targetX
        target.pose.position.y = self.targetY
        target.pose.position.z = self.targetZ
        target.pose.orientation.w = 1.0
        target.pose.orientation.x = 0.0
        target.pose.orientation.y = 0.0
        target.pose.orientation.z = 0.0
        target.confidence = 1.0
        target.covariance = [0.0] * 36
        target.valid = True
        target.age_s = 0.0
        if self.publishTargetEnabled:
            self.targetPublisher.publish(target)
        return target

    def tick(self):
        target = self.makeTarget()
        now = time.time()
        self.ticks += 1
        if self.ticks % 100 == 0:
            self.get_logger().info(
                "target=(%.2f,%.2f,%.2f)" % (
                    self.targetX, self.targetY, self.targetZ))
        if self.startTime is None or now - self.startTime < self.startDelay:
            return
        if self.loop:
            if self.loopPhase == "wait" and now >= self.loopDeadline:
                command = GraspCommand()
                command.header.stamp = self.get_clock().now().to_msg()
                command.target_id = self.targetId
                command.command = GraspCommand.COMMAND_HOME
                self.commandPublisher.publish(command)
                self.loopPhase = "home"
                self.loopDeadline = now + self.homeDelay
                self.get_logger().info("loop home")
                return
            if self.loopPhase == "home" and now >= self.loopDeadline:
                self.loopPhase = "start"
                self.get_logger().info("loop start")
        stable = self.stableSince is not None and now - self.stableSince >= 1.0
        if (stable and self.missionState in (None, GraspState.STATE_IDLE)
                and self.startTries < 4000
                and (not self.loop or self.loopPhase == "start")):
            self.startTries += 1
            command = GraspCommand()
            command.header.stamp = target.header.stamp
            command.target_id = self.targetId
            command.command = GraspCommand.COMMAND_START
            self.commandPublisher.publish(command)
            self.loopPhase = "run"

    def report(self):
        force = self.force if self.force else (0.0, 0.0, 0.0)
        torque = self.torque if self.torque else (0.0, 0.0, 0.0)
        line = ""
        if self.baseZ is not None:
            line = "x=%.3f z=%.3f vz=%.3f spd=%.3f yaw=%.2f rp=(%.3f,%.3f) f=(%.2f,%.2f,%.2f) tq=(%.2f,%.2f,%.2f) state=%s %s" % (
                self.baseX, self.baseZ, self.baseVz, self.baseSpeed, self.baseYaw,
                self.baseRoll, self.basePitch,
                force[0], force[1], force[2],
                torque[0], torque[1], torque[2],
                self.missionState, self.detail)
        if self.latestEe is not None:
            position = self.latestEe.pose.position
            orientation = self.latestEe.pose.orientation
            dot = abs(orientation.x * 0.0 + orientation.y * 0.0
                      + orientation.z * 0.0 + orientation.w * 1.0)
            error = math.degrees(2.0 * math.acos(min(1.0, dot)))
            line += " ee=(%.3f,%.3f,%.3f) rot_to_identity=%.2fdeg" % (
                position.x, position.y, position.z, error)
        self.get_logger().info(line)


def main():
    cleanupStaleExperiment("probe")
    rclpy.init()
    probe = GraspProbe()
    end = time.time() + probe.runSeconds
    while time.time() < end:
        rclpy.spin_once(probe, timeout_sec=0.05)
    probe.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
