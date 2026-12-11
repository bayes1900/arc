#!/usr/bin/python3
"""PX4 allocator bridge for the live-PX4 co-simulation (plan2 R1.7).

This node does NOT run the controller. The ee-centric controller runs inside the Isaac
co-simulation process (conda Python 3.12), which cannot import rclpy / px4_msgs. This bridge
therefore relays, over plain UDP on localhost, between that process and a live PX4:

    Isaac  --setpoint(6 float32)-->  [this node]  --DDS-->  PX4

The bridge:
  * listens on ``setpointPort`` for the normalised wrench setpoint ``[torque(3), thrust(3)]``;
  * republishes it as ``offboard_control_mode(thrust_and_torque)`` +
    ``vehicle_thrust_setpoint`` + ``vehicle_torque_setpoint`` at ``publishRate`` using PX4-domain
    timestamps (taken from an incoming PX4 message so the offboard regains-lost timeout holds).

Motor commands come back through the HIL MAVLink link (HIL_ACTUATOR_CONTROLS), not through
this node: PX4 does not publish ``/fmu/out/actuator_motors`` in the default SITL DDS profile.
"""

import os
import socket
import struct
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from px4_msgs.msg import (
    EstimatorStatusFlags,
    OffboardControlMode,
    SensorMag,
    VehicleAttitude,
    VehicleThrustSetpoint,
    VehicleTorqueSetpoint,
)


class Px4AllocBridge(Node):
    def __init__(self):
        super().__init__("px4_alloc_bridge")
        self.declare_parameters(
            namespace="",
            parameters=[
                ("setpointPort", 45670),
                ("recvHost", "127.0.0.1"),
                ("publishRate", 100.0),
                ("poseTopic", "/fmu/out/vehicle_attitude"),
            ],
        )
        self.setpointPort = int(self.get_parameter("setpointPort").value)
        self.publishPeriod = 1.0 / float(self.get_parameter("publishRate").value)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((str(self.get_parameter("recvHost").value), self.setpointPort))
        self.sock.setblocking(False)

        self.peerAddr = None
        self.latestSetpoint = None
        self.latestSeq = 0
        self.latestSimTime = 0.0
        self.latencyTrace = os.environ.get("LATENCY_TRACE") == "1"
        self.px4TimeUs = 0
        self.px4RosUs = 0
        self.sentSetpoints = 0
        self.magCount = 0
        self.lastEstimatorLog = 0
        self.attitudeCount = 0
        self.ekfCount = 0
        self.subscriptionRefresh = 0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.ocmPub = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", 1)
        self.thrustPub = self.create_publisher(VehicleThrustSetpoint, "/fmu/in/vehicle_thrust_setpoint", 1)
        self.torquePub = self.create_publisher(VehicleTorqueSetpoint, "/fmu/in/vehicle_torque_setpoint", 1)
        self.qos = qos
        self.createPx4Subscriptions()
        self.create_timer(self.publishPeriod, self.onTimer)
        self.create_timer(5.0, self.refreshPx4Subscriptions)
        self.get_logger().info(
            f"px4_alloc_bridge listening for setpoints on udp {self.get_parameter('recvHost').value}:{self.setpointPort}"
        )

    def createPx4Subscriptions(self):
        self.poseSub = self.create_subscription(
            VehicleAttitude, str(self.get_parameter("poseTopic").value),
            self.onPose, self.qos)
        self.ekfSub = self.create_subscription(
            EstimatorStatusFlags, "/fmu/out/estimator_status_flags",
            self.onEstimatorStatusFlags, self.qos)
        self.magSub = self.create_subscription(
            SensorMag, "/fmu/out/sensor_mag", self.onSensorMag, self.qos)

    def refreshPx4Subscriptions(self):
        if self.attitudeCount > 0 and self.ekfCount > 0:
            return
        if self.subscriptionRefresh >= 12:
            return
        self.subscriptionRefresh += 1
        for sub in (self.poseSub, self.ekfSub, self.magSub):
            self.destroy_subscription(sub)
        self.createPx4Subscriptions()
        self.get_logger().warn(
            "refresh px4 subscriptions attempt %d" % self.subscriptionRefresh)

    def onPose(self, msg):
        self.attitudeCount += 1
        self.px4TimeUs = int(msg.timestamp)
        self.px4RosUs = self.get_clock().now().nanoseconds // 1000
        if self.attitudeCount == 1:
            self.get_logger().info(
                "ATTITUDE first timestamp=%d q=%s" % (
                    msg.timestamp, np.round(list(msg.q), 3).tolist()))

    def onEstimatorStatusFlags(self, msg):
        self.ekfCount += 1
        if msg.timestamp > 0:
            self.px4TimeUs = int(msg.timestamp)
            self.px4RosUs = self.get_clock().now().nanoseconds // 1000
        now = self.get_clock().now().nanoseconds
        if now - self.lastEstimatorLog < 10_000_000_000:
            return
        self.lastEstimatorLog = now
        self.get_logger().info(
            "EKF yaw_align=%d mag_fault=%d mag_disturbed=%d "
            "mag_ok=%d gps_pos=%d tilt_align=%d" % (
                msg.cs_yaw_align, msg.cs_mag_fault,
                msg.cs_mag_field_disturbed,
                msg.cs_mag_heading_consistent,
                msg.cs_gnss_pos, msg.cs_tilt_align))

    def onSensorMag(self, msg):
        self.magCount += 1
        if self.magCount == 1:
            self.get_logger().info(
                "SENSOR_MAG x=%.4f y=%.4f z=%.4f device=%d" % (
                    msg.x, msg.y, msg.z, msg.device_id))

    def pollSetpoint(self):
        while True:
            try:
                data, addr = self.sock.recvfrom(256)
            except BlockingIOError:
                break
            except OSError:
                break
            if len(data) == 8 * 4:
                values = struct.unpack("<8f", data)
                self.latestSetpoint = values[:6]
                self.latestSeq = int(values[6])
                self.latestSimTime = float(values[7])
                self.peerAddr = addr
                if self.latencyTrace:
                    seq = self.latestSeq
                    if seq % 10 == 0:
                        print(
                            "LAT SETPOINT_RECV seq=%d t=%.9f simstamp=%.6f"
                            % (seq, time.monotonic(), self.latestSimTime),
                            flush=True)

    def nowUs(self):
        rosNowUs = self.get_clock().now().nanoseconds // 1000
        if self.px4TimeUs > 0:
            return self.px4TimeUs + max(0, rosNowUs - self.px4RosUs)
        return rosNowUs

    def onTimer(self):
        self.pollSetpoint()
        if self.latestSetpoint is None:
            return
        now = self.nowUs()
        ocm = OffboardControlMode()
        ocm.timestamp = now
        ocm.thrust_and_torque = True
        self.ocmPub.publish(ocm)

        torque = VehicleTorqueSetpoint()
        torque.timestamp = now
        torque.timestamp_sample = now
        torque.xyz = [float(self.latestSetpoint[0]), float(self.latestSetpoint[1]), float(self.latestSetpoint[2])]
        self.torquePub.publish(torque)

        thrust = VehicleThrustSetpoint()
        thrust.timestamp = now
        thrust.timestamp_sample = now
        thrust.xyz = [float(self.latestSetpoint[3]), float(self.latestSetpoint[4]), float(self.latestSetpoint[5])]
        self.thrustPub.publish(thrust)
        self.sentSetpoints += 1
        if self.latencyTrace:
            print(
                "LAT SETPOINT_DDS seq=%d t=%.9f px4us=%.6f simstamp=%.6f"
                % (self.latestSeq, time.monotonic(), now * 1e-6, self.latestSimTime),
                flush=True)
        if self.sentSetpoints == 1:
            self.get_logger().info(
                "SETPOINT stream received from %s value=%s" % (
                    self.peerAddr,
                    np.round(self.latestSetpoint, 4).tolist()))
        if self.sentSetpoints % 2000 == 0:
            self.get_logger().info(
                "SETPOINT sent=%d" % self.sentSetpoints)


def main(args=None):
    rclpy.init(args=args)
    node = Px4AllocBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()