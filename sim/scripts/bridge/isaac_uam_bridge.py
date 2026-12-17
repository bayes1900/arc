#!/usr/bin/python3

import os
import struct
import sys
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState, PointCloud2, PointField
import tf2_ros

from arcmsgs.msg import ActuatorWrench, AttitudeCommand, TaskStatus, UamCommand
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from udp.uam_udp_protocol import (
    TASK_STATUS_PORT,
    UdpCommandSender,
    UdpSensorReceiver,
    UdpStateReceiver,
    UdpTaskStatusReceiver,
)


class IsaacUamBridge(Node):
    def __init__(self):
        super().__init__("isaac_uam_bridge")
        self.statePort = int(self.declare_parameter("state_port", 46000).value)
        self.commandPort = int(self.declare_parameter("command_port", 46001).value)
        self.sensorPort = int(self.declare_parameter("sensor_port", 46002).value)
        self.taskStatusPort = int(self.declare_parameter(
            "task_status_port", TASK_STATUS_PORT).value)
        self.publishSensors = bool(self.declare_parameter(
            "publish_sensors", True).value)
        self.publishOdom = bool(self.declare_parameter(
            "publish_odom", True).value)
        self.truthOdomTopic = str(self.declare_parameter(
            "truth_odom_topic", "").value)
        self.isaacHost = str(self.declare_parameter("isaac_host", "127.0.0.1").value)
        self.odomFrame = str(self.declare_parameter("odom_frame", "world").value)
        self.baseFrame = str(self.declare_parameter("base_frame", "base_link").value)
        self.objectFrame = str(self.declare_parameter(
            "object_frame", self.baseFrame).value)
        self.jointNames = list(self.declare_parameter(
            "joint_names",
            [
                "arm_link1_yaw_joint",
                "arm_link2_pitch_joint",
                "arm_link3_pitch_joint",
                "arm_link4_pitch_joint",
                "arm_lfinger_joint",
                "arm_rfinger_joint",
            ],
        ).value)
        self.publishRate = float(self.declare_parameter("publish_rate", 100.0).value)
        self.publishSimStamp = bool(self.declare_parameter(
            "publish_sim_stamp", True).value)
        self.lidarDropStart = float(self.declare_parameter(
            "lidar_drop_start", -1.0).value)
        self.lidarDropDuration = float(self.declare_parameter(
            "lidar_drop_duration", 0.0).value)
        self.imuDropStart = float(self.declare_parameter(
            "imu_drop_start", -1.0).value)
        self.imuDropDuration = float(self.declare_parameter(
            "imu_drop_duration", 0.0).value)
        self.lidarDropLogged = False
        self.imuDropLogged = False
        self.commandSource = str(self.declare_parameter("command_source", "attitude").value)
        self.latencyTrace = os.environ.get("LATENCY_TRACE") == "1"
        self.commandSeq = 0
        self.stateSeq = 0
        self.latencyPrintDivider = 10

        self.stateReceiver = UdpStateReceiver(port=self.statePort)
        self.commandSender = UdpCommandSender(host=self.isaacHost, port=self.commandPort)
        self.sensorReceiver = UdpSensorReceiver(port=self.sensorPort)
        self.taskStatusReceiver = UdpTaskStatusReceiver(port=self.taskStatusPort)

        self.odomPub = self.create_publisher(Odometry, "odom_world", 5)
        self.truthOdomPub = None
        if self.truthOdomTopic:
            self.truthOdomPub = self.create_publisher(
                Odometry, self.truthOdomTopic, 100)
        self.jointPub = self.create_publisher(JointState, "joint_states", 5)
        self.actuatorWrenchPub = self.create_publisher(
            ActuatorWrench, "actuator/wrench", 20)
        self.wrenchTruthPub = self.create_publisher(
            ActuatorWrench, "sim/wrench_truth", 20)
        self.clockPub = self.create_publisher(Clock, "/clock", 10)
        self.lidarPub = self.create_publisher(PointCloud2, "sensor/lidar_1", 10)
        self.imuPub = self.create_publisher(Imu, "sensor/imu_1", 200)
        self.detectionPub = self.create_publisher(
            Detection3DArray, "/tracking/output", 10)
        self.taskStatusPub = self.create_publisher(
            TaskStatus, "sim/task_status", 10)
        if self.commandSource == "attitude":
            self.commandSub = self.create_subscription(
                AttitudeCommand, "control/attitude_cmd", self.onAttitudeCommand, 10)
        else:
            self.commandSub = self.create_subscription(
                UamCommand, "control/uam_cmd", self.onCommand, 10)
        self.tfBroadcaster = tf2_ros.TransformBroadcaster(self)

        self.timer = self.create_timer(1.0 / self.publishRate, self.onTimer)
        self.get_logger().info(
            "isaac bridge state_port=%d command_port=%d isaac_host=%s source=%s"
            % (self.statePort, self.commandPort, self.isaacHost, self.commandSource)
        )

    def onCommand(self, message):
        self.commandSeq += 1
        if self.latencyTrace:
            now = self.get_clock().now()
            stamp = rclpy.time.Time.from_msg(message.header.stamp)
            age = (now - stamp).nanoseconds * 1e-9
            if self.commandSeq % self.latencyPrintDivider == 0:
                print(
                    "LAT CMD_BRIDGE seq=%d t=%.9f age=%.6f"
                    % (self.commandSeq, time.monotonic(), age),
                    flush=True)
        self.commandSender.send(
            [message.force.x, message.force.y, message.force.z],
            [message.torque.x, message.torque.y, message.torque.z],
            list(message.arm_joint),
            message.gripper,
            message.mode,
            self.commandSeq,
        )

    def onAttitudeCommand(self, message):
        self.commandSeq += 1
        if self.latencyTrace:
            now = self.get_clock().now()
            stamp = rclpy.time.Time.from_msg(message.header.stamp)
            age = (now - stamp).nanoseconds * 1e-9
            if self.commandSeq % self.latencyPrintDivider == 0:
                print(
                    "LAT CMD_BRIDGE seq=%d t=%.9f age=%.6f"
                    % (self.commandSeq, time.monotonic(), age),
                    flush=True)
        self.commandSender.sendAttitude(
            [
                message.orientation.w,
                message.orientation.x,
                message.orientation.y,
                message.orientation.z,
            ],
            [message.torque.x, message.torque.y, message.torque.z],
            message.thrust,
            list(message.arm_joint),
            message.gripper,
            message.mode,
            self.commandSeq,
        )

    @staticmethod
    def quatConj(quat):
        return [quat[0], -quat[1], -quat[2], -quat[3]]

    @staticmethod
    def quatMul(lhs, rhs):
        lw, lx, ly, lz = lhs
        rw, rx, ry, rz = rhs
        return [
            lw * rw - lx * rx - ly * ry - lz * rz,
            lw * rx + lx * rw + ly * rz - lz * ry,
            lw * ry - lx * rz + ly * rw + lz * rx,
            lw * rz + lx * ry - ly * rx + lz * rw,
        ]

    @staticmethod
    def quatToMatrix(quat):
        w, x, y, z = quat
        norm = w * w + x * x + y * y + z * z
        if norm < 1e-12:
            return np.eye(3)
        scale = 2.0 / norm
        return np.array([
            [1.0 - scale * (y * y + z * z), scale * (x * y - w * z),
             scale * (x * z + w * y)],
            [scale * (x * y + w * z), 1.0 - scale * (x * x + z * z),
             scale * (y * z - w * x)],
            [scale * (x * z - w * y), scale * (y * z + w * x),
             1.0 - scale * (x * x + y * y)],
        ])

    def bodyRelativeObjectPose(self, objectState, truthState):
        objectPosition = np.asarray(objectState["position"], dtype=np.float64)
        objectQuat = objectState["orientation"]
        truthPosition = np.asarray(truthState["position"], dtype=np.float64)
        truthQuat = truthState["orientation"]
        truthRotation = self.quatToMatrix(truthQuat)
        relativePosition = truthRotation.T @ (objectPosition - truthPosition)
        relativeQuat = self.quatMul(
            self.quatConj(truthQuat), objectQuat)
        return relativePosition.tolist(), relativeQuat

    def publishObjectDetection(self, objectState, stamp, truthState=None):
        frameId = str(objectState.get("frame", self.objectFrame))
        position = objectState["position"]
        orientation = objectState["orientation"]
        if frameId == self.baseFrame and truthState is not None:
            position, orientation = self.bodyRelativeObjectPose(
                objectState, truthState)
        detection = Detection3DArray()
        detection.header.stamp = stamp
        detection.header.frame_id = frameId
        item = Detection3D()
        item.header = detection.header
        item.bbox.center.position.x = float(position[0])
        item.bbox.center.position.y = float(position[1])
        item.bbox.center.position.z = float(position[2])
        item.bbox.center.orientation.w = float(orientation[0])
        item.bbox.center.orientation.x = float(orientation[1])
        item.bbox.center.orientation.y = float(orientation[2])
        item.bbox.center.orientation.z = float(orientation[3])
        item.bbox.size.x = 0.07
        item.bbox.size.y = 0.07
        item.bbox.size.z = 0.10
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = "target"
        hypothesis.hypothesis.score = 1.0
        item.results.append(hypothesis)
        detection.detections.append(item)
        self.detectionPub.publish(detection)

    def pollSensors(self):
        if not self.publishSensors:
            return
        sensors = self.sensorReceiver.receive()
        lidar = sensors.get("lidar")
        if lidar is not None:
            self.publishLidar(lidar)
        imu = sensors.get("imu")
        if imu is not None:
            self.publishImu(imu)

    def pollTaskStatus(self):
        status = self.taskStatusReceiver.receive()
        if status is None:
            return
        message = TaskStatus()
        stampValue = float(status.get("stamp", 0.0))
        if self.publishSimStamp and stampValue >= 0.0:
            message.header.stamp = self.sensorStamp(stampValue)
        else:
            message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.odomFrame
        message.task = str(status.get("task", ""))
        message.success = bool(status.get("success", False))
        message.done = bool(status.get("done", False))
        message.criteria_names = [
            str(name) for name in status.get("criteria_names", [])]
        message.criteria_values = [
            bool(value) for value in status.get("criteria_values", [])]
        message.progress = float(status.get("progress", 0.0))
        message.detail = str(status.get("detail", ""))
        self.taskStatusPub.publish(message)

    def sensorStamp(self, value):
        stamp = Time()
        seconds = float(value)
        stamp.sec = int(seconds)
        stamp.nanosec = int((seconds - stamp.sec) * 1e9)
        if stamp.nanosec < 0:
            stamp.nanosec += 1000000000
            stamp.sec -= 1
        return stamp

    @staticmethod
    def inDropWindow(stamp, start, duration):
        return start >= 0.0 and duration > 0.0 and start <= stamp <= start + duration

    def publishLidar(self, sensor):
        stamp = float(sensor.get("stamp", 0.0))
        if self.inDropWindow(stamp, self.lidarDropStart, self.lidarDropDuration):
            if not self.lidarDropLogged:
                self.get_logger().warn("LIDAR_DROP active at %.3f" % stamp)
                self.lidarDropLogged = True
            return
        points = sensor.get("points", [])
        message = PointCloud2()
        message.header.stamp = self.sensorStamp(sensor.get("stamp", 0.0))
        message.header.frame_id = self.baseFrame
        message.height = 1
        message.width = len(points)
        message.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name="time", offset=16, datatype=PointField.FLOAT32, count=1),
        ]
        message.is_bigendian = False
        message.point_step = 20
        message.row_step = message.point_step * message.width
        message.is_dense = True
        message.data = b"".join(
            struct.pack("<5f", point[0], point[1], point[2], point[3], point[4])
            for point in points)
        self.lidarPub.publish(message)

    def publishImu(self, sensor):
        stamp = float(sensor.get("stamp", 0.0))
        if self.inDropWindow(stamp, self.imuDropStart, self.imuDropDuration):
            if not self.imuDropLogged:
                self.get_logger().warn("IMU_DROP active at %.3f" % stamp)
                self.imuDropLogged = True
            return
        message = Imu()
        message.header.stamp = self.sensorStamp(sensor.get("stamp", 0.0))
        message.header.frame_id = self.baseFrame
        accel = sensor.get("accel", [0.0, 0.0, 0.0])
        gyro = sensor.get("gyro", [0.0, 0.0, 0.0])
        message.linear_acceleration.x = float(accel[0])
        message.linear_acceleration.y = float(accel[1])
        message.linear_acceleration.z = float(accel[2])
        message.angular_velocity.x = float(gyro[0])
        message.angular_velocity.y = float(gyro[1])
        message.angular_velocity.z = float(gyro[2])
        message.orientation.w = 1.0
        self.imuPub.publish(message)

    def onTimer(self):
        self.pollSensors()
        self.pollTaskStatus()
        state = self.stateReceiver.receive()
        if state is None:
            return

        self.stateSeq += 1
        if self.latencyTrace and self.stateSeq % self.latencyPrintDivider == 0:
            print(
                "LAT STATE_BRIDGE seq=%d remote_seq=%d t=%.9f sim_stamp=%.6f"
                % (self.stateSeq, int(state.get("seq", 0)),
                   time.monotonic(), float(state.get("stamp", 0.0))),
                flush=True)

        if self.publishSimStamp:
            stamp = Time()
            simStamp = float(state.get("stamp", 0.0))
            stamp.sec = int(simStamp)
            stamp.nanosec = int((simStamp - int(simStamp)) * 1e9)
            if stamp.nanosec < 0:
                stamp.nanosec += 1000000000
                stamp.sec -= 1

            clock = Clock()
            clock.clock = stamp
            self.clockPub.publish(clock)
        else:
            stamp = self.get_clock().now().to_msg()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odomFrame
        odom.child_frame_id = self.baseFrame
        odom.pose.pose.position.x = state["position"][0]
        odom.pose.pose.position.y = state["position"][1]
        odom.pose.pose.position.z = state["position"][2]
        odom.pose.pose.orientation.w = state["orientation"][0]
        odom.pose.pose.orientation.x = state["orientation"][1]
        odom.pose.pose.orientation.y = state["orientation"][2]
        odom.pose.pose.orientation.z = state["orientation"][3]
        odom.twist.twist.linear.x = state["linear_velocity"][0]
        odom.twist.twist.linear.y = state["linear_velocity"][1]
        odom.twist.twist.linear.z = state["linear_velocity"][2]
        odom.twist.twist.angular.x = state["angular_velocity"][0]
        odom.twist.twist.angular.y = state["angular_velocity"][1]
        odom.twist.twist.angular.z = state["angular_velocity"][2]
        if self.publishOdom:
            self.odomPub.publish(odom)
        if self.truthOdomPub is not None:
            self.truthOdomPub.publish(odom)

        joints = JointState()
        joints.header.stamp = stamp
        joints.name = list(self.jointNames)
        joints.position = [float(v) for v in state["joint_position"]]
        joints.velocity = [float(v) for v in state["joint_velocity"]]
        self.jointPub.publish(joints)

        actuatorWrench = state.get("actuator_wrench")
        if actuatorWrench is not None:
            wrench = ActuatorWrench()
            wrench.header.stamp = stamp
            wrench.header.frame_id = self.odomFrame
            wrench.force_world.x = float(actuatorWrench["force_world"][0])
            wrench.force_world.y = float(actuatorWrench["force_world"][1])
            wrench.force_world.z = float(actuatorWrench["force_world"][2])
            wrench.torque_body.x = float(actuatorWrench["torque_body"][0])
            wrench.torque_body.y = float(actuatorWrench["torque_body"][1])
            wrench.torque_body.z = float(actuatorWrench["torque_body"][2])
            self.actuatorWrenchPub.publish(wrench)

        disturbanceTruth = state.get("disturbance_truth")
        if disturbanceTruth is not None:
            truth = ActuatorWrench()
            truth.header.stamp = stamp
            truth.header.frame_id = self.odomFrame
            truth.force_world.x = float(disturbanceTruth["force_world"][0])
            truth.force_world.y = float(disturbanceTruth["force_world"][1])
            truth.force_world.z = float(disturbanceTruth["force_world"][2])
            truth.torque_body.x = float(disturbanceTruth["torque_body"][0])
            truth.torque_body.y = float(disturbanceTruth["torque_body"][1])
            truth.torque_body.z = float(disturbanceTruth["torque_body"][2])
            self.wrenchTruthPub.publish(truth)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.odomFrame
        transform.child_frame_id = self.baseFrame
        transform.transform.translation.x = state["position"][0]
        transform.transform.translation.y = state["position"][1]
        transform.transform.translation.z = state["position"][2]
        transform.transform.rotation.w = state["orientation"][0]
        transform.transform.rotation.x = state["orientation"][1]
        transform.transform.rotation.y = state["orientation"][2]
        transform.transform.rotation.z = state["orientation"][3]
        if self.publishOdom:
            self.tfBroadcaster.sendTransform(transform)

        if "object" in state:
            self.publishObjectDetection(state["object"], stamp, state)

    def destroy_node(self):
        self.sensorReceiver.close()
        self.stateReceiver.close()
        self.commandSender.close()
        self.taskStatusReceiver.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = IsaacUamBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
