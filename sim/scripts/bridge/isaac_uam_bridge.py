#!/usr/bin/python3

import os
import sys

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
import tf2_ros

from arcmsgs.msg import AttitudeCommand, UamCommand
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from udp.uam_udp_protocol import UdpCommandSender, UdpStateReceiver


class IsaacUamBridge(Node):
    def __init__(self):
        super().__init__("isaac_uam_bridge")
        self.statePort = int(self.declare_parameter("state_port", 46000).value)
        self.commandPort = int(self.declare_parameter("command_port", 46001).value)
        self.isaacHost = str(self.declare_parameter("isaac_host", "127.0.0.1").value)
        self.odomFrame = str(self.declare_parameter("odom_frame", "world").value)
        self.baseFrame = str(self.declare_parameter("base_frame", "base_link").value)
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
        self.commandSource = str(self.declare_parameter("command_source", "attitude").value)

        self.stateReceiver = UdpStateReceiver(port=self.statePort)
        self.commandSender = UdpCommandSender(host=self.isaacHost, port=self.commandPort)

        self.odomPub = self.create_publisher(Odometry, "odom_world", 20)
        self.jointPub = self.create_publisher(JointState, "joint_states", 50)
        self.detectionPub = self.create_publisher(
            Detection3DArray, "/tracking/output", 10)
        self.tipPub = self.create_publisher(PoseStamped, "grasp/tip_pose", 20)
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
        self.commandSender.send(
            [message.force.x, message.force.y, message.force.z],
            [message.torque.x, message.torque.y, message.torque.z],
            list(message.arm_joint),
            message.gripper,
            message.mode,
        )

    def onAttitudeCommand(self, message):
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
        )

    def publishObjectDetection(self, objectState, stamp):
        detection = Detection3DArray()
        detection.header.stamp = stamp
        detection.header.frame_id = self.odomFrame
        item = Detection3D()
        item.header = detection.header
        item.bbox.center.position.x = float(objectState["position"][0])
        item.bbox.center.position.y = float(objectState["position"][1])
        item.bbox.center.position.z = float(objectState["position"][2])
        item.bbox.center.orientation.w = float(objectState["orientation"][0])
        item.bbox.center.orientation.x = float(objectState["orientation"][1])
        item.bbox.center.orientation.y = float(objectState["orientation"][2])
        item.bbox.center.orientation.z = float(objectState["orientation"][3])
        item.bbox.size.x = 0.07
        item.bbox.size.y = 0.07
        item.bbox.size.z = 0.10
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = "target"
        hypothesis.hypothesis.score = 1.0
        item.results.append(hypothesis)
        detection.detections.append(item)
        self.detectionPub.publish(detection)

    def onTimer(self):
        state = self.stateReceiver.receive()
        if state is None:
            return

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
        self.odomPub.publish(odom)

        joints = JointState()
        joints.header.stamp = stamp
        joints.name = list(self.jointNames)
        joints.position = [float(v) for v in state["joint_position"]]
        joints.velocity = [float(v) for v in state["joint_velocity"]]
        self.jointPub.publish(joints)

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
        self.tfBroadcaster.sendTransform(transform)

        if "tip" in state:
            tip = PoseStamped()
            tip.header.stamp = stamp
            tip.header.frame_id = self.odomFrame
            tip.pose.position.x = state["tip"][0]
            tip.pose.position.y = state["tip"][1]
            tip.pose.position.z = state["tip"][2]
            tip.pose.orientation.w = 1.0
            self.tipPub.publish(tip)
        if "object" in state:
            self.publishObjectDetection(state["object"], stamp)

    def destroy_node(self):
        self.stateReceiver.close()
        self.commandSender.close()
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
