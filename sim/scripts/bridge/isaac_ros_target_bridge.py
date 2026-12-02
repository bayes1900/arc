#!/usr/bin/python3

import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
import tf2_geometry_msgs
import tf2_ros
from vision_msgs.msg import Detection3DArray

from arcmsgs.msg import TargetPose


class TargetPoseBridge(Node):
    def __init__(self):
        super().__init__("target_pose_bridge")
        self.trackingTopic = str(self.declare_parameter(
            "tracking_topic", "/tracking/output").value)
        self.estimationTopic = str(self.declare_parameter(
            "estimation_topic", "/pose_estimation/output").value)
        self.worldFrame = str(self.declare_parameter("world_frame", "world").value)
        self.outputTopic = str(self.declare_parameter(
            "output_topic", "perception/object_pose").value)
        self.publishRate = float(self.declare_parameter("publish_rate", 30.0).value)
        self.maxAge = float(self.declare_parameter("max_age", 0.3).value)
        self.maxReceiptAge = float(self.declare_parameter("max_receipt_age", 0.3).value)
        self.targetId = int(self.declare_parameter("target_id", 7).value)
        self.classId = str(self.declare_parameter("class_id", "target").value)
        self.velocityGain = float(self.declare_parameter("velocity_gain", 0.4).value)

        self.tfBuffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tfListener = tf2_ros.TransformListener(self.tfBuffer, self)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.trackingSub = self.create_subscription(
            Detection3DArray, self.trackingTopic,
            lambda msg: self.onDetection(msg, True), qos)
        self.estimationSub = self.create_subscription(
            Detection3DArray, self.estimationTopic,
            lambda msg: self.onDetection(msg, False), qos)
        self.posePub = self.create_publisher(TargetPose, self.outputTopic, 10)

        self.lastTracking = None
        self.lastEstimation = None
        self.lastTrackingReceipt = 0.0
        self.lastEstimationReceipt = 0.0
        self.previousPosition = None
        self.previousOrientation = None
        self.previousStamp = None
        self.linearVelocity = [0.0, 0.0, 0.0]
        self.angularVelocity = [0.0, 0.0, 0.0]

        self.timer = self.create_timer(1.0 / max(self.publishRate, 1.0), self.publish)
        self.get_logger().info(
            "target bridge tracking=%s estimation=%s -> %s"
            % (self.trackingTopic, self.estimationTopic, self.outputTopic)
        )

    def onDetection(self, message, tracking):
        now = self.get_clock().now().nanoseconds * 1e-9
        if tracking:
            self.lastTracking = message
            self.lastTrackingReceipt = now
        else:
            self.lastEstimation = message
            self.lastEstimationReceipt = now

    def selectMessage(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        trackingFresh = (
            self.lastTracking is not None
            and now - self.lastTrackingReceipt <= self.maxReceiptAge
        )
        if trackingFresh:
            return self.lastTracking
        if self.lastEstimation is not None and now - self.lastEstimationReceipt <= self.maxReceiptAge:
            return self.lastEstimation
        return None

    def publish(self):
        message = self.selectMessage()
        output = TargetPose()
        output.header.stamp = self.get_clock().now().to_msg()
        output.header.frame_id = self.worldFrame
        output.target_id = self.targetId
        output.class_id = self.classId
        output.valid = False

        if message is None or not message.detections:
            self.posePub.publish(output)
            return

        detection = message.detections[0]
        inputPose = PoseStamped()
        inputPose.header = message.header
        inputPose.pose = detection.bbox.center
        if not inputPose.header.frame_id:
            self.posePub.publish(output)
            return

        try:
            worldPose = self.tfBuffer.transform(
                inputPose, self.worldFrame, timeout=Duration(seconds=0.05))
        except Exception as error:
            self.get_logger().warn(
                "target transform failed: %s" % str(error),
                throttle_duration_sec=1.0,
            )
            self.posePub.publish(output)
            return

        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if stamp <= 0.0:
            stamp = output.header.stamp.sec + output.header.stamp.nanosec * 1e-9
        age = max(0.0, self.get_clock().now().nanoseconds * 1e-9 - stamp)
        output.header.stamp = message.header.stamp
        output.pose = worldPose.pose
        output.confidence = 1.0
        if detection.results:
            hypothesis = detection.results[0].hypothesis
            if hypothesis.class_id:
                output.class_id = hypothesis.class_id
            if hypothesis.score > 0.0:
                output.confidence = float(hypothesis.score)
        output.age_s = age
        output.valid = age <= self.maxAge

        position = [
            worldPose.pose.position.x,
            worldPose.pose.position.y,
            worldPose.pose.position.z,
        ]
        orientation = [
            worldPose.pose.orientation.w,
            worldPose.pose.orientation.x,
            worldPose.pose.orientation.y,
            worldPose.pose.orientation.z,
        ]

        if self.previousPosition is not None and stamp > self.previousStamp + 1e-4:
            dt = stamp - self.previousStamp
            rawLinear = [
                (position[i] - self.previousPosition[i]) / dt for i in range(3)
            ]
            rawAngular = self.quaternionDelta(
                self.previousOrientation, orientation, dt)
            for i in range(3):
                self.linearVelocity[i] += self.velocityGain * (
                    rawLinear[i] - self.linearVelocity[i])
                self.angularVelocity[i] += self.velocityGain * (
                    rawAngular[i] - self.angularVelocity[i])

        self.previousPosition = position
        self.previousOrientation = orientation
        self.previousStamp = stamp

        output.twist = Twist()
        output.twist.linear.x = self.linearVelocity[0]
        output.twist.linear.y = self.linearVelocity[1]
        output.twist.linear.z = self.linearVelocity[2]
        output.twist.angular.x = self.angularVelocity[0]
        output.twist.angular.y = self.angularVelocity[1]
        output.twist.angular.z = self.angularVelocity[2]

        covariance = [0.0] * 36
        for i in range(3):
            covariance[i * 6 + i] = 0.005 ** 2
            covariance[(i + 3) * 6 + (i + 3)] = 0.02 ** 2
        output.covariance = covariance
        self.posePub.publish(output)

    @staticmethod
    def quaternionDelta(previous, current, dt):
        w0, x0, y0, z0 = previous
        w1, x1, y1, z1 = current
        dw = w1 * w0 + x1 * x0 + y1 * y0 + z1 * z0
        dx = -w1 * x0 + x1 * w0 - y1 * z0 + z1 * y0
        dy = -w1 * y0 + x1 * z0 + y1 * w0 - z1 * x0
        dz = -w1 * z0 - x1 * y0 + y1 * x0 + z1 * w0
        if dw < 0.0:
            dx, dy, dz = -dx, -dy, -dz
        norm = math.sqrt(dx * dx + dy * dy + dz * dz)
        if norm < 1e-9:
            return [0.0, 0.0, 0.0]
        angle = 2.0 * math.atan2(norm, abs(dw))
        return [2.0 * angle * dx / (2.0 * norm * dt),
                2.0 * angle * dy / (2.0 * norm * dt),
                2.0 * angle * dz / (2.0 * norm * dt)]


def main():
    rclpy.init()
    node = TargetPoseBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
