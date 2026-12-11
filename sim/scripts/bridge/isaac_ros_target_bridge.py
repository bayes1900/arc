#!/usr/bin/python3

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from vision_msgs.msg import Detection3DArray

from arcmsgs.msg import TargetPose


class TargetPoseBridge(Node):
    def __init__(self):
        super().__init__("target_pose_bridge")
        self.trackingTopic = str(self.declare_parameter(
            "tracking_topic", "/tracking/output").value)
        self.estimationTopic = str(self.declare_parameter(
            "estimation_topic", "/pose_estimation/output").value)
        self.targetFrame = str(self.declare_parameter(
            "target_frame", "base_link").value)
        self.outputTopic = str(self.declare_parameter(
            "output_topic", "perception/object_pose").value)
        self.publishRate = float(self.declare_parameter(
            "publish_rate", 30.0).value)
        self.maxAge = float(self.declare_parameter("max_age", 0.3).value)
        self.maxReceiptAge = float(self.declare_parameter(
            "max_receipt_age", 0.3).value)
        self.targetId = int(self.declare_parameter("target_id", 7).value)
        self.classId = str(self.declare_parameter(
            "class_id", "target").value)
        self.velocityGain = float(self.declare_parameter(
            "velocity_gain", 0.4).value)
        self.detectionDelay = float(self.declare_parameter(
            "detection_delay", 0.0).value)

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
        self.pending = []

        self.timer = self.create_timer(
            1.0 / max(self.publishRate, 1.0), self.publish)
        self.get_logger().info(
            "target bridge tracking=%s estimation=%s frame=%s delay=%.3f -> %s"
            % (self.trackingTopic, self.estimationTopic,
               self.targetFrame, self.detectionDelay, self.outputTopic))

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
        if (self.lastEstimation is not None
                and now - self.lastEstimationReceipt <= self.maxReceiptAge):
            return self.lastEstimation
        return None

    def makeEmpty(self):
        output = TargetPose()
        output.header.stamp = self.get_clock().now().to_msg()
        output.header.frame_id = self.targetFrame
        output.target_id = self.targetId
        output.class_id = self.classId
        output.valid = False
        return output

    def flushPending(self, now):
        while self.pending and self.pending[0][0] <= now:
            _, message, _ = self.pending.pop(0)
            self.publishDetection(message)

    def publish(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.flushPending(now)
        message = self.selectMessage()
        if message is None or not message.detections:
            self.posePub.publish(self.makeEmpty())
            return
        if message.header.frame_id != self.targetFrame:
            self.get_logger().warn(
                "drop detection: frame=%s expected=%s"
                % (message.header.frame_id, self.targetFrame),
                throttle_duration_sec=1.0,
            )
            self.posePub.publish(self.makeEmpty())
            return
        if self.detectionDelay > 0.0:
            stamp = (message.header.stamp.sec
                     + message.header.stamp.nanosec * 1e-9)
            if not self.pending or self.pending[-1][2] != stamp:
                self.pending.append((now + self.detectionDelay, message, stamp))
            return
        self.publishDetection(message)

    def publishDetection(self, message):
        detection = message.detections[0]
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = (message.header.stamp.sec
                 + message.header.stamp.nanosec * 1e-9)
        output = self.makeEmpty()
        if stamp <= 0.0:
            stamp = now
            output.header.stamp = self.get_clock().now().to_msg()
        else:
            output.header.stamp = message.header.stamp
        age = max(0.0, now - stamp)
        output.pose = detection.bbox.center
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
            output.pose.position.x,
            output.pose.position.y,
            output.pose.position.z,
        ]
        orientation = [
            output.pose.orientation.w,
            output.pose.orientation.x,
            output.pose.orientation.y,
            output.pose.orientation.z,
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
        if self.detectionDelay > 0.0:
            self.get_logger().info(
                "publish age=%.3f stamp=%.3f" % (age, stamp),
                throttle_duration_sec=1.0,
            )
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