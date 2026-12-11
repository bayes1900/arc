#!/usr/bin/python3

"""Compare a LIO odometry stream against the plant ground-truth odometry."""

import argparse
import bisect
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


class OdomProbe(Node):
    @staticmethod
    def yawFromQuaternion(q):
        w, x, y, z = q
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    def __init__(self, truthTopic, estimateTopic, tolerance, trace=False,
                 spike=False, spikeThreshold=0.1):
        super().__init__("lio_probe")
        self.tolerance = float(tolerance)
        self.trace = bool(trace)
        self.spike = bool(spike)
        self.spikeThreshold = float(spikeThreshold)
        self.lastSpikeStamp = -1.0
        self.truthStamps = []
        self.truthStates = []
        self.samples = []
        self.truthCount = 0
        self.estimateCount = 0
        self.startedAt = self.get_clock().now()
        self.create_subscription(Odometry, truthTopic, self.onTruth, 200)
        self.create_subscription(Odometry, estimateTopic, self.onEstimate, 200)
        self.create_timer(2.0, self.report)
        self.get_logger().info(
            "comparing %s against %s" % (estimateTopic, truthTopic))

    def onTruth(self, message):
        self.truthCount += 1
        self.truthStamps.append(message.header.stamp.sec
                                + message.header.stamp.nanosec * 1e-9)
        pose = message.pose.pose
        self.truthStates.append((
            pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.w, pose.orientation.x,
            pose.orientation.y, pose.orientation.z,
            message.twist.twist.linear.x, message.twist.twist.linear.y,
            message.twist.twist.linear.z))
        if len(self.truthStamps) > 4000:
            del self.truthStamps[:2000]
            del self.truthStates[:2000]

    def onEstimate(self, message):
        self.estimateCount += 1
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        index = bisect.bisect_left(self.truthStamps, stamp)
        candidates = [value for value in (index - 1, index)
                      if 0 <= value < len(self.truthStamps)]
        if not candidates:
            return
        best = min(candidates, key=lambda value: abs(self.truthStamps[value] - stamp))
        if abs(self.truthStamps[best] - stamp) > self.tolerance:
            return
        pose = message.pose.pose
        estimate = (
            pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.w, pose.orientation.x,
            pose.orientation.y, pose.orientation.z,
            message.twist.twist.linear.x, message.twist.twist.linear.y,
            message.twist.twist.linear.z)
        truth = self.truthStates[best]
        error = math.sqrt(sum(
            (estimate[axis] - truth[axis]) ** 2 for axis in range(3)))
        velocityError = math.sqrt(sum(
            (estimate[axis] - truth[axis]) ** 2 for axis in range(7, 10)))
        yawError = abs(self.yawFromQuaternion(estimate[3:7])
                       - self.yawFromQuaternion(truth[3:7]))
        yawError = math.atan2(math.sin(yawError), math.cos(yawError))
        dot = abs(sum(estimate[3 + axis] * truth[3 + axis]
                      for axis in range(4)))
        attitudeError = 2.0 * math.acos(min(1.0, max(-1.0, dot)))
        self.samples.append(
            (stamp, error, yawError, estimate, truth, velocityError,
             attitudeError))
        if (self.spike and velocityError > self.spikeThreshold
                and stamp - self.lastSpikeStamp > 0.05):
            self.lastSpikeStamp = stamp
            delta = [estimate[axis] - truth[axis] for axis in range(3)]
            deltaVelocity = [
                estimate[axis] - truth[axis] for axis in range(7, 10)]
            self.get_logger().warn(
                "LIO_SPIKE t=%.3f dv=%.3f v=(%.3f,%.3f,%.3f) "
                "tv=(%.3f,%.3f,%.3f) dp=(%.3f,%.3f,%.3f)" % (
                    stamp, velocityError,
                    estimate[7], estimate[8], estimate[9],
                    truth[7], truth[8], truth[9],
                    delta[0], delta[1], delta[2]))

    def report(self):
        if not self.samples:
            self.get_logger().warn(
                "no paired samples yet (truth=%d estimate=%d)" % (
                    self.truthCount, self.estimateCount))
            return
        errors = [sample[1] for sample in self.samples]
        yawErrors = [abs(sample[2]) for sample in self.samples]
        velocityErrors = [sample[5] for sample in self.samples]
        attitudeErrors = [sample[6] for sample in self.samples]
        rms = math.sqrt(sum(value * value for value in errors) / len(errors))
        velocityRms = math.sqrt(sum(
            value * value for value in velocityErrors) / len(velocityErrors))
        latest = self.samples[-1]
        self.get_logger().info(
            "LIO_EVAL n=%d pos_rms=%.4f pos_max=%.4f yaw_max=%.4f "
            "vel_rms=%.4f vel_max=%.4f att_max=%.4f "
            "truth_rx=%d estimate_rx=%d "
            "est=(%.3f,%.3f,%.3f) truth=(%.3f,%.3f,%.3f) t=%.3f" % (
                len(errors), rms, max(errors), max(yawErrors),
                velocityRms, max(velocityErrors), max(attitudeErrors),
                self.truthCount, self.estimateCount,
                latest[3][0], latest[3][1], latest[3][2],
                latest[4][0], latest[4][1], latest[4][2], latest[0]))
        if self.trace:
            delta = [latest[3][axis] - latest[4][axis] for axis in range(3)]
            deltaVelocity = [
                latest[3][axis] - latest[4][axis] for axis in range(7, 10)]
            self.get_logger().info(
                "LIO_TRACE t=%.2f dp=(%.3f,%.3f,%.3f) dv=(%.3f,%.3f,%.3f) "
                "v=(%.3f,%.3f,%.3f) tv=(%.3f,%.3f,%.3f)" % (
                    latest[0], delta[0], delta[1], delta[2],
                    deltaVelocity[0], deltaVelocity[1], deltaVelocity[2],
                    latest[3][7], latest[3][8], latest[3][9],
                    latest[4][7], latest[4][8], latest[4][9]))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--truth-topic", default="/odom_world")
    parser.add_argument("--estimate-topic", default="/lio/odom")
    parser.add_argument("--tolerance", type=float, default=0.05)
    parser.add_argument("--trace", action="store_true", default=False)
    parser.add_argument("--spike", action="store_true", default=False)
    parser.add_argument("--spike-threshold", type=float, default=0.1)
    arguments = parser.parse_args()
    rclpy.init()
    node = OdomProbe(
        arguments.truth_topic, arguments.estimate_topic, arguments.tolerance,
        arguments.trace, arguments.spike, arguments.spike_threshold)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.report()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()