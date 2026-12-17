#!/usr/bin/env python3

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from uam_udp_protocol import (
    SENSOR_PORT,
    TASK_STATUS_PORT,
    UdpCommandReceiver,
    UdpSensorSender,
    UdpStateSender,
    UdpTaskStatusSender,
)


class IsaacUamSide:
    """UDP endpoint for the Isaac Sim process.

    The ROS 2 bridge runs in the ROS Python environment and owns rclpy. This
    helper only uses standard Python sockets, so it can run inside Isaac Lab's
    Python environment.

    Typical integration inside the AM-Bench loop::

        side = IsaacUamSide()
        while simulation_app.is_running():
            command = side.pollCommand()
            if command is not None:
                robot_io.apply(RobotCommand(
                    force_b=torch.tensor(command["force"], device=device),
                    torque_b=torch.tensor(command["torque"], device=device),
                    arm_position_targets=torch.tensor([command["joint"]], device=device),
                    gripper_position_targets=...,
                ))
            env.step(action)
            side.sendState(
                stamp=env_unwrapped.common_step_counter * env_unwrapped.step_dt,
                position=...,
                orientation=...,
                linearVelocity=...,
                angularVelocity=...,
                jointPosition=...,
                jointVelocity=...,
                gripper=...,
            )
    """

    def __init__(self, rosHost="127.0.0.1", statePort=46000, commandPort=46001,
                 sensorPort=SENSOR_PORT, taskStatusPort=TASK_STATUS_PORT):
        self.commandReceiver = UdpCommandReceiver(host="0.0.0.0", port=commandPort)
        self.stateSender = UdpStateSender(host=rosHost, port=statePort)
        self.sensorSender = UdpSensorSender(host=rosHost, port=sensorPort)
        self.taskStatusSender = UdpTaskStatusSender(host=rosHost, port=taskStatusPort)

    def sendState(
        self,
        stamp,
        position,
        orientation,
        linearVelocity,
        angularVelocity,
        jointPosition,
        jointVelocity,
        gripper,
        objectPose=None,
        seq=0,
        actuatorWrench=None,
        disturbanceTruth=None,
    ):
        self.stateSender.send(
            stamp,
            position,
            orientation,
            linearVelocity,
            angularVelocity,
            jointPosition,
            jointVelocity,
            gripper,
            objectPose,
            seq,
            actuatorWrench,
            disturbanceTruth,
        )

    def pollCommand(self):
        return self.commandReceiver.receive()

    def sendLidar(self, stamp, points, seq=0):
        self.sensorSender.sendLidar(stamp, points, seq)

    def sendImu(self, stamp, accel, gyro, seq=0):
        self.sensorSender.sendImu(stamp, accel, gyro, seq)

    def sendTaskStatus(
        self,
        task,
        success,
        done,
        criteria=None,
        progress=0.0,
        detail="",
        stamp=0.0,
        seq=0,
    ):
        self.taskStatusSender.send(
            task,
            success,
            done,
            criteria,
            progress,
            detail,
            stamp,
            seq,
        )

    def close(self):
        self.commandReceiver.close()
        self.stateSender.close()
        self.sensorSender.close()
        self.taskStatusSender.close()


if __name__ == "__main__":
    print("IsaacUamSide is a library; import it from the Isaac Lab script.")
