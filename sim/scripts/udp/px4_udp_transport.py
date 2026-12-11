"""UDP IPC transport for the live-PX4 co-simulation.

The Isaac co-simulation runs in the conda Python 3.12 environment, while ROS 2 Humble / rclpy
and ``px4_msgs`` are built for the system Python 3.10, so the Isaac process cannot import rclpy
directly. This transport therefore talks to a small ROS 2 bridge process
(``px4_alloc_bridge``) over plain UDP on localhost:

    Isaac (this transport)  --setpoint(6 floats)-->  bridge  --DDS-->  PX4

Motor commands come back through the HIL MAVLink link owned by ``px4_hil_bridge``.
Only the standard library is used, so it imports cleanly under both Python 3.10 and 3.12.
"""

import socket
import struct
import time


class UdpPx4Transport:
    setpointCount = 8

    def __init__(
        self,
        sendPort,
        sendHost="127.0.0.1",
    ):
        self.sendHost = sendHost
        self.sendPort = int(sendPort)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.lastSendTime = 0.0
        self.sentSetpoints = 0

    def sendSetpoint(self, setpoint, simTime=0.0):
        self.sentSetpoints += 1
        values = [float(v) for v in setpoint[:6]]
        values.append(float(self.sentSetpoints))
        values.append(float(simTime))
        payload = struct.pack("<8f", *values)
        self.lastSendTime = time.monotonic()
        self.sock.sendto(payload, (self.sendHost, self.sendPort))

    def close(self):
        self.sock.close()