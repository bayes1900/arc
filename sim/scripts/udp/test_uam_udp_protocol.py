#!/usr/bin/env python3

import unittest

from uam_udp_protocol import (
    UdpTaskStatusReceiver,
    UdpTaskStatusSender,
    decodeCommand,
    decodeState,
    decodeTaskStatus,
    encodeCommand,
    encodeState,
    encodeTaskStatus,
)


class UdpProtocolTest(unittest.TestCase):
    def testStateRoundTripIncludesDisturbanceTruth(self):
        payload = encodeState(
            1.25,
            [1.0, 2.0, 3.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.1, 0.2, 0.3],
            [0.01, 0.02, 0.03],
            [0.0, 1.4, 1.3, 1.4, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            0.5,
            disturbanceTruth={
                "force_world": [1.0, 2.0, 3.0],
                "torque_body": [0.0, 0.0, 0.5],
            },
        )
        state = decodeState(payload)
        self.assertIsNotNone(state)
        self.assertNotIn("actuator_wrench", state)
        self.assertEqual(state["disturbance_truth"]["force_world"], [1.0, 2.0, 3.0])
        self.assertEqual(state["disturbance_truth"]["torque_body"], [0.0, 0.0, 0.5])

    def testStateRoundTripWithoutWrench(self):
        payload = encodeState(
            0.5,
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            0.0,
        )
        state = decodeState(payload)
        self.assertNotIn("actuator_wrench", state)
        self.assertNotIn("disturbance_truth", state)

    def testStateRoundTripIncludesObjectFrame(self):
        payload = encodeState(
            1.0,
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0],
            0.0,
            objectPose={
                "position": [1.9, 0.1, 1.0],
                "orientation": [0.5, -0.5, -0.5, 0.5],
                "frame": "world",
            },
        )
        state = decodeState(payload)
        self.assertIsNotNone(state)
        self.assertEqual(state["object"]["frame"], "world")
        self.assertEqual(state["object"]["position"], [1.9, 0.1, 1.0])
        self.assertEqual(
            state["object"]["orientation"], [0.5, -0.5, -0.5, 0.5])

    def testStateRoundTripIncludesEscTelemetry(self):
        payload = encodeState(
            2.0,
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 1.4, 1.3, 1.4, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            0.0,
            esc={
                "stamp": 2.0,
                "seq": 4,
                "thrust": [10.0, 11.0, 12.0, 13.0],
                "motor_norm": [0.4, 0.45, 0.5, 0.55],
                "rpm": [1000.0, 1100.0, 1200.0, 1300.0],
                "valid": True,
            },
        )
        state = decodeState(payload)
        self.assertIsNotNone(state)
        self.assertEqual(state["esc"]["stamp"], 2.0)
        self.assertEqual(state["esc"]["seq"], 4)
        self.assertEqual(state["esc"]["thrust"], [10.0, 11.0, 12.0, 13.0])
        self.assertEqual(state["esc"]["motor_norm"], [0.4, 0.45, 0.5, 0.55])
        self.assertIs(state["esc"]["valid"], True)

    def testCommandRoundTrip(self):
        payload = encodeCommand(
            [1.0, 2.0, 3.0], [0.1, 0.2, 0.3],
            [0.0, 1.4, 1.3, 1.4], 0.5, seq=7)
        command = decodeCommand(payload)
        self.assertEqual(command["seq"], 7)
        self.assertEqual(command["kind"], "wrench")
        self.assertEqual(command["force"], [1.0, 2.0, 3.0])
        self.assertEqual(command["torque"], [0.1, 0.2, 0.3])
        self.assertEqual(command["joint"], [0.0, 1.4, 1.3, 1.4])
        self.assertNotIn("mode", command)

    def testTaskStatusRoundTrip(self):
        payload = encodeTaskStatus(
            "pull_lever",
            True,
            False,
            criteria={"lever_engaged": True, "lever_pulled": 1},
            progress=0.5,
            detail="engaged",
            stamp=2.25,
            seq=9,
        )
        status = decodeTaskStatus(payload)
        self.assertIsNotNone(status)
        self.assertEqual(status["task"], "pull_lever")
        self.assertIs(status["success"], True)
        self.assertIs(status["done"], False)
        self.assertEqual(
            status["criteria_names"], ["lever_engaged", "lever_pulled"])
        self.assertEqual(status["criteria_values"], [True, True])
        self.assertEqual(status["progress"], 0.5)
        self.assertEqual(status["detail"], "engaged")
        self.assertEqual(status["stamp"], 2.25)
        self.assertEqual(status["seq"], 9)
        self.assertIsNone(decodeState(payload))
        self.assertIsNone(decodeTaskStatus(encodeState(
            0.0,
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0],
            0.0,
        )))

    def testTaskStatusUdpRoundTrip(self):
        receiver = UdpTaskStatusReceiver(host="127.0.0.1", port=0)
        port = receiver.socket.getsockname()[1]
        sender = UdpTaskStatusSender(host="127.0.0.1", port=port)
        try:
            sender.send("press_button", False, False, progress=0.0, seq=1)
            sender.send(
                "press_button", True, True,
                criteria={"pressed": True}, progress=1.0, stamp=1.5, seq=2)
            status = receiver.receive()
        finally:
            sender.close()
            receiver.close()
        self.assertIsNotNone(status)
        self.assertEqual(status["task"], "press_button")
        self.assertIs(status["success"], True)
        self.assertIs(status["done"], True)
        self.assertEqual(status["criteria_names"], ["pressed"])
        self.assertEqual(status["criteria_values"], [True])
        self.assertEqual(status["seq"], 2)


if __name__ == "__main__":
    unittest.main()