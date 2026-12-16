#!/usr/bin/env python3

import unittest

from uam_udp_protocol import decodeCommand, decodeState, encodeCommand, encodeState


class UdpProtocolTest(unittest.TestCase):
    def testStateRoundTripIncludesWrench(self):
        payload = encodeState(
            1.25,
            [1.0, 2.0, 3.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.1, 0.2, 0.3],
            [0.01, 0.02, 0.03],
            [0.0, 1.4, 1.3, 1.4, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            0.5,
            actuatorWrench={
                "force_world": [4.0, 0.0, -2.0],
                "torque_body": [0.1, 0.2, 0.3],
            },
            disturbanceTruth={
                "force_world": [1.0, 2.0, 3.0],
                "torque_body": [0.0, 0.0, 0.5],
            },
        )
        state = decodeState(payload)
        self.assertIsNotNone(state)
        self.assertEqual(state["actuator_wrench"]["force_world"], [4.0, 0.0, -2.0])
        self.assertEqual(state["actuator_wrench"]["torque_body"], [0.1, 0.2, 0.3])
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

    def testCommandRoundTrip(self):
        payload = encodeCommand(
            [1.0, 2.0, 3.0], [0.1, 0.2, 0.3],
            [0.0, 1.4, 1.3, 1.4], 0.5, 0, seq=7)
        command = decodeCommand(payload)
        self.assertEqual(command["seq"], 7)
        self.assertEqual(command["force"], [1.0, 2.0, 3.0])
        self.assertEqual(command["joint"], [0.0, 1.4, 1.3, 1.4])


if __name__ == "__main__":
    unittest.main()