#!/usr/bin/env python3

import json
import subprocess
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "arc" / "tools" / "mpc"))

from urdf_model import CasadiRobot, RobotDescription


class UrdfParityTest:
    TOLERANCE = 1e-5

    @staticmethod
    def require(condition, message):
        if not condition:
            raise RuntimeError(message)

    @classmethod
    def compareArray(cls, label, actual, expected):
        actualArray = np.asarray(actual, dtype=float).reshape(-1)
        expectedArray = np.asarray(expected, dtype=float).reshape(-1)
        cls.require(
            actualArray.shape == expectedArray.shape,
            "%s shape mismatch: %s vs %s" % (
                label, actualArray.shape, expectedArray.shape),
        )
        difference = float(np.max(np.abs(actualArray - expectedArray)))
        cls.require(
            difference <= cls.TOLERANCE,
            "%s mismatch: %s vs %s (max diff %.3g)" % (
                label, actualArray, expectedArray, difference),
        )

    @classmethod
    def modelPayload(cls, body):
        return {
            "mass": body["mass"],
            "com": body["com"],
            "inertia": body["inertia"].reshape(-1),
            "com_jacobian": body["comJacobian"].reshape(-1),
        }

    @classmethod
    def run(cls, executable):
        urdfPath = REPO_ROOT / "bringup" / "urdf" / "ua_quad.urdf"
        description = RobotDescription(str(urdfPath))
        robot = CasadiRobot(description)
        home = np.array([0.0, 1.4, 1.3, 1.4])
        frames = robot.numericFrames(home)
        eeHome = frames["ee_link"][0:3, 3]
        expectedEe = np.array([0.071985, -0.0111, -0.217479])
        cls.compareArray("python home EE", eeHome, expectedEe)

        output = subprocess.check_output([str(executable), str(urdfPath)], text=True)
        dumped = json.loads(output)
        cls.compareArray("C++ home EE", dumped["ee_home"], eeHome)

        cls.require(
            len(description.rotors) == len(dumped["rotors"]),
            "rotor count mismatch",
        )
        for index, rotor in enumerate(description.rotors):
            other = dumped["rotors"][index]
            cls.require(rotor["name"] == other["name"], "rotor name order mismatch")
            cls.compareArray("rotor %d position" % index, rotor["position"], other["position"])
            cls.compareArray("rotor %d axis" % index, rotor["axis"], other["axis"])
            cls.compareArray(
                "rotor %d km/max_thrust" % index,
                [rotor["km"], rotor["maxThrust"]],
                [other["km"], other["max_thrust"]],
            )

        pythonLinks = robot.armLinkModels()
        cls.require(len(pythonLinks) == len(dumped["arm_links"]), "arm link count mismatch")
        for index, link in enumerate(pythonLinks):
            other = dumped["arm_links"][index]
            cls.compareArray("arm link %d mass" % index, link["mass"], other["mass"])
            cls.compareArray("arm link %d com" % index, link["com"], other["com"])
            cls.compareArray(
                "arm link %d inertia" % index,
                link["inertia"].reshape(-1),
                other["inertia"],
            )

        joint = np.array([0.1, 1.2, 1.1, 1.3])
        cases = [
            ("unloaded", 0.0, dumped["unloaded"]),
            ("loaded", 0.2, dumped["loaded"]),
        ]
        for label, payloadMass, expected in cases:
            pythonBody = cls.modelPayload(robot.wholeBodyModel(
                joint, payloadMass))
            cls.compareArray("%s mass" % label, pythonBody["mass"], expected["mass"])
            cls.compareArray("%s com" % label, pythonBody["com"], expected["com"])
            cls.compareArray(
                "%s inertia" % label, pythonBody["inertia"], expected["inertia"])
            cls.compareArray(
                "%s com jacobian" % label,
                pythonBody["com_jacobian"], expected["com_jacobian"])

        print("URDF parity ok")


def main():
    if len(sys.argv) != 2:
        raise SystemExit("usage: test_urdf_parity.py <urdf_model_dump>")
    UrdfParityTest.run(sys.argv[1])


if __name__ == "__main__":
    main()
