"""Vehicle model loaded from bringup/config/vehicle.yaml.

The YAML stores rotor geometry in PX4's body FRD frame so the same values can
be pasted into CA_ROTORn_* parameters and fed to Px4Allocation. Isaac works in
body FLU, so the FLU helpers flip y and z.
"""

import numpy as np
import yaml

from common.px4_transform import Px4Allocation


class VehicleConfig:
    def __init__(self, path):
        with open(path, "r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle)
        vehicle = data["vehicle"]
        self.name = str(vehicle["name"])
        self.frame = str(vehicle.get("frame", "FRD"))
        self.mass = float(vehicle["mass"])
        self.inertia = np.asarray(vehicle["inertia"], dtype=np.float64)
        self.thrustMaxTotal = float(vehicle["thrust_max_total"])
        self.comOffsetBase = np.asarray(
            vehicle.get("com_offset_base", [0.0, 0.0, 0.0]),
            dtype=np.float64)

        rotors = vehicle["rotors"]
        self.rotorNames = [str(item["name"]) for item in rotors]
        self.rotorPositions = np.asarray(
            [item["position"] for item in rotors], dtype=np.float64)
        self.rotorAxes = np.asarray(
            [item["axis"] for item in rotors], dtype=np.float64)
        self.rotorCt = np.asarray(
            [float(item["ct"]) for item in rotors], dtype=np.float64)
        self.rotorKm = np.asarray(
            [float(item["km"]) for item in rotors], dtype=np.float64)
        self.rotorMaxThrusts = np.asarray(
            [float(item["max_thrust"]) for item in rotors], dtype=np.float64)
        self.rotorPositionsCog = self.rotorPositions - self.comOffsetBase
        px4 = vehicle.get("px4", {})
        self.px4Airframe = str(px4.get("airframe", ""))

    def buildAllocation(self, reversible=False):
        return Px4Allocation(
            self.rotorPositionsCog,
            self.rotorAxes,
            self.rotorCt,
            self.rotorKm,
            reversible=reversible,
        )

    def comOffsetBaseFlu(self):
        return self.comOffsetBase * np.array([1.0, -1.0, -1.0])

    def rotorPositionsFlu(self):
        # Physical force application points in the base_link frame.
        return self.rotorPositions * np.array([1.0, -1.0, -1.0])

    def rotorAxesFlu(self):
        return self.rotorAxes * np.array([1.0, -1.0, -1.0])

    def motorThrusts(self, commands):
        commands = np.clip(np.asarray(commands, dtype=np.float64), 0.0, 1.0)
        return commands[0:len(self.rotorMaxThrusts)] * self.rotorMaxThrusts