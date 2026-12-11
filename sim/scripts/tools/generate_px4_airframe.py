#!/usr/bin/python3

"""Generate a PX4 SITL airframe file from bringup/config/vehicle.yaml.

The generated file only contains CA_ROTORn_* geometry and motor mapping. It can
be copied into both the PX4 source tree and the active build tree without
rebuilding PX4.

Example:
    /usr/bin/python3 sim/scripts/tools/generate_px4_airframe.py \
        --id 40010 --model none_quad_scorpion \
        --install-build /sandbox/ame/workspace/drone/PX4-Autopilot/build/px4_sitl_default
"""

import argparse
import sys
from pathlib import Path

SCRIPT_PATH = Path(__file__).resolve()
sys.path.insert(0, str(SCRIPT_PATH.parents[1]))

from common.vehicle import VehicleConfig


class AirframeGenerator:
    def __init__(self, vehicle, airframeId, model):
        self.vehicle = vehicle
        self.airframeId = int(airframeId)
        self.model = str(model)

    def fileName(self):
        return "%d_%s" % (self.airframeId, self.model)

    def render(self, configurableAxes=False):
        lines = [
            "#!/bin/sh",
            "#",
            "# @name %s" % self.vehicle.name,
            "# @type Quadrotor x",
            "#",
            "# Generated from bringup/config/vehicle.yaml. Do not edit by hand.",
            "#",
            "",
            ". ${R}etc/init.d/rc.mc_defaults",
            "",
            "param set-default CA_AIRFRAME 0",
            "param set-default CA_ROTOR_COUNT %d" % len(self.vehicle.rotorNames),
            "",
        ]
        for index, name in enumerate(self.vehicle.rotorNames):
            position = self.vehicle.rotorPositionsCog[index]
            lines.extend([
                "# %s" % name,
                "param set-default CA_ROTOR%d_PX %.4f" % (index, position[0]),
                "param set-default CA_ROTOR%d_PY %.4f" % (index, position[1]),
                "param set-default CA_ROTOR%d_PZ %.4f" % (index, position[2]),
            ])
            if configurableAxes:
                axis = self.vehicle.rotorAxes[index]
                lines.extend([
                    "param set-default CA_ROTOR%d_AX %.6f" % (index, axis[0]),
                    "param set-default CA_ROTOR%d_AY %.6f" % (index, axis[1]),
                    "param set-default CA_ROTOR%d_AZ %.6f" % (index, axis[2]),
                ])
            lines.extend([
                "param set-default CA_ROTOR%d_CT %.4f" % (
                    index, self.vehicle.rotorCt[index]),
                "param set-default CA_ROTOR%d_KM %.4f" % (
                    index, self.vehicle.rotorKm[index]),
                "",
            ])
        for index in range(len(self.vehicle.rotorNames)):
            lines.append(
                "param set-default PWM_MAIN_FUNC%d %d" % (index + 1, 101 + index))
        lines.extend([
            "",
            "# HIL magnetometer device id used by PX4Magnetometer.",
            "# Without a matching CAL_MAG0 entry the EKF has no heading",
            "# source and PX4 refuses to arm in HIL mode.",
            "param set-default CAL_MAG0_ID 197388",
            "param set-default CAL_MAG0_PRIO 50",
            "param set-default CAL_MAG0_ROT 0",
            "param set-default CAL_MAG0_XSCALE 1.0",
            "param set-default CAL_MAG0_YSCALE 1.0",
            "param set-default CAL_MAG0_ZSCALE 1.0",
            "param set-default CAL_MAG0_XOFF 0.0",
            "param set-default CAL_MAG0_YOFF 0.0",
            "param set-default CAL_MAG0_ZOFF 0.0",
        ])
        lines.append("")
        return "\n".join(lines)

    def write(self, outputPath, configurableAxes=False):
        outputPath = Path(outputPath)
        outputPath.parent.mkdir(parents=True, exist_ok=True)
        outputPath.write_text(
            self.render(configurableAxes=configurableAxes), encoding="utf-8")
        outputPath.chmod(0o755)
        return outputPath

    def install(self, px4Root, configurableAxes=False):
        px4Root = Path(px4Root)
        targets = [
            px4Root / "ROMFS" / "px4fmu_common" / "init.d-posix" / "airframes",
            px4Root / "build" / "px4_sitl_default" / "etc" / "init.d-posix" / "airframes",
        ]
        written = []
        for targetDir in targets:
            if targetDir.is_dir():
                written.append(self.write(
                    targetDir / self.fileName(),
                    configurableAxes=configurableAxes))
        return written


def parseArgs():
    repoRoot = SCRIPT_PATH.parents[3]
    parser = argparse.ArgumentParser(description="Generate PX4 airframe file")
    parser.add_argument(
        "--vehicle", default=str(repoRoot / "bringup" / "config" / "vehicle.yaml"))
    parser.add_argument("--id", type=int, default=40010)
    parser.add_argument("--model", default="none_quad_scorpion")
    parser.add_argument(
        "--output",
        default=str(repoRoot / "bringup" / "px4" / "airframes"))
    parser.add_argument(
        "--install-px4",
        default="",
        help="PX4 root; writes to ROMFS and build/px4_sitl_default")
    parser.add_argument("--configurable-axes", action="store_true")
    return parser.parse_args()


def main():
    args = parseArgs()
    vehicle = VehicleConfig(args.vehicle)
    generator = AirframeGenerator(vehicle, args.id, args.model)
    if args.install_px4:
        written = generator.install(
            args.install_px4, configurableAxes=args.configurable_axes)
        for path in written:
            print(path)
        return
    outputDir = Path(args.output)
    path = generator.write(
        outputDir / generator.fileName(),
        configurableAxes=args.configurable_axes)
    print(path)


if __name__ == "__main__":
    main()