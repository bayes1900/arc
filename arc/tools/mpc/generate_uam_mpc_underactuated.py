#!/usr/bin/env python3

import argparse
import glob
import os
import re
import shutil
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from acados_template import AcadosOcpSolver
from uam_mpc_model import UamMpcModel

DEFAULT_OUTPUT = os.path.abspath(os.path.join(
    os.path.dirname(__file__), "../../third_party/acados_generated/uam_mpc_underactuated"))
WRAPPER_PATH = os.path.abspath(os.path.join(
    os.path.dirname(__file__), "../../include/manipulation/mpc/underact.h"))


def urdfFingerprint(path):
    value = 14695981039346656037
    with open(path, "rb") as handle:
        for byte in handle.read():
            value ^= byte
            value = (value * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return "%016x" % value


def updateWrapperFingerprint(outputDirectory, urdfPath):
    if os.path.abspath(outputDirectory) != os.path.abspath(DEFAULT_OUTPUT):
        return
    if not os.path.exists(WRAPPER_PATH):
        return
    fingerprint = urdfFingerprint(urdfPath)
    with open(WRAPPER_PATH, "r") as handle:
        text = handle.read()
    updated = re.sub(
        r'(URDF_FINGERPRINT = ")[0-9a-f]{16}(")',
        lambda match: match.group(1) + fingerprint + match.group(2),
        text,
        count=1,
    )
    if updated != text:
        with open(WRAPPER_PATH, "w") as handle:
            handle.write(updated)


def updateWrapperHash(outputDirectory):
    if os.path.abspath(outputDirectory) != os.path.abspath(DEFAULT_OUTPUT):
        return
    headers = glob.glob(os.path.join(
        outputDirectory, "acados_solver_ocp_uam_mpc_underactuated_*.h"))
    headers = [path for path in headers if "sim_solver" not in os.path.basename(path)]
    if not headers:
        return
    match = re.search(r"_([0-9a-f]{8})\.h$", headers[0])
    if not match or not os.path.exists(WRAPPER_PATH):
        return
    newHash = match.group(1)
    with open(WRAPPER_PATH, "r") as handle:
        text = handle.read()
    oldMatch = re.search(
        r"acados_solver_ocp_uam_mpc_underactuated_([0-9a-f]{8})\.h", text)
    if not oldMatch or oldMatch.group(1) == newHash:
        return
    oldHash = oldMatch.group(1)
    text = text.replace(oldHash, newHash).replace(oldHash.upper(), newHash.upper())
    text = re.sub(
        r"(OCP_UAM_MPC_UNDERACTUATED_)[0-9A-Fa-f]{8}(?=_)",
        lambda match: match.group(1) + newHash.upper(),
        text,
    )
    with open(WRAPPER_PATH, "w") as handle:
        handle.write(text)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    outputDirectory = os.path.abspath(args.output_dir)
    if os.path.isdir(outputDirectory):
        shutil.rmtree(outputDirectory)
    os.makedirs(outputDirectory, exist_ok=True)
    model = UamMpcModel("underactuated")
    ocp = model.buildOcp()
    ocp.code_gen_options.code_export_directory = outputDirectory
    ocp.code_gen_options.json_file = os.path.join(
        outputDirectory, "uam_mpc_underactuated.json")
    AcadosOcpSolver(ocp, generate=True, build=True)
    updateWrapperHash(outputDirectory)
    updateWrapperFingerprint(outputDirectory, model.urdfPath)
    print("generated uam_mpc_underactuated in %s" % outputDirectory)


if __name__ == "__main__":
    main()
