import argparse
import os
import re
import signal
import subprocess
import time

DEFAULT_STATE_PORT = 46000
DEFAULT_COMMAND_PORT = 46001


def currentProcessTree():
    # 返回当前进程及其所有祖先，避免清理脚本把自己/启动它的 shell 杀掉。
    excludePids = set()
    pid = os.getpid()
    while pid > 1:
        excludePids.add(pid)
        try:
            with open(f"/proc/{pid}/stat", "r") as handle:
                fields = handle.read().split()
            pid = int(fields[3])
        except (OSError, ValueError, IndexError):
            break
    return excludePids


def matchesMode(comm, args, mode):
    isLaunch = comm == "ros2" and "isaac_grasp.launch.py" in args
    isBridge = comm.startswith("isaac_uam_bridg") or comm.startswith("isaac_ros_targe")
    isGraspNode = comm == "grasp_node"
    isPlant = comm.startswith("python") and (
        "run_ua_quad_plant.py" in args or "run_ambench_bridge.py" in args)
    isProbe = comm.startswith("python") and "grasp_probe.py" in args
    isPx4Bridge = "px4_alloc_bridge" in args
    isPx4Agent = comm.startswith("MicroXRCEAgent")
    isPx4 = comm == "px4" and "etc/init.d-posix/rcS" in args
    if mode == "all":
        return (isLaunch or isBridge or isGraspNode or isPlant or isProbe
                or isPx4Bridge or isPx4Agent or isPx4)
    if mode == "plant":
        return isPlant or isProbe or isPx4
    if mode == "probe":
        return isProbe
    return False


def killProcess(pid, comm, args, mode):
    try:
        os.kill(pid, signal.SIGKILL)
        print(
            f"[grasp-cleanup:{mode}] killed pid={pid} comm={comm} args={args[:100]}",
            flush=True)
        return 1
    except ProcessLookupError:
        return 0


def waitForPorts(ports, excludePids):
    deadline = time.time() + 5.0
    while time.time() < deadline:
        ssOutput = subprocess.run(
            ["ss", "-lunp"], capture_output=True, text=True).stdout
        busyLines = [
            line for line in ssOutput.splitlines()
            if any(f":{port} " in line for port in ports)
        ]
        if not busyLines:
            return
        for line in busyLines:
            match = re.search(r"pid=(\d+)", line)
            if match is None:
                continue
            pid = int(match.group(1))
            if pid in excludePids:
                continue
            try:
                os.kill(pid, signal.SIGKILL)
                print(f"[grasp-cleanup] killed port owner pid={pid}", flush=True)
            except ProcessLookupError:
                pass
        time.sleep(0.2)


def cleanupStaleExperiment(mode="all", commandPort=DEFAULT_COMMAND_PORT):
    excludePids = currentProcessTree()
    psOutput = subprocess.run(
        ["ps", "-eo", "pid=,comm=,args="],
        capture_output=True, text=True).stdout
    killed = 0
    for line in psOutput.splitlines():
        parts = line.strip().split(None, 2)
        if len(parts) < 2:
            continue
        try:
            pid = int(parts[0])
        except ValueError:
            continue
        comm = parts[1]
        args = parts[2] if len(parts) > 2 else ""
        if pid in excludePids:
            continue
        if not matchesMode(comm, args, mode):
            continue
        killed += killProcess(pid, comm, args, mode)

    if mode == "all":
        subprocess.run("rm -f /dev/shm/sem.fastrtps_*", shell=True)
        try:
            subprocess.run(
                ["ros2", "daemon", "stop"], timeout=5, capture_output=True)
        except (subprocess.TimeoutExpired, OSError):
            pass
        waitForPorts([DEFAULT_STATE_PORT, DEFAULT_COMMAND_PORT], excludePids)
    elif mode == "plant":
        waitForPorts([commandPort], excludePids)
    print(f"[grasp-cleanup:{mode}] done, killed={killed}", flush=True)


def main():
    parser = argparse.ArgumentParser(description="Clean stale grasp experiment processes")
    parser.add_argument(
        "--mode", choices=["all", "plant", "probe"], default="all")
    parser.add_argument("--command_port", type=int, default=DEFAULT_COMMAND_PORT)
    args = parser.parse_args()
    cleanupStaleExperiment(args.mode, args.command_port)


if __name__ == "__main__":
    main()
