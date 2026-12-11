#!/usr/bin/python3

"""Summarize LATENCY_TRACE markers from a regression trial."""

import argparse
import re
import statistics
from pathlib import Path

MARKER = re.compile(r"LAT (\w+) (.*)")
FIELD = re.compile(r"(\w+)=(-?[\d.]+)")


def parseEvents(path):
    events = []
    if not path.exists():
        return events
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        match = MARKER.search(line)
        if match is None:
            continue
        fields = {key: float(value) for key, value in FIELD.findall(match.group(2))}
        events.append((match.group(1), fields))
    return events


def summarize(name, values, unit="ms"):
    if not values:
        print("%-40s n=0" % name)
        return
    values = sorted(values)
    count = len(values)
    p95 = values[min(count - 1, int(round(0.95 * (count - 1))))]
    scale = 1e3 if unit == "ms" else 1.0
    print("%-40s n=%-5d mean=%8.2f %s  median=%8.2f  p95=%8.2f  max=%8.2f"
          % (name, count,
              statistics.mean(values) * scale,
              unit,
              statistics.median(values) * scale,
              p95 * scale,
              max(values) * scale))


def nearestBefore(times, value):
    best = None
    for t in times:
        if t <= value and (best is None or t > best):
            best = t
    return best


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("trial", help="trial directory containing ros.log and plant.log")
    args = parser.parse_args()
    trial = Path(args.trial)
    events = parseEvents(trial / "ros.log") + parseEvents(trial / "plant.log")

    commands = {}
    states = {}
    setpointSends = {}
    setpointRecvs = {}
    setpointDds = []
    motorTimes = []
    motorSamples = []
    commandCtrl = []
    commandBridgeAge = []
    stateCtrlAge = []

    for kind, fields in events:
        if kind == "CMD_CTRL":
            commandCtrl.append(fields["t"])
        elif kind == "CMD_BRIDGE":
            seq = int(fields["seq"])
            commands.setdefault(seq, {})["bridge"] = fields
            commandBridgeAge.append(fields["age"])
        elif kind == "CMD_PLANT":
            seq = int(fields["seq"])
            commands.setdefault(seq, {})["plant"] = fields
        elif kind == "CMD_APPLY":
            seq = int(fields["seq"])
            commands.setdefault(seq, {})["apply"] = fields
        elif kind == "STATE_PLANT":
            seq = int(fields["seq"])
            states.setdefault(seq, {})["plant"] = fields
        elif kind == "STATE_BRIDGE":
            seq = int(fields["remote_seq"])
            states.setdefault(seq, {})["bridge"] = fields
        elif kind == "STATE_CTRL":
            stateCtrlAge.append(fields["age"])
        elif kind == "SETPOINT_SEND":
            setpointSends[int(fields["seq"])] = fields
        elif kind == "SETPOINT_RECV":
            setpointRecvs[int(fields["seq"])] = fields
        elif kind == "SETPOINT_DDS":
            setpointDds.append(fields)
        elif kind == "MOTORS":
            motorTimes.append(fields["t"])
            motorSamples.append(fields)

    print("trial:", trial)
    print("events:", len(events))
    print()
    summarize("CMD controller -> bridge (ROS)", commandBridgeAge)
    summarize("CMD bridge -> plant (UDP)", [
        item["plant"]["t"] - item["bridge"]["t"]
        for item in commands.values()
        if "plant" in item and "bridge" in item])
    summarize("CMD plant recv -> apply", [
        item["apply"]["t"] - item["plant"]["t"]
        for item in commands.values()
        if "apply" in item and "plant" in item])
    summarize("STATE plant -> bridge (UDP)", [
        item["bridge"]["t"] - item["plant"]["t"]
        for item in states.values()
        if "plant" in item and "bridge" in item])
    summarize("STATE bridge -> controller (ROS)", stateCtrlAge)
    summarize("SETPOINT plant send -> bridge (UDP)", [
        setpointRecvs[seq]["t"] - item["t"]
        for seq, item in setpointSends.items()
        if seq in setpointRecvs])

    if motorSamples and "lag" in motorSamples[0]:
        summarize("PX4 clock lag vs plant (sim time)", [
            item["lag"] for item in motorSamples])
    if motorSamples and "utime" in motorSamples[0]:
        ddsTimes = sorted(item["px4us"] for item in setpointDds if "px4us" in item)
        if ddsTimes and motorSamples:
            print()
            print("clock check: dds px4us first=%.6f last=%.6f  motors utime first=%.6f last=%.6f"
                  % (ddsTimes[0], ddsTimes[-1],
                     motorSamples[0]["utime"], motorSamples[-1]["utime"]))
        delays = []
        for item in motorSamples:
            ref = nearestBefore(ddsTimes, item["utime"])
            if ref is not None:
                delays.append(item["utime"] - ref)
        summarize("SETPOINT DDS -> motors (PX4 clock)", delays)

        recvTimes = sorted(
            item["simstamp"] for item in setpointRecvs.values() if "simstamp" in item)
        simDelays = []
        for item in motorSamples:
            ref = nearestBefore(recvTimes, item["utime"])
            if ref is not None:
                simDelays.append(item["utime"] - ref)
        summarize("SETPOINT plant send -> motors (sim time)", simDelays)

    if commandCtrl and commandBridgeAge:
        print()
        print("note: CMD_CTRL samples n=%d (10 Hz), CMD_BRIDGE samples n=%d (10 Hz)"
              % (len(commandCtrl), len(commandBridgeAge)))


if __name__ == "__main__":
    main()