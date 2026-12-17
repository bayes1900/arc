import json
import socket
import struct


STATE_PORT = 46000
COMMAND_PORT = 46001
SENSOR_PORT = 46002
TASK_STATUS_PORT = 46003

SENSOR_MAGIC = b"ARC1"
SENSOR_TYPE_LIDAR = 1
SENSOR_TYPE_IMU = 2
SENSOR_HEADER = struct.Struct("<4sBIdI")
LIDAR_CHUNK = struct.Struct("<II")
LIDAR_POINT = struct.Struct("<5f")
IMU_SAMPLE = struct.Struct("<6f")
LIDAR_MAX_POINTS = (65507 - SENSOR_HEADER.size - LIDAR_CHUNK.size) // LIDAR_POINT.size


def encodeState(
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
    state = {
        "type": "state",
        "seq": int(seq),
        "stamp": float(stamp),
        "position": [float(v) for v in position],
        "orientation": [float(v) for v in orientation],
        "linear_velocity": [float(v) for v in linearVelocity],
        "angular_velocity": [float(v) for v in angularVelocity],
        "joint_position": [float(v) for v in jointPosition],
        "joint_velocity": [float(v) for v in jointVelocity],
        "gripper": float(gripper),
    }
    if objectPose is not None:
        objectState = {
            "position": [float(v) for v in objectPose["position"]],
            "orientation": [float(v) for v in objectPose["orientation"]],
        }
        if "frame" in objectPose:
            objectState["frame"] = str(objectPose["frame"])
        state["object"] = objectState
    if actuatorWrench is not None:
        state["actuator_wrench"] = {
            "force_world": [float(v) for v in actuatorWrench["force_world"]],
            "torque_body": [float(v) for v in actuatorWrench["torque_body"]],
        }
    if disturbanceTruth is not None:
        state["disturbance_truth"] = {
            "force_world": [float(v) for v in disturbanceTruth["force_world"]],
            "torque_body": [float(v) for v in disturbanceTruth["torque_body"]],
        }
    return json.dumps(state).encode("utf-8")


def encodeCommand(force, torque, joint, gripper, mode, seq=0):
    return json.dumps({
        "type": "command",
        "seq": int(seq),
        "kind": "wrench",
        "force": [float(v) for v in force],
        "torque": [float(v) for v in torque],
        "joint": [float(v) for v in joint],
        "gripper": float(gripper),
        "mode": int(mode),
    }).encode("utf-8")


def encodeAttitudeCommand(orientation, torque, thrust, joint, gripper, mode, seq=0):
    return json.dumps({
        "type": "command",
        "seq": int(seq),
        "kind": "attitude",
        "orientation": [float(v) for v in orientation],
        "torque": [float(v) for v in torque],
        "thrust": float(thrust),
        "joint": [float(v) for v in joint],
        "gripper": float(gripper),
        "mode": int(mode),
    }).encode("utf-8")


def encodeTaskStatus(
    task,
    success,
    done,
    criteria=None,
    progress=0.0,
    detail="",
    stamp=0.0,
    seq=0,
):
    names = []
    values = []
    if criteria is not None:
        items = criteria.items() if isinstance(criteria, dict) else criteria
        for name, value in items:
            names.append(str(name))
            values.append(bool(value))
    return json.dumps({
        "type": "task_status",
        "seq": int(seq),
        "stamp": float(stamp),
        "task": str(task),
        "success": bool(success),
        "done": bool(done),
        "criteria_names": names,
        "criteria_values": values,
        "progress": float(progress),
        "detail": str(detail),
    }).encode("utf-8")


def decodeTaskStatus(payload):
    data = json.loads(payload.decode("utf-8"))
    if data.get("type") != "task_status":
        return None
    return data


def decodeState(payload):
    data = json.loads(payload.decode("utf-8"))
    if data.get("type") != "state":
        return None
    return data


def decodeCommand(payload):
    data = json.loads(payload.decode("utf-8"))
    if data.get("type") != "command":
        return None
    return data


class UdpStateReceiver:
    def __init__(self, host="0.0.0.0", port=STATE_PORT):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind((host, port))
        self.socket.setblocking(False)

    def receive(self):
        latest = None
        while True:
            try:
                payload, _ = self.socket.recvfrom(8192)
            except BlockingIOError:
                break
            except OSError:
                break
            state = decodeState(payload)
            if state is not None:
                latest = state
        return latest

    def close(self):
        self.socket.close()


class UdpCommandSender:
    def __init__(self, host="127.0.0.1", port=COMMAND_PORT):
        self.address = (host, port)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, force, torque, joint, gripper, mode=0, seq=0):
        self.socket.sendto(
            encodeCommand(force, torque, joint, gripper, mode, seq),
            self.address,
        )

    def sendAttitude(self, orientation, torque, thrust, joint, gripper, mode=1, seq=0):
        self.socket.sendto(
            encodeAttitudeCommand(orientation, torque, thrust, joint, gripper, mode, seq),
            self.address,
        )

    def close(self):
        self.socket.close()


class UdpStateSender:
    def __init__(self, host="127.0.0.1", port=STATE_PORT):
        self.address = (host, port)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(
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
        self.socket.sendto(
            encodeState(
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
            ),
            self.address,
        )

    def close(self):
        self.socket.close()


class UdpCommandReceiver:
    def __init__(self, host="0.0.0.0", port=COMMAND_PORT):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind((host, port))
        self.socket.setblocking(False)

    def receive(self):
        latest = None
        while True:
            try:
                payload, _ = self.socket.recvfrom(8192)
            except BlockingIOError:
                break
            except OSError:
                break
            command = decodeCommand(payload)
            if command is not None:
                latest = command
        return latest

    def close(self):
        self.socket.close()


class UdpTaskStatusSender:
    def __init__(self, host="127.0.0.1", port=TASK_STATUS_PORT):
        self.address = (host, port)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(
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
        self.socket.sendto(
            encodeTaskStatus(
                task,
                success,
                done,
                criteria,
                progress,
                detail,
                stamp,
                seq,
            ),
            self.address,
        )

    def close(self):
        self.socket.close()


class UdpTaskStatusReceiver:
    def __init__(self, host="0.0.0.0", port=TASK_STATUS_PORT):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind((host, port))
        self.socket.setblocking(False)

    def receive(self):
        latest = None
        while True:
            try:
                payload, _ = self.socket.recvfrom(8192)
            except BlockingIOError:
                break
            except OSError:
                break
            status = decodeTaskStatus(payload)
            if status is not None:
                latest = status
        return latest

    def close(self):
        self.socket.close()


def encodeLidar(stamp, points, seq=0):
    chunks = []
    total = len(points)
    chunkCount = max(1, (total + LIDAR_MAX_POINTS - 1) // LIDAR_MAX_POINTS)
    for chunkIndex in range(chunkCount):
        start = chunkIndex * LIDAR_MAX_POINTS
        end = min(total, start + LIDAR_MAX_POINTS)
        part = points[start:end]
        payload = bytearray(SENSOR_HEADER.pack(
            SENSOR_MAGIC, SENSOR_TYPE_LIDAR, int(seq), float(stamp), len(part)))
        payload += LIDAR_CHUNK.pack(chunkCount, chunkIndex)
        for point in part:
            payload += LIDAR_POINT.pack(*[float(value) for value in point])
        chunks.append(bytes(payload))
    return chunks


def encodeImu(stamp, accel, gyro, seq=0):
    return [SENSOR_HEADER.pack(
        SENSOR_MAGIC, SENSOR_TYPE_IMU, int(seq), float(stamp), 1
    ) + IMU_SAMPLE.pack(
        float(accel[0]), float(accel[1]), float(accel[2]),
        float(gyro[0]), float(gyro[1]), float(gyro[2]))]


def decodeSensor(payload):
    if len(payload) < SENSOR_HEADER.size:
        return None
    magic, kind, seq, stamp, count = SENSOR_HEADER.unpack_from(payload)
    if magic != SENSOR_MAGIC:
        return None
    offset = SENSOR_HEADER.size
    if kind == SENSOR_TYPE_LIDAR:
        if offset + LIDAR_CHUNK.size > len(payload):
            return None
        chunkCount, chunkIndex = LIDAR_CHUNK.unpack_from(payload, offset)
        offset += LIDAR_CHUNK.size
        if chunkCount == 0 or chunkIndex >= chunkCount:
            return None
        points = []
        for _ in range(count):
            if offset + LIDAR_POINT.size > len(payload):
                break
            points.append(LIDAR_POINT.unpack_from(payload, offset))
            offset += LIDAR_POINT.size
        return {
            "type": "lidar",
            "seq": seq,
            "stamp": stamp,
            "chunk_index": chunkIndex,
            "chunk_count": chunkCount,
            "points": points,
        }
    if kind == SENSOR_TYPE_IMU:
        if offset + IMU_SAMPLE.size > len(payload):
            return None
        values = IMU_SAMPLE.unpack_from(payload, offset)
        return {
            "type": "imu",
            "seq": seq,
            "stamp": stamp,
            "accel": values[0:3],
            "gyro": values[3:6],
        }
    return None


class UdpSensorSender:
    def __init__(self, host="127.0.0.1", port=SENSOR_PORT):
        self.address = (host, port)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def sendLidar(self, stamp, points, seq=0):
        for payload in encodeLidar(stamp, points, seq):
            self.socket.sendto(payload, self.address)

    def sendImu(self, stamp, accel, gyro, seq=0):
        for payload in encodeImu(stamp, accel, gyro, seq):
            self.socket.sendto(payload, self.address)

    def close(self):
        self.socket.close()


class UdpSensorReceiver:
    def __init__(self, host="0.0.0.0", port=SENSOR_PORT):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 22)
        self.socket.bind((host, port))
        self.socket.setblocking(False)
        self.pending = {}

    def receive(self):
        latest = {}
        while True:
            try:
                payload, _ = self.socket.recvfrom(65536)
            except BlockingIOError:
                break
            except OSError:
                break
            sensor = decodeSensor(payload)
            if sensor is None:
                continue
            if sensor["type"] != "lidar" or sensor.get("chunk_count", 1) == 1:
                latest[sensor["type"]] = sensor
                continue
            entry = self.pending.get(sensor["seq"])
            if entry is None or entry["stamp"] != sensor["stamp"]:
                entry = {
                    "stamp": sensor["stamp"],
                    "chunk_count": sensor["chunk_count"],
                    "parts": [None] * sensor["chunk_count"],
                }
                self.pending = {sensor["seq"]: entry}
            entry["parts"][sensor["chunk_index"]] = sensor["points"]
            if all(part is not None for part in entry["parts"]):
                latest["lidar"] = {
                    "type": "lidar",
                    "seq": sensor["seq"],
                    "stamp": entry["stamp"],
                    "points": [point for part in entry["parts"] for point in part],
                }
                self.pending.pop(sensor["seq"], None)
        return latest

    def close(self):
        self.socket.close()

