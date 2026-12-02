import json
import socket


STATE_PORT = 46000
COMMAND_PORT = 46001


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
    tipPosition=None,
):
    state = {
        "type": "state",
        "stamp": float(stamp),
        "position": [float(v) for v in position],
        "orientation": [float(v) for v in orientation],
        "linear_velocity": [float(v) for v in linearVelocity],
        "angular_velocity": [float(v) for v in angularVelocity],
        "joint_position": [float(v) for v in jointPosition],
        "joint_velocity": [float(v) for v in jointVelocity],
        "gripper": float(gripper),
    }
    if tipPosition is not None:
        state["tip"] = [float(v) for v in tipPosition]
    if objectPose is not None:
        state["object"] = {
            "position": [float(v) for v in objectPose["position"]],
            "orientation": [float(v) for v in objectPose["orientation"]],
        }
    return json.dumps(state).encode("utf-8")


def encodeCommand(force, torque, joint, gripper, mode):
    return json.dumps({
        "type": "command",
        "kind": "wrench",
        "force": [float(v) for v in force],
        "torque": [float(v) for v in torque],
        "joint": [float(v) for v in joint],
        "gripper": float(gripper),
        "mode": int(mode),
    }).encode("utf-8")


def encodeAttitudeCommand(orientation, torque, thrust, joint, gripper, mode):
    return json.dumps({
        "type": "command",
        "kind": "attitude",
        "orientation": [float(v) for v in orientation],
        "torque": [float(v) for v in torque],
        "thrust": float(thrust),
        "joint": [float(v) for v in joint],
        "gripper": float(gripper),
        "mode": int(mode),
    }).encode("utf-8")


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

    def send(self, force, torque, joint, gripper, mode=0):
        self.socket.sendto(
            encodeCommand(force, torque, joint, gripper, mode),
            self.address,
        )

    def sendAttitude(self, orientation, torque, thrust, joint, gripper, mode=1):
        self.socket.sendto(
            encodeAttitudeCommand(orientation, torque, thrust, joint, gripper, mode),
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
        tipPosition=None,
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
                tipPosition,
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

