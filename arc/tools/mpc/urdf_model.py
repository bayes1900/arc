#!/usr/bin/env python3

import math
import xml.etree.ElementTree as ET

import casadi as ca
import numpy as np


class RobotDescription:
    def __init__(self, path):
        self.path = path
        self.joints = []
        self.jointsByChild = {}
        self.links = {}
        self.rotors = []
        self.jointNames = []
        self.parse(path)

    @staticmethod
    def parseVec(text, default=None):
        if text is None:
            return np.zeros(3)
        values = [float(item) for item in text.replace(",", " ").split()]
        if len(values) != 3:
            if default is not None:
                return np.asarray(default, dtype=float)
            raise ValueError("expected 3 values, got %r" % text)
        return np.asarray(values, dtype=float)

    @staticmethod
    def rpyToRotation(rpy):
        roll, pitch, yaw = rpy
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        rotX = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
        rotY = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
        rotZ = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
        return rotZ @ rotY @ rotX

    def parsePose(self, element):
        if element is None:
            return np.zeros(3), np.zeros(3)
        xyz = self.parseVec(element.attrib.get("xyz", "0 0 0"))
        rpy = self.parseVec(element.attrib.get("rpy", "0 0 0"))
        return xyz, rpy

    def parse(self, path):
        root = ET.parse(path).getroot()
        for joint in root.findall("joint"):
            name = joint.attrib["name"]
            jtype = joint.attrib.get("type", "fixed")
            parent = joint.find("parent").attrib["link"]
            child = joint.find("child").attrib["link"]
            xyz, rpy = self.parsePose(joint.find("origin"))
            axis = np.array([0.0, 0.0, 1.0])
            axisNode = joint.find("axis")
            if axisNode is not None:
                axis = self.parseVec(axisNode.attrib.get("xyz", "0 0 1"))
            limits = {"lower": -math.pi, "upper": math.pi}
            limitNode = joint.find("limit")
            if limitNode is not None:
                limits["lower"] = float(limitNode.attrib.get("lower", str(-math.pi)))
                limits["upper"] = float(limitNode.attrib.get("upper", str(math.pi)))
            item = {
                "name": name,
                "type": jtype,
                "parent": parent,
                "child": child,
                "xyz": xyz,
                "rpy": rpy,
                "axis": axis,
                "limits": limits,
            }
            self.joints.append(item)
            self.jointsByChild[child] = item
        for link in root.findall("link"):
            linkName = link.attrib.get("name", "")
            inertial = link.find("inertial")
            if inertial is None or not linkName:
                continue
            massNode = inertial.find("mass")
            if massNode is None:
                continue
            mass = float(massNode.attrib.get("value", "0.0"))
            xyz, rpy = self.parsePose(inertial.find("origin"))
            inertiaNode = inertial.find("inertia")
            values = np.zeros(6)
            if inertiaNode is not None:
                values = np.array([
                    float(inertiaNode.attrib.get("ixx", "0.0")),
                    float(inertiaNode.attrib.get("ixy", "0.0")),
                    float(inertiaNode.attrib.get("ixz", "0.0")),
                    float(inertiaNode.attrib.get("iyy", "0.0")),
                    float(inertiaNode.attrib.get("iyz", "0.0")),
                    float(inertiaNode.attrib.get("izz", "0.0")),
                ])
            ixx, ixy, ixz, iyy, iyz, izz = values
            inertiaRaw = np.array([
                [ixx, ixy, ixz],
                [ixy, iyy, iyz],
                [ixz, iyz, izz],
            ])
            rotation = self.rpyToRotation(rpy)
            self.links[linkName] = {
                "mass": mass,
                "com": xyz,
                "inertia": rotation @ inertiaRaw @ rotation.T,
            }
        for rotor in root.findall("rotor"):
            linkName = rotor.attrib.get("link", "")
            position = np.zeros(3)
            if linkName in self.jointsByChild:
                position = self.jointsByChild[linkName]["xyz"]
            self.rotors.append({
                "name": rotor.attrib.get("name", linkName),
                "link": linkName,
                "position": position,
                "axis": self.parseVec(rotor.attrib.get("axis", "0 0 1")),
                "ct": float(rotor.attrib.get("ct", "1")),
                "km": float(rotor.attrib.get("km", "0")),
                "maxThrust": float(rotor.attrib.get("max_thrust", "23")),
            })
        self.chainJoints = self.buildChainJoints("base_link", "tool_link")
        self.jointNames = [
            joint["name"]
            for joint in self.chainJoints
            if joint["type"] in ("revolute", "continuous")
        ]
        if len(self.jointNames) != 4:
            raise RuntimeError(
                "robot URDF must contain 4 actuated arm joints: %s" % path)

    def buildChainJoints(self, baseLink, tipLink):
        joints = []
        current = tipLink
        while current != baseLink:
            joint = self.jointsByChild.get(current)
            if joint is None:
                raise RuntimeError("no joint chain from %s to %s" % (baseLink, tipLink))
            joints.append(joint)
            current = joint["parent"]
        joints.reverse()
        return joints


class CasadiRobot:
    def __init__(self, description):
        self.description = description
        self.chainJoints = description.chainJoints
        self.jointIndexByName = {name: index for index, name in enumerate(description.jointNames)}

    @staticmethod
    def rotX(angle):
        return ca.vertcat(
            ca.horzcat(1, 0, 0),
            ca.horzcat(0, ca.cos(angle), -ca.sin(angle)),
            ca.horzcat(0, ca.sin(angle), ca.cos(angle)),
        )

    @staticmethod
    def rotY(angle):
        return ca.vertcat(
            ca.horzcat(ca.cos(angle), 0, ca.sin(angle)),
            ca.horzcat(0, 1, 0),
            ca.horzcat(-ca.sin(angle), 0, ca.cos(angle)),
        )

    @staticmethod
    def rotZ(angle):
        return ca.vertcat(
            ca.horzcat(ca.cos(angle), -ca.sin(angle), 0),
            ca.horzcat(ca.sin(angle), ca.cos(angle), 0),
            ca.horzcat(0, 0, 1),
        )

    @classmethod
    def rpyToRot(cls, rpy):
        return cls.rotZ(rpy[2]) @ cls.rotY(rpy[1]) @ cls.rotX(rpy[0])

    @classmethod
    def originMatrix(cls, xyz, rpy):
        return ca.vertcat(
            ca.horzcat(cls.rpyToRot(rpy), ca.DM(xyz)),
            ca.horzcat(0, 0, 0, 1),
        )

    @staticmethod
    def rotAxis(axis, angle):
        axis = np.asarray(axis, dtype=float)
        norm = float(np.linalg.norm(axis))
        if norm < 1e-12:
            return ca.MX.eye(3)
        x, y, z = axis / norm
        c = ca.cos(angle)
        s = ca.sin(angle)
        one = 1 - c
        return ca.vertcat(
            ca.horzcat(c + x * x * one, x * y * one - z * s, x * z * one + y * s),
            ca.horzcat(y * x * one + z * s, c + y * y * one, y * z * one - x * s),
            ca.horzcat(z * x * one - y * s, z * y * one + x * s, c + z * z * one),
        )

    @staticmethod
    def quatToRot(quat):
        w, x, y, z = quat[0], quat[1], quat[2], quat[3]
        return ca.vertcat(
            ca.horzcat(1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
            ca.horzcat(2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
            ca.horzcat(2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)),
        )

    @staticmethod
    def quatDerivative(quat, omega):
        w, x, y, z = quat[0], quat[1], quat[2], quat[3]
        wx, wy, wz = omega[0], omega[1], omega[2]
        return 0.5 * ca.vertcat(
            -wx * x - wy * y - wz * z,
            wx * w + wy * z - wz * y,
            wy * w + wz * x - wx * z,
            wz * w + wx * y - wy * x,
        )

    def buildKinematics(self, q):
        transform = ca.MX.eye(4)
        frames = {"base_link": transform}
        for joint in self.chainJoints:
            transform = transform @ self.originMatrix(joint["xyz"], joint["rpy"])
            if joint["type"] in ("revolute", "continuous"):
                index = self.jointIndexByName.get(joint["name"])
                axisLocal = np.asarray(joint["axis"], dtype=float)
                angle = q[index] if index is not None else 0.0
                transform = transform @ ca.vertcat(
                    ca.horzcat(self.rotAxis(axisLocal, angle), ca.DM.zeros(3, 1)),
                    ca.horzcat(0, 0, 0, 1),
                )
            frames[joint["child"]] = transform
        return frames

    def rotorWrench(self, thrusts, com):
        force = ca.MX.zeros(3, 1)
        torque = ca.MX.zeros(3, 1)
        for index, rotor in enumerate(self.description.rotors):
            axis = ca.DM(rotor["axis"] / np.linalg.norm(rotor["axis"]))
            position = ca.DM(rotor["position"]) - com
            rotorForce = axis * thrusts[index]
            force = force + rotorForce
            torque = torque + ca.cross(position, rotorForce) - ca.DM(rotor["km"]) * thrusts[index] * axis
        return force, torque

    @staticmethod
    def activeJointIndices(chainJoints, linkName, jointIndexByName):
        if linkName == "base_link":
            return []
        active = []
        for joint in chainJoints:
            index = jointIndexByName.get(joint["name"])
            if index is not None:
                active.append(index)
            if joint["child"] == linkName:
                return active
        return []

    def numericFrames(self, joint):
        frames = self.buildKinematics(ca.DM(np.asarray(joint, dtype=float)))
        result = {"base_link": np.eye(4)}
        for name, frame in frames.items():
            result[name] = np.array(ca.evalf(frame), dtype=float)
        return result

    def wholeBodyModel(self, joint, payloadMass=0.0):
        joint = np.asarray(joint, dtype=float)
        frames = self.numericFrames(joint)
        chainLinks = ["base_link"] + [item["child"] for item in self.chainJoints]
        bodies = []
        for linkName in chainLinks:
            info = self.description.links.get(linkName)
            if info is None or info["mass"] <= 0.0:
                continue
            frame = frames[linkName]
            rotation = frame[0:3, 0:3]
            center = rotation @ info["com"] + frame[0:3, 3]
            bodies.append({
                "link": linkName,
                "mass": info["mass"],
                "center": center,
                "inertia": rotation @ info["inertia"] @ rotation.T,
                "active": self.activeJointIndices(
                    self.chainJoints, linkName, self.jointIndexByName),
            })
        totalMass = sum(body["mass"] for body in bodies)
        firstMoment = sum((body["mass"] * body["center"] for body in bodies), np.zeros(3))
        if payloadMass > 1e-9:
            center = frames["tool_link"][0:3, 3]
            bodies.append({
                "link": "payload",
                "mass": float(payloadMass),
                "center": center,
                "inertia": np.zeros((3, 3)),
                "active": self.activeJointIndices(
                    self.chainJoints, "tool_link", self.jointIndexByName),
            })
            totalMass += float(payloadMass)
            firstMoment = firstMoment + float(payloadMass) * center
        com = firstMoment / totalMass if totalMass > 1e-9 else np.zeros(3)
        inertia = np.zeros((3, 3))
        for body in bodies:
            delta = body["center"] - com
            inertia += body["inertia"] + body["mass"] * (
                np.dot(delta, delta) * np.eye(3) - np.outer(delta, delta))
        jointPositions = {}
        jointAxes = {}
        for jointInfo in self.chainJoints:
            index = self.jointIndexByName.get(jointInfo["name"])
            if index is None:
                continue
            parentFrame = frames[jointInfo["parent"]]
            origin = parentFrame @ np.array(ca.evalf(
                self.originMatrix(jointInfo["xyz"], jointInfo["rpy"])), dtype=float)
            axis = jointInfo["axis"] / np.linalg.norm(jointInfo["axis"])
            jointPositions[index] = origin[0:3, 3]
            jointAxes[index] = origin[0:3, 0:3] @ axis
        comJacobian = np.zeros((3, 4))
        if totalMass > 1e-9:
            for body in bodies:
                weight = body["mass"] / totalMass
                for index in body["active"]:
                    comJacobian[:, index] += weight * np.cross(
                        jointAxes[index], body["center"] - jointPositions[index])
        return {
            "mass": totalMass,
            "com": com,
            "inertia": inertia,
            "comJacobian": comJacobian,
        }

    def armLinkModels(self):
        result = []
        armLinks = [
            joint["child"]
            for joint in self.chainJoints
            if joint["type"] in ("revolute", "continuous")
        ]
        for linkName in armLinks:
            info = self.description.links.get(linkName)
            if info is None:
                result.append({"mass": 0.0, "com": np.zeros(3), "inertia": np.zeros((3, 3))})
            else:
                result.append({
                    "mass": info["mass"],
                    "com": info["com"],
                    "inertia": info["inertia"],
                })
        return result
