import math
import unittest
from types import SimpleNamespace

import numpy as np

from ambench_goal import AmbenchGoal


def quatMatrix(quat):
    w, x, y, z = AmbenchGoal.normalizeQuat(quat)
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ])


def xyzwFromWxyz(quat):
    w, x, y, z = quat
    return np.array([x, y, z, w])


def makeFakeEnv(task, wallQuatWxyz=(1.0, 0.0, 0.0, 0.0), basePose=None):
    wallQuat = xyzwFromWxyz(wallQuatWxyz)
    if basePose is None:
        baseState = np.zeros(13)
        baseState[2] = 1.0
        baseState[6] = 1.0
    else:
        basePosition, baseQuatWxyz = basePose
        baseState = np.zeros(13)
        baseState[:3] = basePosition
        baseState[3:7] = xyzwFromWxyz(baseQuatWxyz)
    env = SimpleNamespace()
    env.scene = {
        "wall": SimpleNamespace(data=SimpleNamespace(root_quat_w=np.array([wallQuat]))),
    }
    env.robot = SimpleNamespace(data=SimpleNamespace(
        body_link_state_w=np.array([[baseState]])))
    env.robot_io = SimpleNamespace(base_link_idx=0)
    if task == "press_button":
        buttonState = np.zeros((1, 2, 13))
        buttonState[0, 1, :3] = [1.955, 0.2, 1.1]
        env.button = SimpleNamespace(data=SimpleNamespace(
            body_link_state_w=buttonState,
            joint_pos=np.array([[0.005]])))
        env.button_plunger_idx = 1
        env.button_joint_idx = 0
    elif task == "pull_lever":
        env.lever_object = SimpleNamespace(
            data=SimpleNamespace(root_pos_w=np.array([[1.97, -0.1, 1.0]])))
    else:
        env.slider = SimpleNamespace(
            data=SimpleNamespace(
                body_pos_w=np.array([[[1.95, 0.15, 0.9]]]),
                root_pos_w=np.array([[1.95, 0.0, 1.0]]),
                joint_pos=np.array([[-0.5]]),
                default_joint_pos=np.array([[-0.5]])),
            find_bodies=lambda name: ([0], [name]),
            find_joints=lambda name: ([0], [name]))
    return env


class AmbenchGoalTest(unittest.TestCase):
    def testResolveTaskNames(self):
        self.assertEqual(
            AmbenchGoal.resolveTask("PressButton-Am-UAQuad-Abs-PID-Direct-v0"),
            "press_button")
        self.assertEqual(AmbenchGoal.resolveTask("pull_lever"), "pull_lever")
        self.assertEqual(
            AmbenchGoal.taskId("push_slider"),
            "PushSlider-Am-UAQuad-Abs-PID-Direct-v0")
        with self.assertRaises(ValueError):
            AmbenchGoal.resolveTask("OpenDoor-Am-UAQuad-Abs-PID-Direct-v0")

    def testPressButtonGoalAndOrientation(self):
        env = makeFakeEnv("press_button")
        goal = AmbenchGoal.compute(
            env, "press_button", goalOffset=[0.01, -0.02, 0.03])
        position = np.array(goal["position"])
        expected = np.array([1.96, 0.18, 1.13])
        self.assertTrue(np.allclose(position, expected, atol=1e-9))
        buttonState = env.button.data.body_link_state_w
        buttonState[0, 1, :3] = [1.965, 0.2, 1.1]
        env.button.data.joint_pos[0, 0] = 0.015
        pressedGoal = AmbenchGoal.compute(
            env, "press_button", goalOffset=[0.01, -0.02, 0.03])
        self.assertTrue(np.allclose(pressedGoal["position"], expected, atol=1e-9))
        table = quatMatrix(goal["orientation"])
        self.assertTrue(np.allclose(table @ [0.0, 0.0, -1.0], [1.0, 0.0, 0.0], atol=1e-9))
        self.assertTrue(np.allclose(table @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], atol=1e-9))

    def testPullLeverGoalAndOrientation(self):
        env = makeFakeEnv("pull_lever")
        goal = AmbenchGoal.compute(env, "pull_lever")
        position = np.array(goal["position"])
        expected = np.array([1.97, -0.1, 1.0]) - np.array([0.30, 0.0, 0.0])
        self.assertTrue(np.allclose(position, expected, atol=1e-9))
        table = quatMatrix(goal["orientation"])
        self.assertTrue(np.allclose(table @ [0.0, 0.0, -1.0], [1.0, 0.0, 0.0], atol=1e-9))
        self.assertTrue(np.allclose(table @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], atol=1e-9))

    def testPushSliderTiltedWallNormal(self):
        angle = math.radians(20.0)
        wallQuat = (math.cos(0.5 * angle), 0.0, math.sin(0.5 * angle), 0.0)
        env = makeFakeEnv("push_slider", wallQuatWxyz=wallQuat)
        goal = AmbenchGoal.compute(env, "push_slider")
        normal = quatMatrix(wallQuat) @ np.array([1.0, 0.0, 0.0])
        sliderPos = np.array([1.95, 0.15, 0.9])
        expected = sliderPos - normal * AmbenchGoal.PUSH_SLIDER_KNOB_OFFSET
        self.assertTrue(np.allclose(goal["position"], expected, atol=1e-9))
        table = quatMatrix(goal["orientation"])
        self.assertTrue(np.allclose(table @ [0.0, 0.0, -1.0], normal, atol=1e-9))

    def testPushSliderGoalFrozenAtInitialJoint(self):
        env = makeFakeEnv("push_slider")
        env.slider.data.joint_pos[0, 0] = 0.45
        env.slider.data.body_pos_w[0, 0, 1] = 0.15 - 0.95
        goal = AmbenchGoal.compute(env, "push_slider")
        expected = np.array([1.95 - 0.052, 0.15, 0.9])
        self.assertTrue(np.allclose(goal["position"], expected, atol=1e-9))

    def testBaseLinkFrameConversion(self):
        yaw = 0.5 * math.pi
        baseQuat = (math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw))
        basePos = np.array([0.5, -0.2, 1.1])
        env = makeFakeEnv("press_button", basePose=(basePos, baseQuat))
        worldGoal = AmbenchGoal.compute(
            env, "press_button", goalOffset=[0.01, -0.02, 0.03], goalFrame="world")
        baseGoal = AmbenchGoal.compute(
            env, "press_button", goalOffset=[0.01, -0.02, 0.03], goalFrame="base_link")
        baseRotation = quatMatrix(baseQuat)
        expectedPosition = baseRotation.T @ (
            np.array(worldGoal["position"]) - basePos)
        expectedQuat = AmbenchGoal.quatMul(
            AmbenchGoal.quatConj(baseQuat), worldGoal["orientation"])
        self.assertTrue(np.allclose(baseGoal["position"], expectedPosition, atol=1e-9))
        self.assertTrue(np.allclose(baseGoal["orientation"], expectedQuat, atol=1e-9))


if __name__ == "__main__":
    unittest.main()