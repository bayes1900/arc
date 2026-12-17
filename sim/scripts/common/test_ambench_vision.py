import math
import unittest

import numpy as np

from ambench_vision import AmbenchVision


class SyntheticScene:
    WIDTH = 384
    HEIGHT = 384
    FOCAL = 359.17
    CAMERA_POSITION = (0.15, 0.0, 1.05)
    CAMERA_QUAT_WXYZ = (-0.5, 0.5, -0.5, 0.5)
    WALL_X = 1.95

    def __init__(self):
        self.boxes = []
        self.cylinders = []

    def addBox(self, minimum, maximum):
        self.boxes.append((np.asarray(minimum, dtype=float), np.asarray(maximum, dtype=float)))

    def addCylinderAlongY(self, centerXZ, radius, yMin, yMax):
        self.cylinders.append((float(centerXZ[0]), float(centerXZ[1]), float(radius), float(yMin), float(yMax)))

    def intrinsics(self):
        return {
            "fx": self.FOCAL,
            "fy": self.FOCAL,
            "cx": 0.5 * self.WIDTH,
            "cy": 0.5 * self.HEIGHT,
            "width": self.WIDTH,
            "height": self.HEIGHT,
        }

    def boxDepth(self, origin, direction, box):
        minimum, maximum = box
        safeDirection = np.where(np.abs(direction) < 1e-9, 1e-9, direction)
        t1 = (minimum - origin) / safeDirection
        t2 = (maximum - origin) / safeDirection
        tNear = np.maximum(np.maximum(np.minimum(t1, t2)[..., 0], np.minimum(t1, t2)[..., 1]), np.minimum(t1, t2)[..., 2])
        tFar = np.minimum(np.minimum(np.maximum(t1, t2)[..., 0], np.maximum(t1, t2)[..., 1]), np.maximum(t1, t2)[..., 2])
        hit = (tFar >= tNear) & (tNear > 0.0)
        return np.where(hit, tNear, np.inf)

    def cylinderDepth(self, origin, direction, cylinder):
        centerX, centerZ, radius, yMin, yMax = cylinder
        ox = origin[0] - centerX
        oz = origin[2] - centerZ
        dx = direction[..., 0]
        dz = direction[..., 2]
        a = dx * dx + dz * dz
        b = 2.0 * (ox * dx + oz * dz)
        c = ox * ox + oz * oz - radius * radius
        discriminant = b * b - 4.0 * a * c
        root = np.sqrt(np.maximum(discriminant, 0.0))
        tNear = (-b - root) / (2.0 * a)
        yHit = origin[1] + tNear * direction[..., 1]
        hit = (discriminant >= 0.0) & (tNear > 0.0) & (yHit >= yMin) & (yHit <= yMax)
        return np.where(hit, tNear, np.inf)

    def renderDepth(self):
        intrinsics = self.intrinsics()
        cols, rows = np.meshgrid(np.arange(self.WIDTH), np.arange(self.HEIGHT))
        raysCamera = np.stack([
            (cols - intrinsics["cx"]) / intrinsics["fx"],
            (rows - intrinsics["cy"]) / intrinsics["fy"],
            np.ones_like(cols, dtype=float),
        ], axis=-1)
        rotation = AmbenchVision.quatMatrix(self.CAMERA_QUAT_WXYZ)
        raysWorld = raysCamera @ rotation.T
        origin = np.asarray(self.CAMERA_POSITION, dtype=float)
        wallDepth = (self.WALL_X - origin[0]) / raysWorld[..., 0]
        depth = wallDepth.copy()
        for box in self.boxes:
            depth = np.minimum(depth, self.boxDepth(origin, raysWorld, box))
        for cylinder in self.cylinders:
            depth = np.minimum(depth, self.cylinderDepth(origin, raysWorld, cylinder))
        return depth

    def detect(self, task):
        return AmbenchVision.detect(
            task, self.renderDepth(), self.intrinsics(),
            self.CAMERA_POSITION, self.CAMERA_QUAT_WXYZ)


class AmbenchVisionTest(unittest.TestCase):
    def testPressButtonDetection(self):
        scene = SyntheticScene()
        scene.addBox([1.929, -0.052, 0.948], [1.97, 0.052, 1.052])
        result = scene.detect("press_button")
        self.assertIsNotNone(result)
        position = np.asarray(result["position"])
        self.assertTrue(np.allclose(position, [1.934, 0.0, 1.0], atol=0.004), position)
        self.assertTrue(np.allclose(result["wallNormal"], [1.0, 0.0, 0.0], atol=1e-6))
        table = AmbenchVision.quatMatrix(result["orientation"])
        self.assertTrue(np.allclose(table @ [0.0, 0.0, -1.0], [1.0, 0.0, 0.0], atol=1e-6))

    def testPullLeverDetectionIgnoresAttachment(self):
        scene = SyntheticScene()
        scene.addCylinderAlongY((1.62, 1.0), 0.02, -0.075, 0.075)
        scene.addBox([1.62, -0.02, 0.975], [1.97, 0.02, 1.025])
        result = scene.detect("pull_lever")
        self.assertIsNotNone(result)
        position = np.asarray(result["position"])
        self.assertTrue(np.allclose(position, [1.62, 0.0, 1.0], atol=0.004), position)
        self.assertTrue(abs(result["radius"] - 0.02) < 0.003, result["radius"])

    def testPushSliderDetectionUsesKnobFrontFace(self):
        scene = SyntheticScene()
        scene.addBox([1.92, -0.5, 0.972], [1.97, 0.5, 1.028])
        scene.addBox([1.878, 0.480, 0.972], [1.92, 0.518, 1.028])
        result = scene.detect("push_slider")
        self.assertIsNotNone(result)
        position = np.asarray(result["position"])
        self.assertTrue(np.allclose(position, [1.898, 0.499, 1.0], atol=0.004), position)

    def testUnprojectMatchesCameraGeometry(self):
        depth = np.full((8, 8), 2.0)
        intrinsics = {
            "fx": 10.0, "fy": 10.0, "cx": 4.0, "cy": 4.0,
            "width": 8, "height": 8,
        }
        worldPoints, valid = AmbenchVision.unproject(
            depth, intrinsics, [0.0, 0.0, 1.0], [1.0, 0.0, 0.0, 0.0])
        self.assertTrue(np.all(valid))
        self.assertTrue(np.allclose(worldPoints[4, 4], [0.0, 0.0, 3.0]))
        self.assertTrue(np.allclose(worldPoints[0, 0], [-0.8, -0.8, 3.0]))

    def testInvalidInputs(self):
        self.assertIsNone(AmbenchVision.detect(
            "press_button", np.zeros((16, 16)), SyntheticScene().intrinsics(),
            SyntheticScene.CAMERA_POSITION, SyntheticScene.CAMERA_QUAT_WXYZ))
        scene = SyntheticScene()
        with self.assertRaises(ValueError):
            scene.detect("open_door")

    def testOrientationFromTiltedWallNormal(self):
        normal = np.array([math.cos(0.3), math.sin(0.3), 0.0])
        quat = AmbenchVision.orientationForNormal(normal)
        table = AmbenchVision.quatMatrix(quat)
        self.assertTrue(np.allclose(table @ [0.0, 0.0, -1.0], normal, atol=1e-9))
        self.assertTrue(np.allclose(np.linalg.norm(quat), 1.0))


if __name__ == "__main__":
    unittest.main()