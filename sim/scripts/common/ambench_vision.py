import math

import numpy as np
from scipy import ndimage


class AmbenchVision:
    COMMAND_TO_LINK_WXYZ = (0.5, -0.5, -0.5, 0.5)
    MIN_DEPTH = 0.15
    MAX_DEPTH = 4.0
    WALL_PROTRUSION = 0.012
    OBJECT_MAX_PROTRUSION = 0.55
    COMPONENT_MIN_PIXELS = 20
    PRESS_BUTTON_CAP_HALF_DEPTH = 0.005
    PUSH_SLIDER_KNOB_HALF_DEPTH = 0.020
    LEVER_ATTACHMENT_HALF_WIDTH = 0.025

    @staticmethod
    def normalizeQuat(quat):
        value = np.asarray(quat, dtype=float).reshape(4)
        norm = np.linalg.norm(value)
        if norm < 1e-12:
            return np.array([1.0, 0.0, 0.0, 0.0])
        return value / norm

    @classmethod
    def quatMul(cls, lhs, rhs):
        aw, ax, ay, az = cls.normalizeQuat(lhs)
        bw, bx, by, bz = cls.normalizeQuat(rhs)
        return cls.normalizeQuat(np.array([
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ]))

    @staticmethod
    def quatMatrix(quat):
        w, x, y, z = AmbenchVision.normalizeQuat(quat)
        return np.array([
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ])

    @classmethod
    def quatFromXAxisTo(cls, direction):
        target = np.asarray(direction, dtype=float).reshape(3)
        norm = np.linalg.norm(target)
        if norm < 1e-12:
            return np.array([1.0, 0.0, 0.0, 0.0])
        target = target / norm
        dot = float(target[0])
        cross = np.cross(np.array([1.0, 0.0, 0.0]), target)
        quat = np.array([1.0 + dot, cross[0], cross[1], cross[2]])
        if np.linalg.norm(quat) < 1e-6:
            return np.array([1.0, 0.0, 0.0, 0.0])
        return cls.normalizeQuat(quat)

    @classmethod
    def unproject(cls, depth, intrinsics, cameraPosition, cameraQuatWxyz):
        depth = np.asarray(depth, dtype=float).squeeze()
        if depth.ndim != 2:
            raise ValueError("expected 2D depth image, got %s" % (depth.shape,))
        height, width = depth.shape
        fx = float(intrinsics["fx"])
        fy = float(intrinsics["fy"])
        cx = float(intrinsics.get("cx", 0.5 * width))
        cy = float(intrinsics.get("cy", 0.5 * height))
        rows, cols = np.indices((height, width))
        valid = np.isfinite(depth) & (depth > cls.MIN_DEPTH) & (depth < cls.MAX_DEPTH)
        z = np.where(valid, depth, 0.0)
        x = (cols - cx) / fx * z
        y = (rows - cy) / fy * z
        camPoints = np.stack([x, y, z], axis=-1)
        rotation = cls.quatMatrix(cameraQuatWxyz)
        worldPoints = camPoints @ rotation.T + np.asarray(cameraPosition, dtype=float).reshape(3)
        return worldPoints, valid

    @classmethod
    def fitPlane(cls, worldPoints, valid, cameraPosition):
        points = worldPoints[valid]
        if points.shape[0] < 100:
            return None
        rng = np.random.default_rng(7)
        if points.shape[0] > 20000:
            sample = points[rng.choice(points.shape[0], 20000, replace=False)]
        else:
            sample = points
        bestCount = -1
        bestNormal = None
        bestOffset = 0.0
        for _ in range(160):
            indices = rng.choice(sample.shape[0], 3, replace=False)
            first, second, third = sample[indices]
            normal = np.cross(second - first, third - first)
            norm = np.linalg.norm(normal)
            if norm < 1e-6:
                continue
            normal = normal / norm
            offset = float(np.dot(normal, first))
            count = int(np.count_nonzero(np.abs(sample @ normal - offset) < 0.012))
            if count > bestCount:
                bestCount = count
                bestNormal = normal
                bestOffset = offset
        if bestNormal is None:
            return None
        normal = bestNormal
        offset = bestOffset
        for _ in range(3):
            residual = points @ normal - offset
            inliers = points[np.abs(residual) < 0.012]
            if inliers.shape[0] < 100:
                return None
            centroid = inliers.mean(axis=0)
            _, _, vt = np.linalg.svd(inliers - centroid, full_matrices=False)
            normal = vt[-1]
            norm = np.linalg.norm(normal)
            if norm < 1e-9:
                return None
            normal = normal / norm
            offset = float(np.dot(normal, centroid))
        centroid = points[np.abs(points @ normal - offset) < 0.012].mean(axis=0)
        if np.dot(normal, np.asarray(cameraPosition, dtype=float).reshape(3) - centroid) < 0.0:
            normal = -normal
        return {
            "point": centroid,
            "outward": normal,
            "inlierCount": bestCount,
        }

    @staticmethod
    def wallBasis(outward):
        wallNormal = -np.asarray(outward, dtype=float).reshape(3)
        wallNormal = wallNormal / np.linalg.norm(wallNormal)
        up = np.array([0.0, 0.0, 1.0])
        wallY = np.cross(up, wallNormal)
        norm = np.linalg.norm(wallY)
        if norm < 1e-6:
            wallY = np.array([0.0, 1.0, 0.0])
        else:
            wallY = wallY / norm
        wallZ = np.cross(wallNormal, wallY)
        wallZ = wallZ / np.linalg.norm(wallZ)
        return wallNormal, wallY, wallZ

    @staticmethod
    def orientationForNormal(wallNormal):
        commandQuat = AmbenchVision.quatFromXAxisTo(wallNormal)
        return AmbenchVision.quatMul(
            commandQuat, AmbenchVision.COMMAND_TO_LINK_WXYZ)

    @classmethod
    def segmentObjects(cls, worldPoints, valid, plane, wallY, wallZ):
        points = worldPoints
        relative = points - plane["point"]
        outward = plane["outward"]
        s = relative @ outward
        u = relative @ wallY
        v = relative @ wallZ
        mask = (
            valid
            & (s > cls.WALL_PROTRUSION)
            & (s < cls.OBJECT_MAX_PROTRUSION)
            & (np.abs(u) < 1.2)
            & (np.abs(v) < 1.2)
        )
        labels, count = ndimage.label(mask, structure=np.ones((3, 3), dtype=int))
        components = []
        for label in range(1, count + 1):
            componentMask = labels == label
            size = int(np.count_nonzero(componentMask))
            if size < cls.COMPONENT_MIN_PIXELS:
                continue
            pointsMask = componentMask & valid
            component = {
                "mask": pointsMask,
                "size": size,
                "u": u[pointsMask],
                "v": v[pointsMask],
                "s": s[pointsMask],
                "points": points[pointsMask],
            }
            components.append(component)
        components.sort(key=lambda item: item["size"], reverse=True)
        return mask, components, s, u, v

    @classmethod
    def pointFromWall(cls, plane, wallY, wallZ, u, v, s):
        return (
            plane["point"]
            + wallY * float(u)
            + wallZ * float(v)
            + plane["outward"] * float(s)
        )

    @classmethod
    def detectPressButton(cls, plane, wallY, wallZ, components):
        if not components:
            return None
        component = max(components, key=lambda item: float(np.max(item["s"])))
        sMax = float(np.percentile(component["s"], 99.0))
        capMask = component["s"] >= sMax - 0.01
        capPoints = component["points"][capMask]
        if capPoints.shape[0] < 5:
            capPoints = component["points"]
        position = capPoints.mean(axis=0) - plane["outward"] * cls.PRESS_BUTTON_CAP_HALF_DEPTH
        relative = position - plane["point"]
        s = float(relative @ plane["outward"])
        return {
            "position": position,
            "u": float(relative @ wallY),
            "v": float(relative @ wallZ),
            "s": s,
            "sFront": sMax,
            "fit": "front_cap_centroid",
            "componentSize": component["size"],
        }

    @classmethod
    def fitCircle(cls, s, v):
        design = np.column_stack([s, v, np.ones_like(s)])
        rhs = s * s + v * v
        solution, _, _, _ = np.linalg.lstsq(design, rhs, rcond=None)
        a = 0.5 * solution[0]
        b = 0.5 * solution[1]
        radiusSquared = solution[2] + a * a + b * b
        if radiusSquared <= 1e-8:
            return None
        return float(a), float(b), float(math.sqrt(radiusSquared))

    @classmethod
    def detectPullLever(cls, plane, wallY, wallZ, components):
        if not components:
            return None
        candidates = [item for item in components if float(np.max(item["s"])) > 0.12]
        if not candidates:
            candidates = components
        component = max(candidates, key=lambda item: float(np.max(item["s"])))
        s = component["s"]
        u = component["u"]
        v = component["v"]
        sMax = float(np.percentile(s, 99.5))
        handleMask = s > max(0.18, sMax - 0.06)
        if np.count_nonzero(handleMask) < 10:
            handleMask = s > sMax - 0.08
        handleS = s[handleMask]
        handleU = u[handleMask]
        handleV = v[handleMask]
        uMin, uMax = np.percentile(handleU, [1.0, 99.0])
        vMin, vMax = np.percentile(handleV, [1.0, 99.0])
        uCenter = 0.5 * (uMin + uMax)
        vCenter = 0.5 * (vMin + vMax)
        radius = 0.5 * (vMax - vMin)
        sCenter = sMax - radius
        fitMask = np.abs(handleU - uCenter) > cls.LEVER_ATTACHMENT_HALF_WIDTH
        if np.count_nonzero(fitMask) < 20:
            fitMask = np.ones_like(handleS, dtype=bool)
        fitCircle = cls.fitCircle(handleS[fitMask], handleV[fitMask])
        if fitCircle is not None:
            circleS, circleV, circleRadius = fitCircle
            if 0.005 <= circleRadius <= 0.08 and abs(circleV - vCenter) < 0.05:
                residual = np.abs(
                    np.hypot(handleS[fitMask] - circleS, handleV[fitMask] - circleV) - circleRadius)
                if np.median(residual) < 0.01:
                    sCenter = circleS
                    vCenter = circleV
                    radius = circleRadius
        position = cls.pointFromWall(plane, wallY, wallZ, uCenter, vCenter, sCenter)
        return {
            "position": position,
            "u": uCenter,
            "v": vCenter,
            "s": sCenter,
            "radius": radius,
            "fit": "handle_cylinder",
            "componentSize": component["size"],
        }

    @classmethod
    def detectPushSlider(cls, plane, wallY, wallZ, components):
        if not components:
            return None
        component = max(components, key=lambda item: float(np.max(item["s"])))
        s = component["s"]
        u = component["u"]
        v = component["v"]
        sMax = float(np.percentile(s, 99.5))
        knobMask = s >= sMax - 0.012
        if np.count_nonzero(knobMask) < 8:
            knobMask = s >= np.percentile(s, 90.0)
        knobU = u[knobMask]
        knobV = v[knobMask]
        uCenter = float(0.5 * (np.percentile(knobU, 2.0) + np.percentile(knobU, 98.0)))
        vCenter = float(0.5 * (np.percentile(knobV, 2.0) + np.percentile(knobV, 98.0)))
        sCenter = max(0.0, sMax - cls.PUSH_SLIDER_KNOB_HALF_DEPTH)
        position = cls.pointFromWall(plane, wallY, wallZ, uCenter, vCenter, sCenter)
        return {
            "position": position,
            "u": uCenter,
            "v": vCenter,
            "s": sCenter,
            "sFront": sMax,
            "fit": "knob_front_face",
            "componentSize": component["size"],
        }

    @classmethod
    def detect(cls, task, depth, intrinsics, cameraPosition, cameraQuatWxyz):
        worldPoints, valid = cls.unproject(
            depth, intrinsics, cameraPosition, cameraQuatWxyz)
        if np.count_nonzero(valid) < 100:
            return None
        plane = cls.fitPlane(worldPoints, valid, cameraPosition)
        if plane is None:
            return None
        wallNormal, wallY, wallZ = cls.wallBasis(plane["outward"])
        objectMask, components, s, u, v = cls.segmentObjects(
            worldPoints, valid, plane, wallY, wallZ)
        if task == "press_button":
            result = cls.detectPressButton(plane, wallY, wallZ, components)
        elif task == "pull_lever":
            result = cls.detectPullLever(plane, wallY, wallZ, components)
        elif task == "push_slider":
            result = cls.detectPushSlider(plane, wallY, wallZ, components)
        else:
            raise ValueError("unsupported vision task: %s" % task)
        if result is None:
            return None
        result["orientation"] = [
            float(value) for value in cls.orientationForNormal(wallNormal)]
        result["position"] = [float(value) for value in result["position"]]
        result["wallNormal"] = [float(value) for value in wallNormal]
        result["wallY"] = [float(value) for value in wallY]
        result["wallPoint"] = [float(value) for value in plane["point"]]
        result["componentCount"] = len(components)
        result["objectPixels"] = int(np.count_nonzero(objectMask))
        return result