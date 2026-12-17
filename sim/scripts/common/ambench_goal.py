import numpy as np


class AmbenchGoal:
    COMMAND_TO_LINK_WXYZ = (0.5, -0.5, -0.5, 0.5)
    PULL_LEVER_HANDLE_DISTANCE = 0.30
    PUSH_SLIDER_KNOB_OFFSET = 0.052
    TASK_IDS = {
        "press_button": "PressButton-Am-UAQuad-Abs-PID-Direct-v0",
        "pull_lever": "PullLever-Am-UAQuad-Abs-PID-Direct-v0",
        "push_slider": "PushSlider-Am-UAQuad-Abs-PID-Direct-v0",
    }

    @classmethod
    def resolveTask(cls, task):
        key = str(task).strip()
        if key in cls.TASK_IDS:
            return key
        normalized = key.lower().replace("-", "_")
        if "pressbutton" in normalized or "press_button" in normalized:
            return "press_button"
        if "pulllever" in normalized or "pull_lever" in normalized:
            return "pull_lever"
        if "pushslider" in normalized or "push_slider" in normalized:
            return "push_slider"
        raise ValueError("unsupported AM-Bench task: %s" % task)

    @classmethod
    def taskId(cls, task):
        key = cls.resolveTask(task)
        return cls.TASK_IDS[key]

    @staticmethod
    def valueOf(value):
        if hasattr(value, "detach"):
            value = value.detach().cpu().tolist()
        return np.asarray(value, dtype=float)

    @staticmethod
    def normalizeQuat(quat):
        vector = np.asarray(quat, dtype=float).reshape(4)
        norm = np.linalg.norm(vector)
        if norm < 1e-12:
            return np.array([1.0, 0.0, 0.0, 0.0])
        return vector / norm

    @classmethod
    def quatConj(cls, quat):
        value = cls.normalizeQuat(quat)
        return np.array([value[0], -value[1], -value[2], -value[3]])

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

    @classmethod
    def quatRotate(cls, quat, vector):
        value = cls.normalizeQuat(quat)
        w, x, y, z = value
        point = np.asarray(vector, dtype=float).reshape(3)
        cross = np.cross(value[1:], point)
        second = np.cross(value[1:], cross)
        return point + 2.0 * (w * cross + second)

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
    def taskPosition(cls, env, taskKey):
        wall = env.scene["wall"]
        wallQuatXyzw = cls.valueOf(wall.data.root_quat_w[0])
        wallQuat = cls.normalizeQuat(np.array([
            wallQuatXyzw[3], wallQuatXyzw[0], wallQuatXyzw[1], wallQuatXyzw[2]]))
        wallNormal = cls.quatRotate(wallQuat, np.array([1.0, 0.0, 0.0]))
        if taskKey == "press_button":
            button = env.button
            plungerIndex = int(env.button_plunger_idx)
            state = cls.valueOf(button.data.body_link_state_w[0, plungerIndex, :3])
            position = state[:3].copy()
            if hasattr(env, "button_joint_idx"):
                jointIndex = int(env.button_joint_idx)
                jointPos = cls.valueOf(button.data.joint_pos[0, jointIndex]).reshape(-1)[0]
                position = position - wallNormal * jointPos
            return position, wallNormal
        if taskKey == "pull_lever":
            lever = env.lever_object
            position = cls.valueOf(lever.data.root_pos_w[0])[:3]
            position = position - wallNormal * cls.PULL_LEVER_HANDLE_DISTANCE
            return position, wallNormal
        slider = env.slider
        bodyIds = slider.find_bodies("Slider")[0]
        sliderIndex = int(bodyIds[0]) if len(bodyIds) else 0
        position = cls.valueOf(slider.data.body_pos_w[0, sliderIndex])[:3]
        if hasattr(slider, "find_joints") and hasattr(slider.data, "joint_pos") and hasattr(slider.data, "default_joint_pos"):
            jointIds = slider.find_joints("SliderJoint")[0]
            if len(jointIds):
                jointIndex = int(jointIds[0])
                jointPos = cls.valueOf(slider.data.joint_pos[0, jointIndex]).reshape(-1)[0]
                defaultPos = cls.valueOf(slider.data.default_joint_pos[0, jointIndex]).reshape(-1)[0]
                wallY = cls.quatRotate(wallQuat, np.array([0.0, 1.0, 0.0]))
                position = position + wallY * (jointPos - defaultPos)
        position = position - wallNormal * cls.PUSH_SLIDER_KNOB_OFFSET
        return position, wallNormal

    @classmethod
    def compute(cls, env, task, goalOffset=None, goalFrame="world"):
        taskKey = cls.resolveTask(task)
        position, wallNormal = cls.taskPosition(env, taskKey)
        if goalOffset is not None:
            position = position + cls.valueOf(goalOffset).reshape(3)
        commandQuat = cls.quatFromXAxisTo(wallNormal)
        orientation = cls.quatMul(commandQuat, cls.COMMAND_TO_LINK_WXYZ)
        if goalFrame == "base_link":
            robot = env.robot
            baseState = cls.valueOf(robot.data.body_link_state_w[0, env.robot_io.base_link_idx, :7])
            basePosition = baseState[:3]
            baseQuatXyzw = baseState[3:7]
            baseQuat = cls.normalizeQuat(np.array([
                baseQuatXyzw[3], baseQuatXyzw[0], baseQuatXyzw[1], baseQuatXyzw[2]]))
            inverse = cls.quatConj(baseQuat)
            position = cls.quatRotate(inverse, position - basePosition)
            orientation = cls.quatMul(inverse, orientation)
        elif goalFrame != "world":
            raise ValueError("unsupported goal frame: %s" % goalFrame)
        return {
            "position": [float(value) for value in position],
            "orientation": [float(value) for value in orientation],
        }