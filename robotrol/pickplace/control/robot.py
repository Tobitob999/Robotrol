import time

from robotrol.pickplace.control.transforms import rpy_from_matrix, extract_translation


class RobotInterface:
    def move_cartesian(self, pose, speed: float):
        raise NotImplementedError

    def move_joint(self, joints):
        raise NotImplementedError

    def stop(self):
        raise NotImplementedError


class MockRobot(RobotInterface):
    def __init__(self):
        self.last_pose = None
        self.history = []
        self.stopped = False

    def move_cartesian(self, pose, speed: float):
        self.last_pose = pose
        self.history.append(("cartesian", pose, float(speed)))
        return True

    def move_joint(self, joints):
        self.history.append(("joint", list(joints), None))
        return True

    def stop(self):
        self.stopped = True
        self.history.append(("stop", None, None))
        return True


class RobotrolSerialRobot(RobotInterface):
    """Real robot via kinematics IK + serial (FluidNC/GRBL)."""

    def __init__(self, execute_app, robot_cfg: dict):
        self._execute_app = execute_app
        self._timeout_s = float(robot_cfg.get("move_timeout_s", 60.0))

    def move_cartesian(self, pose, speed: float):
        x, y, z = extract_translation(pose)
        roll, pitch, yaw = rpy_from_matrix(pose)
        kt = self._execute_app.kinematics_tabs
        ok = kt.move_tcp_pose(x, y, z, roll, pitch, yaw, feed=speed, linear=True, wait=True)
        if not ok:
            return False
        return self._wait_for_idle()

    def move_joint(self, joints):
        return True

    def stop(self):
        client = getattr(self._execute_app, "client", None)
        if client:
            client.send_line("!")
        return True

    def _wait_for_idle(self):
        client = getattr(self._execute_app, "client", None)
        if client is None:
            return True
        start = time.time()
        while time.time() - start < self._timeout_s:
            try:
                st = getattr(client, "last_status", None) or {}
                state = str(st.get("state", "")).lower()
                if "idle" in state or state == "":
                    return True
            except Exception:
                pass
            time.sleep(0.05)
        return False
