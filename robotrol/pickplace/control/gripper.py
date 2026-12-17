import time


class GripperInterface:
    def open(self):
        raise NotImplementedError

    def close(self, force: float):
        raise NotImplementedError

    def is_object_grasped(self) -> bool:
        raise NotImplementedError


class MockGripper(GripperInterface):
    def __init__(self, config: dict):
        self.config = config
        self.closed = False
        self.object_grasped = False

    def open(self):
        self.closed = False
        self.object_grasped = False
        return True

    def close(self, force: float):
        self.closed = True
        self.object_grasped = bool(self.config.get("mock_grasped", True))
        return True

    def is_object_grasped(self) -> bool:
        return self.object_grasped


class ServoGripper(GripperInterface):
    """Servo gripper controlled via M3 S<value> over the robot serial connection."""

    def __init__(self, execute_app, gripper_cfg: dict):
        self._execute_app = execute_app
        self._open_s = int(gripper_cfg.get("open_s", 0))
        self._close_s = int(gripper_cfg.get("close_s", 1000))
        self._pause_s = float(gripper_cfg.get("pause_ms", 500)) / 1000.0

    def open(self):
        self._execute_app.send_now(f"M3 S{self._open_s}")
        time.sleep(self._pause_s)
        return True

    def close(self, force: float):
        self._execute_app.send_now(f"M3 S{self._close_s}")
        time.sleep(self._pause_s)
        return True

    def is_object_grasped(self) -> bool:
        return True
