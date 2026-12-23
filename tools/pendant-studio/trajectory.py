"""
Smooth Quintic (minimum-jerk) trajectory interpolator running in a 100 Hz control loop.
Mirrors the planned Step 2 firmware motion engine on M5Stack Atom.
"""

from __future__ import annotations
import time
import numpy as np
from kinematics import clamp_joints, HOME_JOINTS


def quintic_s(u: float) -> float:
    """Minimum-jerk 5th-order polynomial s(u) = 10u^3 - 15u^4 + 6u^5, u in [0, 1]."""
    u = max(0.0, min(1.0, u))
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


class TrajectoryPlanner:
    def __init__(self, initial_joints: np.ndarray | None = None):
        self.current = clamp_joints(HOME_JOINTS if initial_joints is None else initial_joints)
        self.start = self.current.copy()
        self.target = self.current.copy()
        self.t_start = time.perf_counter()
        self.duration = 0.0
        self.moving = False

    def move_to(self, target_deg: np.ndarray, duration_s: float = 0.0, max_speed_dps: float = 90.0):
        """Start a smooth minimum-jerk move from current position to target_deg."""
        target = clamp_joints(target_deg)
        delta = float(np.max(np.abs(target - self.current)))
        if delta < 0.02:
            self.current = target
            self.target = target
            self.moving = False
            return

        if duration_s <= 0.0:
            # Auto duration based on max joint velocity (minimum 0.12s for smoothness)
            duration_s = max(0.12, delta / max(10.0, max_speed_dps) * 1.45)

        self.start = self.current.copy()
        self.target = target
        self.t_start = time.perf_counter()
        self.duration = float(duration_s)
        self.moving = True

    def stop_immediately(self):
        self.target = self.current.copy()
        self.start = self.current.copy()
        self.duration = 0.0
        self.moving = False

    def step(self, now: float | None = None) -> np.ndarray:
        if not self.moving:
            return self.current

        t = time.perf_counter() if now is None else now
        if self.duration <= 1e-4:
            self.current = self.target.copy()
            self.moving = False
            return self.current

        u = (t - self.t_start) / self.duration
        if u >= 1.0:
            self.current = self.target.copy()
            self.moving = False
        else:
            s = quintic_s(u)
            self.current = clamp_joints(self.start + s * (self.target - self.start))
        return self.current
