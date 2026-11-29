"""The real follower's calibration <-> joint angles (rad), the mapping B.L.U.S.H and S.H.E.A.R use (arm_map.py).

ticks -> angle is lerobot's DEGREES formula: deg = (ticks - mid) * 360 / 4095, mid = (range_min + range_max) / 2.
That puts angle 0 at the middle of the calibrated range, the same zero as so101_new_calib.xml, with sign +1 on
every joint (checked on this arm with the leader, B.L.U.S.H 2026-10-20).

The gripper is lerobot's RANGE_0_100: 0 % = range_min = jaw closed = -10 deg in the model (where the stock
fingertips touch), 100 % = range_max.

The sim uses the same file, so its joint limits and gripper travel are the real arm's.
"""
import json
import pathlib

import numpy as np

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
ARM = JOINTS[:5]
MAX_RES = 4095
GRIPPER_CLOSED_DEG = -10.0

# Used only when there is no calibration file (sim on another computer): roughly the MJCF ranges in ticks.
_FALLBACK = {j: {"id": i + 1, "homing_offset": 0, "range_min": lo, "range_max": hi} for i, (j, lo, hi) in
             enumerate(zip(JOINTS, (800, 900, 900, 800, 150, 2000), (3300, 3300, 3100, 3070, 3940, 3430)))}


class Calibration:
    def __init__(self, path):
        self.path = pathlib.Path(path).expanduser()
        if self.path.exists():
            cal = json.loads(self.path.read_text())
            self.found = True
        else:
            cal = _FALLBACK
            self.found = False
        self.raw = cal
        self.ids = np.array([cal[j]["id"] for j in JOINTS], int)
        self.offset = np.array([cal[j]["homing_offset"] for j in JOINTS], int)
        self.lo = np.array([cal[j]["range_min"] for j in JOINTS], float)
        self.hi = np.array([cal[j]["range_max"] for j in JOINTS], float)
        self.mid = (self.lo + self.hi) / 2
        self.gripper_span_deg = (self.hi[5] - self.lo[5]) * 360 / MAX_RES

    def ticks_to_rad(self, ticks):
        t = np.asarray(ticks, float)
        deg = (t - self.mid) * 360 / MAX_RES
        deg[5] = GRIPPER_CLOSED_DEG + (t[5] - self.lo[5]) * 360 / MAX_RES
        return np.radians(deg)

    def rad_to_ticks(self, q):
        deg = np.degrees(np.asarray(q, float))
        t = self.mid + deg * MAX_RES / 360
        t[5] = self.lo[5] + (deg[5] - GRIPPER_CLOSED_DEG) * MAX_RES / 360
        return t

    def rad_limits(self):
        """Joint limits (rad) of the real arm, from the calibrated ranges."""
        lo, hi = self.ticks_to_rad(self.lo), self.ticks_to_rad(self.hi)
        return np.minimum(lo, hi), np.maximum(lo, hi)

    # --- gripper ---
    def gripper_rad(self, pct):
        return np.radians(GRIPPER_CLOSED_DEG + np.clip(pct, 0, 100) / 100 * self.gripper_span_deg)

    def gripper_pct(self, rad):
        return float((np.degrees(rad) - GRIPPER_CLOSED_DEG) / self.gripper_span_deg * 100)
