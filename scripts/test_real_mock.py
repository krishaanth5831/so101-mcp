"""The real backend against a pretend Feetech bus (no hardware): start-up checks, lerobot settings written only
where they differ, hold-in-place at torque on, moves through the controller, rate limit, torque off.

    .venv/bin/python scripts/test_real_mock.py
"""
import sys
import threading

import numpy as np

from so101_mcp import calib, config, real_backend
from so101_mcp.motion import Controller


class FakeBus:
    """Registers per motor; Present_Position walks toward Goal_Position while the torque is on."""

    def __init__(self, cal, voltage=12.1, eeprom_ok=True, start_ticks=None):
        self.cal = cal
        self.r = {}
        self.writes = []
        self.lock = threading.Lock()
        for k, mid in enumerate(cal.ids):
            self.r[mid] = {"Present_Voltage": int(voltage * 10), "Homing_Offset": int(cal.offset[k]),
                           "Min_Position_Limit": int(cal.lo[k]), "Max_Position_Limit": int(cal.hi[k]),
                           "Return_Delay_Time": 0, "Maximum_Acceleration": 254, "Acceleration": 254,
                           "Operating_Mode": 0, "P_Coefficient": 32, "I_Coefficient": 0, "D_Coefficient": 32,
                           "Max_Torque_Limit": 1000, "Protection_Current": 500, "Overload_Torque": 80,
                           "Phase": 0x10, "Torque_Enable": 0, "Lock": 1, "Present_Temperature": 30}
            t = int(start_ticks[k]) if start_ticks is not None else int(cal.mid[k])
            self.r[mid]["Present_Position"] = t
            self.r[mid]["Goal_Position"] = t
        if not eeprom_ok:
            self.r[cal.ids[4]]["Homing_Offset"] = 1589          # the wrist_roll revert seen on 2026-11-03

    def ping(self, mid):
        return mid in self.r, 777

    def read(self, name, mid, retries=3):
        return self.r[mid][name]

    def write(self, name, mid, value, retries=3):
        self.writes.append((name, mid, value))
        self.r[mid][name] = value

    def sync_read(self, name, ids):
        with self.lock:
            if name == "Present_Position":
                for mid in ids:
                    reg = self.r[mid]
                    if reg["Torque_Enable"]:
                        d = reg["Goal_Position"] - reg["Present_Position"]
                        reg["Present_Position"] += int(np.clip(d, -40, 40))
            return np.array([self.r[mid][name] for mid in ids])

    def sync_write(self, name, ids, values):
        with self.lock:
            for mid, v in zip(ids, values):
                self.r[mid][name] = int(round(v))

    def close(self):
        pass


def main():
    cfg = config.load()
    cal = calib.Calibration(cfg["follower"]["calibration"])
    fails = 0

    def check(label, cond, detail=""):
        nonlocal fails
        fails += not cond
        print(f"{'PASS' if cond else 'FAIL'}  {label}  {detail}", flush=True)

    def make(**kw):
        fake = FakeBus(cal, **kw)
        real_backend.Bus = lambda port: fake
        return fake

    make(voltage=4.6)
    try:
        real_backend.RealBackend(cfg, cal, torque=True, log=lambda m: None)
        check("refuses the leader (4.6 V)", False)
    except SystemExit as e:
        check("refuses the leader (4.6 V)", "LEADER" in str(e), str(e).splitlines()[1][:90])

    make(eeprom_ok=False)
    try:
        real_backend.RealBackend(cfg, cal, torque=True, log=lambda m: None)
        check("refuses a calibration mismatch", False)
    except SystemExit as e:
        check("refuses a calibration mismatch", "wrist_roll" in str(e), str(e).splitlines()[1][:90])

    # A real rest pose: shoulder_lift and elbow sitting ON their stops (outside the 3 deg margin), jaw nearly shut.
    rest_ticks = cal.rad_to_ticks(np.radians([0, 0, 0, 62, 0, 0]) + [0, 0, 0, 0, 0, cal.gripper_rad(3)])
    rest_ticks[1], rest_ticks[2] = cal.lo[1], cal.hi[2]
    fake = make(start_ticks=rest_ticks)
    b = real_backend.RealBackend(cfg, cal, torque=True, log=lambda m: None)
    written = {(n, mid) for n, mid, _ in fake.writes}
    check("writes lerobot P=16 where it differed", ("P_Coefficient", cal.ids[0]) in written)
    check("writes gripper protection", ("Max_Torque_Limit", cal.ids[5]) in written
          and ("Max_Torque_Limit", cal.ids[0]) not in written)
    check("clears Phase bit 4", all(fake.r[mid]["Phase"] & 0x10 == 0 for mid in cal.ids))
    goal_eq_present = all(fake.r[mid]["Goal_Position"] == fake.r[mid]["Present_Position"] for mid in cal.ids)
    check("goal = present before torque on", goal_eq_present)
    check("torque on + locked", all(fake.r[mid]["Torque_Enable"] == 1 and fake.r[mid]["Lock"] == 1
                                    for mid in cal.ids))
    ctl = Controller(cfg, cal, b, log=lambda m: None)
    ctl.set_rest_here()
    ok, res = ctl.named_pose("ready", 0.8)
    check("named_pose ready on the fake arm", ok, str(res)[:160])
    ok, res = ctl.move_to(22, -5, 4, -90, 30, 0.8)
    check("move_to on the fake arm", ok and res.get("error_mm", 99) < 6, str(res)[:160])
    # a far target must still be rate-limited per tick
    b.command(np.array([1.5, 0, 0, 0, 0, 0]))
    before = b.sent.copy()
    import time
    time.sleep(0.025)
    step = np.abs(b.sent - before).max() * 360 / 4095
    check("per-tick rate limit", step <= real_backend.MAX_STEP_DEG + 0.01, f"{step:.1f} deg in one tick")
    b.command(ctl.measured())
    ok, res = ctl.named_pose("rest", 0.8)
    back = np.abs(np.degrees(ctl.measured()[:5] - cal.ticks_to_rad(rest_ticks)[:5])).max()
    check("back to the start pose (on the stops)", ok and back < 4.0, f"{back:.1f} deg off; {str(res)[:120]}")
    b.close()
    check("torque off at close", all(fake.r[mid]["Torque_Enable"] == 0 for mid in cal.ids))

    fake = make()
    b = real_backend.RealBackend(cfg, cal, torque=False, log=lambda m: None)
    ctl = Controller(cfg, cal, b, log=lambda m: None)
    ok, res = ctl.move_to(20, 0, 5, -90, 0, 0.5)
    check("read-only mode refuses moves", not ok and "torque is off" in res["why"])
    check("read-only mode never writes", not any(n in ("Torque_Enable", "P_Coefficient") for n, _, _ in fake.writes))
    b.close()
    print(f"\n{'ALL PASSED' if not fails else f'{fails} FAILED'}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
