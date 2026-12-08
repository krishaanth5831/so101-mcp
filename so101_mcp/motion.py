"""The controller: turns a request (move_to, jog, joints, gripper, named pose) into a planned, timed move and runs
it on a backend (sim or real), watching that every joint keeps up.

Every arm move: IK finds the goal (kinematics.ik), RRT-Connect finds a collision-checked route
(kinematics.plan), and each route segment is played as a quintic (smooth start and stop) no faster than
max_joint_speed * speed. A joint that falls more than blocked_error_deg behind for blocked_time_s means the
arm is pushing on something: the move stops and the arm holds where it is.

Replies are dicts that the ROS node turns into JSON for the LLM.
"""
import bisect
import threading
import time

import numpy as np

from .calib import ARM
from .kinematics import Kinematics

TICK = 0.02                          # s, command rate (50 Hz)
SETTLE_TOL = np.radians(2.0)
SETTLE_TIME = 1.2
GRIPPER_SPEED_DEG_S = 150.0          # at speed 1.0
GRIP_SQUEEZE_DEG = 6.0               # after the jaw stalls on an object, aim this far past where it stopped
HOLD_MARGIN_PCT = 4.0                # measured this much more open than commanded = something is in the jaw


def _quintic(s):
    return s * s * s * (10 - 15 * s + 6 * s * s)


class Busy(Exception):
    pass


class Controller:
    def __init__(self, cfg, cal, backend, log=print):
        self.cfg, self.cal, self.backend, self.log = cfg, cal, backend, log
        self.kin = Kinematics(cfg, cal)          # planning: used only while holding move_lock
        self.kin_state = Kinematics(cfg, cal)    # forward kinematics for the state topic
        self.state_lock = threading.Lock()
        self.move_lock = threading.Lock()
        self.stop_evt = threading.Event()
        mot = cfg["motion"]
        self.vmax = np.radians(mot["max_joint_speed_deg_s"])
        self.blocked_err = np.radians(mot["blocked_error_deg"])
        self.blocked_time = mot["blocked_time_s"]
        self.busy = None
        self.last_command, self.last_result = None, None
        self.grip_target = self.backend.read()[5]
        # name -> (q5, trusted, allow): trusted joint poses skip the base-cylinder rule; allow = problems the
        # pose is known to have and may keep (the real start pose resting on the table)
        self.named = {}
        self._resolve_named_poses()

    # --- set-up ---
    def _resolve_named_poses(self):
        rest = None
        for name, p in self.cfg["named_poses"].items():
            if "joints" in p:
                q = np.radians([p["joints"].get(j, 0.0) for j in ARM])
                self.named[name] = (np.clip(q, self.kin.lo, self.kin.hi), True, frozenset())
                if name == "rest":
                    rest = q
        for name, p in self.cfg["named_poses"].items():
            if "tool" in p:
                seed = rest if rest is not None else np.zeros(5)
                q, why = self.kin.ik(np.array(p["tool"], float) / 100 + [0, 0, self.kin.table_z],
                                     np.radians(p.get("pitch", -90)), np.radians(p.get("roll", 0)), seed)
                if q is None:
                    self.log(f"named pose '{name}' skipped: {why}")
                else:
                    self.named[name] = (q, False, frozenset())

    def set_rest_here(self):
        """Real arm: 'rest' = where the arm was when the driver started (it goes back there before torque off).
        A rest pose sits on the joint stops (outside the 3 deg margin: clipped just inside it, the arm settles the
        last few degrees when the torque goes off) and may touch the table: whatever it touched at the start
        is allowed when going back."""
        q6 = self.backend.read()
        q = np.clip(q6[:5], self.kin.lo, self.kin.hi)
        allow = frozenset(self.kin.problems(q, q6[5], base=False))
        self.named["rest"] = (q, True, allow)
        if allow:
            self.log(f"start pose touches {sorted(allow)}: allowed when going back to rest")

    # --- state ---
    def measured(self):
        return self.backend.read()

    def tool_now(self, q6=None):
        q6 = self.measured() if q6 is None else q6
        with self.state_lock:
            return self.kin_state.tool(q6[:5])

    def state(self):
        q6 = self.measured()
        pct = self.cal.gripper_pct(q6[5])
        cmd_pct = self.cal.gripper_pct(self.grip_target)
        out = {
            "mode": self.backend.mode,
            "torque_on": self.backend.torque_on,
            "busy": self.busy,
            "tool": self.tool_now(q6),
            "gripper_open_percent": round(pct, 1),
            "holding_object_guess": bool(cmd_pct < pct - HOLD_MARGIN_PCT and pct > 3),
            "joints_deg": {j: round(float(np.degrees(v)), 1) for j, v in zip(ARM, q6[:5])},
            "named_poses": sorted(self.named),
            "last_command": self.last_command,
            "last_result": self.last_result,
        }
        out.update(self.backend.extra_state())
        return out

    # --- requests ---
    def _speed(self, speed):
        speed = 0.5 if not speed or speed <= 0 else float(speed)
        # remote arm: a stop reaches it only after the Wi-Fi delay, so it runs slower (config remote.max_speed)
        return float(np.clip(speed, 0.05, getattr(self.backend, "max_speed", 1.0)))

    def _latency(self):
        """How far the measured pose trails the commands: 0 on a local bus, the Wi-Fi delay on the remote arm."""
        return float(getattr(self.backend, "latency_s", 0.0) or 0.0)

    def _link_problem(self):
        fn = getattr(self.backend, "link_problem", None)
        return fn() if fn else None

    def _guard(self, label, fn):
        """Run one request: one at a time, recorded for the state topic, never raising."""
        link = self._link_problem()
        if link or not self.backend.torque_on:
            res = {"result": "refused", "why": f"link to the arm: {link}" if link else
                   "torque is off (read-only mode): the arm can't move"}
            self.last_command, self.last_result = label, res
            return False, res
        if not self.move_lock.acquire(timeout=15):
            return False, {"result": "busy", "why": f"still doing: {self.busy}. Call /so101/stop to cancel it."}
        try:
            self.stop_evt.clear()
            self.busy = label
            self.last_command = label
            ok, res = fn()
        except Exception as e:                     # a bug must not kill the node or leave it busy
            ok, res = False, {"result": "error", "why": f"{type(e).__name__}: {e}"}
            self.log(f"{label} failed: {e!r}")
        finally:
            self.busy = None
            self.move_lock.release()
        self.last_result = res
        return ok, res

    def move_to(self, x_cm, y_cm, z_cm, pitch_deg, roll_deg, speed):
        label = (f"move_to(x={x_cm:g}, y={y_cm:g}, z={z_cm:g} cm, pitch={pitch_deg:g}, roll={roll_deg:g}, "
                 f"speed={speed:g})")
        return self._guard(label, lambda: self._cartesian(np.array([x_cm, y_cm, z_cm], float),
                                                          pitch_deg, roll_deg, self._speed(speed)))

    def jog(self, dx, dy, dz, dpitch, droll, speed):
        label = f"jog(dx={dx:g}, dy={dy:g}, dz={dz:g} cm, dpitch={dpitch:g}, droll={droll:g})"

        def run():
            t = self.tool_now()
            return self._cartesian(np.array([t["x_cm"] + dx, t["y_cm"] + dy, t["z_cm"] + dz]),
                                   t["pitch_deg"] + dpitch, t["roll_deg"] + droll, self._speed(speed))
        return self._guard(label, run)

    def move_joints(self, names, degrees, speed):
        label = "move_joints(" + ", ".join(f"{n}={d:g}" for n, d in zip(names, degrees)) + ")"

        def run():
            if len(names) != len(degrees) or not names:
                return False, {"result": "refused", "why": "give one value in degrees for each name"}
            bad = [n for n in names if n not in ARM]
            if bad:
                return False, {"result": "refused", "why": f"unknown joints {bad}; use {list(ARM)} "
                                                           "(the jaw has its own service, /so101/gripper)"}
            q = self.measured()[:5].copy()
            for n, d in zip(names, degrees):
                q[ARM.index(n)] = np.radians(d)
            out = [n for n in names if not self.kin.lo[ARM.index(n)] <= q[ARM.index(n)] <= self.kin.hi[ARM.index(n)]]
            if out:
                lim = {n: [round(float(np.degrees(self.kin.lo[ARM.index(n)]))),
                           round(float(np.degrees(self.kin.hi[ARM.index(n)])))] for n in out}
                return False, {"result": "refused", "why": "outside the joint range", "ranges_deg": lim}
            return self._go(q, self._speed(speed), trusted=False)
        return self._guard(label, run)

    def named_pose(self, name, speed):
        def run():
            if name not in self.named:
                return False, {"result": "refused", "why": f"no pose called '{name}'", "poses": sorted(self.named)}
            q, trusted, allow = self.named[name]
            return self._go(q, self._speed(speed), trusted=trusted, allow=allow)
        return self._guard(f"named_pose('{name}')", run)

    def gripper(self, open_percent, speed):
        return self._guard(f"gripper(open_percent={open_percent:g})",
                           lambda: self._grip(float(np.clip(open_percent, 0, 100)), self._speed(speed)))

    def stop(self):
        self.stop_evt.set()
        q = self.measured()
        q[5] = self.grip_target
        self.backend.command(q)
        return True, {"result": "stopped", "tool": self.tool_now(q)}

    # --- planning ---
    def _cartesian(self, xyz_cm, pitch_deg, roll_deg, speed):
        q_now = self.measured()
        target = xyz_cm / 100 + [0, 0, self.kin.table_z]
        pitch, roll = np.radians(pitch_deg), np.radians(roll_deg)
        q_goal, why = self.kin.ik(target, pitch, roll, q_now[:5], q_now[5])
        if q_goal is None:
            return False, {"result": "refused", "why": why, "target": {"x_cm": xyz_cm[0], "y_cm": xyz_cm[1],
                           "z_cm": xyz_cm[2], "pitch_deg": pitch_deg, "roll_deg": roll_deg},
                           **self._suggest(target, pitch, roll, q_now)}
        ok, res = self._go(q_goal, speed, trusted=False)
        if ok:
            t = res["tool"]
            res["error_mm"] = round(float(np.linalg.norm(np.array([t["x_cm"], t["y_cm"], t["z_cm"]]) - xyz_cm)) * 10, 1)
        return ok, res

    def _suggest(self, target, pitch, roll, q_now):
        """Nearby targets that would work: another pitch at the same point, or another height at this pitch."""
        out = {}
        p = self.kin.ik_any_pitch(target, pitch, roll, q_now[:5], q_now[5])
        if p is not None:
            out["works_with_pitch_deg"] = round(float(np.degrees(p)))
        for dz in np.arange(0.01, 0.20, 0.01):
            hit = None
            for z in (target[2] - dz, target[2] + dz):
                if z < self.kin.table_z:
                    continue
                q, _ = self.kin.ik(np.array([target[0], target[1], z]), pitch, roll, q_now[:5], q_now[5])
                if q is not None:
                    hit = z
                    break
            if hit is not None:
                out["works_at_z_cm"] = round(float(hit - self.kin.table_z) * 100, 1)
                break
        if not out:
            r = float(np.hypot(target[0] - 0.0388, target[1])) * 100
            out["hint"] = (f"that point is {r:.0f} cm from the shoulder axis; fingers-down grasps work from about "
                           "12 to 26 cm out, tilted grasps (pitch -30..-60) reach about 35 cm")
        return out

    def _go(self, q_goal, speed, trusted, allow=()):
        q_now = self.measured()
        grip = q_now[5]
        path = self.kin.plan(q_now[:5], q_goal, grip, base=not trusted, allow=allow)
        if path is None:
            hits = sorted(set(self.kin.problems(q_goal, grip, base=not trusted)) - set(allow))
            why = (f"the goal pose hits: {', '.join(hits)}" if hits else
                   "no collision-free route found from here (try going up first, or to 'ready')")
            return False, {"result": "refused", "why": why}
        return self._play(path, speed)

    # --- execution ---
    def _play(self, path, speed):
        vmax = self.vmax * speed
        g = self.grip_target
        t0 = time.monotonic()
        lag_since = None
        # (time, command) history: the measured pose is compared with the command from one latency ago, so the
        # remote arm's Wi-Fi delay isn't taken for a blocked joint. On a local bus the latency is 0.
        hist_t, hist_q = [], []
        for a, b in zip(path[:-1], path[1:]):
            dist = float(np.abs(b - a).max())
            T = max(0.3, 1.875 * dist / vmax)        # a quintic's peak speed is 1.875x its mean
            ts = time.monotonic()
            while True:
                s = min(1.0, (time.monotonic() - ts) / T)
                q_cmd = a + (b - a) * _quintic(s)
                self.backend.command(np.append(q_cmd, g))
                if self.stop_evt.is_set():
                    return False, self._halt("stopped by request")
                link = self._link_problem()
                if link:
                    return False, self._halt(f"link to the arm: {link}")
                now = time.monotonic()
                hist_t.append(now)
                hist_q.append(q_cmd)
                i = bisect.bisect_right(hist_t, now - self._latency()) - 1
                err = np.abs(self.measured()[:5] - (hist_q[i] if i >= 0 else path[0]))
                if err.max() > self.blocked_err:
                    lag_since = lag_since or time.monotonic()
                    if time.monotonic() - lag_since > self.blocked_time:
                        j = ARM[int(np.argmax(err))]
                        return False, self._halt(f"blocked: {j} couldn't follow (is something in the way?)")
                else:
                    lag_since = None
                if s >= 1.0:
                    break
                time.sleep(TICK)
        settle_end = time.monotonic() + SETTLE_TIME + self._latency()
        while time.monotonic() < settle_end and not self.stop_evt.is_set():
            if np.abs(self.measured()[:5] - path[-1]).max() < SETTLE_TOL:
                break
            time.sleep(TICK)
        q = self.measured()
        return True, {"result": "done", "tool": self.tool_now(q), "duration_s": round(time.monotonic() - t0, 1),
                      "route_waypoints": len(path),
                      "gripper_open_percent": round(self.cal.gripper_pct(q[5]), 1)}

    def _halt(self, why):
        q = self.measured()
        q[5] = self.grip_target
        self.backend.command(q)
        return {"result": "halted", "why": why, "tool": self.tool_now(q)}

    def _grip(self, pct, speed):
        q0 = self.measured()
        goal = float(self.cal.gripper_rad(pct))
        start = q0[5]
        T = max(0.2, abs(goal - start) / (np.radians(GRIPPER_SPEED_DEG_S) * speed))
        ts = time.monotonic()
        while True:
            s = min(1.0, (time.monotonic() - ts) / T)
            self.grip_target = start + (goal - start) * _quintic(s)
            self.backend.command(np.append(q0[:5], self.grip_target))
            if self.stop_evt.is_set():
                return False, self._halt("stopped by request")
            if s >= 1.0:
                break
            time.sleep(TICK)
        # wait for the jaw to arrive or to stall on something (remote arm: its readings arrive late, so give the
        # jaw one latency to start moving before calling it stalled)
        time.sleep(self._latency())
        last, still_since = self.measured()[5], None
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            time.sleep(TICK)
            now = self.measured()[5]
            if abs(now - goal) < np.radians(1.5):
                break
            if abs(now - last) < np.radians(0.3):
                still_since = still_since or time.monotonic()
                if time.monotonic() - still_since > 0.3:
                    break
            else:
                still_since = None
            last = now
        meas = self.measured()[5]
        meas_pct = self.cal.gripper_pct(meas)
        holding = pct < meas_pct - HOLD_MARGIN_PCT and goal < start
        if holding:
            # Stalled on an object: squeeze a little past it instead of driving the servo at the far target.
            self.grip_target = max(goal, meas - np.radians(GRIP_SQUEEZE_DEG))
            self.backend.command(np.append(self.measured()[:5], self.grip_target))
        res = {"result": "done", "gripper_open_percent": round(meas_pct, 1), "holding_object_guess": bool(holding)}
        if not holding and abs(meas_pct - pct) > 8:
            res["result"] = "incomplete"
            res["note"] = f"the jaw is at {meas_pct:.0f}%, not {pct:.0f}%: something stops it from moving"
            return False, res
        if holding:
            res["note"] = (f"the jaw stopped at {meas_pct:.0f}% instead of {pct:.0f}%: something is between the "
                           "fingers. Check the wrist camera before lifting.")
        return True, res
