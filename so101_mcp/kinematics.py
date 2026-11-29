"""Kinematics, collision checks and route planning on a kinematic copy of the scene (no objects in it).

    kin = Kinematics(cfg, cal)
    kin.tool(q5)                          -> {"x_cm", "y_cm", "z_cm", "pitch_deg", "roll_deg"}
    kin.ik(xyz_m, pitch, roll, q_seed)    -> q5 or None           IK finds the GOAL pose only
    kin.plan(q_start, q_goal, grip)       -> [q5, ...] or None    RRT-Connect finds the ROUTE there
    kin.problems(q5, grip)                -> what q5 runs into (empty list = free)

q5 = the five arm joints (rad) in calib.ARM order; grip = the jaw angle (rad), which moves the finger pads.

Tool point: the `tcp` site (model.py), the middle of the jaw opening at the fingertips. Its x axis is the direction
the fingers point, so pitch = atan2(a_z, |a_xy|) of that axis (-90 deg = straight down) and the roll is the wrist_roll joint.

Route planning follows the rule for every arm move in these projects: IK for the goal, RRT for the route,
checked against what the arm mustn't hit (S.H.E.A.R sim/rrt.py: RRT-Connect in joint space, then shortcutting).
What's checked here:
- the table and the keep-out boxes from the config, with a clearance (the arm's colliders vs them),
- a cylinder round the shoulder axis the gripper tip stays out of when it's low (self-collision with the base
  isn't modelled: the convex-hull model overlaps itself in folded poses),
- the real arm's joint limits minus a margin.
Objects on the table (cubes, the bowl in the sim) are NOT obstacles: the arm has to reach them.
"""
import mujoco
import numpy as np

from . import model
from .calib import ARM

STEP = np.radians(3.0)          # collision-check resolution along a joint-space segment (largest joint)
EXTEND = np.radians(12.0)       # RRT step (S.H.E.A.R rrt.EXTEND)
MAX_ITERS = 3000
SHORTCUT_TRIES = 150
PITCH_WEIGHT = 0.05             # m per rad: how a pitch error weighs against a position error in IK
IK_TOL_M = 0.0015
IK_TOL_PITCH = np.radians(1.5)
PAN_AXIS_XY = np.array([0.0388, 0.0])   # shoulder_pan axis position (so101_new_calib.xml body "shoulder")


class Kinematics:
    def __init__(self, cfg, cal):
        self.cfg, self.cal = cfg, cal
        self.m = model.build(cfg, cal, objects=False).compile()
        self.d = mujoco.MjData(self.m)
        P = model.PREFIX
        self.qadr = np.array([self.m.joint(P + j).qposadr[0] for j in ARM])
        self.gadr = self.m.joint(P + "gripper").qposadr[0]
        self.site = self.m.site(P + "tcp").id
        self.gripper_body = self.m.body(P + "gripper").id
        self.pad_tip = self.m.geom(P + "pad_moving0").id
        self.wrist_body = self.m.body(P + "wrist").id
        mot = cfg["motion"]
        margin = np.radians(mot["limit_margin_deg"])
        lo, hi = cal.rad_limits()
        self.lo, self.hi = lo[:5] + margin, hi[:5] - margin
        self.clearance = mot["table_clearance_cm"] / 100
        self.base_r = mot["base_keepout_radius_cm"] / 100
        self.base_h = mot["base_keepout_height_cm"] / 100 + cfg["table"]["z_cm"] / 100
        self.table_z = cfg["table"]["z_cm"] / 100
        # Which geoms move with the arm (attached to a body with a joint above it) and which are the world.
        weld = self.m.body_weldid[self.m.geom_bodyid]
        self.arm_geom = (weld != 0) & (self.m.geom_contype > 0)
        for g in np.flatnonzero(self.arm_geom):
            self.m.geom_margin[g] = self.clearance       # report contacts this close, not only touching
        self.rng = np.random.default_rng(0)
        self._allow = frozenset()      # problems ignored during one plan() call (see plan's `allow`)

    # --- forward kinematics ---
    def _set(self, q5, grip=None):
        self.d.qpos[self.qadr] = q5
        if grip is not None:
            self.d.qpos[self.gadr] = grip

    def fk(self, q5):
        self._set(q5)
        mujoco.mj_kinematics(self.m, self.d)
        return self.d.site_xpos[self.site].copy(), self.d.site_xmat[self.site].reshape(3, 3).copy()

    @staticmethod
    def pitch_of(R, pan):
        """Signed pitch in the arm's vertical plane: 0 = level and pointing away from the base, -90 deg =
        straight down, below -90 = tilted back toward the base. (atan2(a_z, |a_xy|) has a kink at -90 that
        stops IK converging on top-down grasps.) A positive pan turns the arm toward -y."""
        a = R[:, 0]
        f = np.array([np.cos(pan), -np.sin(pan), 0.0])
        return float(np.arctan2(a[2], a @ f))

    def tool(self, q5):
        p, R = self.fk(q5)
        return {"x_cm": round(float(p[0]) * 100, 1), "y_cm": round(float(p[1]) * 100, 1),
                "z_cm": round(float(p[2] - self.table_z) * 100, 1),
                "pitch_deg": round(float(np.degrees(self.pitch_of(R, q5[0]))), 1),
                "roll_deg": round(float(np.degrees(q5[4])), 1)}

    def jaw_gap_mm(self, grip):
        """Opening between the fixed finger's inner face and the moving fingertip (mm) at jaw angle grip (rad)."""
        self.d.qpos[self.gadr] = grip
        mujoco.mj_kinematics(self.m, self.d)
        Rg, pg = self.d.xmat[self.gripper_body].reshape(3, 3), self.d.xpos[self.gripper_body]
        g = self.pad_tip
        Rp, cp, h = self.d.geom_xmat[g].reshape(3, 3), self.d.geom_xpos[g], self.m.geom_size[g]
        corners = np.array(
            [cp + Rp @ (h * np.array([sx, sy, sz])) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
        x = (corners - pg) @ Rg[:, 0]
        return max(0.0, float(x.min() - model.FIXED_FACE_X) * 1000)

    # --- inverse kinematics ---
    def _residual(self, q5, target, pitch):
        p, R = self.fk(q5)
        return np.concatenate([target - p, [PITCH_WEIGHT * (pitch - self.pitch_of(R, q5[0]))]])

    def _solve(self, q0, target, pitch, roll, iters=150):
        q = np.clip(np.asarray(q0, float).copy(), self.lo, self.hi)
        q[4] = roll
        best, stall = np.inf, 0
        for _ in range(iters):
            r = self._residual(q, target, pitch)
            if np.linalg.norm(r[:3]) < IK_TOL_M and abs(r[3]) / PITCH_WEIGHT < IK_TOL_PITCH:
                return q, True
            n = np.linalg.norm(r)
            stall = stall + 1 if n > 0.99 * best else 0      # stuck on a limit or in a local minimum: give up early
            best = min(best, n)
            if stall > 12:
                break
            J = np.zeros((4, 4))
            for k in range(4):
                dq = q.copy()
                dq[k] += 1e-5
                J[:, k] = -(self._residual(dq, target, pitch) - r) / 1e-5
            step = J.T @ np.linalg.solve(J @ J.T + 1e-6 * np.eye(4), r)
            step *= min(1.0, 0.25 / max(np.abs(step).max(), 1e-12))
            q[:4] = np.clip(q[:4] + step, self.lo[:4], self.hi[:4])
        r = self._residual(q, target, pitch)
        return q, bool(np.linalg.norm(r[:3]) < IK_TOL_M and abs(r[3]) / PITCH_WEIGHT < IK_TOL_PITCH)

    def ik(self, target_m, pitch, roll, q_seed, grip=None):
        """Joint angles that put the tool point at target_m with this pitch and roll (rad), clear of obstacles.
        Returns (q5, None) or (None, reason). Of the solutions found, the one nearest q_seed wins."""
        target_m = np.asarray(target_m, float)
        if not self.lo[4] <= roll <= self.hi[4]:
            return None, (f"roll {np.degrees(roll):.0f} deg is outside the wrist's range "
                          f"({np.degrees(self.lo[4]):.0f}..{np.degrees(self.hi[4]):.0f})")
        pan = -np.arctan2(target_m[1] - PAN_AXIS_XY[1], target_m[0] - PAN_AXIS_XY[0])
        seeds = [np.asarray(q_seed, float)]
        for lift, elbow, wflex in ((0.0, 0.0, 1.0), (0.6, -0.3, 1.2), (-0.4, 0.8, 0.8), (0.3, 0.6, 0.4),
                                   (-0.9, 1.3, 1.1), (0.9, -0.8, 1.4)):
            seeds.append(np.array([pan, lift, elbow, wflex, roll]))
        best, reached_any = None, False
        for s in seeds:
            q, ok = self._solve(s, target_m, pitch, roll)
            if not ok:
                continue
            reached_any = True
            if self.problems(q, grip):
                continue
            cost = np.abs(q - q_seed).max()
            if best is None or cost < best[1]:
                best = (q, cost)
        if best is not None:
            return best[0], None
        return None, ("in reach, but every way of getting there hits something" if reached_any
                      else "out of reach with this pitch")

    def ik_any_pitch(self, target_m, pitch, roll, q_seed, grip=None):
        """The pitch nearest the requested one that reaches target_m (for suggestions), or None."""
        for off in range(5, 181, 5):
            for p in (pitch + np.radians(off), pitch - np.radians(off)):
                if -np.pi <= p <= np.pi / 2 + 1e-6:
                    q, _ = self.ik(target_m, p, roll, q_seed, grip)
                    if q is not None:
                        return p
        return None

    # --- collision checks ---
    def problems(self, q5, grip=None, base=True):
        q5 = np.asarray(q5, float)
        out = []
        if np.any(q5 < self.lo - 1e-9) or np.any(q5 > self.hi + 1e-9):
            bad = [ARM[k] for k in range(5) if not self.lo[k] - 1e-9 <= q5[k] <= self.hi[k] + 1e-9]
            out.append("joint limit: " + ", ".join(bad))
        self._set(q5, grip)
        mujoco.mj_fwdPosition(self.m, self.d)
        for c in self.d.contact[:self.d.ncon]:
            a, b = self.arm_geom[c.geom1], self.arm_geom[c.geom2]
            if a == b:
                continue
            other = c.geom2 if a else c.geom1
            if c.dist < self.clearance:
                out.append(self.m.geom(other).name or f"geom{other}")
        tip = self.d.site_xpos[self.site]
        wrist = self.d.xpos[self.wrist_body]
        for name, p in (("gripper tip", tip), ("wrist", wrist)) if base else ():
            if np.hypot(*(p[:2] - PAN_AXIS_XY)) < self.base_r and p[2] < self.base_h:
                out.append(f"{name} too close to the robot base")
        return sorted(set(out) - self._allow)

    def free(self, q5, grip=None, base=True):
        return not self.problems(q5, grip, base)

    def segment_free(self, q0, q1, grip=None, base=True):
        n = max(2, int(np.ceil(np.abs(np.asarray(q1) - q0).max() / STEP)) + 1)
        return all(self.free(q0 + (q1 - q0) * s, grip, base) for s in np.linspace(0, 1, n)[1:])

    # --- RRT-Connect (S.H.E.A.R sim/rrt.py) ---
    @staticmethod
    def _steer(q_from, q_to, step=EXTEND):
        d = q_to - q_from
        n = np.abs(d).max()
        return q_to.copy() if n <= step else q_from + d * (step / n)

    def _connect(self, tree, parents, q, grip, base):
        while True:
            i = int(np.argmin(np.abs(np.array(tree) - q).max(1)))
            q_new = self._steer(tree[i], q)
            if not self.segment_free(tree[i], q_new, grip, base):
                return "trapped", None
            tree.append(q_new)
            parents.append(i)
            if np.abs(q_new - q).max() < 1e-9:
                return "reached", len(tree) - 1

    @staticmethod
    def _trace(tree, parents, i):
        out = []
        while i is not None:
            out.append(tree[i])
            i = parents[i]
        return out[::-1]

    def plan(self, q_start, q_goal, grip=None, iters=MAX_ITERS, base=True, allow=()):
        """See _plan. allow: problems to ignore for this one route, e.g. the table contact the real arm's start
        pose already had (it rests with the gripper on the table), so it can always drive back there."""
        self._allow = frozenset(allow)
        try:
            return self._plan(q_start, q_goal, grip, iters, base)
        finally:
            self._allow = frozenset()

    def _plan(self, q_start, q_goal, grip=None, iters=MAX_ITERS, base=True):
        """Collision-free joint-space route (list of q5) from q_start to q_goal, or None.
        The start may already be in contact (e.g. resting a cube on the table): the route is then allowed to
        leave that contact, but nothing else. base=False drops the base-cylinder rule (for trusted joint poses
        such as "rest", which fold the wrist next to the base)."""
        q_start, q_goal = np.asarray(q_start, float), np.asarray(q_goal, float)
        if not self.free(q_goal, grip, base):
            return None
        start_ok = self.free(q_start, grip, base)
        if self.segment_free(q_start, q_goal, grip, base) or (
                not start_ok and self._escape_ok(q_start, q_goal, grip, base)):
            return [q_start, q_goal]
        if not start_ok:
            return None
        A, pa, B, pb = [q_start], [None], [q_goal], [None]
        for _ in range(iters):
            q_rand = self.rng.uniform(self.lo, self.hi)
            i = int(np.argmin(np.abs(np.array(A) - q_rand).max(1)))
            q_new = self._steer(A[i], q_rand)
            if self.segment_free(A[i], q_new, grip, base):
                A.append(q_new)
                pa.append(i)
                status, j = self._connect(B, pb, q_new, grip, base)
                if status == "reached":
                    path = self._trace(A, pa, len(A) - 1) + self._trace(B, pb, j)[::-1][1:]
                    if A[0] is not q_start:          # the trees were swapped an odd number of times
                        path = path[::-1]
                    return self._shortcut(path, grip, base)
            A, pa, B, pb = B, pb, A, pa
        return None

    def _escape_ok(self, q0, q1, grip, base):
        """A straight move out of a contact the arm is already in: fine while it only gets clearer."""
        n = max(2, int(np.ceil(np.abs(q1 - q0).max() / STEP)) + 1)
        before = set(self.problems(q0, grip, base))
        for s in np.linspace(0, 1, n)[1:]:
            now = set(self.problems(q0 + (q1 - q0) * s, grip, base))
            if now - before:
                return False
            before = now
        return not before

    def _shortcut(self, path, grip, base):
        path = [np.asarray(q, float) for q in path]
        for _ in range(SHORTCUT_TRIES):
            if len(path) < 3:
                break
            i, j = sorted(self.rng.choice(len(path), 2, replace=False))
            if j - i < 2:
                continue
            if self.segment_free(path[i], path[j], grip, base):
                path = path[:i + 1] + path[j:]
        return path

