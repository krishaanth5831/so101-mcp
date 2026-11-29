"""MuJoCo stand-in for the real arm: same joints, same limits, same gripper travel, plus cubes and a bowl to play
with, a wrist ("claw") camera and a birdseye camera rendered to JPEG.

One physics thread owns every MuJoCo call (stepping at wall-clock speed, the viewer window, the camera renders),
the B.L.U.S.H so101_mujoco plugin pattern: cameras through EGL, the passive viewer through GLFW, both in that
thread. Everything else talks to it through read()/command() under a lock.
"""
import os
import threading
import time

os.environ.setdefault("MUJOCO_GL", "egl")      # offscreen camera renders; the viewer window still uses GLFW

import cv2  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from . import model  # noqa: E402
from .calib import ARM  # noqa: E402

CAMERAS = {"wrist": model.PREFIX + "claw", "birdseye": "birdseye"}
JPEG_QUALITY = 85
GRID_STEP_CM = 5
AIM_HEIGHT = 0.0125     # m: the middle of a 2.5 cm cube


class SimBackend:
    mode = "sim"
    torque_on = True

    def __init__(self, cfg, cal, viewer=True, log=print):
        self.cfg, self.cal, self.log = cfg, cal, log
        self.m = model.build(cfg, cal, objects=True).compile()
        self.d = mujoco.MjData(self.m)
        P = model.PREFIX
        self.qadr = np.array([self.m.joint(P + j).qposadr[0] for j in ARM + ("gripper",)])
        self.act = np.array([self.m.actuator(P + j).id for j in ARM + ("gripper",)])
        self.table_z = cfg["table"]["z_cm"] / 100
        self.objects = [o for o in cfg["sim"]["objects"] if o in model.OBJECT_COLOURS]
        self.has_bowl = "bowl" in cfg["sim"]["objects"]
        self.lock = threading.RLock()
        rest = cfg["named_poses"].get("rest", {}).get("joints", {})
        q0 = np.radians([rest.get(j, 0.0) for j in ARM] + [0.0])
        q0[5] = cal.gripper_rad(20)
        self.target = q0.copy()
        self.d.qpos[self.qadr] = q0
        self.d.ctrl[self.act] = q0
        self.rng = np.random.default_rng(cfg["sim"].get("seed"))
        self.reset_objects()
        self.frames = {}
        self.cam_hz = float(cfg["sim"].get("camera_hz", 10))
        self.viewer_on = viewer
        self.viewer_open = False
        self._running = True
        self._ready = threading.Event()
        self.thread = threading.Thread(target=self._loop, name="sim-physics", daemon=True)
        self.thread.start()
        self._ready.wait(10)

    # --- the backend interface (same as RealBackend) ---
    def read(self):
        with self.lock:
            return self.d.qpos[self.qadr].copy()

    def command(self, q6):
        with self.lock:
            self.target = np.asarray(q6, float).copy()

    def extra_state(self):
        return {}

    def close(self):
        self._running = False
        self.thread.join(timeout=5)

    # --- sim only ---
    def reset_objects(self, seed=None):
        """New random layout: everything within the fingers-down reach, apart from each other and the arm."""
        rng = np.random.default_rng(seed) if seed is not None else self.rng
        with self.lock:
            placed = []
            items = (["bowl"] if self.has_bowl else []) + self.objects
            for name in items:
                clear = 0.15 if name == "bowl" else 0.07
                for _ in range(500):
                    r = rng.uniform(0.17, 0.22) if name == "bowl" else rng.uniform(0.14, 0.25)
                    th = rng.uniform(-np.radians(55), np.radians(55))
                    xy = np.array([0.0388 + r * np.cos(th), r * np.sin(th)])
                    if all(np.linalg.norm(xy - p) > max(clear, c) for p, c in placed):
                        break
                placed.append((xy, clear))
                if name == "bowl":
                    mb = self.m.body("bowl").mocapid[0]
                    self.d.mocap_pos[mb] = (*xy, self.table_z)
                else:
                    a = self.m.joint(name).qposadr[0]
                    yaw = rng.uniform(0, np.pi / 2)
                    self.d.qpos[a:a + 3] = (*xy, self.table_z + model.CUBE / 2 + 0.0005)
                    self.d.qpos[a + 3:a + 7] = (np.cos(yaw / 2), 0, 0, np.sin(yaw / 2))
                    v = self.m.joint(name).dofadr[0]
                    self.d.qvel[v:v + 6] = 0
            mujoco.mj_forward(self.m, self.d)

    def object_positions(self):
        """Ground truth for tests only (the LLM finds things with the cameras)."""
        with self.lock:
            out = {n: np.round(self.d.body(n).xpos * 100, 1).tolist() for n in self.objects}
            if self.has_bowl:
                out["bowl"] = np.round(self.d.mocap_pos[self.m.body("bowl").mocapid[0]] * 100, 1).tolist()
            return out

    def object_yaw_deg(self, name):
        """Ground truth for tests only: a cube's rotation about z (deg)."""
        with self.lock:
            w, x, y, z = self.d.body(name).xquat
            return float(np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))))

    def _camera(self, cam):
        with self.lock:
            c = self.m.camera(CAMERAS[cam])
            return self.d.cam_xpos[c.id].copy(), self.d.cam_xmat[c.id].reshape(3, 3).copy(), float(c.fovy[0])

    def pixel_to_table(self, cam, u, v, height_m=0.0):
        pos, R, fovy = self._camera(cam)
        f = (model.CAM_H / 2) / np.tan(np.radians(fovy) / 2)
        ray = R @ np.array([(u - model.CAM_W / 2) / f, -(v - model.CAM_H / 2) / f, -1.0])
        z = self.table_z + height_m
        if ray[2] >= -1e-6:
            return None
        t = (z - pos[2]) / ray[2]
        return pos + t * ray

    def project(self, cam, pts):
        pos, R, fovy = self._camera(cam)
        f = (model.CAM_H / 2) / np.tan(np.radians(fovy) / 2)
        c = (np.atleast_2d(pts) - pos) @ R             # camera frame: x right, y up, looking along -z
        u = model.CAM_W / 2 + f * c[:, 0] / -c[:, 2]
        v = model.CAM_H / 2 - f * c[:, 1] / -c[:, 2]
        return np.stack([u, v], 1)

    # --- birdseye grid overlay: table coordinates drawn into a copy of the image ---
    def _grid_layer(self):
        z = self.table_z
        layer = np.zeros((model.CAM_H, model.CAM_W, 3), np.uint8)
        mask = np.zeros((model.CAM_H, model.CAM_W), np.uint8)

        def line(a, b, major):
            uv = self.project("birdseye", np.linspace(a, b, 40)).astype(np.int32)
            col = (255, 255, 255) if major else (190, 190, 190)
            cv2.polylines(layer, [uv], False, col, 2 if major else 1, cv2.LINE_AA)
            cv2.polylines(mask, [uv], False, 255, 2 if major else 1, cv2.LINE_AA)

        def label(text, p):
            u, v = self.project("birdseye", p)[0].astype(int)
            (w, h), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
            x0, y0 = u - w // 2, v + h // 2
            cv2.rectangle(layer, (x0 - 3, y0 - h - 3), (x0 + w + 3, y0 + 4), (40, 40, 40), -1)
            cv2.rectangle(mask, (x0 - 3, y0 - h - 3), (x0 + w + 3, y0 + 4), 255, -1)
            cv2.putText(layer, text, (x0, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)

        X0, X1, Y = 0.05, 0.40, 0.25
        for x in range(5, 41, GRID_STEP_CM):
            line([x / 100, -Y, z], [x / 100, Y, z], x % 10 == 0)
        for y in range(-25, 26, GRID_STEP_CM):
            line([X0, y / 100, z], [X1, y / 100, z], y % 10 == 0)
        # labels just past the line ends, so no line runs through them
        for x in range(10, 41, 10):
            label(f"x={x}", [x / 100, -Y - 0.035, z])
        for y in range(-20, 21, 10):
            label(f"y={y:+d}" if y else "y=0", [X1 + 0.025, y / 100, z])
        return layer, mask > 0

    def _aim_pixel(self):
        """Wrist image pixel of the spot the fingertips point at, at the height of a small object's middle
        (AIM_HEIGHT above the table): the green crosshair. Call with the lock held."""
        site = self.m.site(model.PREFIX + "tcp").id
        tcp = self.d.site_xpos[site]
        a = self.d.site_xmat[site].reshape(3, 3)[:, 0]
        z = self.table_z + AIM_HEIGHT
        P = tcp + max(0.0, (z - tcp[2]) / a[2]) * a if a[2] < -0.2 else None
        if P is None:
            return None
        c = self.m.camera(CAMERAS["wrist"])
        pos, R = self.d.cam_xpos[c.id], self.d.cam_xmat[c.id].reshape(3, 3)
        f = (model.CAM_H / 2) / np.tan(np.radians(float(c.fovy[0])) / 2)
        pc = (P - pos) @ R
        if pc[2] > -1e-3:
            return None
        u, v = model.CAM_W / 2 + f * pc[0] / -pc[2], model.CAM_H / 2 - f * pc[1] / -pc[2]
        return (int(u), int(v)) if 0 <= u < model.CAM_W and 0 <= v < model.CAM_H else None

    # --- physics thread ---
    def _loop(self):
        renderer = mujoco.Renderer(self.m, model.CAM_H, model.CAM_W)
        viewer = None
        viewer_threads = []
        if self.viewer_on:
            try:
                from mujoco import viewer as mj_viewer
                before = set(threading.enumerate())
                viewer = mj_viewer.launch_passive(self.m, self.d, show_left_ui=False, show_right_ui=False)
                # its render-loop thread, to join on exit (B.L.U.S.H so101_mujoco: close() alone can hang the exit)
                viewer_threads = [t for t in set(threading.enumerate()) - before if "_launch_internal" in t.name]
                viewer.cam.lookat[:] = (0.18, 0.0, 0.06)
                viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 0.85, 205, -28
            except Exception as e:                                   # no display: run headless
                self.log(f"viewer window unavailable ({e}); running without it")
                viewer = None
        self.viewer_open = viewer is not None
        grid, grid_mask = self._grid_layer()
        wall0, sim0 = time.perf_counter(), self.d.time
        next_cam = next_view = 0.0
        aim = None
        self._ready.set()
        while self._running:
            now = time.perf_counter()
            shots = None
            with self.lock:
                self.d.ctrl[self.act] = self.target
                n = 0
                while self.d.time - sim0 < now - wall0 and n < 60:
                    mujoco.mj_step(self.m, self.d)
                    n += 1
                if self.d.time - sim0 < now - wall0 - 0.2:          # fell behind (slow render): don't race to catch up
                    sim0 = self.d.time - (now - wall0)
                if viewer is not None and now >= next_view:
                    if not viewer.is_running():
                        viewer = None
                        self.viewer_open = False
                    else:
                        viewer.sync()
                    next_view = now + 1 / 30
                if now >= next_cam:
                    shots = {}
                    for name, cam in CAMERAS.items():
                        renderer.update_scene(self.d, camera=cam)
                        shots[name] = renderer.render().copy()
                    aim = self._aim_pixel()
                    next_cam = now + 1 / self.cam_hz
            if shots:
                stamp = time.time()
                for name, rgb in shots.items():
                    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
                    if name == "wrist" and aim is not None:
                        u, v = aim
                        cv2.circle(bgr, (u, v), 9, (60, 230, 60), 2, cv2.LINE_AA)
                        cv2.line(bgr, (u - 16, v), (u - 5, v), (60, 230, 60), 2, cv2.LINE_AA)
                        cv2.line(bgr, (u + 5, v), (u + 16, v), (60, 230, 60), 2, cv2.LINE_AA)
                    self.frames[name] = (stamp, cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])[1])
                    if name == "birdseye":
                        g = bgr.copy()
                        g[grid_mask] = (0.35 * g[grid_mask] + 0.65 * grid[grid_mask]).astype(np.uint8)
                        self.frames["birdseye_grid"] = (
                            stamp, cv2.imencode(".jpg", g, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])[1])
            time.sleep(0.001)
        if viewer is not None:
            viewer.close()
        for t in viewer_threads:
            t.join(timeout=5)
        renderer.close()
