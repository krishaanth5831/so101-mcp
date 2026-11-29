"""The MuJoCo model: the SO-101 on a table, plus (sim only) objects to play with and the birdseye camera.

    spec = build(cfg, cal, objects=True)     # sim: physics scene
    spec = build(cfg, cal, objects=False)    # kinematic copy for IK + route checks (real and sim)

The arm is so101_new_calib_camera.xml (TheRobotStudio/SO-ARM100, Apache-2.0) attached at the origin with the
prefix "arm/". Its frame already matches the robot frame used everywhere: x forward, y left, z up, base bottom
on the table at z = 0. Changes at load time, as in B.L.U.S.H / S.H.E.A.R scene.py:
- the stock jaw meshes are visual only (their convex hulls would fill the jaw opening); boxes per 8 mm slab of
  each finger stand in as colliders,
- joint ranges and gripper travel are the real follower's (calib.py),
- a "claw" camera on the wrist camera housing (B.L.U.S.H CLAW_POS_IN_BODY / CLAW_XYAXES).

Collision bits: arm colliders (contype 2, conaffinity 1) touch the world (table, objects, keep-out boxes:
contype 1, conaffinity 3) but never each other. The convex-hull model overlaps itself in folded poses
(lerobot-touchstone found 10-23 mm), so arm-on-arm contact isn't modelled at all.
"""
import functools

import mujoco
import numpy as np

from .calib import ARM, Calibration
from .config import REPO

SO101_XML = REPO / "assets" / "so101" / "so101_new_calib_camera.xml"
PREFIX = "arm/"

ARM_BITS = (2, 1)
WORLD_BITS = (1, 3)

# Finger pads (S.H.E.A.R scene.py, measured on the stock meshes).
PAD_SLAB = 0.008
FIXED_FINGER_Z_END = -0.048     # gripper frame: where the wrist part starts
MOVING_FINGER_Y_END = -0.028    # jaw frame: where the hinge boss starts
PAD_FRICTION = (1.2, 0.01, 0.001)

FIXED_FACE_X = -0.0079          # gripper frame: the fixed finger's inner face (S.H.E.A.R scene.py)
TCP_IN_GRIPPER = (FIXED_FACE_X + 0.014, -0.0002, -0.0981)   # 14 mm into the opening, at gripperframe's height

# Wrist camera: B.L.U.S.H scene.py's position (just outside the housing, looking along the housing's +z), turned
# 90 deg about its view axis so that with the fingers pointing down (roll 0) the image is oriented like the
# birdseye: image up = away from the robot (+x), image right = the robot's right (-y). Easier to reason about.
CLAW_POS_IN_BODY = (0.0, 0.0, 0.03)
CLAW_XYAXES = (0.0403, 0.9992, 0.0, 0.9992, -0.0403, 0.0)
CLAW_FOVY = 55.0                # InnoMaker 130 deg D lens cropped to 640x480 ~ 72 x 52 deg (B.L.U.S.H lens.py guess)

# Birdseye: high above the workspace, a little behind the gripper's usual area, looking down and forward.
BIRDSEYE_POS = (0.10, 0.0, 0.62)
BIRDSEYE_LOOKAT = (0.24, 0.0, 0.0)
BIRDSEYE_FOVY = 50.0
CAM_W, CAM_H = 640, 480

CUBE = 0.025                    # m, edge
CUBE_MASS = 0.02
OBJECT_COLOURS = {"red_cube": (0.85, 0.12, 0.10, 1), "green_cube": (0.15, 0.65, 0.20, 1),
                  "blue_cube": (0.12, 0.30, 0.85, 1), "yellow_cube": (0.95, 0.80, 0.10, 1)}
BOWL_INNER = 0.10               # m, inside width of the square bowl (a tray with low walls)
BOWL_WALL_H = 0.03
BOWL_WALL_T = 0.006


def lookat_xyaxes(pos, target, up=(0, 0, 1)):
    """MuJoCo camera xyaxes (x right, y up; the camera looks along -z) for a camera at pos looking at target."""
    fwd = np.asarray(target, float) - np.asarray(pos, float)
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, up)
    right /= np.linalg.norm(right)
    upv = np.cross(right, fwd)
    return tuple(np.concatenate([right, upv]))


def _mesh_verts(m, d, meshname, body):
    """Vertices of the colliding geom that uses `meshname`, in `body`'s frame (S.H.E.A.R scene.py)."""
    b = m.body(body).id
    for g in range(m.ngeom):
        if (m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and m.geom_contype[g]
                and mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, m.geom_dataid[g]) == meshname):
            a, n = m.mesh_vertadr[m.geom_dataid[g]], m.mesh_vertnum[m.geom_dataid[g]]
            w = d.geom_xpos[g] + m.mesh_vert[a:a + n] @ d.geom_xmat[g].reshape(3, 3).T
            return (w - d.xpos[b]) @ d.xmat[b].reshape(3, 3)
    raise KeyError(meshname)


def _slabs(V, axis, start, end, step):
    """Bounding box (lo, hi) of the mesh in each slab along `axis`, from start toward end (S.H.E.A.R scene.py)."""
    out, t, sgn = [], start, np.sign(end - start)
    while (end - t) * sgn > 1e-9:
        t1 = t + sgn * min(step, abs(end - t))
        lo_t, hi_t = min(t, t1), max(t, t1)
        s = V[(V[:, axis] >= lo_t) & (V[:, axis] <= hi_t)]
        if len(s):
            lo, hi = s.min(0), s.max(0)
            lo[axis], hi[axis] = lo_t, hi_t
            out.append((lo, hi))
        t = t1
    return out


@functools.lru_cache(maxsize=None)
def finger_slabs():
    if not SO101_XML.exists():
        raise FileNotFoundError(f"{SO101_XML} missing: run scripts/setup.sh (it fetches the SO-101 model)")
    m = mujoco.MjModel.from_xml_path(str(SO101_XML))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    F = _mesh_verts(m, d, "wrist_roll_follower_so101_v1", "gripper")
    M = _mesh_verts(m, d, "moving_jaw_so101_v1", "moving_jaw_so101_v1")
    fixed = _slabs(F, 2, float(F[:, 2].min()), FIXED_FINGER_Z_END, PAD_SLAB)
    moving = _slabs(M, 1, float(M[:, 1].min()), MOVING_FINGER_Y_END, PAD_SLAB)
    return fixed, moving


def arm_spec(cal: Calibration):
    s = mujoco.MjSpec.from_file(str(SO101_XML))
    for g in s.geoms:
        if g.contype or g.conaffinity:
            g.contype, g.conaffinity = ARM_BITS
    for body, mesh in (("gripper", "wrist_roll_follower_so101_v1"), ("moving_jaw_so101_v1", "moving_jaw_so101_v1")):
        for g in s.body(body).geoms:
            if g.meshname == mesh:
                g.contype = g.conaffinity = 0
    fixed, moving = finger_slabs()
    box = mujoco.mjtGeom.mjGEOM_BOX
    for body, part, slabs in (("gripper", "fixed", fixed), ("moving_jaw_so101_v1", "moving", moving)):
        for k, (lo, hi) in enumerate(slabs):
            g = s.body(body).add_geom(name=f"pad_{part}{k}", type=box, pos=(lo + hi) / 2, size=(hi - lo) / 2,
                                      rgba=(1, 0.5, 0, 0.25))
            g.contype, g.conaffinity = ARM_BITS
            g.group, g.condim, g.priority = 3, 4, 1
            g.friction = PAD_FRICTION
    # Joint ranges: wide enough for both the CAD limits and the real follower's (the controller enforces the
    # real ones minus a margin; the sim must not clip earlier than the real arm would).
    rlo, rhi = cal.rad_limits()
    for k, j in enumerate(ARM):
        jr = s.joint(j).range
        s.joint(j).range = (min(jr[0], rlo[k]), max(jr[1], rhi[k]))
        s.actuator(j).ctrlrange = s.joint(j).range
    g_range = (float(cal.gripper_rad(0)), float(cal.gripper_rad(100)))
    s.joint("gripper").range = g_range
    s.actuator("gripper").ctrlrange = g_range
    # The tool point: the middle of the jaw opening at the fingertips, oriented like gripperframe (x = the way the
    # fingers point). gripperframe itself sits ON the fixed finger's inner face (x = -7.9 mm), so an object
    # centred on it ends up under that finger.
    s.body("gripper").add_site(name="tcp", pos=TCP_IN_GRIPPER, quat=(0.707107, 0, 0.707107, 0), group=3)
    cam = s.body("wrist_camera").add_camera(name="claw", pos=CLAW_POS_IN_BODY, fovy=CLAW_FOVY)
    cam.alt.type = mujoco.mjtOrientation.mjORIENTATION_XYAXES
    cam.alt.xyaxes = CLAW_XYAXES
    return s


def _box_xml(name, center_m, size_m, rgba):
    c = " ".join(f"{v:.4f}" for v in center_m)
    h = " ".join(f"{v / 2:.4f}" for v in size_m)
    r = " ".join(f"{v:.3f}" for v in rgba)
    return (f'<geom name="{name}" type="box" pos="{c}" size="{h}" rgba="{r}" '
            f'contype="{WORLD_BITS[0]}" conaffinity="{WORLD_BITS[1]}"/>')


def world_xml(cfg, objects):
    z_table = cfg["table"]["z_cm"] / 100
    keepout = "\n    ".join(_box_xml(f"keepout_{b['name']}", np.array(b["center"]) / 100,
                                     np.array(b["size"]) / 100, (0.9, 0.2, 0.2, 0.25))
                            for b in cfg["keep_out_boxes"])
    bodies = ""
    if objects:
        for name in cfg["sim"]["objects"]:
            if name in OBJECT_COLOURS:
                r = " ".join(f"{v:.3f}" for v in OBJECT_COLOURS[name])
                bodies += f"""
    <body name="{name}" pos="0.2 0 {z_table + CUBE / 2:.4f}">
      <freejoint name="{name}"/>
      <geom type="box" size="{CUBE / 2} {CUBE / 2} {CUBE / 2}" mass="{CUBE_MASS}" rgba="{r}" condim="4"
            friction="1.2 0.01 0.001" contype="{WORLD_BITS[0]}" conaffinity="{WORLD_BITS[1]}"/>
    </body>"""
            elif name == "bowl":
                a, h, t = BOWL_INNER / 2, BOWL_WALL_H, BOWL_WALL_T
                walls = "".join(
                    f'<geom type="box" pos="{px:.4f} {py:.4f} {h / 2:.4f}" size="{sx:.4f} {sy:.4f} {h / 2:.4f}" '
                    f'rgba="0.55 0.55 0.6 1" contype="{WORLD_BITS[0]}" conaffinity="{WORLD_BITS[1]}"/>'
                    for px, py, sx, sy in ((a + t / 2, 0, t / 2, a + t), (-a - t / 2, 0, t / 2, a + t),
                                           (0, a + t / 2, a, t / 2), (0, -a - t / 2, a, t / 2)))
                bodies += f"""
    <body name="bowl" mocap="true" pos="0.22 0.12 {z_table:.4f}">
      <geom type="box" pos="0 0 0.002" size="{a + t:.4f} {a + t:.4f} 0.002" rgba="0.55 0.55 0.6 1"
            contype="{WORLD_BITS[0]}" conaffinity="{WORLD_BITS[1]}"/>
      {walls}
    </body>"""
    bx = " ".join(f"{v:.5f}" for v in lookat_xyaxes(BIRDSEYE_POS, BIRDSEYE_LOOKAT))
    bp = " ".join(f"{v:.4f}" for v in BIRDSEYE_POS)
    return f"""<mujoco model="so101_mcp">
  <compiler angle="radian"/>
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <visual>
    <global offwidth="{CAM_W * 2}" offheight="{CAM_H * 2}" azimuth="200" elevation="-25"/>
    <headlight diffuse="0.25 0.25 0.25" ambient="0.25 0.25 0.25" specular="0 0 0"/>
    <quality shadowsize="4096"/>
    <map shadowclip="1.5" znear="0.01"/>
    <rgba haze="0.15 0.15 0.17 1"/>
  </visual>
  <asset>
    <texture name="wood" type="2d" builtin="flat" rgb1="0.76 0.63 0.47" width="64" height="64"/>
    <material name="table" texture="wood" rgba="1 1 1 1"/>
  </asset>
  <worldbody>
    <light name="key" directional="true" pos="0.3 -0.3 1.2" dir="-0.15 0.2 -1" diffuse="0.45 0.45 0.45"
           castshadow="true"/>
    <light name="fill" directional="true" pos="-0.2 0.4 1.0" dir="0.2 -0.3 -1" diffuse="0.15 0.15 0.15"
           castshadow="false"/>
    <geom name="table" type="plane" pos="0 0 {z_table:.4f}" size="0.5 0.5 0.01" material="table"
          contype="{WORLD_BITS[0]}" conaffinity="{WORLD_BITS[1]}"/>
    {keepout}
    <camera name="birdseye" pos="{bp}" xyaxes="{bx}" fovy="{BIRDSEYE_FOVY}"/>{bodies}
  </worldbody>
</mujoco>"""


def build(cfg, cal, objects):
    world = mujoco.MjSpec.from_string(world_xml(cfg, objects))
    world.attach(arm_spec(cal), frame=world.worldbody.add_frame(), prefix=PREFIX)
    return world
