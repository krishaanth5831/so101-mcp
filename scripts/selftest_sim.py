"""Scripted pick-and-place in the sim, through the same controller the LLM drives (no ROS, no LLM).

Checks that IK, routes, timing, the gripper and the physics work together: each cube is picked from where the
sim knows it is (ground truth) and dropped in the bowl.

    scripts/run.sh selftest            # watch it in the MuJoCo window
    scripts/run.sh selftest --headless
"""
import argparse
import json
import sys
import time

import numpy as np

from so101_mcp import calib, config
from so101_mcp.motion import Controller
from so101_mcp.sim_backend import SimBackend


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--speed", type=float, default=0.6)
    ap.add_argument("--close-at-end", action="store_true", help="don't wait for the window to be closed")
    a = ap.parse_args()
    cfg = config.load()
    cfg["sim"]["seed"] = a.seed
    cal = calib.Calibration(cfg["follower"]["calibration"])
    sim = SimBackend(cfg, cal, viewer=not a.headless)
    ctl = Controller(cfg, cal, sim)
    log = []

    def step(label, ok_res):
        ok, res = ok_res
        log.append((label, ok, res))
        print(f"{'OK ' if ok else 'BAD'} {label}: {json.dumps(res)}", flush=True)
        return ok, res

    time.sleep(1.0)
    objs = sim.object_positions()
    print("objects (cm):", objs)
    bowl = np.array(objs.pop("bowl"))
    placed = 0
    step("ready", ctl.named_pose("ready", a.speed))
    for name, p in objs.items():
        x, y = p[0], p[1]
        # Line the jaw up with the cube's faces (what operator/CLAUDE.md asks the LLM to do by eye): with the
        # fingers down, roll 0 closes along the reach direction, and a positive roll turns that counter-clockwise.
        reach = np.degrees(np.arctan2(y, x - 3.88))
        roll = (sim.object_yaw_deg(name) - reach + 45) % 90 - 45
        step(f"open over {name}", ctl.gripper(35, a.speed))
        if not step(f"hover {name}", ctl.move_to(x, y, 6.0, -90, roll, a.speed))[0]:
            continue
        step(f"descend {name}", ctl.move_to(x, y, 1.4, -90, roll, 0.3))
        _, g = step(f"close on {name}", ctl.gripper(0, 0.5))
        step("lift", ctl.move_to(x, y, 6.0, -90, roll, 0.4))
        step("over bowl", ctl.move_to(bowl[0], bowl[1], 6.5, -90, roll, a.speed))
        step("release", ctl.gripper(35, a.speed))
        time.sleep(0.8)
        now = np.array(sim.object_positions()[name])
        inside = bool(np.all(np.abs(now[:2] - bowl[:2]) < 5.0) and now[2] < 7)   # stacked on another cube is in too
        print(f"  {name} now at {now.tolist()} -> {'IN THE BOWL' if inside else 'not in the bowl'}", flush=True)
        placed += inside
    step("rest", ctl.named_pose("rest", a.speed))
    print(f"\n{placed}/{len(objs)} cubes in the bowl", flush=True)
    if not a.headless and not a.close_at_end and sim.viewer_open:
        print("Close the MuJoCo window (or Ctrl-C) to finish.")
        try:
            while sim.viewer_open:
                time.sleep(0.3)
        except KeyboardInterrupt:
            pass
    sim.close()
    return 0 if placed == len(objs) else 1


if __name__ == "__main__":
    sys.exit(main())
