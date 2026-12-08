"""The remote backend against the Pi's teleop host running on THIS computer with its simulated arm (no Pi, no
arm, no ROS): connect, units, camera passthrough, moves through the controller (with a Wi-Fi-sized delay),
gripper, refusals (second sender, link lost, no Pi). The read-only refusal needs the real bus: checked on the Pi.

    .venv/bin/python scripts/test_remote.py

Needs the so101-remote-teleop repo at config `remote.rtele_repo`. Uses ports 5655/5656 on 127.0.0.1.
"""
import os
import pathlib
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np

from so101_mcp import calib, config
from so101_mcp.motion import Controller

CMD, OBS = 5655, 5656
RESULTS = []


def check(label, cond, detail=""):
    RESULTS.append(bool(cond))
    print(f"{'PASS' if cond else 'FAIL'}  {label}  {detail}", flush=True)


def host_config(cal_path, mode, playout_ms, droop):
    return f"""units = "m100"
[arm]
calibration = "{cal_path}"
mode = "{mode}"
mock_droop_deg = {list(droop)}
[safety]
watchdog_s = 0.5
ramp_deg_s = 30.0
converge_deg = 3.0
max_step_deg = 4.0
playout_ms = {playout_ms}
[net]
bind = "127.0.0.1"
cmd_port = {CMD}
obs_port = {OBS}
obs_hz = 30
[[camera]]
name = "claw"
device = "synthetic"
fps = 15
[[camera]]
name = "birdseye"
device = "synthetic"
fps = 15
"""


def start_host(rtele, cal_path, playout_ms=150, droop=(0.0,) * 6):
    cfg = pathlib.Path(tempfile.mkdtemp()) / "host.toml"
    cfg.write_text(host_config(cal_path, "mock", playout_ms, droop))
    p = subprocess.Popen([sys.executable, "-u", "-m", "rtele.host", "--config", str(cfg)], cwd=rtele,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    time.sleep(2.5)
    return p


def stop_host(p):
    p.send_signal(signal.SIGINT)
    try:
        return p.communicate(timeout=30)[0]
    except subprocess.TimeoutExpired:
        p.kill()
        return p.communicate()[0]


def make_backend(cfg, cal, **over):
    from so101_mcp.remote_backend import RemoteBackend
    c = dict(cfg)
    c["remote"] = {**cfg["remote"], "host": "127.0.0.1", "cmd_port": CMD, "obs_port": OBS, "connect_timeout_s": 5,
                   **over}
    return RemoteBackend(c, cal, log=lambda m: print("   backend:", m))


def main():
    cfg = config.load()
    cal = calib.Calibration(cfg["follower"]["calibration"])
    if not cal.found:
        print(f"needs the follower calibration at {cal.path}")
        return 1
    rtele = pathlib.Path(cfg["remote"]["rtele_repo"]).expanduser()

    # 0. unit round trip: radians -> ticks -> lerobot m100 -> ticks -> radians, as both sides convert
    from so101_mcp.remote_backend import _import_rtele
    _, RCal = _import_rtele(rtele)
    rcal = RCal(cal.path)
    rng = np.random.default_rng(0)
    lo, hi = cal.rad_limits()
    worst = 0.0
    for _ in range(200):
        q = rng.uniform(lo, hi)
        t1 = cal.rad_to_ticks(q)
        t2 = rcal.unnormalize(rcal.normalize(t1, "m100"), "m100")
        worst = max(worst, float(np.max(np.abs(t1 - t2))))
    check("units: rad -> ticks -> m100 -> ticks round trip", worst < 0.01, f"(worst {worst:.4f} ticks)")

    # 1. live (simulated arm on the host), 150 ms playout like the Pi
    host = start_host(rtele, cal.path)
    try:
        be = make_backend(cfg, cal)
        q0 = be.read()
        check("connects and reads the arm's pose", np.all(np.isfinite(q0)) and be.torque_on,
              f"(joints {np.round(np.degrees(q0[:5]), 1).tolist()})")
        time.sleep(1.0)
        ok_frames = all(n in be.frames and be.frames[n][1][:2].tobytes() == b"\xff\xd8" for n in ("wrist", "birdseye"))
        check("both cameras arrive as JPEG, passed through", ok_frames, f"({sorted(be.frames)})")
        st = be.extra_state()
        check("link ok, latency includes the playout", st["link"] == "ok" and be.latency_s >= 0.15,
              f"(latency {be.latency_s:.2f} s, round trip {st['round_trip_ms']} ms, playout {st.get('playout_ms')})")
        time.sleep(1.0)
        check("connecting doesn't move the arm", np.max(np.abs(np.degrees(be.read() - q0))) < 1.0)

        ctl = Controller(cfg, cal, be, log=lambda m: print("   ctl:", m))
        ctl.set_rest_here()
        start = np.degrees(be.read()[0])
        ok, res = ctl.move_joints(["shoulder_pan"], [start + 15], 0.3)
        got = np.degrees(be.read()[0])
        check("move_joints +15 deg on shoulder_pan", ok and res.get("result") == "done" and abs(got - start - 15) < 2,
              f"({res.get('result')}, now {got:.1f}, wanted {start + 15:.1f}, {res.get('duration_s')} s)")
        ok, res = ctl.gripper(40, 0.3)
        check("gripper to 40 %", ok and abs(res.get("gripper_open_percent", -99) - 40) < 5, f"({res})")
        ok, res = ctl.move_joints(["shoulder_pan"], [start + 30], 5.0)
        check("speed is capped at remote.max_speed (0.3)", ok and res.get("duration_s", 0) >= 0.9,
              f"({res.get('duration_s')} s for 15 deg asked at speed 5; uncapped would be ~0.3 s)")
        ok, res = ctl.named_pose("rest", 0.3)
        check("back to rest", ok and np.max(np.abs(np.degrees(be.read() - q0)[:5])) < 2, f"({res.get('result')})")

        # 2. a second sender (the leader-arm teleop) shows up: stop at once
        import zmq
        ctx = zmq.Context()
        other = ctx.socket(zmq.PUSH)
        other.connect(f"tcp://127.0.0.1:{CMD}")
        sys.path.insert(0, str(rtele))
        from rtele import protocol
        for k in range(10):
            other.send(protocol.pack_cmd(k + 1, "m100", rcal.normalize(rcal.mid, "m100")))
            time.sleep(0.03)
        time.sleep(0.5)
        prob = be.link_problem()
        ok, res = ctl.move_joints(["shoulder_pan"], [start + 5], 0.3)
        check("a second sender stops it and moves are refused", prob and "another program" in prob and not ok,
              f"({prob})")
        other.close()
        ctx.term()
        be.close()
    finally:
        out = stop_host(host)
    check("host parked and switched the torque off at the end", "torque OFF" in out)

    # 3. a big fast move with a long Wi-Fi delay must not be taken for a blocked joint
    host = start_host(rtele, cal.path, playout_ms=400)
    try:
        be = make_backend(cfg, cal, max_speed=1.0)
        ctl = Controller(cfg, cal, be, log=lambda m: print("   ctl:", m))
        start = np.degrees(be.read()[0])
        ok, res = ctl.move_joints(["shoulder_pan"], [start + 60], 1.0)
        check("60 deg at full speed with 400 ms delay: not 'blocked'", ok and res.get("result") == "done",
              f"({res.get('result')}: {res.get('why', '')}, latency {be.latency_s:.2f} s)")
        # ... and that is thanks to the delay allowance: without it the same move counts as blocked
        ctl._latency = lambda: 0.0
        ok, res = ctl.move_joints(["shoulder_pan"], [start], 1.0)
        check("same move without the delay allowance: falsely 'blocked' (control)", not ok and "blocked" in
              res.get("why", ""), f"({res.get('result')}: {res.get('why', '')})")
        del ctl._latency
        time.sleep(1.0)
        # 4. link lost: the host dies mid-session
        out = stop_host(host)
        host = None
        time.sleep(1.0)
        ok, res = ctl.move_joints(["shoulder_pan"], [start], 0.3)
        check("link lost: moves refused with the reason", not ok and "no data from the Pi" in res.get("why", ""),
              f"({res.get('why')})")
        be.close()
    finally:
        if host is not None:
            stop_host(host)

    # 5. a joint that really can't follow (simulated arm stuck 35 deg short on shoulder_pan) is still caught
    host = start_host(rtele, cal.path, droop=(-35.0, 0, 0, 0, 0, 0))
    try:
        be = make_backend(cfg, cal)
        ctl = Controller(cfg, cal, be, log=lambda m: print("   ctl:", m))
        start = np.degrees(be.read()[0])
        ok, res = ctl.move_joints(["shoulder_pan"], [start + 45], 0.3)
        check("a really blocked joint is still detected", not ok and "blocked" in res.get("why", ""),
              f"({res.get('result')}: {res.get('why', '')})")
        be.close()
    finally:
        stop_host(host)

    # 6. no host at all
    try:
        make_backend(cfg, cal, connect_timeout_s=2)
        check("no Pi: refuses to start", False)
    except SystemExit as e:
        check("no Pi: refuses to start with a clear reason", "no answer from the Pi" in str(e), f"({e})")

    n = sum(RESULTS)
    print(f"\n{n}/{len(RESULTS)} passed")
    return 0 if n == len(RESULTS) else 1


if __name__ == "__main__":
    os.environ.setdefault("PYTHONUNBUFFERED", "1")
    sys.exit(main())
