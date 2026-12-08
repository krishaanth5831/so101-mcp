"""The real follower when it hangs off a Raspberry Pi: talks to the Pi's teleop host (so101-remote-teleop,
`python -m rtele.host` on the Pi) over Wi-Fi instead of driving a Feetech bus on this computer.

    Pi:     cd so101-remote-teleop && .venv/bin/python -m rtele.host                 (or --mode readonly)
    here:   scripts/run.sh remote

The Pi stays in charge of the arm and keeps its own protections whatever this side sends: start-up checks
(voltage, EEPROM == calibration), every target clamped to the calibrated range, a speed cap, a slow catch-up
after start and after every hold, a 0.5 s watchdog that holds the arm when commands stop, and Ctrl-C on the Pi
parks the arm and switches the torque off. This side never touches the torque.

What this side does:
- It speaks the teleop host's own message format and units (imported from the so101-remote-teleop repo, path in
  config `remote.rtele_repo`), so it is a stand-in for the leader arm: lerobot-normalised joint values, converted
  with the same calibration file the Pi uses.
- It streams the current target 30 times a second from the moment it connects, starting from the pose the Pi
  reports, so the arm doesn't move when it connects and never falls into "hold" between two requests.
- It reads the follower's measured pose and the two camera JPEGs from the Pi's observation stream and passes the
  JPEGs on untouched (no re-encoding) to the same camera topics the sim and the USB cameras use.
- It refuses to run next to another sender (the leader-arm teleop): both would steer the same arm.
- A link that has gone quiet for more than `remote.stale_s` counts as torque off: moves are refused and the state
  says why, so nobody acts on an old pose or old pictures.
"""
from __future__ import annotations

import collections
import pathlib
import sys
import threading
import time

import numpy as np

SEQ_START = 10_000_000          # our command numbers start here: a sequence number below it is someone else's


def _import_rtele(repo):
    repo = pathlib.Path(repo).expanduser()
    if not (repo / "rtele" / "protocol.py").exists():
        raise SystemExit(f"remote.rtele_repo = {repo} isn't the so101-remote-teleop repo (no rtele/protocol.py)")
    if str(repo) not in sys.path:
        sys.path.insert(0, str(repo))
    from rtele import protocol
    from rtele.calib import Calibration as RteleCalibration
    return protocol, RteleCalibration


class RemoteBackend:
    mode = "remote"

    def __init__(self, cfg, cal, log=print):
        import zmq
        if not cal.found:
            raise SystemExit(f"calibration file {cal.path} not found: the remote arm needs the follower's calibration")
        self.cfg, self.cal, self.log, self.zmq = cfg, cal, log, zmq
        r = cfg["remote"]
        self.protocol, RCal = _import_rtele(r["rtele_repo"])
        self.rcal = RCal(cal.path)
        self.units = r.get("units", "m100")
        self.host = r["host"]
        self.hz = float(r.get("send_hz", 30))
        self.stale_s = float(r.get("stale_s", 0.5))
        self.max_speed = float(r.get("max_speed", 0.3))
        self.extra_latency_s = float(r.get("extra_latency_s", 0.1))
        self.cam_map = dict(r.get("cameras", {"wrist": "claw", "birdseye": "birdseye"}))   # ours -> Pi's
        self.camera_names = tuple(self.cam_map)
        self.rotate = {name: int(cfg.get("cameras", {}).get(name, {}).get("rotate", 0)) for name in self.cam_map}

        self.ctx = zmq.Context()
        self.cmd = self.ctx.socket(zmq.PUSH)
        self.cmd.setsockopt(zmq.CONFLATE, 1)
        self.cmd.setsockopt(zmq.LINGER, 0)
        self.cmd.setsockopt(zmq.IMMEDIATE, 1)
        self.cmd.connect(f"tcp://{self.host}:{int(r.get('cmd_port', self.protocol.CMD_PORT))}")
        self.obs = self.ctx.socket(zmq.SUB)
        self.obs.setsockopt(zmq.RCVHWM, 4)
        self.obs.setsockopt(zmq.LINGER, 0)
        self.obs.setsockopt(zmq.SUBSCRIBE, b"")
        self.obs.connect(f"tcp://{self.host}:{int(r.get('obs_port', self.protocol.OBS_PORT))}")

        self.lock = threading.Lock()
        self.header = None                   # newest observation header from the Pi
        self.t_obs = None                    # when it arrived (monotonic)
        self.ticks = None                    # follower's measured pose, ticks
        self.target = None                   # what we stream, as the protocol's action dict
        self.frames = {}                     # our camera name -> (stamp, uint8 array of JPEG bytes)
        self.seq = SEQ_START
        self.sent_at = collections.OrderedDict()
        self.rtt_s = None
        self.foreign = None                  # set when another sender shows up
        self.seq_at_connect = None           # the Pi's last command number before we started (an old session's)
        self.problem = None

        # 1. wait for the Pi
        t_end = time.monotonic() + float(r.get("connect_timeout_s", 10))
        while self.header is None and time.monotonic() < t_end:
            self._drain(200)
        if self.header is None:
            self._close_sockets()
            raise SystemExit(f"no answer from the Pi at {self.host}: is `python -m rtele.host` running there? "
                             "(and is this computer on the same network?)")
        h = self.header
        if h.get("units") != self.units:
            self._close_sockets()
            raise SystemExit(f"the Pi runs units {h.get('units')!r}, this side {self.units!r}: set remote.units to match")
        arm = h.get("arm", {})
        if arm.get("state") == "off" or not h.get("state"):
            self._close_sockets()
            raise SystemExit("the Pi host runs without the arm (--no-arm): start it with the arm "
                             "(`python -m rtele.host`, or `--mode readonly` for a dry run)")
        # 2. nobody else may be steering it (the leader-arm teleop on this or another laptop)
        time.sleep(0.6)
        self._drain(100)
        arm = self.header.get("arm", {})
        age = arm.get("cmd_age_s")
        if age is not None and age < 0.5:
            self._close_sockets()
            raise SystemExit("another program is sending commands to the Pi right now (the leader-arm teleop?). "
                             "Close it first: two senders would both steer the arm.")
        # 3. start streaming exactly where the arm is
        with self.lock:
            self.target = self.rcal.normalize(self.ticks, self.units)
        log(f"connected to the Pi at {self.host}: arm {arm.get('mode')}, torque {'on' if arm.get('torque') else 'OFF'}, "
            f"cameras {[c.get('name') for c in self.header.get('cams', [])]}")
        self._running = True
        self.thread = threading.Thread(target=self._loop, name="remote-link", daemon=True)
        self.thread.start()

    # --- link ---
    def _drain(self, timeout_ms):
        zmq = self.zmq
        if not self.obs.poll(timeout_ms):
            return
        while True:
            try:
                msg = self.obs.recv_multipart(zmq.NOBLOCK)
            except zmq.Again:
                break
            try:
                header, jpegs = self.protocol.unpack_obs(msg)
            except Exception as e:           # a Pi on another protocol version: say so once, keep the old data
                self.problem = f"bad observation from the Pi: {e}"
                continue
            now = time.monotonic()
            st = header.get("state") or {}
            ticks = self.rcal.unnormalize(st, self.units) if all(k in st for k in self.protocol.KEYS) else None
            with self.lock:
                self.header, self.t_obs = header, now
                if ticks is not None:
                    self.ticks = ticks
                for ours, theirs in self.cam_map.items():
                    jpeg = jpegs.get(theirs)
                    if jpeg:
                        self.frames[ours] = (now, self._rotated(ours, jpeg))
            last = header.get("last_cmd_seq")
            if self.seq_at_connect is None:
                self.seq_at_connect = last
            if isinstance(last, int) and last > 0 and last != self.seq_at_connect:
                sent = self.sent_at.get(last)
                if sent is not None:
                    rtt = now - sent
                    self.rtt_s = rtt if self.rtt_s is None else 0.8 * self.rtt_s + 0.2 * rtt
                elif last < SEQ_START and self.foreign is None:
                    self.foreign = f"another program sent the Pi command #{last} (the leader-arm teleop?)"
                    self.log(f"STOPPING: {self.foreign}. Two senders would both steer the arm.")

    def _rotated(self, name, jpeg):
        rot = self.rotate.get(name, 0)
        if rot not in (90, 180, 270):
            return np.frombuffer(jpeg, np.uint8)
        import cv2
        img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return np.frombuffer(jpeg, np.uint8)
        img = cv2.rotate(img, {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180,
                               270: cv2.ROTATE_90_COUNTERCLOCKWISE}[rot])
        ok, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])
        return enc.reshape(-1) if ok else np.frombuffer(jpeg, np.uint8)

    def _loop(self):
        period = 1 / self.hz
        nxt = time.monotonic()
        while self._running:
            with self.lock:
                target = dict(self.target)
            if self.foreign is None:
                self.seq += 1
                try:
                    self.cmd.send(self.protocol.pack_cmd(self.seq, self.units, target), flags=self.zmq.NOBLOCK)
                    self.sent_at[self.seq] = time.monotonic()
                    while len(self.sent_at) > 300:
                        self.sent_at.popitem(last=False)
                except self.zmq.Again:
                    pass                      # Pi unreachable right now: the next one is newer anyway
            nxt += period
            self._drain(max(0, int((nxt - time.monotonic()) * 1000)))
            delay = nxt - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                nxt = time.monotonic()

    # --- what the controller uses ---
    def link_age(self):
        with self.lock:
            return None if self.t_obs is None else time.monotonic() - self.t_obs

    def link_problem(self):
        """A reason the arm can't be trusted to follow right now, or None."""
        if self.foreign:
            return self.foreign
        age = self.link_age()
        if age is None or age > self.stale_s:
            return f"no data from the Pi for {age:.1f} s (Wi-Fi?)" if age is not None else "no data from the Pi"
        arm = (self.header or {}).get("arm", {})
        if arm.get("state") == "hold":
            return "the Pi lost our commands for a moment and is holding the arm"
        if arm.get("state") == "parking":
            return "the Pi is parking the arm (someone pressed Ctrl-C on the Pi)"
        return None

    @property
    def latency_s(self):
        """How far the measured pose trails our commands: the Pi's playout delay + the round trip + servo lag."""
        arm = (self.header or {}).get("arm", {})
        playout = float(arm.get("playout_ms", 0) or 0) / 1000
        return playout + (self.rtt_s if self.rtt_s is not None else 0.1) + self.extra_latency_s

    @property
    def torque_on(self):
        arm = (self.header or {}).get("arm", {})
        # "mock" = the Pi host's simulated arm (tests); "readonly" never has the torque on
        return bool(arm.get("torque")) and arm.get("mode") in ("live", "mock") and self.link_problem() is None

    def read(self):
        with self.lock:
            return self.cal.ticks_to_rad(self.ticks)

    def command(self, q6):
        if self.foreign:
            return
        t = self.cal.rad_to_ticks(np.asarray(q6, float))
        action = self.rcal.normalize(t, self.units)       # clamps to the calibrated range too
        with self.lock:
            self.target = action

    def extra_state(self):
        h = self.header or {}
        arm, pi = h.get("arm", {}), h.get("pi", {})
        age = self.link_age()
        out = {"link": self.link_problem() or self.problem or "ok",
               "link_age_s": None if age is None else round(age, 2),
               "round_trip_ms": None if self.rtt_s is None else round(self.rtt_s * 1000),
               "latency_s": round(self.latency_s, 2),
               "pi_arm_state": arm.get("state"), "pi_arm_mode": arm.get("mode")}
        for k in ("bus_voltage", "motor_temp_c", "starved_pct", "playout_ms"):
            if k in arm:
                out[k] = arm[k]
        if pi.get("undervoltage_now"):
            out["pi_undervoltage"] = True
        return out

    def _close_sockets(self):
        self.cmd.close()
        self.obs.close()
        self.ctx.term()

    def close(self, torque_off=True):
        """Stop streaming. The Pi then holds the arm where it is (torque stays on): Ctrl-C on the Pi parks it and
        switches the torque off. This side can't, and doesn't pretend to."""
        self._running = False
        self.thread.join(timeout=2)
        self._close_sockets()
