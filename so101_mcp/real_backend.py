"""The real SO-101 follower over its Feetech bus (feetech-servo-sdk, the SDK lerobot wraps), without lerobot:
rclpy needs the system Python 3.14, lerobot lives in a 3.12 conda env.

    python -m so101_mcp.real_backend probe       # read-only check: ports, voltage, calibration, live joint readout
    python -m so101_mcp.real_backend torque-off  # make the arm limp (if the driver couldn't park it)

Safety, in the order it happens at start-up:
1. The port is the follower's by-id path (config). A bus voltage under follower.min_voltage means it's the
   LEADER (logic power only, ~4.6 V) or the 12 V supply is off: refuse.
2. Every motor's EEPROM calibration (Homing_Offset, Min/Max_Position_Limit) must equal lerobot's calibration
   JSON, the check lerobot's is_calibrated does. A mismatch (the follower's wrist_roll EEPROM has reverted
   before) means the joint angles would be wrong: refuse, and say how to fix it.
3. lerobot's follower configure() settings (Return_Delay_Time 0, position mode, PID 16/0/32, the gripper's
   torque/current/overload protection, the Phase bit) are read and only written where they differ (with the
   torque off and the EEPROM unlocked, exactly like lerobot does).
4. Torque on: every Goal_Position is first set to the Present_Position, so nothing jumps.
5. While running (50 Hz bus thread): goals are clamped to the calibrated ranges and to at most MAX_STEP_DEG per
   tick per joint, whatever the controller asks.
On exit the node drives back to the start pose (where the arm was when it started) and then switches torque off;
if it can't get there, the torque stays on (so the arm doesn't drop) and it says so.
"""
import sys
import threading
import time

import numpy as np

from .calib import JOINTS, Calibration

BAUD = 1_000_000
TICK = 0.02
MAX_STEP_DEG = 4.0            # per 20 ms tick = 200 deg/s, above anything the controller plans (100 deg/s)
RANGE_MARGIN_TICKS = 10

# STS3215 control table (lerobot motors/feetech/tables.py): name -> (address, bytes)
REG = {
    "Return_Delay_Time": (7, 1), "Min_Position_Limit": (9, 2), "Max_Position_Limit": (11, 2),
    "Max_Torque_Limit": (16, 2), "Phase": (18, 1), "P_Coefficient": (21, 1), "D_Coefficient": (22, 1),
    "I_Coefficient": (23, 1), "Protection_Current": (28, 2), "Homing_Offset": (31, 2), "Operating_Mode": (33, 1),
    "Overload_Torque": (36, 1), "Torque_Enable": (40, 1), "Acceleration": (41, 1), "Goal_Position": (42, 2),
    "Lock": (55, 1), "Present_Position": (56, 2), "Present_Load": (60, 2), "Present_Voltage": (62, 1),
    "Present_Temperature": (63, 1), "Maximum_Acceleration": (85, 1),
}
SIGN_BIT = {"Homing_Offset": 11, "Goal_Position": 15, "Present_Position": 15, "Present_Load": 10}

# lerobot so_follower.configure() + FeetechMotorsBus.configure_motors(): (register, value, motors or None = all)
CONFIGURE = [("Return_Delay_Time", 0, None), ("Maximum_Acceleration", 254, None), ("Acceleration", 254, None),
             ("Operating_Mode", 0, None), ("P_Coefficient", 16, None), ("I_Coefficient", 0, None),
             ("D_Coefficient", 32, None), ("Max_Torque_Limit", 500, ("gripper",)),
             ("Protection_Current", 250, ("gripper",)), ("Overload_Torque", 25, ("gripper",))]


def _decode(name, v):
    b = SIGN_BIT.get(name)
    if b is None:
        return v
    return -(v & ((1 << b) - 1)) if (v >> b) & 1 else v & ((1 << b) - 1)


def _encode(name, v):
    b = SIGN_BIT.get(name)
    if b is None or v >= 0:
        return int(v)
    return int(-v) | (1 << b)


class BusError(RuntimeError):
    pass


class Bus:
    """Thin wrapper over scservo_sdk with lerobot's packet-timeout fix."""

    def __init__(self, port):
        import scservo_sdk as scs
        self.scs = scs
        self.ph = scs.PortHandler(port)

        def set_packet_timeout(ph, packet_length):        # lerobot feetech.py patch_setPacketTimeout
            ph.packet_start_time = ph.getCurrentTime()
            ph.packet_timeout = (ph.tx_time_per_byte * packet_length) + (ph.tx_time_per_byte * 3.0) + 50
        self.ph.setPacketTimeout = set_packet_timeout.__get__(self.ph, scs.PortHandler)
        self.pk = scs.PacketHandler(0)
        if not self.ph.openPort():
            raise BusError(f"can't open {port}")
        if not self.ph.setBaudRate(BAUD):
            raise BusError(f"can't set {BAUD} baud on {port}")
        self.lock = threading.Lock()

    def _ok(self, comm, err, what):
        if comm != self.scs.COMM_SUCCESS:
            raise BusError(f"{what}: {self.pk.getTxRxResult(comm)}")

    def ping(self, mid):
        with self.lock:
            model, comm, err = self.pk.ping(self.ph, mid)
        return comm == self.scs.COMM_SUCCESS, model

    def read(self, name, mid, retries=3):
        addr, n = REG[name]
        for k in range(retries + 1):
            with self.lock:
                if n == 1:
                    v, comm, err = self.pk.read1ByteTxRx(self.ph, mid, addr)
                else:
                    v, comm, err = self.pk.read2ByteTxRx(self.ph, mid, addr)
            if comm == self.scs.COMM_SUCCESS:
                return _decode(name, v)
        self._ok(comm, err, f"read {name} from motor {mid}")

    def write(self, name, mid, value, retries=3):
        addr, n = REG[name]
        value = _encode(name, value)
        for k in range(retries + 1):
            with self.lock:
                if n == 1:
                    comm, err = self.pk.write1ByteTxRx(self.ph, mid, addr, value)
                else:
                    comm, err = self.pk.write2ByteTxRx(self.ph, mid, addr, value)
            if comm == self.scs.COMM_SUCCESS:
                return
        self._ok(comm, err, f"write {name}={value} to motor {mid}")

    def sync_read(self, name, ids):
        addr, n = REG[name]
        g = self.scs.GroupSyncRead(self.ph, self.pk, addr, n)
        for mid in ids:
            g.addParam(mid)
        with self.lock:
            comm = g.txRxPacket()
        if comm != self.scs.COMM_SUCCESS:
            raise BusError(f"sync read {name}: {self.pk.getTxRxResult(comm)}")
        return np.array([_decode(name, g.getData(mid, addr, n)) for mid in ids])

    def sync_write(self, name, ids, values):
        addr, n = REG[name]
        g = self.scs.GroupSyncWrite(self.ph, self.pk, addr, n)
        for mid, v in zip(ids, values):
            v = _encode(name, int(round(v)))
            g.addParam(mid, [v & 0xFF, (v >> 8) & 0xFF] if n == 2 else [v & 0xFF])
        with self.lock:
            comm = g.txPacket()
        if comm != self.scs.COMM_SUCCESS:
            raise BusError(f"sync write {name}: {self.pk.getTxRxResult(comm)}")

    def close(self):
        self.ph.closePort()


def check(bus, cal, min_voltage, log=print):
    """Steps 1-2 of the start-up checks. Returns a list of problems (empty = fine)."""
    problems = []
    for j, mid in zip(JOINTS, cal.ids):
        ok, model = bus.ping(mid)
        if not ok:
            problems.append(f"motor {mid} ({j}) doesn't answer")
    if problems:
        return problems
    volts = [bus.read("Present_Voltage", mid) / 10 for mid in cal.ids]
    log(f"bus voltage: {min(volts):.1f}..{max(volts):.1f} V")
    if min(volts) < min_voltage:
        problems.append(f"voltage {min(volts):.1f} V < {min_voltage} V: this is probably the LEADER arm (logic power "
                        "only) or the follower's 12 V supply is off")
    for j, mid, off, lo, hi in zip(JOINTS, cal.ids, cal.offset, cal.lo, cal.hi):
        got = (bus.read("Homing_Offset", mid), bus.read("Min_Position_Limit", mid), bus.read("Max_Position_Limit", mid))
        want = (int(off), int(lo), int(hi))
        if got != want:
            problems.append(f"{j}: motor EEPROM offset/min/max {got} != calibration file {want}")
    if any("EEPROM" in p for p in problems):
        problems.append("fix: write the calibration file back to the motors (lerobot-touchstone: `touchstone sync`, "
                        "or lerobot-calibrate and press ENTER to reuse the file), then start again")
    return problems


def configure(bus, cal, log=print):
    """Step 3: lerobot's follower settings, written only where the motor differs (torque must be off)."""
    changes = []
    for reg, value, motors in CONFIGURE:
        for j, mid in zip(JOINTS, cal.ids):
            if motors is not None and j not in motors:
                continue
            if bus.read(reg, mid) != value:
                changes.append((reg, j, mid, value))
    for j, mid in zip(JOINTS, cal.ids):
        phase = bus.read("Phase", mid)
        if phase & 0x10:
            changes.append(("Phase", j, mid, phase & ~0x10))
    if changes:
        log("writing lerobot follower settings: " + ", ".join(f"{j}.{r}={v}" for r, j, _, v in changes))
        for _, mid in zip(JOINTS, cal.ids):
            bus.write("Torque_Enable", mid, 0)
            bus.write("Lock", mid, 0)
        for reg, _, mid, value in changes:
            bus.write(reg, mid, value)


class RealBackend:
    mode = "real"

    def __init__(self, cfg, cal: Calibration, torque=True, log=print):
        if not cal.found:
            raise SystemExit(f"calibration file {cal.path} not found: the real arm needs lerobot's calibration")
        self.cfg, self.cal, self.log = cfg, cal, log
        port = cfg["follower"]["port"]
        self.bus = Bus(port)
        problems = check(self.bus, cal, cfg["follower"]["min_voltage"], log)
        if problems:
            self.bus.close()
            raise SystemExit("REFUSING TO START:\n  " + "\n  ".join(problems))
        self.ids = list(cal.ids)
        lo_t = cal.lo + RANGE_MARGIN_TICKS
        hi_t = cal.hi - RANGE_MARGIN_TICKS
        lo_t[5], hi_t[5] = cal.lo[5], cal.hi[5]           # the gripper may close fully on its stop
        self.lo_t, self.hi_t = lo_t, hi_t
        self.max_step = MAX_STEP_DEG * 4095 / 360
        ticks = self.bus.sync_read("Present_Position", self.ids).astype(float)
        self.ticks = ticks.copy()
        self.goal = ticks.copy()
        self.sent = ticks.copy()
        self.extra = {}
        self.torque_on = False
        if torque:
            configure(self.bus, cal, log)
            self.bus.sync_write("Goal_Position", self.ids, ticks)       # hold exactly here: no jump
            for mid in self.ids:
                self.bus.write("Torque_Enable", mid, 1)
                self.bus.write("Lock", mid, 1)
            self.torque_on = True
            log("torque ON, holding the current pose")
        else:
            log("read-only: torque stays OFF, moves are refused")
        self.lock = threading.Lock()
        self._running = True
        self.errors = 0
        self.thread = threading.Thread(target=self._loop, name="feetech-bus", daemon=True)
        self.thread.start()

    def read(self):
        with self.lock:
            return self.cal.ticks_to_rad(self.ticks)

    def command(self, q6):
        if not self.torque_on:
            return
        t = np.clip(self.cal.rad_to_ticks(np.asarray(q6, float)), self.lo_t, self.hi_t)
        with self.lock:
            self.goal = t

    def extra_state(self):
        with self.lock:
            return dict(self.extra)

    def _loop(self):
        k = 0
        while self._running:
            t0 = time.monotonic()
            try:
                with self.lock:
                    goal = self.goal.copy()
                if self.torque_on:
                    step = np.clip(goal - self.sent, -self.max_step, self.max_step)
                    self.sent = self.sent + step
                    self.bus.sync_write("Goal_Position", self.ids, self.sent)
                ticks = self.bus.sync_read("Present_Position", self.ids).astype(float)
                with self.lock:
                    self.ticks = ticks
                if k % 25 == 0:
                    temps = self.bus.sync_read("Present_Temperature", self.ids)
                    volts = self.bus.sync_read("Present_Voltage", self.ids) / 10
                    with self.lock:
                        self.extra = {"motor_temp_c_max": int(temps.max()), "bus_voltage": round(float(volts.min()), 1)}
                    if temps.max() >= 60:
                        self.log(f"WARNING: motor temperature {temps.max()} C")
                self.errors = 0
            except Exception as e:                         # a dropped packet now and then is normal on this bus
                self.errors += 1
                if self.errors in (5, 50):
                    self.log(f"bus errors: {e}")
            k += 1
            time.sleep(max(0.0, TICK - (time.monotonic() - t0)))

    def torque_off(self):
        for mid in self.ids:
            try:
                self.bus.write("Torque_Enable", mid, 0)
                self.bus.write("Lock", mid, 0)
            except BusError as e:
                self.log(f"torque off failed on motor {mid}: {e}")
        self.torque_on = False

    def close(self, torque_off=True):
        self._running = False
        self.thread.join(timeout=2)
        if torque_off and self.torque_on:
            self.torque_off()
            self.log("torque OFF")
        self.bus.close()


def probe():
    """Read-only check of the real arm: nothing is written, torque is never touched."""
    from . import config
    cfg = config.load(sys.argv[2] if len(sys.argv) > 2 else None)
    cal = Calibration(cfg["follower"]["calibration"])
    print(f"port: {cfg['follower']['port']}\ncalibration: {cal.path} ({'found' if cal.found else 'MISSING'})")
    bus = Bus(cfg["follower"]["port"])
    problems = check(bus, cal, cfg["follower"]["min_voltage"])
    print("checks:", "all fine" if not problems else "\n  " + "\n  ".join(problems))
    if any("answer" in p for p in problems):
        bus.close()
        return 1
    ids = list(cal.ids)
    print("live joint readout (move the arm by hand if the torque is off; Ctrl-C to stop):")
    try:
        while True:
            t = bus.sync_read("Present_Position", ids).astype(float)
            deg = np.degrees(cal.ticks_to_rad(t))
            line = "  ".join(f"{j[:10]:>10} {d:7.1f}" for j, d in zip(JOINTS[:5], deg[:5]))
            print(f"\r{line}  gripper {cal.gripper_pct(np.radians(deg[5])):5.1f}%  ticks {t.astype(int).tolist()}",
                  end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print()
    bus.close()
    return 0 if not problems else 1


def torque_off_cli():
    """Switch the follower's torque off (the arm goes limp): for when the driver couldn't park it."""
    from . import config
    cfg = config.load()
    cal = Calibration(cfg["follower"]["calibration"])
    bus = Bus(cfg["follower"]["port"])
    for k in (3, 2, 1):
        print(f"\rHOLD THE ARM: torque off in {k} s (Ctrl-C to cancel) ", end="", flush=True)
        time.sleep(1)
    for mid in cal.ids:
        bus.write("Torque_Enable", int(mid), 0)
        bus.write("Lock", int(mid), 0)
    print("\ntorque OFF")
    bus.close()
    return 0


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "probe":
        sys.exit(probe())
    if len(sys.argv) > 1 and sys.argv[1] == "torque-off":
        sys.exit(torque_off_cli())
    print(__doc__)
