"""The ROS 2 node an LLM drives through rosbridge + ros-mcp-server.

    python -m so101_mcp.arm_node --backend sim            # MuJoCo arm + cubes + cameras (+ viewer window)
    python -m so101_mcp.arm_node --backend real           # the follower arm (torque on)
    python -m so101_mcp.arm_node --backend real --no-torque   # read-only: state only, moves refused
    python -m so101_mcp.arm_node --backend remote         # the follower on the Raspberry Pi (rtele.host there)

Services (so101_mcp_interfaces/srv/... unless noted). Every move blocks until the arm has stopped and answers
with JSON in `message`:
    /so101/move_to        MoveTo         gripper tip to x, y, z (cm), pitch, roll
    /so101/jog            Jog            relative move of the gripper tip
    /so101/move_joints    MoveJoints     joint angles in degrees
    /so101/gripper        Gripper        0 = closed .. 100 = open
    /so101/named_pose     NamedPose      ready / home / rest ...
    /so101/stop           std_srvs/srv/Trigger   halt now, hold position
    /so101/get_state      std_srvs/srv/Trigger   the state JSON in `message`
    /so101/pixel_to_table PixelToTable   birdseye pixel -> table x, y (sim; real needs a camera calibration)
    /so101/sim/reset_objects std_srvs/srv/Trigger (sim) new random layout
Topics:
    /so101/state          std_msgs/msg/String      the same JSON as get_state, 5 Hz
    /joint_states         sensor_msgs/msg/JointState  radians, 30 Hz
    /cameras/{wrist,birdseye,birdseye_grid}/image/compressed  sensor_msgs/msg/CompressedImage (sim; real cameras
                          come from camera_node.py on the same topics; remote: wrist + birdseye from the Pi)
"""
import argparse
import json
import signal
import threading
import time

import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CompressedImage, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from so101_mcp_interfaces.srv import Gripper, Jog, MoveJoints, MoveTo, NamedPose, PixelToTable

from . import calib, config
from .calib import JOINTS
from .motion import Controller


def _j(d):
    return json.dumps(d, separators=(", ", ": "))


class ArmNode(Node):
    def __init__(self, ctl, backend):
        super().__init__("so101")
        self.ctl, self.backend = ctl, backend
        cb = ReentrantCallbackGroup()
        srv = self.create_service
        srv(MoveTo, "/so101/move_to", self.on_move_to, callback_group=cb)
        srv(Jog, "/so101/jog", self.on_jog, callback_group=cb)
        srv(MoveJoints, "/so101/move_joints", self.on_move_joints, callback_group=cb)
        srv(Gripper, "/so101/gripper", self.on_gripper, callback_group=cb)
        srv(NamedPose, "/so101/named_pose", self.on_named_pose, callback_group=cb)
        srv(Trigger, "/so101/stop", self.on_stop, callback_group=cb)
        srv(Trigger, "/so101/get_state", self.on_get_state, callback_group=cb)
        srv(PixelToTable, "/so101/pixel_to_table", self.on_pixel_to_table, callback_group=cb)
        if backend.mode == "sim":
            srv(Trigger, "/so101/sim/reset_objects", self.on_reset_objects, callback_group=cb)
        self.pub_state = self.create_publisher(String, "/so101/state", 10)
        self.pub_js = self.create_publisher(JointState, "/joint_states", 10)
        self.create_timer(0.2, self.publish_state, callback_group=cb)
        self.create_timer(1 / 30, self.publish_joints, callback_group=cb)
        self.cam_pubs = {}
        if backend.mode in ("sim", "remote"):      # local USB cameras publish from camera_node.py instead
            for name in getattr(backend, "camera_names", ("wrist", "birdseye", "birdseye_grid")):
                self.cam_pubs[name] = self.create_publisher(CompressedImage, f"/cameras/{name}/image/compressed", 2)
            self._sent = {}
            self.create_timer(1 / 30, self.publish_cameras, callback_group=cb)
        self.get_logger().info(f"so101 ready ({backend.mode}, torque {'on' if backend.torque_on else 'OFF'})")

    # --- services ---
    def _reply(self, resp, ok_res):
        ok, res = ok_res
        resp.success = bool(ok)
        resp.message = _j(res)
        self.get_logger().info(f"{self.ctl.last_command} -> {res.get('result')}"
                               + (f" ({res['why']})" if 'why' in res else ""))
        return resp

    def on_move_to(self, req, resp):
        return self._reply(resp, self.ctl.move_to(req.x_cm, req.y_cm, req.z_cm, req.pitch_deg, req.roll_deg,
                                                  req.speed))

    def on_jog(self, req, resp):
        return self._reply(resp, self.ctl.jog(req.dx_cm, req.dy_cm, req.dz_cm, req.dpitch_deg, req.droll_deg,
                                              req.speed))

    def on_move_joints(self, req, resp):
        return self._reply(resp, self.ctl.move_joints(list(req.names), list(req.degrees), req.speed))

    def on_gripper(self, req, resp):
        return self._reply(resp, self.ctl.gripper(req.open_percent, req.speed))

    def on_named_pose(self, req, resp):
        return self._reply(resp, self.ctl.named_pose(req.name, req.speed))

    def on_stop(self, req, resp):
        ok, res = self.ctl.stop()
        resp.success, resp.message = ok, _j(res)
        self.get_logger().info("STOP")
        return resp

    def on_get_state(self, req, resp):
        resp.success, resp.message = True, _j(self.ctl.state())
        return resp

    def on_pixel_to_table(self, req, resp):
        cam = req.camera or "birdseye"
        if cam == "birdseye_grid":
            cam = "birdseye"
        if not hasattr(self.backend, "pixel_to_table"):
            resp.success = False
            resp.message = ("not available on the real arm yet (the birdseye camera isn't calibrated to the table). "
                            "Line the gripper up using the wrist camera instead.")
            return resp
        if cam != "birdseye":
            resp.success, resp.message = False, "only the birdseye camera can be mapped to the table"
            return resp
        p = self.backend.pixel_to_table(cam, req.u, req.v, req.height_cm / 100)
        if p is None:
            resp.success, resp.message = False, "that pixel doesn't look at the table"
            return resp
        resp.success = True
        resp.x_cm, resp.y_cm = round(float(p[0]) * 100, 1), round(float(p[1]) * 100, 1)
        resp.message = _j({"x_cm": resp.x_cm, "y_cm": resp.y_cm, "at_height_cm": req.height_cm})
        return resp

    def on_reset_objects(self, req, resp):
        self.backend.reset_objects()
        resp.success, resp.message = True, "new random layout of the objects"
        return resp

    # --- topics ---
    def publish_state(self):
        self.pub_state.publish(String(data=_j(self.ctl.state())))

    def publish_joints(self):
        q = self.ctl.measured()
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINTS)
        msg.position = [float(v) for v in q]
        self.pub_js.publish(msg)

    def publish_cameras(self):
        for name, pub in self.cam_pubs.items():
            f = self.backend.frames.get(name)
            if f is None or self._sent.get(name) == f[0]:
                continue
            self._sent[name] = f[0]
            msg = CompressedImage()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = name
            msg.format = "jpeg"
            msg.data = f[1].tobytes()
            pub.publish(msg)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--backend", choices=("sim", "real", "remote"), default="sim",
                    help="remote = the follower on the Raspberry Pi (rtele.host there), config `remote:`")
    ap.add_argument("--config", default=None)
    ap.add_argument("--no-viewer", action="store_true", help="sim: no MuJoCo window")
    ap.add_argument("--no-torque", action="store_true", help="real: read-only, the arm stays limp")
    ap.add_argument("--keep-torque", action="store_true",
                    help="real: on exit, hold the last pose instead of going back to rest and switching torque off")
    a = ap.parse_args()
    cfg = config.load(a.config)
    cal = calib.Calibration(cfg["follower"]["calibration"])
    if a.backend == "sim":
        from .sim_backend import SimBackend
        backend = SimBackend(cfg, cal, viewer=not a.no_viewer)
    elif a.backend == "remote":
        from .remote_backend import RemoteBackend
        backend = RemoteBackend(cfg, cal)
    else:
        from .real_backend import RealBackend
        backend = RealBackend(cfg, cal, torque=not a.no_torque)
    ctl = Controller(cfg, cal, backend)
    if a.backend in ("real", "remote"):
        ctl.set_rest_here()

    # Python's own Ctrl-C handling, so the finally block below (back to rest, torque off) always runs.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ArmNode(ctl, backend)
    ex = MultiThreadedExecutor(num_threads=8)
    ex.add_node(node)
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    try:
        while not stop.is_set() and spin.is_alive() and (a.backend != "sim" or backend.thread.is_alive()):
            time.sleep(0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        ctl.stop_evt.set()
        torque_off = True
        if a.backend in ("real", "remote") and backend.torque_on:
            if a.keep_torque:
                torque_off = False
            else:
                print("going back to the start pose" + (" ..." if a.backend == "remote" else
                      " before switching torque off ..."), flush=True)
                ctl.stop_evt.clear()
                ok, res = ctl.named_pose("rest", 0.3)
                if not ok:
                    torque_off = False
                    why = res.get('why', res.get('result'))
                    if a.backend == "remote":       # the Pi parks on its own route; the 12 V advice is the Pi's job
                        print(f"COULDN'T GET BACK TO THE START POSE ({why}).", flush=True)
                    else:
                        print(f"COULDN'T GET BACK TO THE START POSE ({why}).\n"
                              "Torque stays ON so the arm doesn't drop. Hold the arm and switch off its 12 V supply, "
                              "or run: scripts/run.sh torque-off", flush=True)
        if a.backend == "remote":
            backend.close()
            print("Stopped sending: the Pi holds the arm where it is. Now press Ctrl-C in the Pi's terminal: it "
                  "parks the arm and switches the torque off (if it was on).", flush=True)
        else:
            backend.close(torque_off=torque_off) if a.backend == "real" else backend.close()
        try:
            ex.shutdown(timeout_sec=2)
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
