"""Test the so101 node over plain ROS 2 (rclpy), without rosbridge or MCP: services answer, moves happen,
cameras publish. Needs the arm node running (scripts/run.sh sim, or arm_node --backend sim --no-viewer).

    .venv/bin/python scripts/test_ros.py
"""
import json
import pathlib
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_srvs.srv import Trigger

from so101_mcp_interfaces.srv import Gripper, Jog, MoveTo, NamedPose, PixelToTable

OUT = pathlib.Path(__file__).resolve().parents[1] / "logs" / "test_ros"


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    n = Node("so101_test")
    fails = 0

    def check(label, cond, detail=""):
        nonlocal fails
        fails += not cond
        print(f"{'PASS' if cond else 'FAIL'}  {label}  {detail}", flush=True)

    def call(srv_type, name, req, timeout=30):
        cli = n.create_client(srv_type, name)
        if not cli.wait_for_service(timeout_sec=10):
            return None
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(n, fut, timeout_sec=timeout)
        return fut.result()

    r = call(Trigger, "/so101/get_state", Trigger.Request())
    check("get_state", r is not None and r.success, r.message[:250] if r else "no service")

    frames = {}
    for cam in ("wrist", "birdseye", "birdseye_grid"):
        n.create_subscription(CompressedImage, f"/cameras/{cam}/image/compressed",
                              lambda m, c=cam: frames.setdefault(c, bytes(m.data)), 2)
    end = time.time() + 5
    while time.time() < end and len(frames) < 3:
        rclpy.spin_once(n, timeout_sec=0.1)
    for cam, data in frames.items():
        (OUT / f"{cam}.jpg").write_bytes(data)
    check("3 camera topics publish", len(frames) == 3, f"{sorted(frames)}")

    t = time.time()
    r = call(NamedPose, "/so101/named_pose", NamedPose.Request(name="ready"))
    check("named_pose ready", r is not None and r.success, f"{r.message[:250] if r else ''} ({time.time() - t:.1f}s)")

    req = MoveTo.Request(x_cm=22.0, y_cm=5.0, z_cm=6.0)          # pitch/roll/speed from the .srv defaults
    r = call(MoveTo, "/so101/move_to", req)
    msg = json.loads(r.message) if r else {}
    check("move_to (defaults: pitch -90)", r is not None and r.success and msg["tool"]["pitch_deg"] < -85,
          r.message[:250] if r else "")

    r = call(MoveTo, "/so101/move_to", MoveTo.Request(x_cm=20.0, y_cm=0.0, z_cm=15.0))
    msg = json.loads(r.message) if r else {}
    check("unreachable target refused with suggestions", r is not None and not r.success
          and ("works_with_pitch_deg" in msg or "works_at_z_cm" in msg), r.message[:250] if r else "")

    r = call(Jog, "/so101/jog", Jog.Request(dz_cm=-2.0))
    check("jog down 2 cm", r is not None and r.success, r.message[:250] if r else "")

    r = call(Gripper, "/so101/gripper", Gripper.Request(open_percent=35.0))
    check("gripper 35 %", r is not None and r.success, r.message[:200] if r else "")

    r = call(PixelToTable, "/so101/pixel_to_table", PixelToTable.Request(camera="birdseye", u=320.0, v=240.0))
    check("pixel_to_table (image centre)", r is not None and r.success, r.message if r else "")

    # stop during a move
    cli = n.create_client(MoveTo, "/so101/move_to")
    fut = cli.call_async(MoveTo.Request(x_cm=18.0, y_cm=-14.0, z_cm=5.0, speed=0.15))
    time.sleep(0.8)
    r = call(Trigger, "/so101/stop", Trigger.Request())
    rclpy.spin_until_future_complete(n, fut, timeout_sec=20)
    res = fut.result()
    check("stop halts a slow move", r is not None and res is not None and not res.success
          and "stopped" in res.message, (res.message[:200] if res else "no reply"))

    r = call(Trigger, "/so101/sim/reset_objects", Trigger.Request())
    check("sim reset_objects", r is not None and r.success)

    n.destroy_node()
    rclpy.shutdown()
    print(f"\n{'ALL PASSED' if not fails else f'{fails} FAILED'}; images in {OUT}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
