"""A window that shows what the LLM sees and does: both cameras, the gripper pose, and the last command + result.

    python -m so101_mcp.viewer

Keys (with the window focused):
    SPACE or s   STOP: halt the arm now and hold (calls /so101/stop; doesn't wait for the LLM)
    g            show the birdseye with or without the table grid
    q / Esc      close this window (the arm keeps running)
"""
import json
import textwrap
import threading

import cv2
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from std_srvs.srv import Trigger

W, H = 640, 480
WIN = "so101-mcp: what the LLM sees (SPACE = stop)"


class Viewer(Node):
    def __init__(self):
        super().__init__("so101_viewer")
        self.imgs = {}
        self.state = {}
        for name in ("wrist", "birdseye", "birdseye_grid"):
            self.create_subscription(CompressedImage, f"/cameras/{name}/image/compressed",
                                     lambda m, n=name: self._img(n, m), 2)
        self.create_subscription(String, "/so101/state", self._state, 5)
        self.stop_cli = self.create_client(Trigger, "/so101/stop")
        self.flash = 0

    def _img(self, name, msg):
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if img is not None:
            self.imgs[name] = img

    def _state(self, msg):
        try:
            self.state = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def stop(self):
        if self.stop_cli.service_is_ready():
            self.stop_cli.call_async(Trigger.Request())
            self.flash = 15


def _fit(img):
    if img is None:
        out = np.full((H, W, 3), 40, np.uint8)
        cv2.putText(out, "no image yet", (W // 2 - 70, H // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (180, 180, 180), 1)
        return out
    return cv2.resize(img, (W, H))


def _panel(state, flash):
    p = np.full((200, 2 * W, 3), 25, np.uint8)
    y = 26

    def put(text, colour=(230, 230, 230), scale=0.55):
        nonlocal y
        for line in textwrap.wrap(text, 150) or [""]:
            cv2.putText(p, line, (12, y), cv2.FONT_HERSHEY_SIMPLEX, scale, colour, 1, cv2.LINE_AA)
            y += 22
    if not state:
        put("waiting for /so101/state ...", (150, 150, 150))
        return p
    t = state.get("tool", {})
    busy = state.get("busy")
    head = (f"[{state.get('mode', '?').upper()}]  torque {'on' if state.get('torque_on') else 'OFF'}   "
            f"tip x {t.get('x_cm')}  y {t.get('y_cm')}  z {t.get('z_cm')} cm   pitch {t.get('pitch_deg')}  "
            f"roll {t.get('roll_deg')}   jaw {state.get('gripper_open_percent')}%"
            + ("   HOLDING" if state.get("holding_object_guess") else ""))
    put(head, (120, 220, 255))
    put(("NOW: " + busy) if busy else "idle", (90, 230, 90) if busy else (160, 160, 160))
    put("last command: " + str(state.get("last_command")))
    res = state.get("last_result")
    put("result: " + (json.dumps(res) if res else "-"), (200, 200, 200), 0.5)
    if flash:
        cv2.putText(p, "STOP SENT", (2 * W - 230, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (60, 60, 255), 2, cv2.LINE_AA)
    else:
        cv2.putText(p, "SPACE = stop", (2 * W - 170, 190), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (120, 120, 120), 1)
    return p


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)     # Ctrl-C -> KeyboardInterrupt, clean exit
    node = Viewer()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    grid = True
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, 2 * W, H + 200)
    try:
        while True:
            bird = node.imgs.get("birdseye_grid") if grid else None
            bird = bird if bird is not None else node.imgs.get("birdseye")
            top = np.hstack([_fit(node.imgs.get("wrist")), _fit(bird)])
            cv2.putText(top, "wrist", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
            cv2.putText(top, "birdseye", (W + 10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2,
                        cv2.LINE_AA)
            cv2.imshow(WIN, np.vstack([top, _panel(node.state, node.flash)]))
            node.flash = max(0, node.flash - 1)
            k = cv2.waitKey(66) & 0xFF
            if k in (ord(" "), ord("s")):
                node.stop()
            elif k == ord("g"):
                grid = not grid
            elif k in (ord("q"), 27):
                break
            if cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
                break
    except KeyboardInterrupt:
        pass
    cv2.destroyAllWindows()
    ex.shutdown(timeout_sec=2)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
