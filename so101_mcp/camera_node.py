"""Real USB cameras -> /cameras/<name>/image/compressed (sensor_msgs/CompressedImage, JPEG), the same topics the
sim publishes. Devices come from config `cameras:` (an index or a /dev/v4l/by-path/... path).

    python -m so101_mcp.camera_node
"""
import argparse
import threading
import time

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

from . import config

ROTATE = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}


class Camera:
    def __init__(self, name, c, log):
        self.name, self.c, self.log = name, c, log
        self.frame, self.stamp = None, 0.0
        self.running = True
        self.thread = threading.Thread(target=self._loop, name=f"cam-{name}", daemon=True)
        self.thread.start()

    def _open(self):
        dev = self.c["device"]
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.c.get("width", 640))
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.c.get("height", 480))
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap

    def _loop(self):
        cap, warned = None, False
        while self.running:
            if cap is None or not cap.isOpened():
                cap = self._open()
                if not cap.isOpened():
                    if not warned:
                        self.log(f"camera '{self.name}' ({self.c['device']}) not found; retrying every 2 s")
                        warned = True
                    time.sleep(2)
                    cap = None
                    continue
                self.log(f"camera '{self.name}' open ({self.c['device']})")
                warned = False
            ok, img = cap.read()
            if not ok:
                cap.release()
                cap = None
                continue
            rot = self.c.get("rotate", 0)
            if rot in ROTATE:
                img = cv2.rotate(img, ROTATE[rot])
            self.frame, self.stamp = img, time.time()
        if cap is not None:
            cap.release()


class CameraNode(Node):
    def __init__(self, cams):
        super().__init__("so101_cameras")
        self.cams = {name: Camera(name, c, lambda m: self.get_logger().info(m)) for name, c in cams.items()}
        self.pubs = {name: self.create_publisher(CompressedImage, f"/cameras/{name}/image/compressed", 2)
                     for name in cams}
        self.sent = {}
        for name, c in cams.items():
            self.create_timer(1 / float(c.get("publish_hz", 10)), lambda n=name: self.publish(n))

    def publish(self, name):
        cam = self.cams[name]
        if cam.frame is None or self.sent.get(name) == cam.stamp:
            return
        self.sent[name] = cam.stamp
        ok, jpg = cv2.imencode(".jpg", cam.frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if not ok:
            return
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = name
        msg.format = "jpeg"
        msg.data = jpg.tobytes()
        self.pubs[name].publish(msg)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    a = ap.parse_args()
    cfg = config.load(a.config)
    rclpy.init()
    node = CameraNode(cfg["cameras"])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for c in node.cams.values():
            c.running = False
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
