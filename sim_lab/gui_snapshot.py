#!/usr/bin/env python3
"""Render the real monitor GUI under a virtual display and save a screenshot.

  gui_snapshot.py publisher RUN_DIR [seconds]   publish the photos and a camera frame of a run
  gui_snapshot.py capture OUT.png [seconds]     open the GUI, wait, save the window as a PNG

Run both inside the lab container with DISPLAY pointing at Xvfb (see lab.sh gui-snapshot).
"""

import json
import os
import sys
import time
from pathlib import Path

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "ros2_ws" / "src" / "my_robot"))
from asv_mission_plan import photo_info_topic, photo_topic  # noqa: E402


def image_message(bgr, encoding="bgr8"):
    message = Image()
    message.height, message.width = bgr.shape[:2]
    message.encoding = encoding
    message.step = message.width * 3
    message.data = bgr.tobytes()
    return message


def publisher(run_dir, seconds):
    run = Path(run_dir)
    records = [json.loads(line) for line in (run / "photos" / "index.jsonl").read_text().splitlines()]
    rclpy.init()
    node = Node("gui_snapshot_publisher")
    latched = QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE
    )
    photo_pubs = {}
    info_pubs = {}
    camera_pub = node.create_publisher(Image, "/camera/image_raw", 1)
    monitor_pub = node.create_publisher(String, "/asv/monitoring", 10)
    frames = sorted((run / "robot_cam").glob("cam_*.png"))
    camera = cv2.imread(str(frames[len(frames) // 2])) if frames else None

    def send_photos():
        for record in records:
            path = record.get("path")
            if not path or not os.path.exists(path):
                continue
            pub = photo_pubs.setdefault(
                record["label"], node.create_publisher(Image, photo_topic(record["label"]), latched)
            )
            pub.publish(image_message(cv2.imread(path)))
            info = info_pubs.setdefault(
                record["label"],
                node.create_publisher(String, photo_info_topic(record["label"]), latched),
            )
            message = String()
            message.data = json.dumps(record)
            info.publish(message)

    send_photos()
    end = time.time() + seconds
    while time.time() < end and rclpy.ok():
        if camera is not None:
            camera_pub.publish(image_message(cv2.cvtColor(camera, cv2.COLOR_BGR2RGB), "rgb8"))
        text = String()
        text.data = "state=FINISHED;x=-5.920;y=-12.830;heading=0.020;follow_mode=SEARCH;mission_step=G13:final"
        monitor_pub.publish(text)
        rclpy.spin_once(node, timeout_sec=0.2)
    rclpy.shutdown()


def capture(out, seconds):
    from PIL import ImageGrab

    from asv_monitor_gui import AsvMonitorGui

    gui = AsvMonitorGui()
    end = time.time() + seconds
    while time.time() < end:
        gui.root.update()
        time.sleep(0.02)
    gui.root.update_idletasks()
    gui.root.update()
    x, y = gui.root.winfo_rootx(), gui.root.winfo_rooty()
    width, height = gui.root.winfo_width(), gui.root.winfo_height()
    ImageGrab.grab(xdisplay=os.environ["DISPLAY"]).crop((x, y, x + width, y + height)).save(out)
    print(f"saved {out} ({width}x{height})")
    gui.close()


if __name__ == "__main__":
    mode = sys.argv[1]
    if mode == "publisher":
        publisher(sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 20.0)
    elif mode == "capture":
        capture(sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 6.0)
    else:
        raise SystemExit(__doc__)
