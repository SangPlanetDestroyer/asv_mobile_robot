#!/usr/bin/env python3
"""Records ground truth, commands, vision and the overhead camera of a simulation run.

Runs inside the ROS container next to the simulation. Output goes to --out:
  trajectory.csv   20 Hz ground-truth pose, commands and controller status
  detections.jsonl compact vision output (replayable offline)
  top.mp4          overhead video with trail, gates and controller mode
  top_final.png    last overhead frame with the whole trail
  top_calib.png    first overhead frame with world ball positions drawn (mapping check)
  robot_cam/*.png  periodic robot camera frames
  meta.json        run settings and real-time factor
"""

import argparse
import csv
import json
import math
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode

sys.path.insert(0, str(Path(__file__).resolve().parent))
import field  # noqa: E402

ROBOT_NAME = "asv_mobile_robot"
SAMPLE_PERIOD = 0.05
CSV_COLUMNS = [
    "t", "x", "y", "yaw", "cmd_v", "cmd_w", "mode", "pair_error", "mission_state",
    "gate_event", "n_red", "n_green", "vision_age",
]


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def image_to_bgr(message):
    array = np.frombuffer(message.data, dtype=np.uint8)
    array = array[: message.height * message.step].reshape(message.height, message.step)
    array = array[:, : message.width * 3].reshape(message.height, message.width, 3)
    return cv2.cvtColor(array, cv2.COLOR_RGB2BGR) if message.encoding == "rgb8" else array.copy()


class Recorder(Node):
    def __init__(self, out_dir, duration, stop_on_finish):
        super().__init__("sim_lab_recorder", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)
        ])
        self.out = Path(out_dir)
        (self.out / "robot_cam").mkdir(parents=True, exist_ok=True)
        self.duration = duration
        self.stop_on_finish = stop_on_finish
        self.gates = field.load_gates()
        self.balls = field.load_balls()

        self.pose = None
        self.cmd = (0.0, 0.0)
        self.status = {}
        self.detections = {"red": 0, "green": 0}
        self.last_vision_time = None
        self.start_time = None
        self.start_wall = None
        self.done = False
        self.finished_reason = "duration"
        self.trail = []
        self.top_frames = 0
        self.last_robot_cam = -1e9
        self.writer = None
        self.first_top = None
        self.last_top = None
        self.rows = 0
        self.camera_stamps = []

        self.csv_file = open(self.out / "trajectory.csv", "w", newline="")
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(CSV_COLUMNS)
        self.det_file = open(self.out / "detections.jsonl", "w")

        # Ground truth comes straight from Gazebo; the ROS bridge for Pose_V returns empty frames.
        self.gz_node = GzNode()
        self.gz_node.subscribe(Pose_V, "/world/asv_field/dynamic_pose/info", self.pose_cb)
        self.create_subscription(Twist, "/cmd_vel", self.cmd_cb, 10)
        self.create_subscription(String, "/asv/monitoring", self.status_cb, 10)
        self.create_subscription(String, "/asv/vision/detections", self.vision_cb, 10)
        self.create_subscription(Image, "/top_camera/image_raw", self.top_cb, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/image_raw", self.camera_cb, qos_profile_sensor_data)
        self.create_timer(SAMPLE_PERIOD, self.sample)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    # ---- subscriptions -------------------------------------------------
    def pose_cb(self, message):
        for pose in message.pose:
            if pose.name == ROBOT_NAME:
                self.pose = (pose.position.x, pose.position.y, yaw_from_quaternion(pose.orientation))

    def cmd_cb(self, message):
        self.cmd = (message.linear.x, message.angular.z)

    def status_cb(self, message):
        self.status = dict(
            item.split("=", 1) for item in message.data.split(";") if "=" in item
        )

    def vision_cb(self, message):
        try:
            payload = json.loads(message.data)
        except json.JSONDecodeError:
            return
        now = self.now()
        self.last_vision_time = now
        colors = payload.get("colors", {})
        self.detections = {c: len(colors.get(c, [])) for c in ("red", "green")}
        compact = {
            color: [
                [round(d["bearing_rad"], 4), d["estimated_range_m"], d.get("diameter_px")]
                for d in colors.get(color, [])
            ]
            for color in ("red", "green")
        }
        self.det_file.write(json.dumps({"t": round(now, 3), **compact}) + "\n")

    def camera_cb(self, message):
        now = self.now()
        self.camera_stamps.append(now)
        if now - self.last_robot_cam >= 2.0 and self.pose is not None:
            self.last_robot_cam = now
            image = image_to_bgr(message)
            label = f"t={now - (self.start_time or now):6.1f}s mode={self.status.get('follow_mode', '?')}"
            cv2.putText(image, label, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 2)
            cv2.imwrite(str(self.out / "robot_cam" / f"cam_{now - (self.start_time or now):06.1f}.png"), image)

    def top_cb(self, message):
        if self.start_time is None:
            return
        image = image_to_bgr(message)
        if self.first_top is None:
            self.first_top = image.copy()
            calib = image.copy()
            for color, bgr in (("red", (0, 0, 255)), ("green", (0, 160, 0))):
                for x, y in self.balls[color]:
                    u, v = field.top_camera_pixel(x, y, z=field.BALL_RADIUS)
                    cv2.circle(calib, (int(u), int(v)), 16, (255, 255, 0), 1)
            cv2.imwrite(str(self.out / "top_calib.png"), calib)
        frame = self.draw_overlay(image)
        self.last_top = frame
        if self.writer is None:
            height, width = frame.shape[:2]
            self.writer = cv2.VideoWriter(
                str(self.out / "top.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 8.0, (width, height)
            )
        self.writer.write(frame)
        self.top_frames += 1

    # ---- overlay -------------------------------------------------------
    def draw_overlay(self, image):
        frame = image.copy()
        for gate in self.gates:
            cu, cv_ = field.top_camera_pixel(*gate["center"])
            cv2.putText(frame, gate["id"], (int(cu) - 14, int(cv_) - 26),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (80, 80, 80), 1)
            cv2.circle(frame, (int(cu), int(cv_)), 3, (255, 0, 255), -1)
        points = [field.top_camera_pixel(x, y) for x, y in self.trail]
        for first, second in zip(points, points[1:]):
            cv2.line(frame, (int(first[0]), int(first[1])), (int(second[0]), int(second[1])), (255, 120, 0), 2)
        if self.pose is not None:
            u, v = field.top_camera_pixel(self.pose[0], self.pose[1])
            tip = field.top_camera_pixel(
                self.pose[0] + 0.5 * math.cos(self.pose[2]), self.pose[1] + 0.5 * math.sin(self.pose[2])
            )
            cv2.circle(frame, (int(u), int(v)), 7, (0, 200, 255), 2)
            cv2.line(frame, (int(u), int(v)), (int(tip[0]), int(tip[1])), (0, 200, 255), 2)
        elapsed = self.now() - self.start_time
        lines = [
            f"t={elapsed:6.1f}s  mode={self.status.get('follow_mode', '?')}  state={self.status.get('state', '?')}",
            f"cmd v={self.cmd[0]:+.2f} w={self.cmd[1]:+.2f}  pair_err={self.status.get('pair_error', '?')}",
        ]
        for index, text in enumerate(lines):
            cv2.putText(frame, text, (10, 24 + 22 * index), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)
        return frame

    # ---- sampling ------------------------------------------------------
    def sample(self):
        if self.pose is None:
            return
        now = self.now()
        if self.start_time is None:
            self.start_time = now
            self.start_wall = time.time()
        elapsed = now - self.start_time
        age = -1.0 if self.last_vision_time is None else now - self.last_vision_time
        x, y, yaw = self.pose
        self.trail.append((x, y))
        self.csv.writerow([
            f"{elapsed:.3f}", f"{x:.4f}", f"{y:.4f}", f"{yaw:.4f}",
            f"{self.cmd[0]:.3f}", f"{self.cmd[1]:.3f}",
            self.status.get("follow_mode", ""), self.status.get("pair_error", ""),
            self.status.get("state", ""), self.status.get("gate_event", ""),
            self.detections["red"], self.detections["green"], f"{age:.3f}",
        ])
        self.rows += 1
        if self.rows % 100 == 0:
            self.csv_file.flush()
            self.det_file.flush()
        if self.stop_on_finish and self.status.get("state") in ("FINISHED", "FAIL_SAFE"):
            self.finished_reason = self.status["state"]
            self.done = True
        if elapsed >= self.duration:
            self.done = True

    def close(self):
        self.csv_file.close()
        self.det_file.close()
        if self.writer is not None:
            self.writer.release()
        if self.last_top is not None:
            cv2.imwrite(str(self.out / "top_final.png"), self.last_top)
        wall = time.time() - self.start_wall if self.start_wall else 0.0
        sim = self.now() - self.start_time if self.start_time else 0.0
        stamps = self.camera_stamps
        camera_hz = (len(stamps) - 1) / (stamps[-1] - stamps[0]) if len(stamps) > 1 else 0.0
        (self.out / "meta.json").write_text(json.dumps({
            "sim_seconds": round(sim, 2),
            "wall_seconds": round(wall, 2),
            "real_time_factor": round(sim / wall, 3) if wall else None,
            "robot_camera_hz_sim": round(camera_hz, 2),
            "top_frames": self.top_frames,
            "stop_reason": self.finished_reason,
        }, indent=2))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", required=True)
    parser.add_argument("--duration", type=float, default=120.0, help="simulated seconds")
    parser.add_argument("--stop-on-finish", action="store_true")
    parser.add_argument("--startup-timeout", type=float, default=120.0, help="wall seconds to wait for the first pose")
    args = parser.parse_args()

    rclpy.init()
    node = Recorder(args.out, args.duration, args.stop_on_finish)
    began = time.time()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.start_time is None and time.time() - began > args.startup_timeout:
                node.finished_reason = "no_pose_data"
                break
    except KeyboardInterrupt:
        node.finished_reason = "interrupted"
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
    sys.stdout.flush()
    os._exit(0)  # gz transport teardown segfaults otherwise, after all files are written
