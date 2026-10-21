#!/usr/bin/env python3

import json
import math
import time
import tkinter as tk
from tkinter import ttk

import numpy as np
import rclpy
from PIL import Image as PilImage
from PIL import ImageDraw
from PIL import ImageTk
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image as ImageMessage
from std_msgs.msg import String

from asv_mission_plan import IMAGING_TARGETS, photo_info_topic, photo_topic

COLOR_NAMES = {"blue": "biru", "green": "hijau"}
IMAGING_NAMES = {"blue": "bawah permukaan", "green": "permukaan"}
THUMBNAIL_SIZE = (316, 237)


def box_sections():
    """The two photo sections in the order the robot visits the boxes (blue, then green)."""
    return [
        {
            "id": target["id"],
            "label": target["label"],
            "color": target["color"],
            "topic": photo_topic(target["label"]),
            "info_topic": photo_info_topic(target["label"]),
            "title": (
                f"{target['id']}  Box {COLOR_NAMES[target['color']]} "
                f"({IMAGING_NAMES[target['color']]})"
            ),
        }
        for target in IMAGING_TARGETS
    ]


def message_to_rgb(message):
    """ROS image message -> RGB uint8 array. Raises ValueError with a message for the GUI."""
    channel_counts = {"mono8": 1, "rgb8": 3, "bgr8": 3}
    channel_count = channel_counts.get(message.encoding.lower())
    if channel_count is None:
        raise ValueError(f"Encoding kamera tidak didukung: {message.encoding}")
    expected_size = message.height * message.step
    data = np.frombuffer(message.data, dtype=np.uint8)
    if data.size < expected_size:
        raise ValueError("Frame kamera tidak lengkap")
    rows = data[:expected_size].reshape(message.height, message.step)
    pixels = rows[:, : message.width * channel_count]
    if channel_count == 1:
        frame = np.repeat(pixels.reshape(message.height, message.width, 1), 3, axis=2)
    else:
        frame = pixels.reshape(message.height, message.width, 3)
        if message.encoding.lower() == "bgr8":
            frame = frame[:, :, ::-1]
    return np.ascontiguousarray(frame)


def fit_image(image, size=THUMBNAIL_SIZE):
    """Scale a PIL image down to fit `size`, keeping the aspect ratio."""
    fitted = image.copy()
    fitted.thumbnail(size)
    return fitted


def photo_caption(section, record):
    """One line under a photo: when, whether the box was in view, and how far away."""
    if not record:
        return f"{section['id']}: menunggu foto..."
    stamp = record.get("wall_time")
    when = time.strftime("%H:%M:%S", time.localtime(stamp)) if stamp else "-"
    visible = "ya" if record.get("box_visible") else "tidak"
    box = record.get("box") or {}
    distance = box.get("estimated_range_m")
    distance_text = f" | jarak {distance:.2f} m" if isinstance(distance, (int, float)) else ""
    return f"{section['id']} | {when} | box terlihat: {visible}{distance_text}"


def frame_to_pil_image(frame):
    return PilImage.fromarray(frame)


class AsvMonitorGui:
    def __init__(self):
        rclpy.init()
        self.node = Node("asv_monitor_gui")
        self.root = tk.Tk()
        self.root.title("ASV Robot Monitor")
        self.root.protocol("WM_DELETE_WINDOW", self.close)

        self.last_frame = None
        self.last_detections = {}
        self.gate_debug = {}
        self.photo = None
        self.last_monitoring = "Menunggu data controller..."
        self.last_vision = "Menunggu data kamera..."
        self.box_sections = box_sections()
        self.box_frames = {}
        self.box_records = {}
        self.box_dirty = set()
        self.box_widgets = {}

        container = ttk.Frame(self.root, padding=10)
        container.grid(sticky="nsew")
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
        container.columnconfigure(0, weight=1)

        self.camera_label = ttk.Label(
            container, text="Menunggu frame /camera/image_raw", anchor="center"
        )
        self.camera_label.grid(row=0, column=0, sticky="nsew")
        self.pose_label = ttk.Label(container, text="Odometri: menunggu...")
        self.pose_label.grid(row=1, column=0, sticky="w", pady=(8, 0))
        self.mission_label = ttk.Label(
            container, text=self.last_monitoring, wraplength=900
        )
        self.mission_label.grid(row=2, column=0, sticky="w", pady=(4, 0))
        self.vision_label = ttk.Label(container, text=self.last_vision)
        self.vision_label.grid(row=3, column=0, sticky="w", pady=(4, 0))
        self.gate_label = ttk.Label(
            container, text="FSM gate: menunggu data", wraplength=900
        )
        self.gate_label.grid(row=4, column=0, sticky="w", pady=(4, 0))

        photos = ttk.Frame(container)
        photos.grid(row=5, column=0, sticky="ew", pady=(10, 0))
        for column, section in enumerate(self.box_sections):
            photos.columnconfigure(column, weight=1, uniform="photos")
            frame = ttk.LabelFrame(photos, text=section["title"], padding=6)
            frame.grid(row=0, column=column, sticky="nsew", padx=(0 if column == 0 else 6, 0))
            image_label = ttk.Label(
                frame,
                text="Belum ada foto",
                anchor="center",
                width=THUMBNAIL_SIZE[0] // 8,
            )
            image_label.grid(row=0, column=0, sticky="nsew")
            caption_label = ttk.Label(frame, text=photo_caption(section, None), wraplength=330)
            caption_label.grid(row=1, column=0, sticky="w", pady=(4, 0))
            self.box_widgets[section["label"]] = {
                "image": image_label,
                "caption": caption_label,
            }

        self.node.create_subscription(
            ImageMessage, "/camera/image_raw", self._on_image, 1
        )
        self.node.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.node.create_subscription(
            String, "/asv/monitoring", self._on_monitoring, 10
        )
        self.node.create_subscription(
            String, "/asv/vision/detections", self._on_vision, 10
        )
        self.node.create_subscription(
            String, "/asv/gate_debug", self._on_gate_debug, 10
        )
        # The vision node keeps the last photo of each box (transient local), so a monitor that
        # is opened after the photos were taken still shows them.
        photo_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        for section in self.box_sections:
            self.node.create_subscription(
                ImageMessage,
                section["topic"],
                lambda message, label=section["label"]: self._on_box_photo(label, message),
                photo_qos,
            )
            self.node.create_subscription(
                String,
                section["info_topic"],
                self._on_photo_record,
                photo_qos,
            )
        self.root.after(10, self._spin_ros)
        self.root.after(100, self._refresh_image)
        self.root.after(200, self._refresh_box_photos)

    def _spin_ros(self):
        if not rclpy.ok():
            return
        rclpy.spin_once(self.node, timeout_sec=0.0)
        self.root.after(10, self._spin_ros)

    def _on_image(self, message):
        try:
            self.last_frame = message_to_rgb(message)
        except ValueError as error:
            self.camera_label.configure(text=str(error), image="")

    def _on_box_photo(self, label, message):
        try:
            self.box_frames[label] = message_to_rgb(message)
        except ValueError as error:
            self.box_widgets[label]["image"].configure(text=str(error), image="")
            return
        self.box_dirty.add(label)

    def _on_photo_record(self, message):
        try:
            record = json.loads(message.data)
        except json.JSONDecodeError:
            return
        label = record.get("label")
        section = next((s for s in self.box_sections if s["label"] == label), None)
        if section is None:
            return
        self.box_records[label] = record
        self.box_widgets[label]["caption"].configure(text=photo_caption(section, record))

    def _on_odom(self, message):
        position = message.pose.pose.position
        self.pose_label.configure(
            text=(
                f"Odometri: x={position.x:.2f} m, y={position.y:.2f} m, "
                f"z={position.z:.2f} m"
            )
        )

    def _on_monitoring(self, message):
        self.last_monitoring = message.data
        self.mission_label.configure(text=f"Misi: {message.data}")

    def _on_vision(self, message):
        try:
            self.last_detections = json.loads(message.data).get("colors", {})
        except json.JSONDecodeError:
            self.last_vision = "Data deteksi kamera tidak valid"
        else:
            red_count = len(self.last_detections.get("red", []))
            green_count = len(self.last_detections.get("green", []))
            blue_count = len(self.last_detections.get("blue", []))
            self.last_vision = (
                f"Kandidat bola: merah={red_count}, hijau={green_count}, "
                f"biru={blue_count}"
            )
        self.vision_label.configure(text=self.last_vision)

    def _on_gate_debug(self, message):
        try:
            self.gate_debug = json.loads(message.data)
        except json.JSONDecodeError:
            self.gate_label.configure(text="FSM gate: data debug tidak valid")
            return

        gate = self.gate_debug.get("gate")
        if gate is None:
            self.gate_label.configure(text="FSM gate: semua checkpoint selesai")
            return
        observed = self.gate_debug.get("observed_pair")
        observed_text = "tidak ada pasangan cocok"
        if observed:
            inferred_color = observed.get("inferred_color")
            inferred_text = (
                "" if inferred_color is None else f" (perkiraan {inferred_color})"
            )
            observed_text = (
                f"estimasi merah=({observed['red'][0]:.1f}, {observed['red'][1]:.1f}), "
                f"hijau=({observed['green'][0]:.1f}, {observed['green'][1]:.1f})"
                f"{inferred_text}"
            )
        self.gate_label.configure(
            text=(
                f"{gate['id']} {self.gate_debug['state']} | "
                f"ref merah={tuple(round(v, 2) for v in gate['red'])}, "
                f"hijau={tuple(round(v, 2) for v in gate['green'])} | "
                f"titik tengah=({gate['center'][0]:.2f}, "
                f"{gate['center'][1]:.2f}) | "
                f"{observed_text}"
            )
        )

    def _annotate_frame(self, frame):
        image = frame_to_pil_image(frame)
        draw = ImageDraw.Draw(image)
        image_width, image_height = image.size
        center_x = image_width // 2
        draw.line(
            (center_x, 0, center_x, image_height - 1),
            fill=(255, 255, 0),
            width=2,
        )
        draw.text((center_x + 4, 4), "TENGAH | MERAH KIRI - HIJAU KANAN", fill=(255, 255, 0))
        colors = {
            "red": (255, 55, 55),
            "green": (30, 230, 70),
            "blue": (50, 130, 255),
        }
        for color_name, detections in self.last_detections.items():
            for detection in detections:
                bbox = detection.get("bbox")
                if not isinstance(bbox, list) or len(bbox) != 4:
                    continue
                x, y, width, height = (int(value) for value in bbox)
                outline = colors.get(color_name, (255, 255, 255))
                draw.ellipse(
                    (x, y, x + width, y + height),
                    outline=outline,
                    width=2,
                )
                label = (
                    f"{color_name.upper()} candidate "
                    f"{detection.get('estimated_range_m', '?')}m"
                )
                draw.text((x, max(0, y - 14)), label, fill=outline)

        gate = self.gate_debug.get("gate")
        robot = self.gate_debug.get("robot_position")
        heading = self.gate_debug.get("robot_heading")
        if gate and robot and heading is not None:
            focal_length = image_width / (2.0 * math.tan(1.047 / 2.0))
            midpoint = gate.get("center")
            if isinstance(midpoint, (list, tuple)) and len(midpoint) == 2:
                midpoint_bearing = math.atan2(
                    math.sin(
                        heading
                        - math.atan2(
                            midpoint[1] - robot[1],
                            midpoint[0] - robot[0],
                        )
                    ),
                    math.cos(
                        heading
                        - math.atan2(
                            midpoint[1] - robot[1],
                            midpoint[0] - robot[0],
                        )
                    ),
                )
                if abs(midpoint_bearing) <= 1.047 / 2.0:
                    midpoint_x = int(
                        image_width / 2.0
                        + focal_length * math.tan(midpoint_bearing)
                    )
                    draw.line(
                        (
                            image_width // 2,
                            image_height - 1,
                            midpoint_x,
                            image_height // 2,
                        ),
                        fill=(255, 255, 0),
                        width=3,
                    )
                    draw.ellipse(
                        (
                            midpoint_x - 7,
                            image_height // 2 - 7,
                            midpoint_x + 7,
                            image_height // 2 + 7,
                        ),
                        fill=(255, 255, 0),
                        outline=(0, 0, 0),
                        width=2,
                    )
                    draw.text(
                        (midpoint_x + 9, image_height // 2 - 8),
                        f"MIDPOINT ({midpoint[0]:.2f}, {midpoint[1]:.2f})",
                        fill=(255, 255, 0),
                    )

            for color_name in ("red", "green"):
                target_x, target_y = gate[color_name]
                world_bearing = math.atan2(target_y - robot[1], target_x - robot[0])
                camera_bearing = math.atan2(
                    math.sin(heading - world_bearing),
                    math.cos(heading - world_bearing),
                )
                if abs(camera_bearing) > 1.047 / 2.0:
                    continue
                pixel_x = image_width / 2.0 + focal_length * math.tan(camera_bearing)
                marker_color = colors[color_name]
                marker_x = int(pixel_x)
                draw.polygon(
                    (
                        (marker_x, 4),
                        (marker_x - 7, 18),
                        (marker_x + 7, 18),
                    ),
                    fill=marker_color,
                )
                draw.text(
                    (marker_x + 8, 4),
                    f"REF {color_name[0].upper()}",
                    fill=marker_color,
                )

        observed_pair = self.gate_debug.get("observed_pair")
        if observed_pair:
            for color_name in ("red", "green"):
                center_px = observed_pair.get(f"{color_name}_center_px")
                if not isinstance(center_px, (list, tuple)) or len(center_px) != 2:
                    continue
                ball_x, ball_y = (int(value) for value in center_px)
                color = colors[color_name]
                draw.ellipse(
                    (ball_x - 9, ball_y - 9, ball_x + 9, ball_y + 9),
                    outline=(255, 255, 0),
                    width=3,
                )
                draw.text(
                    (ball_x + 11, max(0, ball_y - 9)),
                    f"DETECTED BALL: {color_name.upper()}",
                    fill=(255, 255, 0),
                )

        if gate:
            overlay = f"{gate['id']} {self.gate_debug.get('state', '')}"
            draw.rectangle((4, image.size[1] - 24, 240, image.size[1] - 4), fill="black")
            draw.text((8, image.size[1] - 22), overlay, fill="white")
        return image

    def _refresh_image(self):
        if self.last_frame is not None:
            self.photo = ImageTk.PhotoImage(
                self._annotate_frame(self.last_frame),
                master=self.root,
            )
            self.camera_label.configure(image=self.photo, text="")
        self.root.after(100, self._refresh_image)

    def _refresh_box_photos(self):
        for label in list(self.box_dirty):
            frame = self.box_frames.get(label)
            if frame is None:
                continue
            photo = ImageTk.PhotoImage(
                fit_image(frame_to_pil_image(frame)), master=self.root
            )
            widgets = self.box_widgets[label]
            widgets["image"].configure(image=photo, text="")
            widgets["photo"] = photo  # keep a reference or Tk drops the image
            self.box_dirty.discard(label)
        self.root.after(200, self._refresh_box_photos)

    def close(self):
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def main():
    gui = AsvMonitorGui()
    try:
        gui.run()
    finally:
        if rclpy.ok():
            gui.node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
