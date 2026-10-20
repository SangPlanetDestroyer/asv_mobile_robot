#!/usr/bin/env python3

import json
import tkinter as tk
from tkinter import ttk

import numpy as np
import rclpy
from PIL import Image as PilImage
from PIL import ImageTk
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image as ImageMessage
from std_msgs.msg import String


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
        self.photo = None
        self.last_monitoring = "Menunggu data controller..."
        self.last_vision = "Menunggu data kamera..."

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
        self.root.after(10, self._spin_ros)
        self.root.after(100, self._refresh_image)

    def _spin_ros(self):
        if not rclpy.ok():
            return
        rclpy.spin_once(self.node, timeout_sec=0.0)
        self.root.after(10, self._spin_ros)

    def _on_image(self, message):
        channel_counts = {"mono8": 1, "rgb8": 3, "bgr8": 3}
        channel_count = channel_counts.get(message.encoding.lower())
        if channel_count is None:
            self.camera_label.configure(
                text=f"Encoding kamera tidak didukung: {message.encoding}",
                image="",
            )
            return

        expected_size = message.height * message.step
        data = np.frombuffer(message.data, dtype=np.uint8)
        if data.size < expected_size:
            self.camera_label.configure(text="Frame kamera tidak lengkap", image="")
            return
        rows = data[:expected_size].reshape(message.height, message.step)
        pixels = rows[:, : message.width * channel_count]
        if channel_count == 1:
            frame = np.repeat(
                pixels.reshape(message.height, message.width, 1), 3, axis=2
            )
        else:
            frame = pixels.reshape(message.height, message.width, 3)
            if message.encoding.lower() == "bgr8":
                frame = frame[:, :, ::-1]
        self.last_frame = np.ascontiguousarray(frame)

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
            colors = json.loads(message.data).get("colors", {})
        except json.JSONDecodeError:
            self.last_vision = "Data deteksi kamera tidak valid"
        else:
            red_count = len(colors.get("red", []))
            green_count = len(colors.get("green", []))
            blue_count = len(colors.get("blue", []))
            self.last_vision = (
                f"Kandidat bola: merah={red_count}, hijau={green_count}, "
                f"biru={blue_count}"
            )
        self.vision_label.configure(text=self.last_vision)

    def _refresh_image(self):
        if self.last_frame is not None:
            self.photo = ImageTk.PhotoImage(
                frame_to_pil_image(self.last_frame),
                master=self.root,
            )
            self.camera_label.configure(image=self.photo, text="")
        self.root.after(100, self._refresh_image)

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
