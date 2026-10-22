#!/usr/bin/env python3

import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from asv_mission_plan import photo_info_topic, photo_topic


COLOR_HSV_RANGES = {
    # The red balls sit at hue 0-3 in every lighting. The brown walls are hue 14-15 (sat ~165), so
    # the upper hue must stay clear of them: with 15 the wall behind a green ball leaves a round
    # hole in the mask and Hough reports a phantom red ball exactly where the green ball is.
    "red": [((0, 55, 40), (8, 255, 255)), ((170, 55, 40), (179, 255, 255))],
    "green": [((35, 70, 50), (90, 255, 255))],
    "blue": [((90, 70, 50), (135, 255, 255))],
}
MIN_VISIBLE_CIRCLE_FRACTION = 0.28


def build_color_mask(hsv, color):
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for lower, upper in COLOR_HSV_RANGES[color]:
        mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lower, upper))
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)


def detect_ball_circles(
    mask,
    width,
    height,
    diameter_m,
    horizontal_fov=1.047,
    min_blob_area=120.0,
    max_range_m=5.0,
):
    """Estimate ball circles from complete silhouettes and visible edge arcs."""
    if (
        width <= 0
        or height <= 0
        or diameter_m <= 0.0
        or horizontal_fov <= 0.0
        or max_range_m <= 0.0
    ):
        return []

    focal_length_px = width / (2.0 * math.tan(horizontal_fov / 2.0))
    minimum_radius = max(
        6,
        round(min(width, height) * 0.0125),
        math.ceil(focal_length_px * diameter_m / (2.0 * max_range_m)),
    )
    maximum_radius = max(minimum_radius + 1, round(min(width, height) * 0.45))
    blurred = cv2.GaussianBlur(mask, (9, 9), 2.0)
    edges = cv2.Canny(mask, 40, 120)
    edge_support = cv2.dilate(edges, np.ones((5, 5), dtype=np.uint8))
    hough_circles = cv2.HoughCircles(
        blurred,
        cv2.HOUGH_GRADIENT,
        dp=1.2,
        minDist=max(16, round(min(width, height) * 0.035)),
        param1=100,
        param2=22,
        minRadius=minimum_radius,
        maxRadius=maximum_radius,
    )

    candidates = []
    if hough_circles is not None:
        for center_x, center_y, radius in hough_circles[0]:
            candidate = _make_circle_detection(
                mask,
                width,
                height,
                diameter_m,
                focal_length_px,
                center_x,
                center_y,
                radius,
                source="hough_arc",
                support_mask=edge_support,
            )
            if (
                candidate is not None
                and candidate["visible_fraction"] >= MIN_VISIBLE_CIRCLE_FRACTION
                and candidate["estimated_range_m"] <= max_range_m
            ):
                candidates.append(candidate)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for contour in contours:
        contour_area = cv2.contourArea(contour)
        if contour_area < min_blob_area:
            continue
        perimeter = cv2.arcLength(contour, True)
        if perimeter <= 0.0:
            continue
        circularity = 4.0 * math.pi * contour_area / (perimeter * perimeter)
        x, y, box_width, box_height = cv2.boundingRect(contour)
        aspect_ratio = box_width / max(box_height, 1)
        if circularity < 0.78 or not 0.65 <= aspect_ratio <= 1.55:
            continue
        (center_x, center_y), radius = cv2.minEnclosingCircle(contour)
        if radius < minimum_radius:
            continue
        candidate = _make_circle_detection(
            mask,
            width,
            height,
            diameter_m,
            focal_length_px,
            center_x,
            center_y,
            radius,
            source="contour_circle",
        )
        if candidate is not None and candidate["estimated_range_m"] <= max_range_m:
            candidate["visible_fraction"] = 1.0
            candidate["confidence"] = min(1.0, max(0.0, circularity))
            if not _duplicates_circle(candidate, candidates):
                candidates.append(candidate)

    candidates.sort(key=lambda item: item["pixel_area"], reverse=True)
    return candidates


def detect_boxes(
    mask,
    width,
    height,
    horizontal_fov=1.047,
    box_height_m=0.60,
    min_area_px=900.0,
    min_fill=0.86,
):
    """Find solid rectangular blobs (the blue and green boxes) in a color mask.

    Balls fill about 78% of their bounding box and cropped balls less, a box seen from the
    front or at an angle fills 90% or more, so the fill ratio separates them. The range is the
    depth from the known height of the box: depth = focal * box_height / pixel_height.
    """
    if width <= 0 or height <= 0 or horizontal_fov <= 0.0 or box_height_m <= 0.0:
        return []
    focal_length_px = width / (2.0 * math.tan(horizontal_fov / 2.0))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    boxes = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < min_area_px:
            continue
        x, y, box_width, box_height = cv2.boundingRect(contour)
        if box_width < 20 or box_height < 12:
            continue
        fill = area / float(box_width * box_height)
        if fill < min_fill:
            continue
        center_x = x + box_width / 2.0
        boxes.append(
            {
                "x": round(center_x / width * 2.0 - 1.0, 4),
                "y": round((y + box_height / 2.0) / height * 2.0 - 1.0, 4),
                "bearing_rad": round(math.atan2(center_x - width / 2.0, focal_length_px), 5),
                "bbox": [x, y, box_width, box_height],
                "width_px": box_width,
                "height_px": box_height,
                "pixel_area": round(area, 1),
                "fill": round(fill, 3),
                "estimated_range_m": round(focal_length_px * box_height_m / box_height, 3),
            }
        )
    boxes.sort(key=lambda item: item["pixel_area"], reverse=True)
    return boxes


def _make_circle_detection(
    mask,
    width,
    height,
    diameter_m,
    focal_length_px,
    center_x,
    center_y,
    radius,
    source,
    support_mask=None,
):
    if radius <= 0.0:
        return None
    angles = np.linspace(0.0, 2.0 * math.pi, 72, endpoint=False)
    circle_x = np.rint(center_x + (radius - 1.5) * np.cos(angles)).astype(int)
    circle_y = np.rint(center_y + (radius - 1.5) * np.sin(angles)).astype(int)
    inside = (circle_x >= 0) & (circle_x < width) & (circle_y >= 0) & (circle_y < height)
    visible = np.zeros(len(angles), dtype=bool)
    boundary = mask if support_mask is None else support_mask
    visible[inside] = boundary[circle_y[inside], circle_x[inside]] > 0
    visible_fraction = float(np.mean(visible))
    radius = float(radius)
    center_x = float(center_x)
    center_y = float(center_y)
    circle_area = math.pi * radius * radius
    return {
        "x": round(center_x / width * 2.0 - 1.0, 4),
        "y": round(center_y / height * 2.0 - 1.0, 4),
        "area": round(circle_area / (width * height), 6),
        "pixel_area": round(circle_area, 1),
        "bbox": [round(center_x - radius), round(center_y - radius), round(2 * radius), round(2 * radius)],
        "center_px": [round(center_x, 1), round(center_y, 1)],
        "radius_px": round(radius, 2),
        "diameter_px": round(2 * radius, 2),
        "bearing_rad": round(math.atan2(center_x - width / 2.0, focal_length_px), 5),
        "estimated_range_m": round(focal_length_px * diameter_m / (2.0 * radius), 3),
        "visible_fraction": round(visible_fraction, 3),
        "confidence": round(min(1.0, visible_fraction / 0.75), 3),
        "source": source,
    }


def _duplicates_circle(candidate, existing):
    x1, y1 = candidate["center_px"]
    for item in existing:
        x2, y2 = item["center_px"]
        smaller_radius = min(candidate["radius_px"], item["radius_px"])
        center_distance = math.hypot(x1 - x2, y1 - y2)
        radius_difference = abs(candidate["radius_px"] - item["radius_px"])
        if center_distance < 0.55 * smaller_radius and radius_difference < max(5.0, 0.3 * smaller_radius):
            return True
    return False


DEBUG_COLORS = {"red": (0, 0, 255), "green": (0, 200, 0), "blue": (255, 120, 0)}


def draw_debug_image(image, colors, boxes):
    """Camera frame with every detection drawn on it, for RViz or any image viewer (BGR)."""
    debug = image.copy()
    height, width = debug.shape[:2]
    cv2.line(debug, (width // 2, 0), (width // 2, height - 1), (0, 255, 255), 1)
    for color, detections in colors.items():
        outline = DEBUG_COLORS.get(color, (255, 255, 255))
        for detection in detections:
            x, y, box_width, box_height = detection["bbox"]
            center = (int(x + box_width / 2), int(y + box_height / 2))
            cv2.circle(debug, center, max(int(box_width / 2), 2), outline, 2)
            cv2.putText(debug, f"{color[0].upper()} {detection['estimated_range_m']:.1f}m",
                        (x, max(y - 6, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, outline, 1)
    for color, found in boxes.items():
        outline = DEBUG_COLORS.get(color, (255, 255, 255))
        for box in found:
            x, y, box_width, box_height = box["bbox"]
            cv2.rectangle(debug, (x, y), (x + box_width, y + box_height), outline, 3)
            cv2.putText(debug, f"BOX {color} {box['estimated_range_m']:.1f}m",
                        (x, max(y - 6, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, outline, 2)
    return debug


def annotate_photo(image, label, box):
    """Draw the detected box and the label on a copy of the photo."""
    annotated = image.copy()
    if box is not None:
        x, y, box_width, box_height = box["bbox"]
        cv2.rectangle(annotated, (x, y), (x + box_width, y + box_height), (0, 255, 255), 2)
        cv2.putText(
            annotated,
            f"{box['estimated_range_m']:.2f} m",
            (x, max(y - 8, 14)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 255),
            2,
        )
    cv2.putText(annotated, label, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 3)
    cv2.putText(annotated, label, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1)
    return annotated


class AsvVision(Node):
    def __init__(self):
        super().__init__("asv_vision")
        self.declare_parameter("min_blob_area", 120.0)
        self.declare_parameter("publish_rate_limit", 10.0)
        self.declare_parameter("camera_horizontal_fov", 1.047)
        self.declare_parameter("red_green_ball_diameter_m", 0.70)
        self.declare_parameter("blue_ball_diameter_m", 0.60)
        self.declare_parameter("max_ball_range_m", 5.0)
        self.declare_parameter("box_height_m", 0.60)
        self.declare_parameter("photo_dir", "~/asv_photos")
        self.min_blob_area = float(self.get_parameter("min_blob_area").value)
        self.publish_period = 1.0 / float(self.get_parameter("publish_rate_limit").value)
        self.camera_horizontal_fov = float(self.get_parameter("camera_horizontal_fov").value)
        self.red_green_ball_diameter_m = float(self.get_parameter("red_green_ball_diameter_m").value)
        self.blue_ball_diameter_m = float(self.get_parameter("blue_ball_diameter_m").value)
        self.max_ball_range_m = float(self.get_parameter("max_ball_range_m").value)
        if self.max_ball_range_m <= 0.0:
            raise ValueError("Parameter max_ball_range_m harus lebih besar dari 0")
        self.box_height_m = float(self.get_parameter("box_height_m").value)
        self.photo_dir = os.path.expanduser(str(self.get_parameter("photo_dir").value))
        self.last_publish_time = 0.0
        self.last_image = None
        self.last_boxes = {}
        self.photo_count = 0
        self.photo_image_pubs = {}
        self.photo_info_pubs = {}
        self.debug_pub = self.create_publisher(Image, "/asv/vision/debug_image", 1)

        self.detection_pub = self.create_publisher(String, "/asv/vision/detections", 10)
        self.status_pub = self.create_publisher(String, "/asv/vision/status", 10)
        self.photo_pub = self.create_publisher(String, "/asv/imaging/photo", 10)
        self.create_subscription(Image, "/camera/image_raw", self.image_callback, 10)
        self.create_subscription(String, "/asv/imaging/capture", self.capture_callback, 10)

        self.get_logger().info("ASV vision aktif: deteksi warna merah, hijau, dan biru")

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def image_callback(self, message):
        current_time = self.now()
        if current_time - self.last_publish_time < self.publish_period:
            return

        image = self.image_to_bgr(message)
        if image is None:
            self.publish_status("unsupported_encoding")
            return

        height, width = image.shape[:2]
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        masks = {color: build_color_mask(hsv, color) for color in ("red", "green", "blue")}
        diameters = {
            "red": self.red_green_ball_diameter_m,
            "green": self.red_green_ball_diameter_m,
            "blue": self.blue_ball_diameter_m,
        }
        colors = {
            color: detect_ball_circles(
                masks[color],
                width,
                height,
                diameters[color],
                horizontal_fov=self.camera_horizontal_fov,
                min_blob_area=self.min_blob_area,
                max_range_m=self.max_ball_range_m,
            )
            for color in masks
        }
        boxes = {
            color: detect_boxes(
                masks[color],
                width,
                height,
                horizontal_fov=self.camera_horizontal_fov,
                box_height_m=self.box_height_m,
            )
            for color in ("green", "blue")
        }
        self.last_image = image
        self.last_boxes = boxes
        detections = {
            "stamp": current_time,
            "width": width,
            "height": height,
            "colors": colors,
            "boxes": boxes,
        }

        if self.debug_pub.get_subscription_count() > 0:
            self.debug_pub.publish(self.bgr_to_message(draw_debug_image(image, colors, boxes)))

        output = String()
        output.data = json.dumps(detections, separators=(",", ":"))
        self.detection_pub.publish(output)
        self.publish_status("ok")
        self.last_publish_time = current_time

    def image_to_bgr(self, message):
        channels = {
            "mono8": 1,
            "rgb8": 3,
            "bgr8": 3,
            "rgba8": 4,
            "bgra8": 4,
        }
        channel_count = channels.get(message.encoding.lower())
        if channel_count is None:
            return None

        array = np.frombuffer(message.data, dtype=np.uint8)
        expected_size = message.height * message.step
        if array.size < expected_size:
            return None
        array = array[:expected_size].reshape(message.height, message.step)
        array = array[:, : message.width * channel_count]
        if channel_count == 1:
            return cv2.cvtColor(array.reshape(message.height, message.width), cv2.COLOR_GRAY2BGR)
        image = array.reshape(message.height, message.width, channel_count)
        encoding = message.encoding.lower()
        if encoding == "rgb8":
            return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        if encoding == "rgba8":
            return cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
        if encoding == "bgra8":
            return cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
        return image

    def detect_color(self, hsv, color, width, height, ball_diameter_m):
        return detect_ball_circles(
            build_color_mask(hsv, color),
            width,
            height,
            ball_diameter_m,
            horizontal_fov=self.camera_horizontal_fov,
            min_blob_area=self.min_blob_area,
            max_range_m=self.max_ball_range_m,
        )

    def capture_callback(self, message):
        """Save the latest camera frame as an imaging photo and report where it went."""
        try:
            request = json.loads(message.data)
            label = str(request["label"])
            color = str(request.get("color", ""))
        except (json.JSONDecodeError, KeyError, TypeError):
            self.get_logger().warning("Perintah foto tidak valid")
            return
        if self.last_image is None:
            self.publish_photo({"label": label, "color": color, "path": None, "error": "no_image"})
            return
        os.makedirs(self.photo_dir, exist_ok=True)
        self.photo_count += 1
        base = f"{self.photo_count:02d}_{label}"
        raw_path = os.path.join(self.photo_dir, f"{base}_raw.png")
        path = os.path.join(self.photo_dir, f"{base}.png")
        image = self.last_image.copy()
        cv2.imwrite(raw_path, image)
        box = (self.last_boxes.get(color) or [None])[0]
        annotated = annotate_photo(image, label, box)
        cv2.imwrite(path, annotated)
        record = {
            "label": label,
            "color": color,
            "path": path,
            "raw_path": raw_path,
            "box_visible": box is not None,
            "box": box,
            "wall_time": time.time(),
        }
        with open(os.path.join(self.photo_dir, "index.jsonl"), "a") as handle:
            handle.write(json.dumps(record) + "\n")
        self.publish_photo_image(label, annotated, record)
        self.publish_photo(record)
        self.get_logger().info(f"Foto {label}: {path} (box terlihat: {box is not None})")

    def bgr_to_message(self, image):
        message = Image()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "camera_link"
        message.height, message.width = image.shape[:2]
        message.encoding = "bgr8"
        message.is_bigendian = 0
        message.step = message.width * 3
        message.data = image.tobytes()
        return message

    def publish_photo_image(self, label, image, record=None):
        """Publish the annotated photo so a monitor on another machine does not need the file.

        Transient-local keeps the last photo and its record per label for a monitor that starts
        later.
        """
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        publisher = self.photo_image_pubs.get(label)
        if publisher is None:
            publisher = self.create_publisher(Image, photo_topic(label), qos)
            self.photo_image_pubs[label] = publisher
        if record is not None:
            info_publisher = self.photo_info_pubs.get(label)
            if info_publisher is None:
                info_publisher = self.create_publisher(String, photo_info_topic(label), qos)
                self.photo_info_pubs[label] = info_publisher
            info = String()
            info.data = json.dumps(record, separators=(",", ":"))
            info_publisher.publish(info)
        publisher.publish(self.bgr_to_message(image))

    def publish_photo(self, record):
        output = String()
        output.data = json.dumps(record, separators=(",", ":"))
        self.photo_pub.publish(output)

    def publish_status(self, status):
        message = String()
        message.data = status
        self.status_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = AsvVision()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()