import math
import unittest

from visualization_msgs.msg import Marker

from asv_rviz_publisher import MARKER_TYPES, odom_to_field, spec_to_marker
from asv_mission_plan import yaw_to_quaternion
from asv_course_markers import course_marker_specs


class RvizPublisherTests(unittest.TestCase):
    def test_yaw_to_quaternion_is_a_rotation_about_the_vertical_axis(self):
        self.assertEqual(yaw_to_quaternion(0.0), (0.0, 0.0, 0.0, 1.0))
        x, y, z, w = yaw_to_quaternion(math.pi / 2.0)
        self.assertAlmostEqual(z, math.sqrt(0.5))
        self.assertAlmostEqual(w, math.sqrt(0.5))
        self.assertEqual((x, y), (0.0, 0.0))

    def test_odom_maps_into_the_field_frame_like_the_controller(self):
        spawn = (-4.47, -11.0, math.pi / 2.0)
        origin = (3.0, 2.0, 0.4)  # the first odometry message
        x, y, yaw = odom_to_field(spawn, origin, 3.0, 2.0, 0.4)
        self.assertAlmostEqual(x, -4.47)
        self.assertAlmostEqual(y, -11.0)
        self.assertAlmostEqual(yaw, math.pi / 2.0)
        # 2 m straight ahead in the odometry frame is 2 m along the spawn heading (+y)
        x, y, yaw = odom_to_field(spawn, origin, 5.0, 2.0, 0.4)
        self.assertAlmostEqual(x, -4.47)
        self.assertAlmostEqual(y, -9.0)

    def test_every_course_spec_becomes_a_marker_of_the_right_type_in_the_field_frame(self):
        for spec in course_marker_specs():
            marker = spec_to_marker(spec, Marker().header.stamp)
            self.assertEqual(marker.header.frame_id, "field")
            self.assertEqual(marker.type, MARKER_TYPES[spec["type"]])
            self.assertEqual(marker.action, Marker.ADD)
            self.assertEqual((marker.ns, marker.id), (spec["ns"], spec["id"]))
            if spec["type"] == "text":
                self.assertEqual(marker.text, spec["text"])
            if spec["type"] == "arrow":
                self.assertEqual(len(marker.points), 2)

    def test_sphere_marker_carries_position_size_and_color(self):
        spec = {"ns": "t", "id": 1, "type": "sphere", "position": (1.0, 2.0, 0.36),
                "scale": (0.7, 0.7, 0.7), "color": (0.9, 0.1, 0.08, 1.0)}
        marker = spec_to_marker(spec, Marker().header.stamp)
        self.assertEqual((marker.pose.position.x, marker.pose.position.y), (1.0, 2.0))
        self.assertAlmostEqual(marker.scale.x, 0.7)
        self.assertAlmostEqual(marker.color.r, 0.9, places=5)


if __name__ == "__main__":
    unittest.main()
