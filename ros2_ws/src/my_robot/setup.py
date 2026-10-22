from glob import glob
import os

from setuptools import setup

package_name = "my_robot"

setup(
    name=package_name,
    version="0.1.0",
    packages=[],
    py_modules=[
        "asv_gate_checkpoint",
        "asv_mission_controller",
        "asv_mission_plan",
        "asv_monitor_gui",
        "asv_motion_test",
        "asv_pair_follower",
        "asv_rviz_publisher",
        "asv_course_markers",
        "asv_dead_reckoning",
        "asv_rviz_config",
        "asv_field_layout",
        "asv_vision",
    ],
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
        (
            os.path.join("share", package_name, "description", "meshes"),
            glob("description/meshes/*"),
        ),
        (
            os.path.join("share", package_name, "description", "urdf"),
            glob("description/urdf/*.urdf"),
        ),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "worlds"), glob("worlds/*.world")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    entry_points={
        "console_scripts": [
            "asv_mission_controller = asv_mission_controller:main",
            "asv_monitor_gui = asv_monitor_gui:main",
            "asv_motion_test = asv_motion_test:main",
            "asv_rviz_publisher = asv_rviz_publisher:main",
            "asv_vision = asv_vision:main",
        ],
    },
    zip_safe=True,
    maintainer="ekonawa",
    maintainer_email="ekonawa@example.com",
    description="ASV mobile robot model and Gazebo Harmonic launch files.",
    license="Apache-2.0",
)
