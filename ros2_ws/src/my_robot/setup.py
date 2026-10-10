from glob import glob
import os

from setuptools import setup

package_name = "my_robot"

setup(
    name=package_name,
    version="0.1.0",
    packages=["asv_rl"],
    py_modules=["asv_mission_controller", "asv_vision", "asv_rl_core"],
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
        (
            os.path.join("share", package_name, "rl"),
            glob("rl/*.md") + glob("rl/*.txt"),
        ),
    ],
    install_requires=["setuptools"],
    entry_points={
        "console_scripts": [
            "asv_mission_controller = asv_mission_controller:main",
            "asv_vision = asv_vision:main",
        ],
    },
    zip_safe=True,
    maintainer="ekonawa",
    maintainer_email="ekonawa@example.com",
    description="ASV mobile robot model and Gazebo Harmonic launch files.",
    license="Apache-2.0",
)
