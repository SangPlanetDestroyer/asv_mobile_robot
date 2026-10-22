import os
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from asv_rviz_config import prepare_config


def generate_launch_description():
    package_name = "my_robot"
    package_share = Path(get_package_share_directory(package_name))
    urdf_path = package_share / "description" / "urdf" / "robot.urdf"
    world_path = package_share / "worlds" / "asv_field.world"

    robot_description = urdf_path.read_text(encoding="utf-8")
    enable_mission_controller = LaunchConfiguration("enable_mission_controller")
    enable_motion_test = LaunchConfiguration("enable_motion_test")
    gui = LaunchConfiguration("gui")
    field = LaunchConfiguration("field")
    route_guidance = LaunchConfiguration("route_guidance")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_yaw = LaunchConfiguration("spawn_yaw")
    gazebo_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=(
            f"{package_share.parent}:"
            f"{os.environ.get('GZ_SIM_RESOURCE_PATH', '')}"
        ),
    )

    def gz_sim_action(context):
        """Start Gazebo on the world; on the right field the overhead camera moves over it."""
        world = world_path
        if field.perform(context) == "right":
            text = world_path.read_text(encoding="utf-8")
            moved = text.replace("<pose>-15 0 22 0 1.5708 1.5708</pose>", "<pose>15 0 22 0 1.5708 1.5708</pose>")
            world = Path(tempfile.gettempdir()) / "asv_field_right.world"
            world.write_text(moved, encoding="utf-8")
        gui_enabled = gui.perform(context) == "true"
        gz_args = f"-r {world}" if gui_enabled else f"-r -s --headless-rendering {world}"
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
                    )
                ),
                launch_arguments={"gz_args": gz_args}.items(),
            )
        ]

    gz_sim = OpaqueFunction(function=gz_sim_action)

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_asv_mobile_robot",
        output="screen",
        arguments=[
            "-name",
            "asv_mobile_robot",
            "-file",
            str(urdf_path),
            "-x",
            spawn_x,
            "-y",
            spawn_y,
            "-z",
            "0.06",
            "-Y",
            spawn_yaw,
        ],
    )

    controller_params = LaunchConfiguration("controller_params")

    def mission_controller_action(context):
        if enable_mission_controller.perform(context) == "false":
            return []
        parameter_sets = [{"use_sim_time": True}]
        params_file = controller_params.perform(context)
        if params_file:
            parameter_sets.append(params_file)
        spawn_pose = [
            float(spawn_x.perform(context)),
            float(spawn_y.perform(context)),
            float(spawn_yaw.perform(context)),
        ]
        overrides = {"spawn_pose": spawn_pose, "field": field.perform(context)}
        route = route_guidance.perform(context)
        if route:  # empty = leave the controller default (or the params file) alone
            overrides["route_guidance"] = route == "true"
        return [
            Node(
                package=package_name,
                executable="asv_mission_controller",
                name="asv_mission_controller",
                output="screen",
                parameters=[*parameter_sets, overrides],
            )
        ]

    mission_controller = OpaqueFunction(function=mission_controller_action)

    motion_test = Node(
        package=package_name,
        executable="asv_motion_test",
        name="asv_motion_test",
        output="screen",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(enable_motion_test),
    )

    motion_test_gui = Node(
        package=package_name,
        executable="asv_monitor_gui",
        name="asv_monitor_gui",
        output="screen",
        condition=IfCondition(enable_motion_test),
    )

    vision_params = LaunchConfiguration("vision_params")

    def vision_action(context):
        parameter_sets = [{"use_sim_time": True}]
        params_file = vision_params.perform(context)
        if params_file:
            parameter_sets.append(params_file)
        return [
            Node(
                package=package_name,
                executable="asv_vision",
                name="asv_vision",
                output="screen",
                parameters=parameter_sets,
            )
        ]

    vision_node = OpaqueFunction(function=vision_action)

    rviz = LaunchConfiguration("rviz")
    view = LaunchConfiguration("view")
    rviz_config = package_share / "rviz" / "asv.rviz"

    def rviz_action(context):
        """rviz:=true starts the RViz publisher node and RViz with the saved configuration."""
        if rviz.perform(context) != "true":
            return []
        spawn_pose = [
            float(spawn_x.perform(context)),
            float(spawn_y.perform(context)),
            float(spawn_yaw.perform(context)),
        ]
        # the saved configuration for this field, starting in the requested view (top | orbit | follow)
        config = Path(tempfile.gettempdir()) / "asv_rviz_run.rviz"
        config.write_text(
            prepare_config(
                rviz_config.read_text(encoding="utf-8"), field.perform(context), view.perform(context)
            ),
            encoding="utf-8",
        )
        return [
            Node(
                package=package_name,
                executable="asv_rviz_publisher",
                name="asv_rviz_publisher",
                output="screen",
                parameters=[
                    {"use_sim_time": True, "spawn_pose": spawn_pose, "field": field.perform(context)}
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="log",
                arguments=["-d", str(config)],
                parameters=[{"use_sim_time": True}],
            ),
        ]

    rviz_nodes = OpaqueFunction(function=rviz_action)

    bridges = [
        ("clock_bridge", "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"),
        ("cmd_vel_bridge", "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist"),
        ("odom_bridge", "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry"),
        ("tf_bridge", "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose"),
        ("imu_bridge", "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU"),
        (
            "camera_image_bridge",
            "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
        ),
        (
            "camera_info_bridge",
            "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
        ),
        (
            "top_camera_image_bridge",
            "/top_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
        ),
        (
            "world_control_bridge",
            "/world/asv_field/control@ros_gz_interfaces/srv/ControlWorld",
        ),
        (
            "set_entity_pose_bridge",
            "/world/asv_field/set_pose@ros_gz_interfaces/srv/SetEntityPose",
        ),
    ]

    bridge_nodes = [
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name=name,
            output="screen",
            arguments=[bridge],
        )
        for name, bridge in bridges
    ]

    return LaunchDescription(
        [
            DeclareLaunchArgument("field", default_value="left"),
            DeclareLaunchArgument("route_guidance", default_value=""),
            DeclareLaunchArgument(
                "spawn_x",
                default_value=PythonExpression(["'4.47' if '", field, "' == 'right' else '-4.47'"]),
            ),
            DeclareLaunchArgument("spawn_y", default_value="-11.0"),
            DeclareLaunchArgument("spawn_yaw", default_value="1.5708"),
            DeclareLaunchArgument("rviz", default_value="false"),
            DeclareLaunchArgument("view", default_value="top"),
            DeclareLaunchArgument("controller_params", default_value=""),
            DeclareLaunchArgument("vision_params", default_value=""),
            DeclareLaunchArgument("enable_mission_controller", default_value="true"),
            DeclareLaunchArgument("enable_motion_test", default_value="false"),
            DeclareLaunchArgument("gui", default_value="false"),
            gazebo_resource_path,
            gz_sim,
            robot_state_publisher,
            spawn_robot,
            *bridge_nodes,
            vision_node,
            mission_controller,
            rviz_nodes,
            motion_test,
            motion_test_gui,
        ]
    )
