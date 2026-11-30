from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.launch_context import LaunchContext


def launch_setup(context: LaunchContext, *args, **kwargs):
    # Declare launch arguments
    prefix = LaunchConfiguration("prefix").perform(context)
    # problematique = LaunchConfiguration("problematique").perform(context)  # NOTE: Unused.
    # navigation = LaunchConfiguration("navigation").perform(context)  # NOTE: Unused.

    path_following_node = Node(
        package="racecar_behaviors",
        executable="path_following",
        name="path_following",
        output="screen",
        parameters=[{"max_speed": 1}],
        remappings=[
            ("/cmd_vel", f"/{prefix}/cmd_vel_abtr_5"),
            ("/scan", f"/{prefix}/scan"),
            ("/odom", f"/{prefix}/odom/filtered"),
        ],
    )

    obstacle_detector_node = Node(
        package="racecar_behaviors",
        executable="obstacle_detector",
        name="obstacle_detector",
        output="screen",
        remappings=[
            ("/cmd_vel", f"/{prefix}/cmd_vel_abtr_1"),
            ("/scan", f"/{prefix}/scan"),
        ],
    )
    
    blob_detector_node = Node(
        package="racecar_behaviors",
        executable="blob_detector",
        name="blob_detector",
        output="screen",
        parameters=[{
            "map_frame_id": f"{prefix}/map",
            "frame_id": f"{prefix}/base_footprint",
            "object_frame_id": f"{prefix}/object",
        }],
        remappings=[
            ("/image", f"/{prefix}/camera/image_raw"),
            ("/camera_info", f"/{prefix}/camera/camera_info"),
            ("/scan", f"/{prefix}/scan"),
            ("/object_detected", f"/{prefix}/object_detected"),
        ],
    )

    mission_mode = Node(
        package="racecar_behaviors",
        executable="mission",
        name="mission",
        output="screen",
        parameters=[{"uturn_x": 13.5, "uturn_y": 2.1}],
        remappings=[
            ("/cmd_vel", f"/{prefix}/cmd_vel_abtr_2"),
            ("/scan", f"/{prefix}/scan"),
            ("/object_detected", f"/{prefix}/object_detected"),
        ],
    )

    # Return nodes
    return [
        path_following_node,
        obstacle_detector_node,
        blob_detector_node,
        mission_mode,
    ]


def generate_launch_description():
    # Declare launch arguments
    prefix_arg = DeclareLaunchArgument(
        "prefix", default_value="racecar", description="Namespace"
    )
    problematique_arg = DeclareLaunchArgument(
        "problematique", default_value="false", choices=["true", "false"]
    )  # NOTE: Unused.
    navigation_arg = DeclareLaunchArgument(
        "navigation", default_value="false", choices=["true", "false"]
    )  # NOTE: Unused.
    # uturn_x_arg = DeclareLaunchArgument("uturn_x", default_value="999")  # NOTE: Unused.
    # uturn_y_arg = DeclareLaunchArgument("uturn_y", default_value="999")  # NOTE: Unused.
    # fixed_frame_id_arg = DeclareLaunchArgument("fixed_frame_id", default_value="odom")  # NOTE: Unused.

    # Add nodes to launch description
    return LaunchDescription(
        [
            prefix_arg,
            problematique_arg,
            navigation_arg,
            OpaqueFunction(function=launch_setup),
        ]
    )
