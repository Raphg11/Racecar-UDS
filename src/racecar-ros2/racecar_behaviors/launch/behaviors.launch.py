import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.launch_context import LaunchContext


def launch_setup(context: LaunchContext, *args, **kwargs):
    # Declare launch arguments
    prefix = LaunchConfiguration("prefix").perform(context)
    min_area = LaunchConfiguration("min_area").perform(context)
    # problematique = LaunchConfiguration("problematique").perform(context)  # NOTE: Unused.
    # navigation = LaunchConfiguration("navigation").perform(context)  # NOTE: Unused.

    path_following_node = Node(
        package="racecar_behaviors",
        executable="path_following",
        name="path_following",
        output="screen",
        parameters=[{"max_speed": 1}],
        remappings=[
            ("/cmd_vel", f"/{prefix}/cmd_vel_abtr_6"),
            ("/scan", f"/{prefix}/scan"),
            ("/odom", f"/{prefix}/odom/filtered"),
        ],
    )

    goal_planner_node = Node(
        package="racecar_behaviors",
        executable="goal_planner",
        name="goal_planner",
        output="screen",
        parameters=[{"uturn_x": 13.5, "uturn_y": 2.1, "alpha": 15.0, "d_influence": 1.5}],
        remappings=[("/scan", f"/{prefix}/scan")],
    )

    blob_approach_node = Node(
        package="racecar_behaviors",
        executable="blob_approach",
        name="blob_approach",
        output="screen",
        remappings=[
            ("/cmd_vel", f"/{prefix}/cmd_vel_abtr_5"),
            ("/scan", f"/{prefix}/scan"),
        ],
    )

    back_up_node = Node(
        package="racecar_behaviors",
        executable="back_up",
        name="back_up",
        output="screen",
        remappings=[
            ("/cmd_vel", f"/{prefix}/cmd_vel_abtr_4"),
            ("/scan", f"/{prefix}/scan"),
            ("/odom", f"/{prefix}/odom/filtered"),
            ("/cmd_vel_suivi", f"/{prefix}/cmd_vel_abtr_6"),
            ("/cmd_vel_urgence", f"/{prefix}/cmd_vel_abtr_1"),
        ],
    )

    u_turn_node = Node(
        package="racecar_behaviors",
        executable="u_turn",
        name="u_turn",
        output="screen",
        parameters=[{"uturn_x": 13.5, "uturn_y": 2.1}],
        remappings=[
            ("/cmd_vel", f"/{prefix}/cmd_vel_abtr_3"),
            ("/scan", f"/{prefix}/scan"),
        ],
    )

    final_stop_node = Node(
        package="racecar_behaviors",
        executable="final_stop",
        name="final_stop",
        output="screen",
        remappings=[
            ("/cmd_vel", f"/{prefix}/cmd_vel_abtr_2"),
            ("/scan", f"/{prefix}/scan"),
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
            ("/odom", f"/{prefix}/odom/filtered"),
            ("/cmd_vel_abtr_2", f"/{prefix}/cmd_vel_abtr_2"),
            ("/cmd_vel_abtr_3", f"/{prefix}/cmd_vel_abtr_3"),
            ("/cmd_vel_abtr_4", f"/{prefix}/cmd_vel_abtr_4"),
            ("/cmd_vel_abtr_5", f"/{prefix}/cmd_vel_abtr_5"),
            ("/cmd_vel_abtr_6", f"/{prefix}/cmd_vel_abtr_6"),
            ("/cmd_vel_abtr_7", f"/{prefix}/cmd_vel_abtr_7"),
        ],
    )

    start_gate_node = Node(
        package="racecar_behaviors",
        executable="start_gate",
        name="start_gate",
        output="screen",
        remappings=[
            ("/cmd_vel", f"/{prefix}/cmd_vel_abtr_0"),
            ("/start", f"/{prefix}/start"),
        ],
    )

    rapport_debris_node = Node(
        package="racecar_behaviors",
        executable="rapport_debris",
        name="rapport_debris",
        output="screen",
        parameters=[{"dossier": "~/rapport_debris", "alpha": 15.0, "d_influence": 1.5}],
    )

    blob_detection = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("racecar_behaviors"), "blob_detection.launch.py")
        ),
        launch_arguments={"prefix": prefix, "min_area": min_area}.items(),
    )

    # Priorites : 0 manette (LB+LT, ou commande go), 1 arret d'urgence, 2 arret final, 3 demi-tour, 4 recul, 5 debris, 6 suivi de piste
    return [
        obstacle_detector_node,
        final_stop_node,
        u_turn_node,
        back_up_node,
        blob_approach_node,
        path_following_node,
        goal_planner_node,
        rapport_debris_node,
        blob_detection,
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
            DeclareLaunchArgument("min_area", default_value="40"),
            OpaqueFunction(function=launch_setup),
        ]
    )
