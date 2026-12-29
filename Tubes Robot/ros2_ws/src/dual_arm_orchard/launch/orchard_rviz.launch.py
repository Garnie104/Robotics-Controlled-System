import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


SCENARIO_MAPS = {
    "3row": "orchard_map.yaml",
    "5row_full": "orchard_5corridors_full.yaml",
    "5row_selective": "orchard_5corridors_selective.yaml",
    "5row_dynamic": "orchard_5corridors_dynamic.yaml",
}


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("dual_arm_orchard")
    scenario = LaunchConfiguration("scenario").perform(context).strip()
    if scenario not in SCENARIO_MAPS:
        raise ValueError(f"Unknown scenario '{scenario}'. Valid: {list(SCENARIO_MAPS.keys())}")
    map_file = os.path.join(pkg_share, "config", SCENARIO_MAPS[scenario])
    urdf_file = os.path.join(pkg_share, "urdf", "dual_arm_robot.urdf")
    rviz_file = os.path.join(pkg_share, "config", "dual_arm_orchard.rviz")

    with open(urdf_file, "r", encoding="utf-8") as f:
        robot_desc = f.read()

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_desc}],
        output="screen",
    )

    sim_bridge = Node(
        package="dual_arm_orchard",
        executable="sim_kinematic_bridge.py",
        parameters=[{"map_file": map_file}],
        output="screen",
    )

    dyn_obs_mgr = Node(
        package="dual_arm_orchard",
        executable="dynamic_obstacle_manager.py",
        parameters=[{"map_file": map_file, "use_gazebo": False}],
        output="screen",
    )

    astar_nav = Node(
        package="dual_arm_orchard",
        executable="astar_nav.py",
        parameters=[{"map_file": map_file}],
        output="screen",
    )

    dual_arm_ik = Node(
        package="dual_arm_orchard",
        executable="dual_arm_ik.py",
        parameters=[{"map_file": map_file}],
        output="screen",
    )

    fsm_logger = Node(
        package="dual_arm_orchard",
        executable="fsm_logger.py",
        parameters=[{
            "map_file": map_file,
            "results_dir": LaunchConfiguration("results_dir"),
            "auto_exit": ParameterValue(LaunchConfiguration("auto_exit"), value_type=bool),
        }],
        output="screen",
    )

    path_viz = Node(
        package="dual_arm_orchard",
        executable="path_visualizer.py",
        parameters=[{"use_gazebo": False}],
        output="screen",
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_file],
        condition=IfCondition(LaunchConfiguration("gui")),
        output="screen",
    )

    shutdown_on_finish = RegisterEventHandler(
        OnProcessExit(
            target_action=fsm_logger,
            on_exit=[EmitEvent(event=Shutdown(reason="Mission finished"))],
        ),
        condition=IfCondition(LaunchConfiguration("auto_exit")),
    )

    return [
        robot_state_publisher,
        sim_bridge,
        dyn_obs_mgr,
        astar_nav,
        dual_arm_ik,
        fsm_logger,
        path_viz,
        rviz2,
        shutdown_on_finish,
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory("dual_arm_orchard")
    default_results = os.path.join(pkg_share, "results")

    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="3row"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("auto_exit", default_value="false"),
        DeclareLaunchArgument("results_dir", default_value=default_results),
        OpaqueFunction(function=_launch_setup),
    ])
