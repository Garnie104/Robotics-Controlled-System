import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


SCENARIO_FILES = {
    "3row": ("orchard_map.yaml", "orchard_3corridors.world"),
    "5row_full": ("orchard_5corridors_full.yaml", "orchard_5corridors.world"),
    "5row_selective": ("orchard_5corridors_selective.yaml", "orchard_5corridors.world"),
    "5row_dynamic": ("orchard_5corridors_dynamic.yaml", "orchard_5corridors.world"),
}


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("dual_arm_orchard")
    gazebo_ros_share = get_package_share_directory("gazebo_ros")

    scenario = LaunchConfiguration("scenario").perform(context).strip()
    if scenario not in SCENARIO_FILES:
        raise ValueError(f"Unknown scenario '{scenario}'. Valid: {list(SCENARIO_FILES.keys())}")
    map_name, world_name = SCENARIO_FILES[scenario]

    urdf_file = os.path.join(pkg_share, "urdf", "dual_arm_robot.urdf")
    world_file = os.path.join(pkg_share, "worlds", world_name)
    map_file = os.path.join(pkg_share, "config", map_name)
    rviz_file = os.path.join(pkg_share, "config", "dual_arm_orchard.rviz")

    with open(urdf_file, "r", encoding="utf-8") as f:
        robot_desc = f.read()
    with open(map_file, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    sx = str(float(cfg["robot"]["start_pose"]["x"]))
    sy = str(float(cfg["robot"]["start_pose"]["y"]))
    syaw = str(float(cfg["robot"]["start_pose"]["yaw"]))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, "launch", "gazebo.launch.py")
        ),
        launch_arguments={
            "world": world_file,
            "gui": LaunchConfiguration("gui"),
        }.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_desc, "use_sim_time": True}],
        output="screen",
    )

    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity", "dual_arm_orchard_robot",
            "-topic", "robot_description",
            "-x", sx,
            "-y", sy,
            "-z", "0.02",
            "-Y", syaw,
            "-timeout", "60",
        ],
        output="screen",
    )

    dyn_obs_mgr = Node(
        package="dual_arm_orchard",
        executable="dynamic_obstacle_manager.py",
        parameters=[{"map_file": map_file, "use_gazebo": True, "use_sim_time": True}],
        output="screen",
    )

    astar_nav = Node(
        package="dual_arm_orchard",
        executable="astar_nav.py",
        parameters=[{"map_file": map_file, "use_sim_time": True}],
        output="screen",
    )

    dual_arm_ik = Node(
        package="dual_arm_orchard",
        executable="dual_arm_ik.py",
        parameters=[{"map_file": map_file, "use_sim_time": True}],
        output="screen",
    )

    fsm_logger = Node(
        package="dual_arm_orchard",
        executable="fsm_logger.py",
        parameters=[{
            "map_file": map_file,
            "results_dir": LaunchConfiguration("results_dir"),
            "auto_exit": ParameterValue(LaunchConfiguration("auto_exit"), value_type=bool),
            "continuous": ParameterValue(LaunchConfiguration("continuous"), value_type=bool),
            "evaporation_rate_pct_per_s": ParameterValue(LaunchConfiguration("evaporation_rate"), value_type=float),
            "use_sim_time": True,
        }],
        output="screen",
    )

    path_viz = Node(
        package="dual_arm_orchard",
        executable="path_visualizer.py",
        parameters=[{"use_gazebo": True, "use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("show_paths")),
        output="screen",
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_file],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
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
        gazebo,
        robot_state_publisher,
        spawn_entity,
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
    share_parent = os.path.dirname(pkg_share)
    existing_model_path = os.environ.get("GAZEBO_MODEL_PATH", "")
    new_model_path = f"{share_parent}:{existing_model_path}" if existing_model_path else share_parent

    return LaunchDescription([
        SetEnvironmentVariable(name="GAZEBO_MODEL_PATH", value=new_model_path),
        SetEnvironmentVariable(name="GAZEBO_MODEL_DATABASE_URI", value=""),
        SetEnvironmentVariable(name="ALSOFT_DRIVERS", value="null"),
        DeclareLaunchArgument("scenario", default_value="3row"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("show_paths", default_value="true"),
        DeclareLaunchArgument("continuous", default_value="false"),
        DeclareLaunchArgument("evaporation_rate", default_value="0.0"),
        DeclareLaunchArgument("auto_exit", default_value="false"),
        DeclareLaunchArgument("results_dir", default_value=default_results),
        OpaqueFunction(function=_launch_setup),
    ])
