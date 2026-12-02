"""Arranca el simulador, el mapeo y los servidores de navegación ROS 2."""

import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml

from launch import LaunchDescription
from rover.perfil import MOTOR_PREDETERMINADO, MOTORES, PROGRESO, RADIO_NAVEGACION, ROBOT

RAIZ = Path(__file__).resolve().parents[1]
CONFIG = RAIZ / "config"


def generate_launch_description() -> LaunchDescription:
    """Mantiene los nodos de terceros en su propio ciclo de vida."""
    sim = ExecuteProcess(
        cmd=[
            sys.executable,
            "-m",
            "rover.ros_sim",
            "--ros-args",
            "-p",
            ["escenario:=", LaunchConfiguration("escenario")],
            "-p",
            ["semilla:=", LaunchConfiguration("semilla")],
            "-p",
            ["factor_tiempo:=", LaunchConfiguration("factor_tiempo")],
            "-p",
            ["robot:=", LaunchConfiguration("robot")],
            "-p",
            ["motor:=", LaunchConfiguration("motor")],
            "-p",
            ["rgbd:=", LaunchConfiguration("rgbd")],
        ],
        cwd=str(RAIZ),
        output="screen",
    )
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory("slam_toolbox")) / "launch" / "online_async_launch.py")
        ),
        launch_arguments={
            "slam_params_file": LaunchConfiguration("slam_params_file"),
            "use_sim_time": "true",
            "use_lifecycle_manager": "true",
        }.items(),
    )
    servidores = (
        ("nav2_controller", "controller_server"),
        ("nav2_planner", "planner_server"),
        ("nav2_smoother", "smoother_server"),
        ("nav2_behaviors", "behavior_server"),
        ("nav2_bt_navigator", "bt_navigator"),
    )
    nav = RewrittenYaml(
        source_file=str(CONFIG / "nav2.yaml"),
        root_key=None,
        param_rewrites={
            "robot_radius": str(RADIO_NAVEGACION),
            "controller_server.ros__parameters.avance.plugin": PROGRESO,
        },
        convert_types=True,
    )
    parametros = [ParameterFile(nav), {"use_sim_time": True}]
    navegacion = [
        Node(package=paquete, executable=nombre, name=nombre, parameters=parametros, output="screen")
        for paquete, nombre in servidores
    ]
    navegacion.append(
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            parameters=[{"autostart": True, "node_names": ["slam_toolbox", *[nombre for _, nombre in servidores]]}],
            output="screen",
        )
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("escenario", default_value="taller"),
            DeclareLaunchArgument("semilla", default_value="2"),
            DeclareLaunchArgument("factor_tiempo", default_value="1.0"),
            DeclareLaunchArgument("robot", default_value=ROBOT, choices=[ROBOT]),
            DeclareLaunchArgument("motor", default_value=MOTOR_PREDETERMINADO, choices=list(MOTORES)),
            DeclareLaunchArgument("rgbd", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("slam_params_file", default_value=str(CONFIG / "slam.yaml")),
            sim,
            slam,
            *navegacion,
        ]
    )
