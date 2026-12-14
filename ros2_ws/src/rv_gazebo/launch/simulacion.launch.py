"""Lanza la simulación de la pista ovalada con el vehículo «rv» y el puente a ROS2.

Uso:  ros2 launch rv_gazebo simulacion.launch.py [gui:=false] [mundo:=pista_ovalada.sdf]
    gui:=true   Gazebo con interfaz (requiere ./ejecutar.sh --gui)
    gui:=false  sin interfaz, con render de los sensores (por omisión)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    gz = get_package_share_directory("rv_gazebo")
    desc = get_package_share_directory("rv_description")
    mundo = PathJoinSubstitution([gz, "worlds", LaunchConfiguration("mundo")])

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false", description="Gazebo con interfaz gráfica"),
        DeclareLaunchArgument("mundo", default_value="pista_ovalada.sdf", description="Archivo del mundo en rv_gazebo/worlds"),
        AppendEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", os.path.join(gz, "models")),
        AppendEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", os.path.join(desc, "models")),
        ExecuteProcess(cmd=["ign", "gazebo", "-r", mundo], output="screen",
                       condition=IfCondition(LaunchConfiguration("gui"))),
        ExecuteProcess(cmd=["ign", "gazebo", "-s", "-r", "--headless-rendering", mundo], output="screen",
                       condition=UnlessCondition(LaunchConfiguration("gui"))),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="puente", output="screen",
             parameters=[{"config_file": os.path.join(gz, "config", "puente.yaml"), "use_sim_time": True}]),
    ])
