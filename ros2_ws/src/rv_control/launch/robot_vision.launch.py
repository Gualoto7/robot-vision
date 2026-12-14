"""Lanza la simulación del entorno base y la solución del equipo:
percepción + decisión + control (+ métricas).

Uso:
  ros2 launch rv_control robot_vision.launch.py escenario:=E2                 # todo, sin interfaz
  ros2 launch rv_control robot_vision.launch.py escenario:=E2 gui:=true       # con Gazebo visible
  ros2 launch rv_control robot_vision.launch.py escenario:=E4 mundo:=pista_ovalada_luz_baja.sdf
  ros2 launch rv_control robot_vision.launch.py con_simulacion:=false         # si la simulación ya corre aparte
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim_time = LaunchConfiguration("use_sim_time")
    cfg_per = PathJoinSubstitution([FindPackageShare("rv_perception"), "config", "percepcion.yaml"])
    cfg_ctl = PathJoinSubstitution([FindPackageShare("rv_control"), "config", "control.yaml"])
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("con_simulacion", default_value="true",
                              description="incluye rv_gazebo/simulacion.launch.py del entorno base"),
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("mundo", default_value="pista_ovalada.sdf",
                              description="pista_ovalada.sdf | pista_ovalada_luz_baja.sdf | pista_ovalada_luz_alta.sdf"),
        DeclareLaunchArgument("metricas", default_value="true"),
        DeclareLaunchArgument("escenario", default_value="E1"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare("rv_gazebo"), "launch", "simulacion.launch.py"])),
            launch_arguments={"gui": LaunchConfiguration("gui"),
                              "mundo": LaunchConfiguration("mundo")}.items(),
            condition=IfCondition(LaunchConfiguration("con_simulacion"))),
        Node(package="rv_perception", executable="percepcion", name="percepcion", output="screen",
             parameters=[cfg_per, {"use_sim_time": sim_time}]),
        Node(package="rv_control", executable="decision", name="decision", output="screen",
             parameters=[cfg_ctl, {"use_sim_time": sim_time}]),
        Node(package="rv_control", executable="control", name="control", output="screen",
             parameters=[cfg_ctl, {"use_sim_time": sim_time}]),
        Node(package="rv_control", executable="metricas", name="metricas", output="screen",
             parameters=[{"use_sim_time": sim_time, "escenario": LaunchConfiguration("escenario")}],
             condition=IfCondition(LaunchConfiguration("metricas"))),
    ])
