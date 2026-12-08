"""Seguidor de trajetória em oito (Prática 05, Exercício 2.1).

Por padrão, o controle usa o estado estimado pelo filtro de Kalman
(/odometry/filtered). O gazebo.launch.py precisa estar em execução, com o
sensor_prep_node e o EKF.

Argumentos:
  pose_source  ekf     -> /odometry/filtered   (padrão)
               sensors -> IMU + GPS (Prática 04)
               odom    -> /odom
  use_sensors  herdado da Prática 04; false equivale a pose_source:=odom
  params_file  YAML de parâmetros (padrão: config/trajectory_eight.yaml)

Exemplos:
  ros2 launch meu_robo_description trajectory_eight.launch.py
  ros2 launch meu_robo_description trajectory_eight.launch.py pose_source:=sensors
  ros2 launch meu_robo_description trajectory_eight.launch.py pose_source:=odom
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('meu_robo_description')
    default_params = os.path.join(pkg, 'config', 'trajectory_eight.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('pose_source', default_value='ekf'),
        DeclareLaunchArgument('use_sensors', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=default_params),

        Node(
            package='meu_robo_description',
            executable='trajectory_eight_node',
            name='trajectory_eight_node',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'use_sim_time': True,
                    'pose_source': LaunchConfiguration('pose_source'),
                    'use_sensors': ParameterValue(LaunchConfiguration('use_sensors'), value_type=bool),
                },
            ],
        ),
    ])
