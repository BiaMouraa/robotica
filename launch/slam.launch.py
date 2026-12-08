"""SLAM 2D com o slam_toolbox (Prática 05.2 e mapeamento do galpão).

Precisa de um ambiente já em execução que publique /scan e a TF
odom -> base_footprint: o slam_sim.launch.py nas práticas ou o
galpao.launch.py na tarefa final.

mode:=mapping       constrói o mapa (Exercícios 2.1 e 2.2; mapeamento do galpão)
mode:=localization  localiza o robô em um mapa salvo (Exercício 3.1, robô sequestrado)

Para usar o modo localization, salve antes o pose-graph:
  ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \\
    "{filename: '/tmp/meu_robo_slam_map'}"

Exemplos:
  ros2 launch meu_robo_description slam.launch.py
  ros2 launch meu_robo_description slam.launch.py mode:=localization
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _configure(context, *args, **kwargs):
    """Escolhe executável e parâmetros do slam_toolbox conforme o modo."""
    pkg = get_package_share_directory('meu_robo_description')
    mode = LaunchConfiguration('mode').perform(context)

    if mode == 'localization':
        params = os.path.join(pkg, 'config', 'mapper_params_localization.yaml')
        executable = 'localization_slam_toolbox_node'
    else:
        params = os.path.join(pkg, 'config', 'mapper_params_online_async.yaml')
        executable = 'async_slam_toolbox_node'

    map_file = LaunchConfiguration('map_file').perform(context)
    extra = {'use_sim_time': True}
    if mode == 'localization' and map_file:
        extra['map_file_name'] = map_file

    return [
        Node(
            package='slam_toolbox',
            executable=executable,
            name='slam_toolbox',
            output='screen',
            parameters=[params, extra],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping',
                              description='mapping | localization'),
        DeclareLaunchArgument(
            'map_file',
            default_value='/tmp/meu_robo_slam_map',
            description='Prefixo do pose-graph salvo pelo slam_toolbox'),
        OpaqueFunction(function=_configure),
    ])
