"""
Tarefa final: navegacao autonoma com Nav2 no galpao.

Requer, em outros terminais:
  ros2 launch warehouse_task_challenge arena.launch.py
  ros2 launch meu_robo_description galpao.launch.py

e um mapa do galpao salvo em maps/galpao.yaml (ver docs/TAREFA_FINAL.md).

Sobe o nav2_bringup do Humble com:
  * map_server + AMCL (TF map -> odom), pose inicial em HOME (0, 0, 0)
  * planner (NavFn), controller (DWB), smoother, behaviors, bt_navigator,
    waypoint_follower e velocity_smoother (publica /cmd_vel)
  * RViz com a visualizacao padrao do Nav2 (desligue com rviz:=false)

Argumentos:
  map          mapa .yaml (padrao: maps/galpao.yaml instalado no pacote)
  params_file  parametros do Nav2 (padrao: config/nav2_params.yaml)
  rviz         abre o RViz (padrao true)

Exemplos:
  ros2 launch meu_robo_description nav2_galpao.launch.py
  ros2 launch meu_robo_description nav2_galpao.launch.py map:=$HOME/mapa_galpao.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _check_map(context, *args, **kwargs):
    """Falha cedo, com instrucao, se o mapa ainda nao foi criado."""
    map_file = LaunchConfiguration('map').perform(context)
    if not os.path.isfile(map_file):
        raise RuntimeError(
            'Mapa nao encontrado: %s\n'
            'Mapeie o galpao (docs/TAREFA_FINAL.md, secao 4), salve em '
            'maps/galpao e rode colcon build, ou passe map:=<arquivo.yaml>.' % map_file)
    return []


def generate_launch_description():
    pkg = get_package_share_directory('meu_robo_description')
    nav2_bringup = get_package_share_directory('nav2_bringup')

    declare_args = [
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'galpao.yaml'),
                              description='Mapa do galpao (.yaml do map_server)'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(pkg, 'config', 'nav2_params.yaml'),
                              description='Parametros do Nav2'),
        DeclareLaunchArgument('rviz', default_value='true', description='Abrir o RViz2'),
    ]

    # Localizacao (map_server + AMCL) e navegacao, com o tempo da simulacao.
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': LaunchConfiguration('params_file'),
            'use_sim_time': 'true',
            'autostart': 'true',
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(nav2_bringup, 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': True}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription(declare_args + [
        OpaqueFunction(function=_check_map),
        nav2,
        rviz,
    ])
