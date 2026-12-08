"""Tarefa final: robô, localização, Nav2 e missão autônoma em um único launch.

O Gazebo e o avaliador pertencem ao pacote do desafio e continuam sendo
iniciados à parte, em outro terminal:

  ros2 launch warehouse_task_challenge arena.launch.py

As opções da prova (robot_name "meu_robo", require_plan_submission e
dynamic_event.enabled) ficam no config/challenge.yaml do desafio, como pede
o README dele; o README deste repositório mostra os valores usados.

Depois, este launch sobe todo o lado do robô:

  ros2 launch meu_robo_description tarefa_final.launch.py

Ordem de subida:
  1. galpao.launch.py: spawn do robô em HOME, sensores com ruído e EKF
     (TF odom -> base_footprint);
  2. após nav2_delay segundos, nav2_galpao.launch.py: mapa, AMCL
     (TF map -> odom) e a pilha de navegação;
  3. o nó de missão (mission_bt), que espera sozinho até avaliador, Nav2 e
     localização estarem prontos e então inicia a prova.

O mapa é verificado logo no início: se maps/galpao.yaml não existir, o launch
para antes de colocar o robô no galpão.

Argumentos principais:
  map            mapa do galpão (padrão: maps/galpao.yaml instalado)
  rviz           abre o RViz do Nav2 (padrão true)
  mission        inicia o nó de missão (padrão true; false para testes manuais)
  auto_start     o nó de missão chama /challenge04/start (padrão true)
  nav2_delay     espera, em segundos, antes de subir o Nav2 (padrão 5.0)
  noise_scale, lidar_noise_scale, odom_noise, camera: repassados ao galpao.launch.py

Exemplos:
  ros2 launch meu_robo_description tarefa_final.launch.py
  ros2 launch meu_robo_description tarefa_final.launch.py auto_start:=false
  ros2 launch meu_robo_description tarefa_final.launch.py map:=$HOME/mapas/galpao.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _check_map(context, *args, **kwargs):
    """Interrompe o launch com uma instrução clara se o mapa não existir."""
    map_file = LaunchConfiguration('map').perform(context)
    if not os.path.isfile(map_file):
        raise RuntimeError(
            'Mapa não encontrado: %s\n'
            'Gere o mapa do galpão (README, seção "Mapeamento do galpão"), salve em '
            'maps/galpao e rode colcon build, ou informe map:=<arquivo.yaml>.' % map_file)
    return []


def generate_launch_description():
    pkg = get_package_share_directory('meu_robo_description')
    launch_dir = os.path.join(pkg, 'launch')

    declare_args = [
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'galpao.yaml'),
                              description='Mapa do galpão (.yaml do map_server)'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(pkg, 'config', 'nav2_params.yaml'),
                              description='Parâmetros do Nav2'),
        DeclareLaunchArgument('mission_params',
                              default_value=os.path.join(pkg, 'config', 'mission_bt.yaml'),
                              description='Parâmetros do nó de missão'),
        DeclareLaunchArgument('rviz', default_value='true', description='Abrir o RViz do Nav2'),
        DeclareLaunchArgument('mission', default_value='true',
                              description='Iniciar o nó de missão (mission_bt)'),
        DeclareLaunchArgument('auto_start', default_value='true',
                              description='O nó de missão chama /challenge04/start'),
        DeclareLaunchArgument('nav2_delay', default_value='5.0',
                              description='Espera (s) entre o spawn do robô e o Nav2'),
        DeclareLaunchArgument('noise_scale', default_value='2.0',
                              description='Multiplicador do ruído de IMU/GPS/câmera'),
        DeclareLaunchArgument('lidar_noise_scale', default_value='2.0',
                              description='Multiplicador do ruído do Lidar 2D'),
        DeclareLaunchArgument('odom_noise', default_value='1.05',
                              description='Viés no diâmetro das rodas (1.0 = sem viés)'),
        DeclareLaunchArgument('camera', default_value='false',
                              description='Inclui a câmera RGB (pesa no Gazebo)'),
    ]

    # 1. Robô no galpão: spawn, sensores, EKF. O RViz deste launch fica
    #    desligado porque o do Nav2 já mostra mapa, robô e trajetórias.
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'galpao.launch.py')),
        launch_arguments={
            'noise_scale': LaunchConfiguration('noise_scale'),
            'lidar_noise_scale': LaunchConfiguration('lidar_noise_scale'),
            'odom_noise': LaunchConfiguration('odom_noise'),
            'camera': LaunchConfiguration('camera'),
            'rviz': 'false',
        }.items(),
    )

    # 2. Nav2 com um pequeno atraso, para o robô já estar no Gazebo
    #    publicando /scan e a odometria quando o AMCL for ativado.
    nav2 = TimerAction(
        period=LaunchConfiguration('nav2_delay'),
        actions=[
            LogInfo(msg='Subindo o Nav2 (mapa, AMCL e navegação)...'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(launch_dir, 'nav2_galpao.launch.py')),
                launch_arguments={
                    'map': LaunchConfiguration('map'),
                    'params_file': LaunchConfiguration('params_file'),
                    'rviz': LaunchConfiguration('rviz'),
                }.items(),
            ),
        ],
    )

    # 3. Missão: o próprio nó aguarda avaliador, Nav2 e localização.
    mission = Node(
        package='meu_robo_description',
        executable='mission_bt',
        name='mission_bt',
        output='screen',
        parameters=[
            LaunchConfiguration('mission_params'),
            {
                'use_sim_time': True,
                'auto_start': ParameterValue(LaunchConfiguration('auto_start'), value_type=bool),
            },
        ],
        condition=IfCondition(LaunchConfiguration('mission')),
    )

    return LaunchDescription(declare_args + [
        OpaqueFunction(function=_check_map),
        robot,
        nav2,
        mission,
    ])
