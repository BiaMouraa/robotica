"""Tarefa final: insere o robô no galpão do warehouse_task_challenge.

Este launch não abre o Gazebo. Antes, em outro terminal, suba o desafio:

  ros2 launch warehouse_task_challenge arena.launch.py

e depois o robô:

  ros2 launch meu_robo_description galpao.launch.py

O que sobe:
  * robot_state_publisher, com o URDF gerado pelo xacro com os ruídos
    configurados;
  * o spawn do modelo no Gazebo do desafio, em HOME (0, 0), voltado para +x;
  * o sensor_prep_node: IMU com ruído e covariância e vx das rodas com sinal;
  * o EKF do robot_localization, que publica a TF odom -> base_footprint
    (o plugin das rodas deixa de publicá-la, para não haver dois donos).

O nome do modelo (entity) precisa ser igual a challenge.robot_name no
config/challenge.yaml do warehouse_task_challenge, porque o avaliador lê a
pose verdadeira do robô por esse nome.

Incertezas exigidas na entrega final, com os padrões deste launch:
  noise_scale        ruído de IMU, GPS e câmera          (2.0)
  lidar_noise_scale  ruído do Lidar 2D                   (2.0)
  odom_noise         viés no diâmetro das rodas (5 %)    (1.05)

Mantenha x = y = yaw = 0: assim o frame odom, e o mapa construído a partir
dele, coincidem com o frame world em que estão as coordenadas das estações.

Exemplos:
  ros2 launch meu_robo_description galpao.launch.py
  ros2 launch meu_robo_description galpao.launch.py rviz:=true
  ros2 launch meu_robo_description galpao.launch.py noise_scale:=4.0 odom_noise:=1.08
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('meu_robo_description')
    xacro_file = os.path.join(pkg, 'urdf', 'meu_robo.urdf.xacro')
    ekf_params = os.path.join(pkg, 'config', 'ekf_galpao.yaml')
    default_rviz = os.path.join(pkg, 'config', 'slam.rviz')

    entity = LaunchConfiguration('entity')
    noise_scale = LaunchConfiguration('noise_scale')

    declare_args = [
        DeclareLaunchArgument('entity', default_value='meu_robo',
                              description='Nome do modelo no Gazebo (= challenge.robot_name)'),
        DeclareLaunchArgument('x', default_value='0.0', description='Spawn x no frame world'),
        DeclareLaunchArgument('y', default_value='0.0', description='Spawn y no frame world'),
        # O piso do galpão (GroundB) fica em z ~ 0,034 m. Nascer um pouco acima
        # evita que o robô comece dentro do chão e seja arremessado pela física.
        DeclareLaunchArgument('z', default_value='0.06', description='Spawn z no frame world'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn yaw (rad)'),
        DeclareLaunchArgument('noise_scale', default_value='2.0',
                              description='Multiplicador do ruido de IMU/GPS/camera'),
        DeclareLaunchArgument('lidar_noise_scale', default_value='2.0',
                              description='Multiplicador do ruido do Lidar 2D'),
        DeclareLaunchArgument('odom_noise', default_value='1.05',
                              description='Vies no diametro das rodas (1.0 = sem vies)'),
        DeclareLaunchArgument('camera', default_value='false',
                              description='Inclui a camera RGB (pesa no Gazebo)'),
        DeclareLaunchArgument('rviz', default_value='false', description='Abrir o RViz2'),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz,
                              description='Arquivo de configuracao do RViz2'),
    ]

    # publish_odom_tf:=false: quem publica odom -> base_footprint é o EKF.
    robot_description = ParameterValue(
        Command([
            PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
            xacro_file, ' ',
            'noise_scale:=', noise_scale, ' ',
            'lidar_noise_scale:=', LaunchConfiguration('lidar_noise_scale'), ' ',
            'odom_noise:=', LaunchConfiguration('odom_noise'), ' ',
            'use_camera:=', LaunchConfiguration('camera'), ' ',
            'publish_odom_tf:=false',
        ]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    # Aguarda o serviço /spawn_entity do Gazebo aberto pelo arena.launch.py.
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', entity,
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw'),
                   '-timeout', '120'],
        output='screen',
    )

    # IMU com ruído -> /imu/data_cov; /odom (encoder) -> /odometry/wheels (vx com sinal).
    sensor_prep = Node(
        package='meu_robo_description',
        executable='sensor_prep_node',
        name='sensor_prep_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'noise_scale': ParameterValue(noise_scale, value_type=float),
            'robot_model_name': entity,
        }],
    )

    # EKF local: rodas + IMU -> /odometry/filtered e TF odom -> base_footprint.
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_params, {'use_sim_time': True}],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': True}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription(declare_args + [
        robot_state_publisher,
        spawn_entity,
        sensor_prep,
        ekf,
        rviz,
    ])
