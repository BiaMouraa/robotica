"""Simulação do robô no Gazebo Classic (Práticas 04 e 05).

Abre um Gazebo próprio com o mundo de testes, insere o robô e sobe a cadeia
de estimação de estados: o sensor_prep_node (GPS -> /odometry/gps e IMU com
covariância) e o EKF do robot_localization (/odometry/filtered).

Argumentos:
  noise_scale  multiplicador do ruído de todos os sensores (padrão 1.0)
  world        arquivo .world (padrão: worlds/sensores.world)
  rviz         abre o RViz2 com a configuração de sensores (padrão false)
  plotjuggler  abre o PlotJuggler com o layout da prática (padrão false)
  gui          abre o cliente gráfico do Gazebo (padrão true)

Exemplos:
  ros2 launch meu_robo_description gazebo.launch.py
  ros2 launch meu_robo_description gazebo.launch.py rviz:=true plotjuggler:=true
  ros2 launch meu_robo_description gazebo.launch.py noise_scale:=8.0 plotjuggler:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_meu_robo = get_package_share_directory('meu_robo_description')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    xacro_file = os.path.join(pkg_meu_robo, 'urdf', 'meu_robo.urdf.xacro')
    default_world = os.path.join(pkg_meu_robo, 'worlds', 'sensores.world')
    rviz_config = os.path.join(pkg_meu_robo, 'config', 'sensores.rviz')
    plotjuggler_layout = os.path.join(pkg_meu_robo, 'config', 'sensores.plotjuggler.xml')
    ekf_params = os.path.join(pkg_meu_robo, 'config', 'ekf.yaml')

    noise_scale = LaunchConfiguration('noise_scale')
    world = LaunchConfiguration('world')
    use_rviz = LaunchConfiguration('rviz')
    use_plotjuggler = LaunchConfiguration('plotjuggler')
    gui = LaunchConfiguration('gui')

    declare_args = [
        DeclareLaunchArgument('noise_scale', default_value='1.0',
                              description='Multiplicador do ruido dos sensores'),
        DeclareLaunchArgument('world', default_value=default_world,
                              description='Arquivo .world do Gazebo'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Abrir RViz2'),
        DeclareLaunchArgument('plotjuggler', default_value='false',
                              description='Abrir PlotJuggler'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Abrir gzclient'),
    ]

    # O xacro é processado durante o launch para que noise_scale chegue
    # aos plugins dos sensores.
    robot_description = ParameterValue(
        Command([
            PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
            xacro_file, ' ',
            'noise_scale:=', noise_scale, ' ',
            'lidar_noise_scale:=', noise_scale,
        ]),
        value_type=str,
    )

    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world, 'verbose': 'false'}.items(),
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
        ),
        condition=IfCondition(gui),
    )

    # O nome do modelo (meu_robo) é o mesmo usado pelos nós que leem a pose
    # verdadeira em /gazebo/model_states.
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'meu_robo',
                   '-z', '0.01', '-timeout', '120'],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='screen',
        condition=IfCondition(use_rviz),
    )

    # PlotJuggler já com o layout da prática (IMU, GPS, trajetória em oito) e
    # com a assinatura de tópicos ROS 2 ativa.
    plotjuggler = Node(
        package='plotjuggler',
        executable='plotjuggler',
        # O argumento é o nome do plugin, não o arquivo .so. Sem ele o
        # PlotJuggler abre sem streaming e os gráficos ficam parados.
        arguments=['--nosplash', '--layout', plotjuggler_layout,
                   '--start_streamer', 'ROS2 Topic Subscriber',
                   '--buffer_size', '120'],
        output='screen',
        condition=IfCondition(use_plotjuggler),
    )

    # GPS (lat/lon) -> /odometry/gps e IMU com covariância -> /imu/data_cov.
    sensor_prep = Node(
        package='meu_robo_description',
        executable='sensor_prep_node',
        name='sensor_prep_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'noise_scale': ParameterValue(noise_scale, value_type=float),
        }],
    )

    # Filtro de Kalman estendido (robot_localization) -> /odometry/filtered.
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_params, {'use_sim_time': True}],
    )

    return LaunchDescription(declare_args + [
        # Impede o Gazebo de consultar o banco de modelos on-line na
        # inicialização, o que atrasa ou trava sem internet; os modelos
        # usados aqui são todos locais.
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        node_robot_state_publisher,
        gzserver,
        gzclient,
        spawn_entity,
        sensor_prep,
        ekf,
        rviz,
        plotjuggler,
    ])
