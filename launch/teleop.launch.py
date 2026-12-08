"""Teleoperação por teclado, usada para percorrer o ambiente durante o SLAM.

O ros2 launch não repassa o teclado aos nós; por isso o teleop abre em uma
janela xterm própria, que precisa estar em foco para receber as teclas:

  ros2 launch meu_robo_description teleop.launch.py

Controles:
  i / ,     frente / ré
  j / l     girar
  k         parar
  q / z     aumentar / diminuir a velocidade
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='teleop_twist_keyboard',
            executable='teleop_twist_keyboard',
            name='teleop_twist_keyboard',
            output='screen',
            prefix='xterm -e',
            parameters=[{'stamped': False}],
        ),
    ])
