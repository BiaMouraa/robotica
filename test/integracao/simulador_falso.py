#!/usr/bin/env python3
"""Simulador mínimo para testar a missão sem Gazebo e sem Nav2.

Ele imita apenas as interfaces que o nó de missão e o avaliador usam:
  * servidor da ação navigate_to_pose (nav2_msgs/NavigateToPose), que leva
    o robô em linha reta até o objetivo com velocidade constante;
  * serviço /bt_navigator/get_state, informando 'active' após alguns segundos;
  * TF map -> base_footprint com a pose ESTIMADA (pose real + erro fixo);
  * /gazebo/model_states com a pose REAL, que é a usada pelo avaliador.

O erro de localização e a chance de o Nav2 abortar um objetivo são
configuráveis, o que permite exercitar os caminhos de recuperação da árvore
de comportamentos. Não há obstáculos: o objetivo aqui é validar o protocolo
com o avaliador, não a navegação em si.
"""
import math
import random
import threading
import time

import rclpy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Pose, TransformStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class SimuladorFalso(Node):

    def __init__(self):
        super().__init__('simulador_falso')
        self.robot_name = self.declare_parameter('robot_name', 'meu_robo').value
        self.speed = self.declare_parameter('velocidade', 0.9).value
        self.error = (self.declare_parameter('erro_x', 0.0).value,
                      self.declare_parameter('erro_y', 0.0).value)
        self.abort_prob = self.declare_parameter('chance_falha_nav', 0.0).value
        self.active_after = self.declare_parameter('nav2_ativo_apos', 2.0).value
        random.seed(self.declare_parameter('semente', 1).value)
        self.t0 = time.monotonic()
        self.lock = threading.Lock()
        self.x, self.y, self.yaw = 0.0, 0.0, 0.0   # pose real (nasce em HOME)
        self.target = None
        self.goal_counter = 0
        self.current_goal = None
        group = ReentrantCallbackGroup()
        self.tf = TransformBroadcaster(self)
        self.states_pub = self.create_publisher(ModelStates, '/gazebo/model_states', 10)
        self.create_service(GetState, '/bt_navigator/get_state', self._get_state,
                            callback_group=group)
        self.server = ActionServer(
            self, NavigateToPose, 'navigate_to_pose', self._execute,
            goal_callback=lambda goal: GoalResponse.ACCEPT,
            cancel_callback=lambda handle: CancelResponse.ACCEPT,
            handle_accepted_callback=self._on_accepted, callback_group=group)
        self.create_timer(0.02, self._step, callback_group=group)

    def _get_state(self, request, response):
        active = time.monotonic() - self.t0 > self.active_after
        response.current_state.id = 3 if active else 2
        response.current_state.label = 'active' if active else 'inactive'
        return response

    def _on_accepted(self, handle):
        # Como no Nav2, um objetivo novo substitui o anterior.
        with self.lock:
            self.goal_counter += 1
            handle.sim_id = self.goal_counter
            self.current_goal = handle.sim_id
        handle.execute()

    def _execute(self, handle):
        position = handle.request.pose.pose.position
        my_id = handle.sim_id
        abort_at = None
        if random.random() < self.abort_prob:
            abort_at = time.monotonic() + random.uniform(0.5, 3.0)
        with self.lock:
            # O controlador leva a pose estimada ao objetivo; logo a pose real
            # termina deslocada do objetivo pelo erro de localização.
            self.target = (position.x - self.error[0], position.y - self.error[1])
        while rclpy.ok():
            time.sleep(0.02)
            with self.lock:
                if self.current_goal != my_id:
                    handle.abort()
                    return NavigateToPose.Result()
                if handle.is_cancel_requested:
                    self.target = None
                    handle.canceled()
                    return NavigateToPose.Result()
                if abort_at is not None and time.monotonic() > abort_at:
                    self.target = None
                    handle.abort()
                    return NavigateToPose.Result()
                if self.target is None or math.hypot(self.target[0] - self.x,
                                                     self.target[1] - self.y) < 0.03:
                    self.target = None
                    handle.succeed()
                    return NavigateToPose.Result()
        return NavigateToPose.Result()

    def _step(self):
        dt = 0.02
        with self.lock:
            if self.target is not None:
                dx, dy = self.target[0] - self.x, self.target[1] - self.y
                dist = math.hypot(dx, dy)
                if dist > 1e-6:
                    advance = min(dist, self.speed * dt)
                    self.x += dx / dist * advance
                    self.y += dy / dist * advance
                    self.yaw = math.atan2(dy, dx)
            x, y, yaw = self.x, self.y, self.yaw
        states = ModelStates()
        states.name = ['ground_plane', self.robot_name]
        real = Pose()
        real.position.x, real.position.y = x, y
        states.pose = [Pose(), real]
        states.twist = [Twist(), Twist()]
        self.states_pub.publish(states)
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'map'
        tf.child_frame_id = 'base_footprint'
        tf.transform.translation.x = x + self.error[0]
        tf.transform.translation.y = y + self.error[1]
        tf.transform.rotation.z = math.sin(yaw / 2.0)
        tf.transform.rotation.w = math.cos(yaw / 2.0)
        self.tf.sendTransform(tf)


def main():
    rclpy.init()
    node = SimuladorFalso()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
