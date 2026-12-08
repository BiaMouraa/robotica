# Tarefa final — transporte de pacotes no galpão

Robô `meu_robo` (práticas 01–05.2) no desafio
[`warehouse_task_challenge`](https://github.com/davihdsantos/warehouse_task_challenge)
(ROS 2 Humble + Gazebo Classic 11).

Situação: o robô entra no galpão com sensores ruidosos e odometria fundida pelo
EKF, o galpão pode ser mapeado com o `slam_toolbox` e o Nav2 está configurado
para navegar no mapa com AMCL. **Ainda falta** a árvore de comportamentos da
missão.

## 1. Workspace

Os três repositórios ficam no mesmo workspace:

```bash
mkdir -p ~/robotica_ws/src && cd ~/robotica_ws/src
git clone --depth 1 --branch ros2 https://github.com/aws-robotics/aws-robomaker-small-warehouse-world.git
git clone https://github.com/davihdsantos/warehouse_task_challenge.git
git clone --branch atividade_final https://github.com/BiaMouraa/robotica.git
cd ~/robotica_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
export REPO=~/robotica_ws/src/robotica
```

## 2. Configuração do desafio

No `warehouse_task_challenge/config/challenge.yaml`, o nome do robô precisa
ser o nome do modelo no Gazebo (o avaliador lê a pose verdadeira por ele):

```yaml
challenge:
  robot_name: "meu_robo"
```

Para testar nas condições da nota (plano enviado pela equipe e evento
dinâmico, 30 pontos), use também `require_plan_submission: true` e
`dynamic_event.enabled: true`. Depois de editar o YAML, rode `colcon build`
de novo (o launch lê a cópia instalada).

## 3. Robô no galpão

```bash
# Terminal 1 — galpão, avaliador e obstáculos
ros2 launch warehouse_task_challenge arena.launch.py

# Terminal 2 — robô
ros2 launch meu_robo_description galpao.launch.py
```

O `galpao.launch.py` não abre o Gazebo; ele insere o robô no Gazebo do
desafio, em `HOME` (0, 0), virado para +x, e sobe:

| Nó | Papel |
|---|---|
| `robot_state_publisher` | URDF com ruídos (xacro) |
| `spawn_entity.py` | Modelo `meu_robo` no Gazebo, z = 0,06 m (o piso fica em ~0,034 m) |
| `sensor_prep_node` | IMU com ruído e covariância; `vx` com sinal das rodas |
| `ekf_node` (`config/ekf_galpao.yaml`) | Rodas + IMU → `/odometry/filtered` e TF `odom → base_footprint` |

Argumentos úteis: `rviz:=true`, `camera:=true` (desligada por padrão para
aliviar o Gazebo) e os ruídos abaixo.

**Confirmação:** com `verbose: true`, o avaliador (terminal 1) deve mostrar
`OK: LENDO pose de 'meu_robo'`. Também dá para conferir:

```bash
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo odom base_footprint
```

### Incertezas

A entrega exige ruído considerável nos sensores e no movimento. Padrões do
`galpao.launch.py`:

| Argumento | Efeito | Padrão |
|---|---|---|
| `noise_scale` | Ruído de IMU (inclusive yaw), GPS e câmera | 2.0 |
| `lidar_noise_scale` | Ruído do Lidar 2D | 2.0 |
| `odom_noise` | Viés no diâmetro das rodas (odometria por encoder) | 1.05 (5%) |

A odometria das rodas vem do encoder (`odometry_source` 0) e acumula erro; a
posição real do Gazebo não é usada pelo robô.

### Frames

As estações do desafio estão no frame `world`. Como o robô nasce na origem com
yaw 0, o `odom` (e o mapa feito a partir dele) coincide com o `world`, e as
coordenadas das estações podem ser usadas direto como metas. Por isso, mantenha
`x`, `y` e `yaw` no padrão.

## 4. Mapeamento do galpão

1. No `challenge.yaml`, ponha `simulation.mapping_mode: true` (sem os
   obstáculos móveis) e rode `colcon build`.
2. Suba tudo:

   ```bash
   # Terminal 1
   ros2 launch warehouse_task_challenge arena.launch.py
   # Terminal 2
   ros2 launch meu_robo_description galpao.launch.py rviz:=true
   # Terminal 3
   ros2 launch meu_robo_description slam.launch.py mode:=mapping
   # Terminal 4 (abre uma janela xterm; clique nela para dirigir)
   ros2 launch meu_robo_description teleop.launch.py
   ```

3. Percorra todo o galpão, voltando a lugares já vistos para fechar laços.
4. Salve o mapa no formato do Nav2 (imagem `.pgm` + `.yaml`):

   ```bash
   mkdir -p "$REPO/maps"
   ros2 run nav2_map_server map_saver_cli -f "$REPO/maps/galpao" \
     --ros-args -p use_sim_time:=true
   ```

5. Volte `simulation.mapping_mode: false` e rode `colcon build` (isso também
   instala o mapa no pacote).

## 5. Navegação (Nav2)

```bash
# Terminal 1
ros2 launch warehouse_task_challenge arena.launch.py
# Terminal 2
ros2 launch meu_robo_description galpao.launch.py
# Terminal 3 — Nav2 + RViz
ros2 launch meu_robo_description nav2_galpao.launch.py
```

O `nav2_galpao.launch.py` sobe o `nav2_bringup` do Humble com
`config/nav2_params.yaml` e o mapa `maps/galpao.yaml`:

| Parte | Configuração |
|---|---|
| Localização | AMCL no mapa (TF `map → odom`), pose inicial em `HOME` (0, 0, 0) |
| Odometria | `/odometry/filtered` do EKF (TF `odom → base_footprint`) |
| Planejador | NavFn; aceita um ponto livre a até 0,5 m se a estação cair perto de uma estante |
| Controlador | DWB, até 0,45 m/s e 1,2 rad/s; desvia dos obstáculos móveis vistos pelo lidar |
| Chegada | 0,2 m de tolerância, sem exigir orientação final (o avaliador aceita 0,65 m) |
| Contorno | Retângulo de 0,53 × 0,42 m; inflação de 0,45 m |

A pose inicial só vale se o robô estiver em `HOME` quando o Nav2 sobe. Se ele
já tiver se movido, use **2D Pose Estimate** no RViz.

**Teste:** mande o robô para uma estação pelo **Nav2 Goal** do RViz ou pelo
terminal (exemplo: `RACK_A`, em -3,9, -0,96):

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: -3.9, y: -0.96}, orientation: {w: 1.0}}}}"
```

Para testar com os obstáculos se movendo, chame `/challenge04/start` antes:

```bash
ros2 service call /challenge04/start std_srvs/srv/Trigger "{}"
```

## 6. Próximos passos

- Árvore de comportamentos da missão (`/challenge04/*`), mandando as estações
  como metas para o `/navigate_to_pose`.
- README final com os itens pedidos no enunciado.
