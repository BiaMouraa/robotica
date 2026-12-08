# Transporte de pacotes em um galpão com ROS 2

Repositório da disciplina de Robótica (UFPB, período 2026.2). Ao longo do
semestre, cada prática acrescentou uma peça ao robô diferencial `meu_robo`: o
modelo no Gazebo, o controle de movimento, os sensores, a estimação de estado
e o SLAM. Na tarefa final essas peças passam a trabalhar juntas no desafio
[`warehouse_task_challenge`](https://github.com/davihdsantos/warehouse_task_challenge)
(Prova 04): o robô precisa coletar, entregar e inspecionar itens em estações
de um galpão, respeitando as dependências entre as tarefas, desviando de
obstáculos móveis e replanejando a missão quando uma área de expedição é
bloqueada no meio da prova.

A navegação autônoma é feita pelo **Nav2** sobre um mapa construído com o
`slam_toolbox`, e o planejamento das tarefas é conduzido por uma **árvore de
comportamentos** (`py_trees`). Tudo funciona com os ruídos de sensores e de
movimento ativados, como exige o enunciado.

- **Ambiente:** Ubuntu 22.04, ROS 2 Humble e Gazebo Classic 11.
- **Branch da entrega:** `atividade_final`.
- **Pacote ROS:** `meu_robo_description` (raiz deste repositório).

## Sumário

1. [Visão geral](#1-visão-geral)
2. [Execução de sucesso: vídeo e pontuação](#2-execução-de-sucesso-vídeo-e-pontuação)
3. [Instalação e compilação](#3-instalação-e-compilação)
4. [Mapeamento do galpão](#4-mapeamento-do-galpão)
5. [Execução da tarefa final](#5-execução-da-tarefa-final)
6. [Como a solução funciona](#6-como-a-solução-funciona)
7. [Papel de cada prática na tarefa final](#7-papel-de-cada-prática-na-tarefa-final)
8. [Testes](#8-testes)
9. [Principais problemas encontrados](#9-principais-problemas-encontrados)
10. [O que pode ser melhorado](#10-o-que-pode-ser-melhorado)
11. [O que cada integrante fez](#11-o-que-cada-integrante-fez)
12. [Organização do repositório](#12-organização-do-repositório)

---

## 1. Visão geral

A execução usa dois terminais. No primeiro sobe o pacote do desafio, com o
Gazebo, o galpão, os obstáculos móveis e o avaliador. No segundo sobe tudo o
que pertence ao robô, com um único launch deste repositório.

```mermaid
flowchart LR
    subgraph desafio["warehouse_task_challenge (terminal 1)"]
        GZ["Gazebo<br/>galpão + obstáculos"]
        AV["Avaliador<br/>/challenge04/*"]
    end
    subgraph robo["meu_robo_description (terminal 2)"]
        SP["sensor_prep_node"]
        EKF["EKF<br/>robot_localization"]
        AMCL["AMCL<br/>mapa do galpão"]
        NAV["Nav2"]
        BT["mission_bt<br/>árvore de comportamentos"]
    end
    GZ -->|"odometria das rodas, IMU"| SP
    SP -->|"/odometry/wheels, /imu/data_cov"| EKF
    EKF -->|"TF odom → base_footprint"| AMCL
    GZ -->|"/scan"| AMCL
    AMCL -->|"TF map → odom"| NAV
    BT -->|"NavigateToPose"| NAV
    NAV -->|"/cmd_vel"| GZ
    BT <-->|"plano, navigate, complete e eventos"| AV
    GZ -->|"pose verdadeira"| AV
```

Em linhas gerais:

- o **avaliador** conhece a pose verdadeira do robô (lida no Gazebo) e
  conversa com a equipe pelos tópicos e serviços `/challenge04/*`; ele não
  move o robô;
- o **robô** só percebe o mundo pelos próprios sensores, todos com ruído:
  odometria das rodas com viés, IMU e lidar 2D;
- o **EKF** funde rodas e IMU em uma odometria contínua, e o **AMCL** corrige a
  deriva dessa odometria comparando o lidar com o mapa do galpão;
- o **Nav2** planeja o caminho até cada estação e o segue, desviando dos
  obstáculos que o lidar enxerga;
- o nó **`mission_bt`** decide o que fazer a cada instante: envia o plano ao
  avaliador, pede a navegação até a estação, manda a meta ao Nav2, confirma a
  tarefa e replaneja quando acontece o evento dinâmico.

---

## 2. Execução de sucesso: vídeo e pontuação

> **A preencher pela equipe após a execução oficial no Gazebo.** Os campos
> abaixo devem receber o link do vídeo e a pontuação mostrada pelo avaliador
> (`/challenge04/score` ou a última linha de log do `mission_bt`).

| Item | Valor |
|---|---|
| Vídeo | _[link do vídeo]_ |
| Configuração | `require_plan_submission: true`, `dynamic_event.enabled: true` (atraso de 45 s), `mission.randomize: _[true/false]_` |
| Pontuação total | _[ ]_ / 30 |
| Tempo da prova | _[ ]_ s |

| Critério do avaliador | Máximo | Obtido |
|---|---:|---:|
| Planejamento e dependências | 8 | _[ ]_ |
| Eficiência da sequência | 5 | _[ ]_ |
| Execução das operações | 8 | _[ ]_ |
| Replanejamento dinâmico | 6 | _[ ]_ |
| Eficiência temporal | 3 | _[ ]_ |
| **Total** | **30** | _[ ]_ |

### Validação antes da execução oficial

Como parte do desenvolvimento foi feita em uma máquina sem suporte ao Gazebo
Classic, a lógica da missão também foi validada em dois ambientes auxiliares,
ambos com o avaliador original do desafio. Esses números não substituem o
resultado oficial acima, mas mostram que a missão fecha de forma consistente:

| Ambiente | O que é real | Cenários | Resultado |
|---|---|---|---|
| Teste de integração (`test/integracao`) | avaliador e nó de missão; robô e Nav2 simulados de forma simples, com erro de localização e falhas de navegação sorteadas | 31 (modos manual e automático, cenários fixos e sorteados, eventos de 4 s a 45 s) | todas as missões concluídas, de 29,67 a 29,93 pontos, sem comandos recusados nem tentativa de ir à estação bloqueada |
| Pilha completa em Docker | avaliador, nó de missão, Nav2, AMCL e EKF com a configuração deste repositório; galpão sintético e robô cinemático no lugar do Gazebo | 3 (manual com evento em 45 s e em 20 s; automático com evento em 20 s) | 29,68, 29,76 e 29,77 pontos, sem colisões |

---

## 3. Instalação e compilação

### 3.1 Dependências

Com o ROS 2 Humble (desktop) instalado, o `rosdep` resolve tudo a partir dos
`package.xml` (passo 3.2). Para referência, os pacotes de sistema usados são:

```bash
sudo apt update
sudo apt install -y \
  ros-humble-gazebo-ros-pkgs ros-humble-xacro \
  ros-humble-robot-localization ros-humble-slam-toolbox \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-py-trees ros-humble-teleop-twist-keyboard \
  ros-humble-plotjuggler-ros ros-humble-tf2-tools \
  python3-colcon-common-extensions python3-rosdep python3-pytest xterm
```

O `xterm` abre a janela do teleop usada no mapeamento, e o PlotJuggler só é
necessário para os gráficos das práticas 04 e 05.

### 3.2 Workspace

O mundo do galpão (AWS), o pacote do desafio e este repositório ficam no mesmo
workspace:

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

Os comandos das próximas seções supõem esse `source` feito em cada terminal e
a variável `REPO` apontando para este repositório.

### 3.3 Configuração do desafio

O README do desafio pede que as opções da prova sejam definidas no arquivo
`warehouse_task_challenge/config/challenge.yaml`, e não pela linha de comando.
Os valores usados na tarefa final são:

```yaml
challenge:
  robot_name: "meu_robo"          # nome do modelo no Gazebo
  require_plan_submission: true   # a equipe envia o próprio plano

simulation:
  mapping_mode: false             # true apenas durante o mapeamento

dynamic_event:
  enabled: true                   # bloqueio de PACK_A e tarefas T6/T7
  delay_sec: 45.0
```

O `robot_name` precisa ser exatamente `meu_robo`, pois é por esse nome que o
avaliador encontra a pose verdadeira do robô. Depois de editar o arquivo, rode
`colcon build` de novo, porque o launch do desafio lê a cópia instalada.

O nó de missão não guarda coordenadas fixas: estações e tarefas são lidas de
`/challenge04/mission`. Por isso ele funciona tanto com o cenário padrão
quanto com `mission.randomize: true`, e também com
`require_plan_submission: false` (nesse caso ele apenas segue a sequência
imposta pelo avaliador).

---

## 4. Mapeamento do galpão

O Nav2 precisa de um mapa do galpão em `maps/galpao.yaml` e
`maps/galpao.pgm`. O mapa é construído uma única vez, com o SLAM da Prática
05.2, e depois fica versionado no repositório. Os launches da tarefa final
verificam a existência do arquivo e param com uma mensagem clara se ele
estiver faltando.

1. No `challenge.yaml`, defina `simulation.mapping_mode: true` (o galpão sobe
   sem os obstáculos móveis) e rode `colcon build`.
2. Suba o galpão, o robô, o SLAM e o teleop:

   ```bash
   # Terminal 1: galpão e avaliador
   ros2 launch warehouse_task_challenge arena.launch.py
   # Terminal 2: robô com sensores, EKF e RViz
   ros2 launch meu_robo_description galpao.launch.py rviz:=true
   # Terminal 3: slam_toolbox em modo de mapeamento
   ros2 launch meu_robo_description slam.launch.py mode:=mapping
   # Terminal 4: teleop (abre uma janela xterm; clique nela para dirigir)
   ros2 launch meu_robo_description teleop.launch.py
   ```

3. Percorra todo o galpão com calma, passando pelos corredores das estantes e
   voltando a lugares já visitados para que o SLAM feche os laços.
4. Salve o mapa no formato do Nav2:

   ```bash
   mkdir -p "$REPO/maps"
   ros2 run nav2_map_server map_saver_cli -f "$REPO/maps/galpao" \
     --ros-args -p use_sim_time:=true
   ```

5. Volte `simulation.mapping_mode: false`, rode `colcon build` (isso também
   instala o mapa no pacote) e versione os dois arquivos
   (`git add maps/galpao.pgm maps/galpao.yaml`).

O robô precisa nascer em `HOME` (0, 0), virado para +x, tanto no mapeamento
quanto na prova. Assim o frame `map` coincide com o frame `world` em que o
avaliador descreve as estações, e as coordenadas recebidas podem ser usadas
diretamente como metas. Por esse motivo, não altere `x`, `y` e `yaw` do
`galpao.launch.py`.

O mapeamento funciona com os ruídos padrão, porque o `slam_toolbox` corrige a
deriva ao fechar os laços. Se o mapa sair torto, vale repeti-lo com
`odom_noise:=1.0` no terminal 2; o mapa é apenas uma preparação, e os ruídos
continuam todos ativos durante a prova.

---

## 5. Execução da tarefa final

### 5.1 Com um único launch

Com o `challenge.yaml` configurado como na seção 3.3 e o mapa gerado:

```bash
# Terminal 1: Gazebo, galpão, obstáculos e avaliador
ros2 launch warehouse_task_challenge arena.launch.py
```

```bash
# Terminal 2: robô, localização, Nav2, RViz e missão
ros2 launch meu_robo_description tarefa_final.launch.py
```

O `tarefa_final.launch.py` executa, em ordem:

1. `galpao.launch.py`: insere o robô em `HOME`, com sensores ruidosos, o
   `sensor_prep_node` e o EKF;
2. depois de `nav2_delay` segundos (5 s por padrão), `nav2_galpao.launch.py`:
   servidor de mapa, AMCL com pose inicial em `HOME`, pilha do Nav2 e RViz;
3. o nó `mission_bt`, que espera sozinho até que a missão, os serviços do
   avaliador, o Nav2 e a localização estejam prontos, inicia a prova e conduz
   a missão até o fim.

O progresso aparece no log do `mission_bt` (próxima tarefa, chegadas,
replanejamento e, ao final, a pontuação). Também é possível acompanhar o
avaliador diretamente:

```bash
ros2 topic echo /challenge04/events
ros2 topic echo /challenge04/score
```

Para uma nova tentativa, encerre os dois terminais e suba tudo de novo. Isso
garante que o robô volte a `HOME`, que é onde o AMCL supõe que ele está ao
iniciar.

### 5.2 Por partes, para depuração

As mesmas peças podem ser iniciadas separadamente:

```bash
# Robô no galpão (sensores, EKF)
ros2 launch meu_robo_description galpao.launch.py
# Nav2 com o mapa do galpão e RViz
ros2 launch meu_robo_description nav2_galpao.launch.py
# Nó de missão
ros2 run meu_robo_description mission_bt --ros-args \
  --params-file "$REPO/config/mission_bt.yaml" -p use_sim_time:=true
```

Para testar só a navegação, basta não iniciar o nó de missão e enviar uma meta
pelo **Nav2 Goal** do RViz ou pelo terminal (exemplo: `RACK_A`, em
(-3,9; -0,96)):

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: -3.9, y: -0.96}, orientation: {w: 1.0}}}}"
```

Os obstáculos móveis só começam a se mover depois que a prova é iniciada:

```bash
ros2 service call /challenge04/start std_srvs/srv/Trigger "{}"
```

### 5.3 Argumentos e parâmetros úteis

| Argumento do `tarefa_final.launch.py` | Padrão | Efeito |
|---|---|---|
| `map` | `maps/galpao.yaml` instalado | mapa usado pelo Nav2 |
| `rviz` | `true` | abre o RViz com a visualização do Nav2 |
| `mission` | `true` | `false` sobe tudo, menos o nó de missão |
| `auto_start` | `true` | `false` faz o nó esperar que alguém chame `/challenge04/start` |
| `nav2_delay` | `5.0` | segundos entre o robô e o Nav2 |
| `noise_scale` | `2.0` | ruído da IMU (inclusive o yaw), do GPS e da câmera |
| `lidar_noise_scale` | `2.0` | ruído do lidar 2D |
| `odom_noise` | `1.05` | viés de 5% no diâmetro das rodas (odometria por encoder) |
| `camera` | `false` | liga a câmera (desligada para aliviar o Gazebo) |

Os parâmetros do nó de missão ficam em
[`config/mission_bt.yaml`](config/mission_bt.yaml), todos comentados. Os mais
importantes são o raio dos pontos de aproximação (`approach_radius`, 0,35 m),
o tempo máximo de cada objetivo do Nav2 (`nav_timeout_sec`, 180 s) e a janela
de proteção em torno do evento dinâmico (`event_guard_sec`, 2 s).

---

## 6. Como a solução funciona

### 6.1 Robô e incertezas

O `meu_robo` é um robô diferencial com corpo de 0,50 m × 0,30 m, rodas de
0,20 m de diâmetro, roda de apoio traseira, lidar 2D, IMU, GPS e câmera,
descrito em [`urdf/meu_robo.urdf.xacro`](urdf/meu_robo.urdf.xacro). Contando
as rodas e uma pequena folga, o contorno usado pelo Nav2 é de 0,53 m × 0,42 m. As incertezas pedidas
no enunciado estão ativas por padrão:

- **odometria das rodas por encoder** (`odometry_source` 0), com o diâmetro
  das rodas superestimado em 5%, o que faz a odometria acumular deriva;
- **IMU** com ruído no giroscópio, no acelerômetro e também na orientação,
  que o plugin do Gazebo não perturba e o `sensor_prep_node` passa a perturbar;
- **lidar** com o dobro do ruído base.

A pose verdadeira do Gazebo nunca é usada pelo robô; ela serve apenas ao
avaliador.

### 6.2 Estimação de estado e frames

| TF | Quem publica | Como |
|---|---|---|
| `map → odom` | AMCL (Nav2) | filtro de partículas com o lidar sobre o mapa do galpão |
| `odom → base_footprint` | EKF (`config/ekf_galpao.yaml`) | funde a velocidade das rodas e a orientação e velocidade angular da IMU |
| `base_footprint → sensores` | `robot_state_publisher` | modelo URDF |

O EKF da Prática 05.1 foi adaptado para o galpão: o GPS continua sendo
convertido pelo `sensor_prep_node`, mas não entra na fusão. Em um ambiente
interno ele não seria uma referência realista, e a correção absoluta da pose
já vem do AMCL. Fundir as duas coisas criaria duas fontes de correção
concorrentes para a mesma transformação.

### 6.3 Navegação com o Nav2

O `nav2_galpao.launch.py` usa o `nav2_bringup` do Humble com
[`config/nav2_params.yaml`](config/nav2_params.yaml):

| Parte | Configuração |
|---|---|
| Localização | AMCL com modelo diferencial, pose inicial em `HOME` (0, 0, 0) |
| Odometria | `/odometry/filtered` do EKF |
| Planejador global | NavFn; aceita um ponto livre a até 0,5 m quando a estação cai perto de uma estante |
| Controlador | DWB, até 0,45 m/s e 1,2 rad/s, a 20 Hz |
| Chegada | tolerância de 0,2 m, sem exigir orientação final (o avaliador aceita até 0,65 m) |
| Contorno e segurança | retângulo de 0,53 m × 0,42 m; inflação de 0,45 m nos dois costmaps |
| Obstáculos móveis | camada de obstáculos alimentada pelo `/scan` no costmap local e no global |

### 6.4 Árvore de comportamentos

O nó [`mission_bt`](meu_robo_description/mission_bt_node.py) avalia a árvore
abaixo dez vezes por segundo:

```text
Missão (sequência)
├── Aguardar sistema       missão, avaliador, Nav2 e localização prontos
├── Iniciar prova          chama /challenge04/start e marca o instante de início
└── Laço da missão (seletor reavaliado a cada tick)
    ├── Missão encerrada?  FINISHED recebido → fim
    ├── Replanejar         falta plano aceito para a fase atual?
    │   ├── Enviar plano               get_task + planejador + submit_plan
    │   └── Confirmar replanejamento   replan_ack após o evento dinâmico
    ├── Executar tarefa
    │   ├── Escolher próxima tarefa
    │   ├── Ir até a estação           navigate + Nav2 até o ARRIVED
    │   └── Concluir tarefa            complete até o TASK_COMPLETED
    └── Aguardar           nada a fazer no momento
```

Como o seletor do laço é reavaliado a cada tick, a necessidade de replanejar
tem prioridade sobre a execução: quando chega o `DYNAMIC_CHANGE`, o objetivo
em andamento no Nav2 é cancelado, um novo plano é calculado a partir da
posição atual do robô e enviado ao avaliador, e só então a execução recomeça.

O deslocamento até cada estação (`Ir até a estação`) combina dois processos.
O pedido `navigate` informa ao avaliador qual é a estação-alvo, e o objetivo
enviado ao Nav2 leva o robô até lá. O comportamento só termina com sucesso
quando o avaliador confirma a chegada (`ARRIVED`), medida pela pose
verdadeira. Se o Nav2 não alcançar o ponto exato da estação, o nó tenta, em
sequência, oito pontos ao redor dela, a 0,35 m, começando pelos mais próximos
do robô.

O estado da prova (tarefas, concluídas, estações bloqueadas, fase, plano
aceito) é mantido por [`mission_state.py`](meu_robo_description/mission_state.py),
alimentado pelos tópicos `/challenge04/mission`, `/challenge04/events` e
`/challenge04/score`.

### 6.5 Planejamento das tarefas

O [`mission_planner.py`](meu_robo_description/mission_planner.py) calcula a
ordem de menor percurso entre as estações das tarefas pendentes, partindo da
posição atual do robô e respeitando as dependências (uma entrega só depois da
coleta correspondente, por exemplo). Usamos uma busca em profundidade com
memorização, que é exata e muito rápida para o tamanho da missão (até sete
tarefas). As distâncias são euclidianas, que é o mesmo critério que o
avaliador usa para medir a eficiência da sequência.

Antes de enviar o plano, o nó o valida localmente (todas as tarefas pendentes,
nenhuma repetida, dependências em ordem). Quando o robô está a menos de 0,3 m
de uma estação, a rota parte da própria estação, para que o pequeno erro da
localização não altere a comparação feita pelo avaliador.

### 6.6 Cuidados para uma execução segura

Várias decisões foram tomadas para proteger a pontuação contra situações que
um teste rápido não revela:

- **Nunca pedir navegação para uma estação bloqueada.** Essa tentativa tira
  de forma definitiva os seis pontos de replanejamento. O nó só envia
  `navigate` para estações fora da lista de bloqueio e, nos segundos em torno
  do instante previsto para o evento dinâmico, retém o pedido até o evento
  chegar, para não correr o risco de o pedido alcançar o avaliador logo depois
  do bloqueio. Durante essa espera o robô continua se deslocando.
- **Confirmar cada comando.** Todo comando espera a resposta correspondente
  em `/challenge04/events`, com tempo limite e reenvio, em vez de supor que deu
  certo.
- **Começar só com tudo pronto.** O nó confere se o avaliador já está
  inscrito no tópico de comandos antes de enviar qualquer mensagem, porque a
  primeira publicação pode se perder durante a descoberta do DDS.
- **Cancelar o Nav2 ao mudar de ideia.** Ao replanejar, encerrar a prova ou
  desligar o nó, o objetivo ativo do Nav2 é cancelado, para que o robô não
  siga sozinho para uma meta antiga.
- **Recuperar falhas de navegação.** Tempo limite por objetivo, pontos de
  aproximação alternativos e, no modo manual, uma pausa curta para a estação
  que falhou, dando a vez a outras tarefas já liberadas.
- **Não interferir na nota de tempo.** O nó nunca chama
  `/challenge04/get_score` depois do fim da prova; a pontuação final é lida
  do evento `FINISHED` e do tópico `/challenge04/score` (ver seção 9).
- **Ter um caminho de contingência.** Se o plano for recusado três vezes, o
  robô segue a ordem calculada localmente em vez de ficar parado.

---

## 7. Papel de cada prática na tarefa final

| Prática | O que foi desenvolvido | Onde aparece na tarefa final |
|---|---|---|
| 01 | Modelo do robô em URDF e lançamento no Gazebo | Base do modelo `meu_robo` (geometria, massas e inércias) que é inserido no galpão |
| 02 | Robô de tração diferencial no Gazebo, com plugin de acionamento, `/cmd_vel` e odometria | É o plugin que executa os comandos de velocidade do Nav2 e produz a odometria das rodas, hoje no modo encoder e com viés |
| 03 | Controle de pose ponto a ponto (`pose_control_node`) e missão por pontos de passagem | Não roda na tarefa final: o papel do controlador foi assumido pelo Nav2 (planejador global e DWB). A ideia de missão como sequência de metas evoluiu para a árvore de comportamentos |
| 04 | Sensores com ruído (lidar 2D, IMU, GPS e câmera) no xacro, trajetória em oito e visualização no PlotJuggler e no RViz | O lidar alimenta o AMCL e os costmaps; a IMU entra no EKF; os parâmetros de ruído criados aqui impõem as incertezas exigidas na prova |
| 05.1 | Estimação de estados com o EKF do `robot_localization` e o `sensor_prep_node` | O mesmo nó e o mesmo filtro, adaptados em `ekf_galpao.yaml` (rodas e IMU), publicam a TF `odom → base_footprint` |
| 05.2 | SLAM com o `slam_toolbox`, odometria verdadeira para comparação e teleop | `slam.launch.py` e `teleop.launch.py` são usados para construir o mapa do galpão que o Nav2 utiliza |
| Final | Integração no galpão, Nav2, árvore de comportamentos, planejador e testes | `galpao.launch.py`, `nav2_galpao.launch.py`, `tarefa_final.launch.py` e os módulos `mission_*` |

Os materiais específicos das práticas continuam no repositório: o
`gazebo.launch.py` e o `trajectory_eight.launch.py` reproduzem as práticas 02
a 05.1, e o [`docs/PRATICA_05_2_SLAM.md`](docs/PRATICA_05_2_SLAM.md) descreve a
Prática 05.2. Cada prática também tem a própria branch
(`atividade_pratica_1` a `atividade_pratica_5_2`).

---

## 8. Testes

### 8.1 Testes unitários

Os módulos do planejador e do estado da missão não dependem do ROS e podem ser
testados diretamente, na raiz do repositório:

```bash
python3 -m pytest test/
```

São 16 testes. Os do planejador conferem dependências, validação de planos e
se a rota calculada coincide com a melhor rota encontrada por força bruta. Os
do estado da missão conferem o tratamento dos eventos do avaliador: versões
antigas da missão, bloqueio de estação, replanejamento e fim da prova.

### 8.2 Teste de integração sem Gazebo

[`test/integracao/rodar_cenario.sh`](test/integracao/rodar_cenario.sh) executa
o avaliador original do desafio junto com o nó de missão e um simulador
simples, que faz o papel do robô, do Nav2 e da localização. Ele exige o
workspace compilado e carregado, mas não precisa do Gazebo:

```bash
bash test/integracao/rodar_cenario.sh
MODO_MANUAL=false ATRASO_EVENTO=30.0 bash test/integracao/rodar_cenario.sh
ALEATORIO=true SEMENTE=7 CHANCE_FALHA_NAV=0.3 bash test/integracao/rodar_cenario.sh
```

O simulador acrescenta erro de localização e falhas de navegação sorteadas. Ao
final o script mostra a pontuação e termina com código 0 somente se a missão
foi concluída sem nenhuma tentativa de ir à estação bloqueada. O teste usa o
`ROS_DOMAIN_ID` 77 e apenas a máquina local, para não interferir em uma
simulação aberta ao mesmo tempo. As variáveis aceitas estão descritas no
cabeçalho do script.

### 8.3 Validação com o Nav2

A configuração do Nav2, do AMCL e do EKF também foi exercitada em contêiner
Docker com ROS 2 Humble, usando um galpão sintético com as mesmas estações e
um robô cinemático no lugar do Gazebo. Os resultados estão resumidos na
seção 2.

---

## 9. Principais problemas encontrados

**Odometria que não errava.** O plugin de tração diferencial do Gazebo, no
modo padrão, publica a pose verdadeira como odometria, e o viés aplicado ao
diâmetro das rodas simplesmente não aparecia. A solução foi configurar
`odometry_source` como encoder, de modo que a odometria passe a ser integrada
pelas rodas e acumule deriva de verdade.

**Velocidade sem sinal e orientação perfeita.** No modo encoder o plugin
informa a velocidade linear sempre positiva, mesmo quando o robô anda de ré, e
o plugin da IMU não acrescenta ruído à orientação. O `sensor_prep_node`
recalcula a velocidade com sinal a partir da variação da pose e perturba a
orientação da IMU com covariância coerente, antes de entregar tudo ao EKF.

**Duas fontes para a mesma TF.** Com o EKF publicando `odom → base_footprint`,
o plugin do Gazebo precisa deixar de publicá-la; caso contrário a árvore de
transformações alterna entre as duas estimativas. No galpão, o argumento
`publish_odom_tf` do xacro é desligado para que apenas o EKF publique essa
transformação.

**Geometria do robô.** As rodas estavam 0,10 m à frente da origem da base,
mas o plugin de tração diferencial supõe que o frame da base fica sobre o eixo
das rodas, o que distorce a odometria nas curvas. As rodas foram movidas para
a origem da base e o centro de massa foi reposicionado entre o eixo e a roda
de apoio traseira, mantendo o robô estável nas frenagens.

**Coerência entre os frames `map` e `world`.** O avaliador descreve as estações
no frame `world` do Gazebo, enquanto o robô navega no frame `map`. Os dois só
coincidem se o robô nascer em `HOME` virado para +x tanto no mapeamento quanto
na prova, e se o AMCL começar com essa mesma pose. Isso foi fixado nos
launches e documentado na seção 4.

**Estações próximas das estantes.** As estações de coleta ficam junto às faces
das estantes, dentro da área de segurança (inflação) do costmap, onde o Nav2
pode recusar a meta exata. A tolerância do planejador global e os pontos de
aproximação alternativos contornam o problema sem reduzir a margem de
segurança, já que o avaliador aceita a chegada a até 0,65 m.

**Corrida com o evento dinâmico.** O bloqueio de `PACK_A` acontece por tempo.
Se um pedido `navigate` para essa estação fosse enviado no mesmo instante, ele
poderia chegar ao avaliador logo depois do bloqueio e custar os seis pontos de
replanejamento. A janela de proteção descrita na seção 6.6 eliminou esse
risco.

**Primeira mensagem perdida.** Logo após o início, a primeira publicação em
`/challenge04/commands` às vezes não chegava ao avaliador, porque a descoberta
do DDS ainda não tinha terminado. O nó passou a esperar a inscrição do
avaliador no tópico e a confirmar cada comando pelos eventos.

**Erro de localização e eficiência da rota.** Por causa do pequeno erro de
localização, o plano calculado a partir da posição estimada às vezes diferia
do que o avaliador considerava ótimo, custando alguns centésimos de ponto. A
aproximação para a estação mais próxima, descrita na seção 6.5, corrigiu isso.

**Mensagem de erro inofensiva do Nav2.** Ao cancelar um objetivo, por exemplo
durante o replanejamento, o Nav2 do Humble registra
`Failed to get result for follow_path in node halt!`. A mensagem é esperada
nesse caso e não indica falha.

**Tempo da prova depois do fim (avaliador).** No avaliador, o tempo decorrido
continua contando depois do evento `FINISHED`, e uma chamada a
`/challenge04/get_score` feita depois do fim recalcula e reduz a nota de
eficiência temporal. Contornamos o problema não chamando esse serviço depois
do fim. A correção no próprio avaliador seria congelar o tempo no instante do
`FINISHED` e pode ser proposta como *pull request* ao repositório do desafio.

**Ambiente de desenvolvimento.** O Gazebo Classic não roda no macOS, e parte
do desenvolvimento foi feita nesse sistema. Por isso foram criados o teste de
integração sem Gazebo e a validação em Docker; a execução oficial precisa de
uma máquina com Ubuntu 22.04.

---

## 10. O que pode ser melhorado

- **Pontuação de tempo.** A velocidade máxima de 0,45 m/s privilegia a
  segurança. Com o mapa definitivo, dá para aumentar a velocidade nos
  corredores largos e trocar o DWB pelo *Regulated Pure Pursuit* ou pelo MPPI,
  que fazem curvas mais suaves. A troca deve ser validada com os obstáculos
  móveis ativos.
- **Desvio de obstáculos móveis.** Hoje os obstáculos são tratados como
  qualquer outro obstáculo do costmap. O `collision_monitor` do Nav2 poderia
  reduzir a velocidade quando algo se aproxima, e uma camada que estime a
  velocidade dos obstáculos permitiria desviar com antecedência.
- **Localização.** O AMCL depende da qualidade do mapa. Um mapa refeito com
  mais fechamentos de laço, ou o `slam_toolbox` em modo de localização,
  reduziria o erro perto das estantes. Outra opção é ajustar o modelo de
  movimento do AMCL com dados de várias execuções.
- **Confirmação visual da estação.** A câmera já existe no modelo. Marcadores
  ArUco nas placas das estações poderiam confirmar a chegada e corrigir a pose
  localmente, o que seria a "funcionalidade adicional" sugerida no enunciado.
- **Planejamento por distância real.** O planejador usa distâncias
  euclidianas porque é assim que o avaliador mede a eficiência da sequência.
  Para reduzir o tempo de prova, a ordem de execução poderia considerar o
  comprimento dos caminhos do Nav2 (`ComputePathToPose`), desde que o plano
  enviado continue respeitando o critério do avaliador.
- **Missões maiores.** A busca exata é adequada para sete tarefas, mas cresce
  rapidamente. Para missões maiores seria preciso uma heurística, como
  inserção gulosa seguida de melhoria local.
- **Visualização da árvore.** Com `py_trees_ros`, a árvore poderia ser
  publicada e acompanhada em tempo real, o que ajudaria na depuração e na
  apresentação.
- **Correção no avaliador.** Enviar o *pull request* que congela o tempo no
  fim da prova (seção 9), o que também conta como pontuação extra.

---

## 11. O que cada integrante fez

> **A completar pela equipe.** O quadro abaixo foi montado a partir do
> histórico de commits; ajustem as descrições e incluam o terceiro integrante,
> se houver.

| Integrante | Contribuições |
|---|---|
| Beatriz Moura | Práticas 01, 03 e 04; correções da Prática 05; integração do robô no galpão; configuração do Nav2; árvore de comportamentos, planejador e estado da missão; testes; launch da tarefa final; documentação |
| Matheus Mendonça | Prática 02 (robô diferencial no Gazebo); correções de launch, frames e RViz; Prática 05.1 (EKF e trajetória em oito); Prática 05.2 (SLAM com o `slam_toolbox` e script de execução) |
| _[nome]_ | _[contribuições]_ |

---

## 12. Organização do repositório

```text
.
├── CMakeLists.txt, package.xml   pacote ament_cmake meu_robo_description
├── config/
│   ├── ekf.yaml, ekf_galpao.yaml           EKF das práticas e do galpão
│   ├── nav2_params.yaml                    Nav2 (AMCL, costmaps, planejador, DWB)
│   ├── mission_bt.yaml                     parâmetros do nó de missão
│   ├── mapper_params_*.yaml                slam_toolbox (mapeamento e localização)
│   └── ...                                 controle, trajetória, RViz e PlotJuggler
├── docs/PRATICA_05_2_SLAM.md     roteiro da Prática 05.2
├── launch/
│   ├── tarefa_final.launch.py    tarefa final completa (robô, Nav2 e missão)
│   ├── galpao.launch.py          robô no galpão com sensores ruidosos e EKF
│   ├── nav2_galpao.launch.py     mapa, AMCL, Nav2 e RViz
│   ├── slam.launch.py            slam_toolbox (mapeamento ou localização)
│   ├── teleop.launch.py          teleop pelo teclado em uma janela xterm
│   └── gazebo.launch.py, trajectory_eight.launch.py, slam_sim.launch.py   práticas
├── maps/                         mapa do galpão usado pelo Nav2
├── meu_robo_description/
│   ├── mission_bt_node.py        árvore de comportamentos da missão
│   ├── mission_planner.py        ordem ótima das tarefas e validação do plano
│   ├── mission_state.py          estado da prova a partir das mensagens do avaliador
│   ├── sensor_prep_node.py       preparação das medidas para o EKF
│   └── gt_odom_node.py, pose_control_node.py, trajectory_eight_node.py   práticas
├── scripts/                      instalação e execução das práticas no WSL
├── test/                         testes unitários e de integração
├── urdf/meu_robo.urdf.xacro      modelo do robô com sensores e ruídos
└── worlds/                       mundos das práticas 04 e 05.2
```

Todo o código está comentado em português, com a explicação das decisões
tomadas em cada módulo.
