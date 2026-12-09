<div align="center">

<img src="docs/media/banner.svg" alt="Transporte de Pacotes em Galpão: ROS 2, Nav2 e árvore de comportamentos" width="100%">

<br>
<br>

<img src="https://img.shields.io/badge/ROS%202-Humble-22314E?style=for-the-badge&logo=ros&logoColor=white" alt="ROS 2 Humble">
<img src="https://img.shields.io/badge/Gazebo-Classic%2011-F58113?style=for-the-badge" alt="Gazebo Classic 11">
<img src="https://img.shields.io/badge/Ubuntu-22.04-E95420?style=for-the-badge&logo=ubuntu&logoColor=white" alt="Ubuntu 22.04">
<img src="https://img.shields.io/badge/Python-3.10-3776AB?style=for-the-badge&logo=python&logoColor=white" alt="Python 3.10">
<br>
<img src="https://img.shields.io/badge/Nav2-AMCL%20%2B%20DWB-2563EB?style=for-the-badge" alt="Nav2 com AMCL e DWB">
<img src="https://img.shields.io/badge/py__trees-%C3%A1rvore%20de%20comportamentos-0F766E?style=for-the-badge" alt="py_trees">
<img src="https://img.shields.io/badge/slam__toolbox-mapeamento-7C3AED?style=for-the-badge" alt="slam_toolbox">
<img src="https://img.shields.io/badge/robot__localization-EKF-0EA5E9?style=for-the-badge" alt="robot_localization">
<img src="https://img.shields.io/badge/Testes-16%20unit%C3%A1rios-16A34A?style=for-the-badge" alt="16 testes unitários">

<h3>Robô móvel autônomo que coleta, entrega e inspeciona itens em um galpão simulado,<br>com navegação pelo Nav2 e missão conduzida por uma árvore de comportamentos</h3>

<sub>Atividade Final · Disciplina de Robótica · Engenharia da Computação · Centro de Informática · UFPB · 2026.2</sub>

<br>
<br>

[Apresentação](https://raw.githack.com/BiaMouraa/robotica/atividade_final/docs/apresentacao.html) · [Demonstração](#demonstração-e-resultado) · [Arquitetura](#arquitetura-do-sistema) · [Instalação](#instalação) · [Execução](#execução) · [Testes](#testes) · [Equipe](#equipe)

</div>

---

Este repositório reúne o trabalho da disciplina de Robótica. Ao longo do semestre, cada prática acrescentou uma peça ao robô diferencial `meu_robo`: o modelo no Gazebo, o controle de movimento, os sensores com ruído, a estimação de estado e o SLAM. Na **atividade final**, essas peças trabalham juntas no desafio [`warehouse_task_challenge`](https://github.com/davihdsantos/warehouse_task_challenge) (Prova 04). O robô precisa coletar, entregar e inspecionar itens nas estações de um galpão, respeitar as dependências entre as tarefas, desviar de obstáculos móveis e replanejar a missão quando uma área de expedição é bloqueada no meio da prova.

| Em resumo | |
|---|---|
| **Ambiente** | Ubuntu 22.04 · ROS 2 Humble · Gazebo Classic 11 |
| **Pacote ROS** | `meu_robo_description` (raiz deste repositório; `ament_cmake` + módulo Python) |
| **Navegação** | Nav2 com AMCL sobre um mapa construído com o `slam_toolbox` |
| **Estimação** | EKF (`robot_localization`) com odometria das rodas e IMU |
| **Decisão** | Árvore de comportamentos (`py_trees`) + planejador exato de tarefas |
| **Incertezas** | Odometria por encoder com viés de 5 %, IMU, lidar e GPS com ruído (ativos por padrão) |
| **Branch de entrega** | `atividade_final` |

> [!TIP]
> **Apresentação do projeto:** [abrir os slides no navegador](https://raw.githack.com/BiaMouraa/robotica/atividade_final/docs/apresentacao.html) (setas ou espaço para navegar, <kbd>F</kbd> para tela cheia). O arquivo fonte é [`docs/apresentacao.html`](docs/apresentacao.html) e também pode ser baixado e aberto localmente.

> [!NOTE]
> Cada prática da disciplina tem uma branch própria; esta é a branch da entrega final. A lista completa está em [Evolução das práticas](#evolução-das-práticas).

---

## Sumário

1. [Visão geral](#visão-geral)
2. [Demonstração e resultado](#demonstração-e-resultado)
3. [Arquitetura do sistema](#arquitetura-do-sistema)
4. [Robô e sensores](#robô-e-sensores)
5. [Estimação de estado](#estimação-de-estado)
6. [Mapeamento do galpão](#mapeamento-do-galpão)
7. [Navegação com o Nav2](#navegação-com-o-nav2)
8. [Árvore de comportamentos](#árvore-de-comportamentos)
9. [Planejamento das tarefas](#planejamento-das-tarefas)
10. [Robustez da execução](#robustez-da-execução)
11. [Instalação](#instalação)
12. [Execução](#execução)
13. [Testes](#testes)
14. [Evolução das práticas](#evolução-das-práticas)
15. [Problemas encontrados e lições](#problemas-encontrados-e-lições)
16. [Melhorias futuras](#melhorias-futuras)
17. [Equipe e o que cada integrante fez](#equipe)
18. [Estrutura do repositório](#estrutura-do-repositório)
19. [Referências](#referências)
20. [Licença](#licença)

### Onde encontrar cada item da entrega

| Item pedido | Onde está |
|---|---|
| Código comentado | Todo o código está comentado em português, com a explicação das decisões tomadas em cada módulo ([`meu_robo_description/`](meu_robo_description), [`launch/`](launch), [`config/`](config), [`urdf/`](urdf), [`test/`](test)) |
| Como compilar e executar (dependências etc.) | [Instalação](#instalação) e [Execução](#execução) |
| Papel de cada prática na tarefa final | [Evolução das práticas](#evolução-das-práticas) |
| Vídeo de uma execução de sucesso e pontuação | [Demonstração e resultado](#demonstração-e-resultado) |
| Principais problemas encontrados | [Problemas encontrados e lições](#problemas-encontrados-e-lições) |
| O que pode ser melhorado e como | [Melhorias futuras](#melhorias-futuras) |
| O que cada integrante fez | [O que cada integrante fez](#o-que-cada-integrante-fez) |

---

## Visão geral

### O desafio

O pacote externo `warehouse_task_challenge` sobe um galpão (mundo *small warehouse* da AWS) no Gazebo, com obstáculos móveis e um **avaliador**. O avaliador conhece a pose verdadeira do robô e conversa com a equipe pelos tópicos e serviços `/challenge04/*`. Ele não move o robô: cabe à equipe planejar, navegar e confirmar cada tarefa.

**Estações do galpão** (frame `world`; no modo aleatório podem variar até 0.25 m, exceto `HOME`):

| Estação | x (m) | y (m) | Tipo |
|---|---:|---:|---|
| `HOME` | 0.00 | 0.00 | largada |
| `RACK_A` | −3.90 | −0.96 | coleta |
| `RACK_B` | 3.25 | −1.24 | coleta |
| `RACK_C` | 3.25 | −6.75 | coleta |
| `RACK_D` | 3.25 | −8.665 | coleta |
| `PACK_A` | 0.00 | −3.00 | expedição |
| `PACK_B` | 1.50 | −7.60 | expedição alternativa |
| `AUDIT` | 0.80 | −0.80 | inspeção |

**Missão padrão:**

| Tarefa | Operação | Item | Estação | Depende de |
|---|---|---|---|---|
| T1 | Coleta | SKU-A | `RACK_A` | — |
| T2 | Entrega | SKU-A | `PACK_A` | T1 |
| T3 | Coleta | SKU-B | `RACK_B` | — |
| T4 | Entrega | SKU-B | `PACK_A` | T3 |
| T5 | Inspeção | — | `AUDIT` | — |

**Evento dinâmico.** Depois de um atraso configurável (45 s na entrega), a estação `PACK_A` é bloqueada. As entregas pendentes são redirecionadas para `PACK_B`, e duas tarefas novas entram na missão: T6 (coleta em um rack) e T7 (entrega em `PACK_B`, dependente de T6). Uma única tentativa de navegar até a estação bloqueada zera os pontos de replanejamento.

**Critérios do avaliador:**

| Critério | Máximo |
|---|---:|
| Planejamento e dependências | 8 |
| Eficiência da sequência | 5 |
| Execução das operações | 8 |
| Replanejamento dinâmico | 6 |
| Eficiência temporal | 3 |
| **Total** | **30** |

A prova tem limite de 600 s, e o atraso do evento dinâmico conta a partir de `/challenge04/start`.

### A solução em uma frase por camada

- **Percepção:** o robô só percebe o mundo pelos próprios sensores, todos com ruído: odometria das rodas com viés, IMU e lidar 2D ([Robô e sensores](#robô-e-sensores)).
- **Estimação:** o EKF funde rodas e IMU em uma odometria contínua, e o AMCL corrige a deriva comparando o lidar com o mapa do galpão ([Estimação de estado](#estimação-de-estado)).
- **Navegação:** o Nav2 planeja o caminho até cada estação e o segue, desviando dos obstáculos que o lidar enxerga ([Navegação com o Nav2](#navegação-com-o-nav2)).
- **Decisão:** o nó `mission_bt` envia o plano ao avaliador, pede a navegação, manda a meta ao Nav2, confirma cada tarefa e replaneja quando acontece o evento dinâmico ([Árvore de comportamentos](#árvore-de-comportamentos)).
- **Planejamento:** uma busca exata calcula a ordem de menor percurso que respeita as dependências ([Planejamento das tarefas](#planejamento-das-tarefas)).

---

## Demonstração e resultado

### Vídeo da execução

<!--
  Para ter o player de vídeo do próprio GitHub: abra Issues → New issue, arraste
  docs/media/execucao_tarefa_final.mp4 para a caixa de texto, copie a URL
  https://github.com/user-attachments/assets/... gerada, descarte a issue e cole a URL
  aqui, sozinha em uma linha (com uma linha em branco antes e depois).
-->

<div align="center">

<img src="docs/media/demo_navegacao.gif" alt="Robô navegando entre as estantes do galpão no Gazebo durante a execução oficial" width="720">

<sub>Trecho da execução oficial: o robô segue o caminho do Nav2 entre as estantes, com o feixe do lidar visível no Gazebo</sub>

<br>
<br>

<a href="docs/media/execucao_tarefa_final.mp4"><img src="https://img.shields.io/badge/Assistir-v%C3%ADdeo%20completo%20(2%20min)-DC2626?style=for-the-badge&logo=youtube&logoColor=white" alt="Assistir ao vídeo completo"></a>

</div>

<sub>O vídeo completo foi gravado com celular, apontado para os monitores (RViz e Gazebo no monitor, log do <code>mission_bt</code> no notebook), e termina com a pontuação do avaliador.</sub>

### Pontuação obtida

<div align="center">

<h3>29.48 / 30 pontos · missão concluída (<code>COMPLETED</code>)</h3>

</div>

| Critério do avaliador | Máximo | Obtido |
|---|---:|---:|
| Planejamento e dependências | 8 | **8.00** |
| Eficiência da sequência | 5 | **5.00** |
| Execução das operações | 8 | **8.00** |
| Replanejamento dinâmico | 6 | **6.00** |
| Eficiência temporal | 3 | **2.48** |
| **Total** | **30** | **29.48** |

| Item | Valor |
|---|---|
| Configuração | `require_plan_submission: true` · `dynamic_event.enabled: true` (atraso de 45 s) · cenário fixo (T6: coleta de SKU-C em `RACK_D`) |
| Tarefas concluídas | T1, T2, T3, T4, T5, T6 e T7 |
| Plano após o evento | T3 → T6 → T2 → T4 → T7, com as entregas redirecionadas para `PACK_B` |
| Tempo da prova | ≈ 104 s (estimado pela nota de eficiência temporal, que vale 3 × (1 − t/600)) |

<div align="center">

<img src="docs/media/pontuacao.jpg" alt="Log final do mission_bt com a pontuação de 29.48 de 30" width="760">

<sub>Final do log do <code>mission_bt</code>: chegadas confirmadas em <code>RACK_B</code>, <code>RACK_D</code> e <code>PACK_B</code> e a prova finalizada com 29.48 de 30 pontos</sub>

</div>

### Execução em imagens

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/media/gazebo_galpao.jpg" alt="Robô no galpão do Gazebo, ao lado das estantes" width="100%"><br>
      <sub>Gazebo: o <code>meu_robo</code> entre as estantes, com o feixe do lidar e as estações sinalizadas</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/media/rviz_nav2.jpg" alt="RViz com o mapa do galpão e os costmaps do Nav2" width="100%"><br>
      <sub>RViz: mapa do galpão com a inflação dos costmaps e o robô em <code>HOME</code></sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/media/demo_navegacao.gif" alt="Robô navegando no galpão" width="100%"><br>
      <sub>Navegação autônoma durante a prova</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/media/mapa_galpao.png" alt="Mapa do galpão construído com o slam_toolbox" width="62%"><br>
      <sub>Mapa do galpão usado pelo Nav2 (<code>maps/galpao.pgm</code>)</sub>
    </td>
  </tr>
</table>

### Validação antes da execução oficial

Parte do desenvolvimento foi feita em uma máquina sem suporte ao Gazebo Classic. Por isso, a lógica da missão também foi validada em dois ambientes auxiliares, ambos com o avaliador original do desafio. Esses números não substituem o resultado oficial, mas mostram que a missão fecha de forma consistente:

| Ambiente | O que é real | Cenários | Resultado |
|---|---|---|---|
| Teste de integração ([`test/integracao`](test/integracao)) | avaliador e nó de missão; robô e Nav2 simulados de forma simples, com erro de localização e falhas de navegação sorteadas | 31 (modos manual e automático, cenários fixos e sorteados, eventos de 4 s a 45 s) | todas as missões concluídas, de 29.67 a 29.93 pontos, sem comandos recusados nem tentativa de ir à estação bloqueada |
| Pilha completa em Docker | avaliador, nó de missão, Nav2, AMCL e EKF com a configuração deste repositório; galpão sintético e robô cinemático no lugar do Gazebo | 3 (manual com evento em 45 s e em 20 s; automático com evento em 20 s) | 29.68, 29.76 e 29.77 pontos, sem colisões |

<sub>O teste de integração pode ser reproduzido com o script do repositório (ver [Testes](#testes)). O ambiente Docker não está versionado.</sub>

---

## Arquitetura do sistema

### Nós e tópicos

A execução usa **dois terminais**. No primeiro sobe o pacote do desafio, com o Gazebo, o galpão, os obstáculos móveis e o avaliador. No segundo sobe tudo o que pertence ao robô, com um único launch deste repositório.

```mermaid
flowchart TB
    subgraph DES ["Terminal 1 · warehouse_task_challenge"]
        GZ["Gazebo Classic<br/>galpão + obstáculos móveis"]
        AV["Avaliador<br/>/challenge04/*"]
    end
    subgraph ROB ["Terminal 2 · meu_robo_description"]
        SP["sensor_prep_node"]
        EKF["ekf_filter_node<br/>robot_localization"]
        MS["map_server<br/>maps/galpao.yaml"]
        AMCL["AMCL"]
        NAV["Nav2<br/>planner · controller · costmaps"]
        VS["velocity_smoother"]
        BT["mission_bt<br/>py_trees"]
    end
    GZ -- "/odom (encoder) · /imu/data" --> SP
    SP -- "/odometry/wheels · /imu/data_cov" --> EKF
    EKF -- "/odometry/filtered · TF odom → base_footprint" --> NAV
    GZ -- "/scan" --> AMCL
    GZ -- "/scan" --> NAV
    MS -- "/map" --> AMCL
    MS -- "/map" --> NAV
    AMCL -- "TF map → odom" --> NAV
    BT -- "ação navigate_to_pose" --> NAV
    NAV -- "cmd_vel_nav" --> VS
    VS -- "/cmd_vel" --> GZ
    BT -- "/challenge04/commands · serviços" --> AV
    AV -- "/challenge04/mission · events · score" --> BT
    GZ -. "/gazebo/model_states (pose verdadeira)" .-> AV
```

| Nó | Origem | Função |
|---|---|---|
| `robot_state_publisher` | `galpao.launch.py` | Publica o modelo (xacro) e as TFs fixas dos sensores |
| `spawn_entity.py` | `galpao.launch.py` | Insere o `meu_robo` em `HOME` (0, 0, z = 0.06 m, yaw 0) |
| `sensor_prep_node` | este pacote | Prepara as medidas para o EKF (velocidade com sinal, IMU com ruído na orientação, GPS em XY) |
| `ekf_filter_node` | `robot_localization` | Funde rodas e IMU; publica `odom → base_footprint` e `/odometry/filtered` |
| `map_server`, `amcl` | `nav2_bringup` | Servem o mapa e localizam o robô nele (`map → odom`) |
| `planner_server`, `controller_server`, `bt_navigator`, `behavior_server`, `velocity_smoother` | `nav2_bringup` | Planejam, seguem o caminho e executam recuperações |
| `mission_bt` | este pacote | Conduz a missão: plano, navegação, confirmação e replanejamento |

### Árvore de transformações

```mermaid
flowchart TB
    MAP["map"] -- "AMCL" --> ODOM["odom"]
    ODOM -- "EKF (ekf_galpao.yaml)" --> BF["base_footprint"]
    BF -- "fixa · z = 0.10 m" --> BL["base_link"]
    BL -- "fixas (robot_state_publisher)" --> SENS["lidar_link · imu_link · gps_link<br/>caster_wheel · camera_link (só com camera:=true)"]
    BF -. "plugin diff_drive (publish_wheel_tf)" .-> WH["roda_esquerda · roda_direita"]
    W["world (Gazebo)"] -. "coincide com map: robô nasce em HOME virado para +x" .- MAP
```

| Transformação | Quem publica | Como |
|---|---|---|
| `map → odom` | AMCL | Filtro de partículas com o lidar sobre o mapa do galpão |
| `odom → base_footprint` | EKF ([`config/ekf_galpao.yaml`](config/ekf_galpao.yaml)) | Funde a velocidade das rodas com a orientação e a velocidade angular da IMU |
| `base_footprint → base_link → sensores` | `robot_state_publisher` | Juntas fixas do modelo xacro (`/tf_static`) |
| frames das rodas | Plugin `diff_drive` | `publish_wheel_tf: true` (não há `/joint_states`). Como o Gazebo funde os links de juntas fixas ao link raiz, o pai publicado deve ser `base_footprint`; confira com `ros2 run tf2_tools view_frames` |

> [!NOTE]
> No galpão, o plugin de tração diferencial **não** publica `odom → base_footprint` (`publish_odom_tf:=false`). Assim, só o EKF publica essa transformação, e a árvore não alterna entre duas estimativas.

<details>
<summary><b>Interação com o avaliador (diagrama de sequência)</b></summary>

<br>

```mermaid
sequenceDiagram
    participant BT as mission_bt
    participant AV as Avaliador
    participant N as Nav2
    BT->>AV: /challenge04/start
    BT->>AV: get_task e submit_plan
    AV-->>BT: PLAN_ACCEPTED
    loop cada tarefa
        BT->>AV: navigate (estação)
        par em paralelo
            BT->>N: NavigateToPose
        and
            AV-->>BT: ARRIVED (pela pose verdadeira)
        end
        BT->>AV: complete
        AV-->>BT: TASK_COMPLETED
    end
    AV-->>BT: DYNAMIC_CHANGE (PACK_A bloqueada)
    BT->>N: cancela o objetivo em andamento
    BT->>AV: get_task, submit_plan e replan_ack
    AV-->>BT: FINISHED e pontuação
```

Os tópicos usam `std_msgs/String` com JSON; os serviços são `std_srvs/Trigger`, com JSON em `response.message`:

| Interface | Tipo | Uso pelo `mission_bt` |
|---|---|---|
| `/challenge04/commands` | tópico | Publica `submit_plan`, `replan_ack`, `navigate` e `complete` |
| `/challenge04/events` | tópico | Assina: `STARTED`, `PLAN_ACCEPTED`, `ARRIVED`, `TASK_COMPLETED`, `DYNAMIC_CHANGE`, `FINISHED` etc. |
| `/challenge04/mission` | tópico (latched) | Assina: estações, tarefas e fase da missão |
| `/challenge04/score` | tópico (latched) | Assina: pontuação parcial e final |
| `/challenge04/start` | serviço `Trigger` | Inicia a prova (com `auto_start: true`) |
| `/challenge04/get_task` | serviço `Trigger` | Lê a missão atual antes de cada plano |
| `/challenge04/get_score` | serviço `Trigger` | Só enquanto o `STARTED` não foi observado, para estimar o instante de início; nunca depois do fim |

</details>

---

## Robô e sensores

O `meu_robo` é um robô de tração diferencial descrito em [`urdf/meu_robo.urdf.xacro`](urdf/meu_robo.urdf.xacro). Os ruídos são parâmetros do xacro, repassados pelos launches.

| Característica | Valor |
|---|---|
| Chassi (`base_link`) | caixa 0.50 × 0.30 × 0.15 m, 5.0 kg, centro de massa em x = −0.10 m |
| Rodas motrizes | raio 0.10 m, largura 0.05 m, separação 0.35 m, no eixo do `base_link` |
| Roda de apoio | esfera de raio 0.05 m, traseira (x = −0.18 m), sem atrito |
| Massa total | ≈ 6.2 kg |
| Contorno usado pelo Nav2 | retângulo de 0.53 × 0.42 m |
| Acionamento | plugin `libgazebo_ros_diff_drive.so`, 50 Hz, odometria por **encoder** (`odometry_source: 0`) |

| Sensor | Tópico | Taxa | Características | Ruído na tarefa final |
|---|---|---|---|---|
| Lidar 2D | `/scan` | 10 Hz | 360 amostras, 360°, alcance 0.12 a 12 m | σ = 0.04 m |
| IMU | `/imu/data` | 100 Hz | giroscópio e acelerômetro | giro σ = 0.02 rad/s, acel. σ = 0.20 m/s²; yaw com σ = 0.06 rad (absoluto, sem deriva), aplicado pelo `sensor_prep_node` |
| Odometria das rodas | `/odom` | 50 Hz | integrada pelos encoders | viés de 5 % no diâmetro das rodas |
| GPS | `/gps/data` | 10 Hz | `NavSatFix` | σ = 0.10 m (convertido, mas fora da fusão no galpão) |
| Câmera RGB | `/camera/image_raw` | 15 Hz | 640 × 480, FOV 80° | desligada por padrão no galpão, para aliviar o Gazebo |

As incertezas pedidas no enunciado estão ativas por padrão (`noise_scale` 2.0, `lidar_noise_scale` 2.0, `odom_noise` 1.05):

- **Odometria por encoder** com o diâmetro das rodas superestimado em 5 %, o que faz a odometria acumular deriva.
- **IMU** com ruído no giroscópio, no acelerômetro e também na orientação. O plugin do Gazebo não perturba a orientação, então o `sensor_prep_node` passa a perturbá-la.
- **Lidar** com o dobro do ruído base.

O robô nunca usa a pose verdadeira do Gazebo para se controlar ou se localizar. O `sensor_prep_node` a lê apenas para publicar `/ground_truth`, usado em comparações e gráficos.

---

## Estimação de estado

```mermaid
flowchart TB
    ENC["Plugin diff_drive<br/>/odom · encoder com viés"] --> SP["sensor_prep_node"]
    IMUR["IMU do Gazebo<br/>/imu/data"] --> SP
    GPSR["GPS<br/>/gps/data"] --> SP
    SP -- "/odometry/wheels<br/>vx com sinal" --> EKF["EKF · ekf_galpao.yaml<br/>30 Hz · modo 2D"]
    SP -- "/imu/data_cov<br/>yaw com ruído e covariância" --> EKF
    SP -. "/odometry/gps<br/>fora da fusão no galpão" .-> X["não usado"]
    EKF -- "TF odom → base_footprint<br/>/odometry/filtered" --> AMCL["AMCL + lidar + mapa"]
    AMCL -- "TF map → odom" --> NAV["Nav2"]
```

**`sensor_prep_node`.** O Gazebo entrega medidas que o `robot_localization` não aproveita diretamente. O nó faz três ajustes:

1. **Velocidade com sinal:** no modo encoder, o plugin informa a velocidade linear sempre positiva. O nó a recalcula pela variação da pose e publica `/odometry/wheels`.
2. **IMU realista:** soma ruído gaussiano ao yaw verdadeiro e preenche covariâncias coerentes em `/imu/data_cov`.
3. **GPS em metros:** projeta latitude e longitude em XY, compensando a posição da antena (`/odometry/gps`).

**EKF do galpão** ([`config/ekf_galpao.yaml`](config/ekf_galpao.yaml)):

| Entrada | Componentes fundidos |
|---|---|
| `/odometry/wheels` | vx, vy (vy = 0, restrição não holonômica) |
| `/imu/data_cov` | yaw, velocidade angular em z |

O EKF da Prática 05.1 ([`config/ekf.yaml`](config/ekf.yaml)) também fundia o GPS. No galpão, o GPS continua convertido, mas não entra na fusão: em um ambiente interno ele não seria uma referência realista, e a correção absoluta da pose já vem do AMCL. Fundir os dois criaria duas fontes de correção concorrentes para a mesma transformação.

---

## Mapeamento do galpão

<table>
  <tr>
    <td width="42%" align="center">
      <img src="docs/media/mapa_galpao.png" alt="Mapa do galpão" width="100%">
    </td>
    <td width="58%">

| Propriedade | Valor |
|---|---|
| Arquivos | [`maps/galpao.yaml`](maps/galpao.yaml), `maps/galpao.pgm` |
| Tamanho | 279 × 417 px · 13.95 × 20.85 m |
| Resolução | 0.05 m/px |
| Origem | (−6.91, −10.40) m |
| Modo | `trinary` (livre 0.25 · ocupado 0.65) |
| Ferramenta | `slam_toolbox` (assíncrono, com fechamento de laços) |

O mapa **já está versionado**. Os launches da tarefa final verificam se ele existe e param com uma mensagem clara caso esteja faltando.

</td>
  </tr>
</table>

Para refazer o mapa (por exemplo, depois de uma mudança no mundo):

1. No `challenge.yaml` do desafio, defina `simulation.mapping_mode: true` (o galpão sobe sem os obstáculos móveis) e rode `colcon build`.
2. Suba o galpão, o robô, o SLAM e o teleop:

   ```bash
   # Terminal 1: galpão e avaliador
   ros2 launch warehouse_task_challenge arena.launch.py
   ```

   ```bash
   # Terminal 2: robô com sensores, EKF e RViz
   ros2 launch meu_robo_description galpao.launch.py rviz:=true
   ```

   ```bash
   # Terminal 3: slam_toolbox em modo de mapeamento
   ros2 launch meu_robo_description slam.launch.py mode:=mapping
   ```

   ```bash
   # Terminal 4: teleop (abre uma janela xterm; clique nela para dirigir)
   ros2 launch meu_robo_description teleop.launch.py
   ```

3. Percorra todo o galpão com calma, passando pelos corredores das estantes e voltando a lugares já visitados, para que o SLAM feche os laços.
4. Salve o mapa no formato do Nav2:

   ```bash
   ros2 run nav2_map_server map_saver_cli -f "$REPO/maps/galpao" \
     --ros-args -p use_sim_time:=true
   ```

5. Volte para `simulation.mapping_mode: false`, rode `colcon build` (isso também instala o mapa no pacote) e versione `maps/galpao.pgm` e `maps/galpao.yaml`.

> [!WARNING]
> O robô precisa nascer em `HOME` (0, 0), virado para +x, **tanto no mapeamento quanto na prova**. Assim o frame `map` coincide com o frame `world` em que o avaliador descreve as estações, e as coordenadas recebidas podem ser usadas diretamente como metas. Por isso, não altere `x`, `y` e `yaw` do `galpao.launch.py`.

O mapeamento funciona com os ruídos padrão, porque o `slam_toolbox` corrige a deriva ao fechar os laços. Se o mapa sair torto, vale repeti-lo com `odom_noise:=1.0` no terminal 2. O mapa é só uma preparação: os ruídos continuam todos ativos durante a prova.

---

## Navegação com o Nav2

O [`nav2_galpao.launch.py`](launch/nav2_galpao.launch.py) usa o `nav2_bringup` do Humble com [`config/nav2_params.yaml`](config/nav2_params.yaml).

| Parte | Configuração |
|---|---|
| Localização | AMCL com modelo diferencial, 500 a 2000 partículas, modelo de laser `likelihood_field`, pose inicial fixa em `HOME` |
| Odometria | `/odometry/filtered`, do EKF |
| Planejador global | NavFn (Dijkstra), que aceita um ponto livre a até 0.5 m quando a estação cai perto de uma estante |
| Controlador | DWB a 20 Hz, até 0.45 m/s e 1.2 rad/s, sem marcha à ré |
| Chegada | tolerância de 0.2 m, sem exigir orientação final (o avaliador aceita até 0.65 m) |
| Contorno e segurança | retângulo de 0.53 × 0.42 m; inflação de 0.45 m nos dois costmaps |
| Obstáculos móveis | camada de obstáculos alimentada pelo `/scan` nos costmaps local (4 × 4 m, frame `odom`) e global |
| Suavização | `velocity_smoother` a 20 Hz (`cmd_vel_nav` → `/cmd_vel`) |

<details>
<summary><b>Parâmetros detalhados do Nav2</b></summary>

<br>

| Componente | Parâmetro | Valor |
|---|---|---|
| AMCL | `alpha1`, `alpha2`, `alpha4`, `alpha5` / `alpha3` | 0.2 / 0.3 (maior por causa do viés das rodas) |
| AMCL | `max_beams`, `laser_max_range` | 60, 12.0 m |
| AMCL | `update_min_d`, `update_min_a` | 0.2 m, 0.2 rad |
| AMCL | `recovery_alpha_fast`, `recovery_alpha_slow` | 0, 0 (sem injeção de partículas) |
| AMCL | `set_initial_pose` | `true`, em (0, 0, yaw 0) |
| bt_navigator | árvore | padrão do Humble (replanejamento e recuperações) |
| Controlador | `progress_checker` | 0.5 m em 10 s |
| Controlador | `xy_goal_tolerance`, `yaw_goal_tolerance` | 0.2 m, 3.2 rad |
| DWB | `max_vel_x`, `max_vel_theta` | 0.45 m/s, 1.2 rad/s |
| DWB | `acc_lim_x`, `acc_lim_theta` | 1.0 m/s², 2.5 rad/s² |
| DWB | `sim_time`, amostras (vx, vθ) | 1.7 s, 20 × 20 |
| NavFn | `tolerance`, `use_astar`, `allow_unknown` | 0.5 m, `false`, `true` |
| Costmap local | janela, resolução, frequência | 4 × 4 m, 0.05 m, 5 Hz |
| Costmap global | camadas | `static_layer`, `obstacle_layer`, `inflation_layer` |
| Inflação | `inflation_radius`, `cost_scaling_factor` | 0.45 m, 4.0 |
| velocity_smoother | limites | ±0.45 m/s, ±1.2 rad/s |

</details>

---

## Árvore de comportamentos

O nó [`mission_bt`](meu_robo_description/mission_bt_node.py) avalia a árvore abaixo **dez vezes por segundo**, em relógio monotônico do sistema (tempo real, não o tempo simulado), porque é assim que o avaliador mede a prova:

```mermaid
flowchart TB
    R["Missão<br/>sequência com memória"] --> W["Aguardar sistema"]
    R --> S["Iniciar prova"]
    R --> L{"Laço da missão<br/>seletor reavaliado a cada tick"}
    L --> F["Missão encerrada?"]
    L --> DR["SuccessIsRunning"]
    DR --> RP["Replanejar<br/>sequência"]
    RP --> RN["Precisa de plano?"]
    RP --> SB["Enviar plano<br/>get_task + planejador + submit_plan"]
    RP --> AK["Confirmar replanejamento<br/>replan_ack"]
    L --> DE["SuccessIsRunning"]
    DE --> EX["Executar tarefa<br/>sequência"]
    EX --> SN["Escolher próxima tarefa"]
    EX --> GS["Ir até a estação<br/>navigate + Nav2 até o ARRIVED"]
    EX --> CT["Concluir tarefa<br/>complete até o TASK_COMPLETED"]
    L --> ID["Aguardar"]
```

<details>
<summary><b>Árvore em texto, com os tipos do py_trees</b></summary>

<br>

```text
Missão                         Sequence(memory=True)
├── Aguardar sistema           WaitSystemReady
├── Iniciar prova              StartChallenge
└── Laço da missão             Selector(memory=False)   ← reavaliado do 1º filho a cada tick
    ├── Missão encerrada?      MissionFinished
    ├── Replanejar (contínuo)  SuccessIsRunning
    │   └── Replanejar         Sequence(memory=True)
    │       ├── Precisa de plano?          ReplanNeeded
    │       ├── Enviar plano               SubmitPlan
    │       └── Confirmar replanejamento   AckReplan
    ├── Executar (contínuo)    SuccessIsRunning
    │   └── Executar tarefa    Sequence(memory=True)
    │       ├── Escolher próxima tarefa    SelectNextTask
    │       ├── Ir até a estação           GoToStation
    │       └── Concluir tarefa            CompleteTask
    └── Aguardar               Idle (sempre RUNNING)
```

</details>

| Comportamento | O que faz |
|---|---|
| Aguardar sistema | Espera a missão, os serviços do avaliador, o avaliador inscrito em `/challenge04/commands`, o `bt_navigator` ativo e a TF `map → base_footprint` |
| Iniciar prova | Chama `/challenge04/start` (com nova tentativa a cada 2 s) e marca o instante de início |
| Precisa de plano? | Verdadeiro se falta plano aceito para a fase atual e ainda há tentativas (até 3) |
| Enviar plano | Lê a missão (`get_task`), calcula a ordem ótima, valida e envia `submit_plan` |
| Confirmar replanejamento | Após o evento dinâmico, envia `replan_ack` e espera a confirmação |
| Escolher próxima tarefa | Primeira tarefa do plano não concluída, com dependências cumpridas e estação desbloqueada |
| Ir até a estação | Pede `navigate` ao avaliador e envia a meta ao Nav2 em paralelo; termina com o `ARRIVED` |
| Concluir tarefa | Envia `complete` e espera o `TASK_COMPLETED`, com reenvio |

**Prioridade do replanejamento.** Como o seletor do laço é reavaliado a cada tick, replanejar tem prioridade sobre executar. Quando chega o `DYNAMIC_CHANGE`, o objetivo em andamento no Nav2 é cancelado. Em seguida, um novo plano é calculado a partir da posição atual do robô e enviado ao avaliador, e só então a execução recomeça.

**Chegada às estações.** O pedido `navigate` informa ao avaliador qual é a estação-alvo, e a meta enviada ao Nav2 leva o robô até lá. O comportamento só termina com sucesso quando o avaliador confirma a chegada (`ARRIVED`), medida pela pose verdadeira. Se o Nav2 não alcançar o ponto exato da estação, o nó tenta, em sequência, oito pontos ao redor dela a 0.35 m, começando pelos mais próximos do robô. Cada meta tem tempo limite de 180 s.

### Estado da missão

O estado da prova (tarefas, concluídas, estações bloqueadas, fase, plano aceito, versão) fica em [`mission_state.py`](meu_robo_description/mission_state.py), alimentado por `/challenge04/mission`, `/challenge04/events` e `/challenge04/score`. Retratos antigos da missão são ignorados, e os conjuntos de tarefas concluídas e de estações bloqueadas só crescem. Assim, uma mensagem atrasada não desfaz o replanejamento.

---

## Planejamento das tarefas

O [`mission_planner.py`](meu_robo_description/mission_planner.py) calcula a ordem de menor percurso entre as estações das tarefas pendentes, partindo da posição atual do robô e respeitando as dependências (uma entrega só depois da coleta correspondente, por exemplo).

- **Algoritmo:** busca em profundidade com memorização sobre (tarefas restantes, última tarefa). É exata e muito rápida para o tamanho da missão (até sete tarefas).
- **Custo:** distâncias euclidianas entre estações, o mesmo critério que o avaliador usa para medir a eficiência da sequência.
- **Validação local:** antes de enviar, o plano é conferido (todas as pendentes, nenhuma repetida, dependências em ordem).
- **Aproximação à estação:** quando o robô está a menos de 0.3 m de uma estação, a rota parte da própria estação. Assim, o pequeno erro de localização não altera a comparação feita pelo avaliador.

| Cenário | Ordem calculada | Percurso |
|---|---|---|
| Missão padrão, saindo de `HOME` | T1 → T5 → T3 → T2 → T4 | 14.90 m |
| Após o evento (T1 e T5 concluídas, saindo de `AUDIT`) | T3 → T6 → T2 → T4 → T7 | 11.96 m |

O nó de missão não guarda coordenadas fixas: estações e tarefas são lidas do avaliador. Por isso ele funciona com o cenário padrão, com `mission.randomize: true` e com `require_plan_submission: false`. Neste último caso, ele apenas segue a sequência imposta pelo avaliador.

---

## Robustez da execução

Várias decisões protegem a pontuação contra situações que um teste rápido não revela:

| Risco | Mitigação |
|---|---|
| Pedir navegação para uma estação bloqueada (perda definitiva dos 6 pontos de replanejamento) | O nó só envia `navigate` para estações fora da lista de bloqueio. Perto do instante previsto do evento, retém o pedido (de 2 s antes até no máximo 15 s depois) até o evento chegar, enquanto o robô continua se deslocando |
| Comando perdido ou recusado | Todo comando espera a resposta correspondente em `/challenge04/events`, com tempo limite e reenvio |
| Primeira mensagem perdida na descoberta do DDS | O nó confere se o avaliador já está inscrito no tópico de comandos antes de publicar |
| Robô seguindo uma meta antiga | Ao replanejar, encerrar a prova ou desligar o nó, o objetivo ativo do Nav2 é cancelado |
| Falha de navegação | Tempo limite por meta, oito pontos de aproximação alternativos e, no modo manual, pausa de 20 s para a estação que falhou, dando a vez a outras tarefas liberadas |
| Nota de tempo reduzida após o fim | O nó nunca chama `/challenge04/get_score` depois do fim; a pontuação final vem do evento `FINISHED` e de `/challenge04/score` |
| Plano recusado repetidamente | Após três falhas na fase, o robô segue a ordem calculada localmente em vez de ficar parado |

---

## Instalação

### Pré-requisitos

| Requisito | Versão |
|---|---|
| Sistema operacional | Ubuntu 22.04 LTS (nativo ou WSL2 com WSLg) |
| ROS 2 | Humble Hawksbill (`ros-humble-desktop`) |
| Simulador | Gazebo Classic 11 |
| Pacotes externos | [`warehouse_task_challenge`](https://github.com/davihdsantos/warehouse_task_challenge) e [`aws-robomaker-small-warehouse-world`](https://github.com/aws-robotics/aws-robomaker-small-warehouse-world) (branch `ros2`) |

### Dependências

Com o ROS 2 Humble instalado, o `rosdep` resolve as dependências a partir dos `package.xml` (próximo passo).

<details>
<summary><b>Lista completa de pacotes do sistema (referência)</b></summary>

<br>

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

O `xterm` abre a janela do teleop usada no mapeamento. O PlotJuggler só é necessário para os gráficos das práticas 04 e 05.

</details>

### Workspace e compilação

O mundo do galpão (AWS), o pacote do desafio e este repositório ficam no mesmo workspace:

```bash
# Criar o workspace e clonar os três repositórios
mkdir -p ~/robotica_ws/src && cd ~/robotica_ws/src
git clone --depth 1 --branch ros2 https://github.com/aws-robotics/aws-robomaker-small-warehouse-world.git
git clone https://github.com/davihdsantos/warehouse_task_challenge.git
git clone --branch atividade_final https://github.com/BiaMouraa/robotica.git

# Instalar dependências e compilar
cd ~/robotica_ws
sudo rosdep init   # apenas na primeira vez na máquina
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build

# Carregar o ambiente e definir o atalho para este repositório
source install/setup.bash
export REPO=~/robotica_ws/src/robotica
```

> [!IMPORTANT]
> Os comandos das próximas seções supõem `source ~/robotica_ws/install/setup.bash` em **cada terminal** e a variável `REPO` apontando para este repositório.

### Configuração do desafio

O README do desafio pede que as opções da prova sejam definidas no arquivo `warehouse_task_challenge/config/challenge.yaml`. O arquivo original vem com outros valores (`robot_name: "my_robot"`, plano e evento dinâmico desligados), então **é obrigatório editá-lo**. Os valores usados na tarefa final são:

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

O `robot_name` precisa ser exatamente `meu_robo`, porque é por esse nome que o avaliador encontra a pose verdadeira do robô. Depois de editar o arquivo, rode `colcon build` de novo, já que o launch do desafio lê a cópia instalada.

<details>
<summary><b>Instalação no WSL sem permissão de administrador</b></summary>

<br>

A pasta [`scripts/`](scripts) contém utilitários usados nas práticas 05.1 e 05.2 para instalar pacotes **sem `sudo`**. Eles baixam os `.deb` e os extraem em `~/ros_overlay`.

| Script | Função |
|---|---|
| `scripts/env_wsl.sh` | Carregar com `source`: prioriza o overlay em `~/ros_overlay` nas variáveis do ROS |
| `scripts/setup_wsl.sh` | Baixa o `robot_localization` e as dependências dele, e copia o repositório para `~/pratica5_ws` |
| `scripts/install_slam_toolbox.sh` | Baixa o `slam_toolbox` e partes do Nav2 (versões fixas) |
| `scripts/install_ceres.sh`, `scripts/install_slam_sysdeps.sh` | Bibliotecas de sistema do solver Ceres usadas pelo `slam_toolbox` |
| `scripts/run_all_slam.sh` | Sobe a simulação, o SLAM e o teleop da Prática 05.2 de uma vez |

Execute os scripts diretamente (`./scripts/<nome>.sh`) ou com `bash`; o `env_wsl.sh` deve ser carregado com `source`. Com acesso de administrador, prefira o `apt`.

</details>

---

## Execução

### Tarefa completa

Com o `challenge.yaml` configurado e o workspace compilado:

**Terminal 1:** Gazebo, galpão, obstáculos e avaliador.

```bash
ros2 launch warehouse_task_challenge arena.launch.py
```

**Terminal 2:** robô, localização, Nav2, RViz e missão.

```bash
ros2 launch meu_robo_description tarefa_final.launch.py
```

```mermaid
flowchart TB
    T1["Terminal 1<br/>arena.launch.py"] --> G["Gazebo · galpão · obstáculos · avaliador"]
    T2["Terminal 2<br/>tarefa_final.launch.py"] --> C["verifica o mapa"]
    C --> P1["galpao.launch.py<br/>robô em HOME · sensores · sensor_prep · EKF"]
    C --> P3["mission_bt<br/>espera tudo pronto e inicia a prova"]
    C -- "5 s após o início do launch (nav2_delay)" --> P2["nav2_galpao.launch.py<br/>map_server · AMCL · Nav2 · RViz"]
    P2 --> P3
    G -.-> P3
```

O `tarefa_final.launch.py` faz o seguinte:

1. Verifica se o mapa existe.
2. Inclui o `galpao.launch.py`, que insere o robô em `HOME` com sensores ruidosos, o `sensor_prep_node` e o EKF.
3. Depois de `nav2_delay` segundos, inclui o `nav2_galpao.launch.py`: servidor de mapa, AMCL com pose inicial em `HOME`, pilha do Nav2 e RViz.
4. Inicia o nó `mission_bt`, que espera sozinho até que a missão, os serviços do avaliador, o Nav2 e a localização estejam prontos, inicia a prova e conduz a missão até o fim.

> [!TIP]
> Para uma nova tentativa, encerre os dois terminais (<kbd>Ctrl</kbd>+<kbd>C</kbd>) e suba tudo de novo. Isso garante que o robô volte a `HOME`, onde o AMCL supõe que ele está ao iniciar.

### Acompanhamento da prova

O progresso aparece no log do `mission_bt`: próxima tarefa, chegadas, replanejamento e, ao final, a pontuação por critério. Também é possível acompanhar o avaliador diretamente:

```bash
ros2 topic echo /challenge04/events
ros2 topic echo /challenge04/score
```

> [!NOTE]
> Ao cancelar um objetivo, por exemplo durante o replanejamento, o Nav2 do Humble registra `Failed to get result for follow_path in node halt!`. A mensagem é esperada nesse caso e não indica falha.

### Argumentos do launch

| Argumento do `tarefa_final.launch.py` | Padrão | Efeito |
|---|---|---|
| `map` | `maps/galpao.yaml` instalado | Mapa usado pelo Nav2 |
| `params_file` | `config/nav2_params.yaml` instalado | Parâmetros do Nav2 |
| `mission_params` | `config/mission_bt.yaml` instalado | Parâmetros do nó de missão |
| `rviz` | `true` | Abre o RViz com a visualização do Nav2 |
| `mission` | `true` | `false` sobe tudo, menos o nó de missão |
| `auto_start` | `true` | `false` faz o nó esperar que alguém chame `/challenge04/start` |
| `nav2_delay` | `5.0` | Segundos entre o robô e o Nav2 |
| `noise_scale` | `2.0` | Ruído da IMU (inclusive o yaw), do GPS e da câmera |
| `lidar_noise_scale` | `2.0` | Ruído do lidar 2D |
| `odom_noise` | `1.05` | Viés de 5 % no diâmetro das rodas |
| `camera` | `false` | Liga a câmera (desligada para aliviar o Gazebo) |

Os parâmetros do nó de missão ficam em [`config/mission_bt.yaml`](config/mission_bt.yaml), todos comentados. Os principais:

| Parâmetro | Valor | Significado |
|---|---|---|
| `tick_rate_hz` | 10.0 | Frequência da árvore |
| `approach_radius` / `approach_count` | 0.35 m / 8 | Pontos de aproximação alternativos ao redor da estação |
| `nav_timeout_sec` | 180.0 s | Tempo máximo de cada meta do Nav2 (relógio real; folga para simulação lenta) |
| `command_timeout_sec` | 3.0 s | Espera pela resposta do avaliador antes de reenviar |
| `event_guard_sec` / `event_guard_max_hold_sec` | 2.0 s / 15.0 s | Janela de proteção em torno do evento dinâmico |
| `station_cooldown_sec` | 20.0 s | Pausa para uma estação que falhou (modo manual) |
| `max_plan_attempts` | 3 | Tentativas de plano por fase antes da contingência |
| `snap_to_station_m` | 0.3 m | Distância para a rota partir da própria estação |

<details>
<summary><b>Execução por partes, para depuração</b></summary>

<br>

Com o Terminal 1 do desafio aberto, as peças podem ser iniciadas separadamente, cada uma em um terminal:

```bash
# Robô no galpão (sensores, EKF)
ros2 launch meu_robo_description galpao.launch.py
```

```bash
# Nav2 com o mapa do galpão e RViz
ros2 launch meu_robo_description nav2_galpao.launch.py
```

```bash
# Nó de missão
ros2 run meu_robo_description mission_bt --ros-args \
  --params-file "$REPO/config/mission_bt.yaml" -p use_sim_time:=true
```

Para testar só a navegação, não inicie o nó de missão e envie uma meta pelo **Nav2 Goal** do RViz ou pelo terminal (exemplo: `RACK_A`, em (−3.9, −0.96)):

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: -3.9, y: -0.96}, orientation: {w: 1.0}}}}"
```

Os obstáculos móveis só começam a se mover depois que a prova é iniciada:

```bash
ros2 service call /challenge04/start std_srvs/srv/Trigger "{}"
```

</details>

<details>
<summary><b>Solução de problemas comuns</b></summary>

<br>

| Sintoma | Causa provável | Ação |
|---|---|---|
| `Package 'meu_robo_description' not found` | Workspace não carregado no terminal | `source ~/robotica_ws/install/setup.bash` |
| O launch para avisando que o mapa não existe | `maps/galpao.yaml` não instalado | Rode `colcon build` na raiz do workspace |
| O avaliador não encontra o robô | `robot_name` diferente de `meu_robo` | Corrija o `challenge.yaml` e rode `colcon build` |
| `No executable found` ao iniciar `mission_bt` ou `sensor_prep_node` | Pacote não compilado, ou permissão de execução perdida ao copiar os arquivos (por exemplo, a partir do Windows) | `chmod +x $REPO/meu_robo_description/*_node.py` e rode `colcon build` |
| Robô perdido no mapa logo no início | Robô fora de `HOME` (por exemplo, após uma tentativa anterior) | Encerre tudo e suba de novo |
| `spawn_entity` esperando por `/spawn_entity` | Gazebo do desafio não iniciado, ou instância antiga presa | Suba o Terminal 1 primeiro; se preciso, `killall -9 gzserver gzclient` |
| Simulação muito lenta (WSL, máquina modesta) | Gazebo abaixo do tempo real | Mantenha `camera:=false` e `rviz:=false` se não precisar; os tempos limite do `mission_bt` já têm folga |

</details>

---

## Testes

### Testes unitários

Os módulos do planejador e do estado da missão não dependem do ROS e podem ser testados diretamente, **na raiz do repositório**:

```bash
cd "$REPO"
python3 -m pytest test/
```

São **16 testes**:

| Arquivo | Testes | O que confere |
|---|---:|---|
| [`test/test_mission_planner.py`](test/test_mission_planner.py) | 7 | Rota ótima igual à da força bruta (missão inicial e fase dinâmica), agrupamento das entregas, dependência impossível, validação de planos, escolha da próxima tarefa, pontos de aproximação |
| [`test/test_mission_state.py`](test/test_mission_state.py) | 9 | Evento `STARTED`, plano pendente, `DYNAMIC_CHANGE` com novo plano e confirmação, missão antiga ignorada, conjuntos que só crescem, modo automático, eventos novos, navegação bloqueada, fim e `RESET` |

> [!NOTE]
> Use `python3 -m pytest` na raiz (o `-m` coloca o repositório no caminho de importação). O `colcon test` executa apenas os linters do ament, não estes testes.

### Teste de integração sem Gazebo

[`test/integracao/rodar_cenario.sh`](test/integracao/rodar_cenario.sh) executa o **avaliador original** do desafio junto com o nó de missão e um simulador simples ([`simulador_falso.py`](test/integracao/simulador_falso.py)), que faz o papel do robô, do Nav2 e da localização. Ele exige o workspace compilado e carregado, mas não precisa do Gazebo:

```bash
# Cenário padrão (modo manual, evento aos 20 s)
bash test/integracao/rodar_cenario.sh

# Modo automático com evento aos 30 s
MODO_MANUAL=false ATRASO_EVENTO=30.0 bash test/integracao/rodar_cenario.sh

# Missão sorteada com mais falhas de navegação
ALEATORIO=true SEMENTE=7 CHANCE_FALHA_NAV=0.3 bash test/integracao/rodar_cenario.sh
```

O simulador acrescenta erro de localização e falhas de navegação sorteadas. Ao final, o script mostra a pontuação e termina com código 0 somente se a missão foi concluída sem nenhuma tentativa de ir à estação bloqueada. O teste usa o `ROS_DOMAIN_ID` 77 e apenas a máquina local, para não interferir em uma simulação aberta ao mesmo tempo.

<details>
<summary><b>Variáveis aceitas pelo script</b></summary>

<br>

| Variável | Padrão | Significado |
|---|---|---|
| `MODO_MANUAL` | `true` | `require_plan_submission` do avaliador |
| `ATRASO_EVENTO` | `20.0` | Atraso do evento dinâmico (s) |
| `ALEATORIO` | `false` | Sorteia a missão |
| `SEMENTE` | `1` | Semente do sorteio |
| `VELOCIDADE` | `0.9` | Velocidade do robô simulado (m/s) |
| `ERRO_X` / `ERRO_Y` | `0.1` / `-0.05` | Erro de localização simulado (m) |
| `CHANCE_FALHA_NAV` | `0.1` | Probabilidade de uma meta abortar |
| `TEMPO_LIMITE` | `300` | Tempo máximo do cenário (s) |
| `ROS_DOMAIN_ID_TESTE` | `77` | Domínio DDS isolado do teste |

</details>

---

## Evolução das práticas

```mermaid
flowchart LR
    P1["P01<br/>URDF"] --> P2["P02<br/>tração diferencial"] --> P3["P03<br/>controle de pose"] --> P4["P04<br/>sensores com ruído"] --> P51["P05.1<br/>EKF"] --> P52["P05.2<br/>SLAM"] --> FIN["Final<br/>Nav2 + BT"]
```

| Prática | Branch | O que foi desenvolvido | Onde aparece na tarefa final |
|---|---|---|---|
| 01 | [`atividade_pratica_1`](https://github.com/BiaMouraa/robotica/tree/atividade_pratica_1) | Modelo do robô em URDF e lançamento no Gazebo | Base do modelo `meu_robo` (geometria, massas e inércias) inserido no galpão |
| 02 | [`atividade_pratica_2`](https://github.com/BiaMouraa/robotica/tree/atividade_pratica_2) | Tração diferencial no Gazebo, com plugin de acionamento, `/cmd_vel` e odometria | O plugin executa os comandos do Nav2 e produz a odometria das rodas, hoje no modo encoder e com viés |
| 03 | [`atividade_pratica_3`](https://github.com/BiaMouraa/robotica/tree/atividade_pratica_3) | Controle de pose ponto a ponto (`pose_control_node`) e missão por pontos de passagem | Não roda na tarefa final: o controlador foi substituído pelo Nav2, e a ideia de missão como sequência de metas evoluiu para a árvore de comportamentos |
| 04 | [`atividade_pratica_4`](https://github.com/BiaMouraa/robotica/tree/atividade_pratica_4) | Modelo em xacro com lidar, IMU, GPS e câmera ruidosos; trajetória em oito; PlotJuggler e RViz | O lidar alimenta o AMCL e os costmaps; a IMU entra no EKF; os parâmetros de ruído impõem as incertezas da prova |
| 05.1 | [`atividade_pratica_5`](https://github.com/BiaMouraa/robotica/tree/atividade_pratica_5) | Estimação de estados com o EKF do `robot_localization` e o `sensor_prep_node` | O mesmo nó e o mesmo filtro, adaptados em `ekf_galpao.yaml`, publicam `odom → base_footprint` |
| 05.2 | [`atividade_pratica_5_2`](https://github.com/BiaMouraa/robotica/tree/atividade_pratica_5_2) e [`atividade_pratica_5_2_run`](https://github.com/BiaMouraa/robotica/tree/atividade_pratica_5_2_run) | SLAM com o `slam_toolbox`, odometria verdadeira para comparação, teleop e script de execução | `slam.launch.py` e `teleop.launch.py` construíram o mapa do galpão |
| Final | `atividade_final` | Integração no galpão, Nav2, árvore de comportamentos, planejador e testes | `galpao.launch.py`, `nav2_galpao.launch.py`, `tarefa_final.launch.py` e os módulos `mission_*` |

Os materiais específicos das práticas continuam nesta branch. O `gazebo.launch.py` e o `trajectory_eight.launch.py` reproduzem as práticas 04 e 05.1. O [`docs/PRATICA_05_2_SLAM.md`](docs/PRATICA_05_2_SLAM.md) descreve a Prática 05.2 (`slam_sim.launch.py`).

---

## Problemas encontrados e lições

| Problema | Solução adotada |
|---|---|
| Odometria que não errava | `odometry_source` configurado como encoder |
| Velocidade sem sinal e orientação perfeita da IMU | `sensor_prep_node` recalcula a velocidade e perturba a orientação |
| Duas fontes para a mesma TF | Plugin com `publish_odom_tf:=false` no galpão |
| Geometria do robô distorcendo a odometria | Rodas movidas para a origem da base e centro de massa reposicionado |
| Frames `map` e `world` desalinhados | Robô sempre nasce em `HOME` virado para +x; AMCL com a mesma pose |
| Estações dentro da área de inflação | Tolerância do planejador global e pontos de aproximação alternativos |
| Corrida com o evento dinâmico | Janela de proteção em torno do instante previsto do evento |
| Primeira mensagem perdida | Espera pela inscrição do avaliador e confirmação de cada comando |
| Erro de localização afetando a eficiência da rota | Rota parte da estação quando o robô está a menos de 0.3 m |
| Simulação lenta estourando o tempo limite | `nav_timeout_sec` ampliado de 90 para 180 s (relógio real) |
| Tempo da prova contando depois do fim (avaliador) | Nunca chamar `get_score` depois do `FINISHED` |

<details>
<summary><b>Odometria que não errava</b></summary>

<br>

O plugin de tração diferencial do Gazebo, no modo padrão, publica a pose verdadeira como odometria, e o viés aplicado ao diâmetro das rodas simplesmente não aparecia. A solução foi configurar `odometry_source` como encoder. Assim, a odometria passa a ser integrada pelas rodas e acumula deriva de verdade.

</details>

<details>
<summary><b>Velocidade sem sinal e orientação perfeita</b></summary>

<br>

No modo encoder, o plugin informa a velocidade linear sempre positiva, mesmo quando o robô anda de ré, e o plugin da IMU não acrescenta ruído à orientação. O `sensor_prep_node` recalcula a velocidade com sinal a partir da variação da pose e perturba a orientação da IMU com covariância coerente, antes de entregar tudo ao EKF.

</details>

<details>
<summary><b>Duas fontes para a mesma TF</b></summary>

<br>

Com o EKF publicando `odom → base_footprint`, o plugin do Gazebo precisa deixar de publicá-la; caso contrário, a árvore de transformações alterna entre as duas estimativas. No galpão, o argumento `publish_odom_tf` do xacro é desligado para que apenas o EKF publique essa transformação.

</details>

<details>
<summary><b>Geometria do robô</b></summary>

<br>

As rodas estavam 0.10 m à frente da origem da base, mas o plugin de tração diferencial supõe que o frame da base fica sobre o eixo das rodas, o que distorce a odometria nas curvas. As rodas foram movidas para a origem da base, e o centro de massa foi reposicionado entre o eixo e a roda de apoio traseira, mantendo o robô estável nas frenagens.

</details>

<details>
<summary><b>Coerência entre os frames <code>map</code> e <code>world</code></b></summary>

<br>

O avaliador descreve as estações no frame `world` do Gazebo, enquanto o robô navega no frame `map`. Os dois só coincidem se o robô nascer em `HOME` virado para +x tanto no mapeamento quanto na prova, e se o AMCL começar com essa mesma pose. Isso foi fixado nos launches e documentado em [Mapeamento do galpão](#mapeamento-do-galpão).

</details>

<details>
<summary><b>Estações próximas das estantes</b></summary>

<br>

As estações de coleta ficam junto às faces das estantes, dentro da área de segurança (inflação) do costmap, onde o Nav2 pode recusar a meta exata. A tolerância do planejador global e os pontos de aproximação alternativos contornam o problema sem reduzir a margem de segurança, já que o avaliador aceita a chegada a até 0.65 m.

</details>

<details>
<summary><b>Corrida com o evento dinâmico</b></summary>

<br>

O bloqueio de `PACK_A` acontece por tempo. Se um pedido `navigate` para essa estação fosse enviado no mesmo instante, ele poderia chegar ao avaliador logo depois do bloqueio e custar os seis pontos de replanejamento. A janela de proteção descrita em [Robustez da execução](#robustez-da-execução) eliminou esse risco.

</details>

<details>
<summary><b>Primeira mensagem perdida</b></summary>

<br>

Logo após o início, a primeira publicação em `/challenge04/commands` às vezes não chegava ao avaliador, porque a descoberta do DDS ainda não tinha terminado. O nó passou a esperar a inscrição do avaliador no tópico e a confirmar cada comando pelos eventos.

</details>

<details>
<summary><b>Erro de localização e eficiência da rota</b></summary>

<br>

Por causa do pequeno erro de localização, o plano calculado a partir da posição estimada às vezes diferia do que o avaliador considerava ótimo, custando alguns centésimos de ponto. A aproximação para a estação mais próxima, descrita em [Planejamento das tarefas](#planejamento-das-tarefas), corrigiu isso.

</details>

<details>
<summary><b>Simulação lenta e tempo limite de navegação</b></summary>

<br>

O `mission_bt` mede os tempos limite em relógio real, porque é assim que o avaliador mede a prova. Em máquinas mais lentas, especialmente no WSL, a simulação roda abaixo do tempo real, e metas longas chegavam a estourar o limite de 90 s. O `nav_timeout_sec` foi ampliado para 180 s.

</details>

<details>
<summary><b>Tempo da prova depois do fim (avaliador)</b></summary>

<br>

No avaliador, o tempo decorrido continua contando depois do evento `FINISHED`, e uma chamada a `/challenge04/get_score` feita depois do fim recalcula e reduz a nota de eficiência temporal. O problema foi contornado não chamando esse serviço depois do fim. A correção no próprio avaliador seria congelar o tempo no instante do `FINISHED`, e pode ser proposta como *pull request* ao repositório do desafio.

</details>

<details>
<summary><b>Ambiente de desenvolvimento</b></summary>

<br>

O Gazebo Classic não roda no macOS, e parte do desenvolvimento foi feita nesse sistema. Por isso foram criados o teste de integração sem Gazebo e a validação em Docker. A execução oficial precisa de uma máquina com Ubuntu 22.04.

</details>

---

## Melhorias futuras

**Navegação**

- **Pontuação de tempo.** A velocidade máxima de 0.45 m/s privilegia a segurança. Com o mapa atual, é possível aumentar a velocidade nos corredores largos e trocar o DWB pelo *Regulated Pure Pursuit* ou pelo MPPI, que fazem curvas mais suaves. A troca deve ser validada com os obstáculos móveis ativos.
- **Desvio de obstáculos móveis.** Hoje os obstáculos são tratados como qualquer outro obstáculo do costmap. O `collision_monitor` do Nav2 poderia reduzir a velocidade quando algo se aproxima, e uma camada que estime a velocidade dos obstáculos permitiria desviar com antecedência.
- **Localização.** O AMCL depende da qualidade do mapa e hoje não reinjeta partículas (`recovery_alpha` = 0). Um mapa refeito com mais fechamentos de laço, o `slam_toolbox` em modo de localização ou um ajuste do modelo de movimento com dados de várias execuções reduziriam o erro perto das estantes.

**Missão**

- **Confirmação visual da estação.** A câmera já existe no modelo. Marcadores ArUco nas placas das estações poderiam confirmar a chegada e corrigir a pose localmente.
- **Planejamento por distância real.** O planejador usa distâncias euclidianas porque é assim que o avaliador mede a eficiência da sequência. Para reduzir o tempo de prova, a ordem de execução poderia considerar o comprimento dos caminhos do Nav2 (`ComputePathToPose`), desde que o plano enviado continue respeitando o critério do avaliador.
- **Missões maiores.** A busca exata é adequada para sete tarefas, mas cresce rapidamente. Para missões maiores seria preciso uma heurística, como inserção gulosa seguida de melhoria local.
- **Visualização da árvore.** Com `py_trees_ros`, a árvore poderia ser publicada e acompanhada em tempo real, o que ajudaria na depuração e na apresentação.

**Projeto**

- **Correção no avaliador.** Enviar ao repositório do desafio o *pull request* que congela o tempo no fim da prova.
- **Testes no `colcon test`.** Registrar os testes unitários no `CMakeLists.txt` (`ament_add_pytest_test`), para que rodem junto com os linters.
- **Metadados do pacote.** Definir a licença e o e-mail do mantenedor no `package.xml`.

---

## Equipe

<table>
  <tr>
    <td align="center" width="25%">
      <a href="https://github.com/BiaMouraa"><img src="https://github.com/BiaMouraa.png?size=120" width="88" alt="Beatriz Moura Almeida"></a><br>
      <b>Beatriz Moura Almeida</b><br>
      <sub><a href="https://github.com/BiaMouraa">@BiaMouraa</a></sub>
    </td>
    <td align="center" width="25%">
      <a href="https://github.com/mattheusmendonca"><img src="https://github.com/mattheusmendonca.png?size=120" width="88" alt="Matheus de Mendonça Barbosa"></a><br>
      <b>Matheus de Mendonça Barbosa</b><br>
      <sub><a href="https://github.com/mattheusmendonca">@mattheusmendonca</a></sub>
    </td>
    <td align="center" width="25%">
      <a href="https://github.com/matheusfer0902"><img src="https://github.com/matheusfer0902.png?size=120" width="88" alt="Matheus Ferreira Miranda da Paixão"></a><br>
      <b>Matheus Ferreira Miranda da Paixão</b><br>
      <sub><a href="https://github.com/matheusfer0902">@matheusfer0902</a></sub>
    </td>
    <td align="center" width="25%">
      <a href="https://github.com/aureliomaciel"><img src="https://github.com/aureliomaciel.png?size=120" width="88" alt="Aurélio Batista Maciel Filho"></a><br>
      <b>Aurélio Batista Maciel Filho</b><br>
      <sub><a href="https://github.com/aureliomaciel">@aureliomaciel</a></sub>
    </td>
  </tr>
</table>

### O que cada integrante fez

O projeto final foi dividido em quatro frentes, que se encaixam na arquitetura descrita acima:

| Integrante | Frente na tarefa final | O que fez |
|---|---|---|
| Aurélio Batista Maciel Filho | Integração com o desafio e execução oficial | Preparou o workspace com o `warehouse_task_challenge` e o mundo da AWS, configurou o `challenge.yaml` (nome do robô, envio de plano e evento dinâmico) e o `galpao.launch.py`, que insere o robô em `HOME` alinhado ao frame do avaliador. Conduziu a execução oficial no Gazebo, gravou o vídeo e analisou a pontuação obtida. |
| Beatriz Moura Almeida | Robô, sensores e estimação de estado | Adaptou o modelo xacro e os ruídos para o galpão (odometria por encoder com viés, IMU, lidar e GPS), ajustou o `sensor_prep_node` (velocidade com sinal e ruído na orientação da IMU) e configurou o EKF do galpão (`ekf_galpao.yaml`), garantindo uma única fonte para `odom → base_footprint`. Montou o `tarefa_final.launch.py`, que sobe toda a pilha do robô em um único comando. |
| Matheus de Mendonça Barbosa | Mapa, navegação e decisão | Construiu o mapa do galpão com o `slam_toolbox` e configurou o Nav2 (AMCL, NavFn, DWB e costmaps), incluindo os pontos de aproximação para as estações próximas das estantes. Implementou a árvore de comportamentos do `mission_bt` e o planejador exato das tarefas (`mission_planner.py`). |
| Matheus Ferreira Miranda da Paixão | Replanejamento, robustez, testes e documentação | Implementou o tratamento do evento dinâmico e as proteções da missão: estado da prova (`mission_state.py`), janela de proteção em torno do bloqueio, confirmação e reenvio de comandos, cancelamento das metas do Nav2 e plano de contingência. Escreveu os testes unitários e o teste de integração sem Gazebo, fez a validação em Docker e produziu a documentação e a apresentação do projeto. |


---

## Estrutura do repositório

<details>
<summary><b>Árvore de arquivos comentada</b></summary>

<br>

```text
.
├── CMakeLists.txt                 pacote ament_cmake; instala launch, config, urdf, worlds, maps e os nós
├── package.xml                    metadados e dependências do meu_robo_description
├── setup.py                       arquivo vazio, sem uso (o build é ament_cmake)
├── .gitattributes                 força LF (scripts com CRLF quebram o shebang no Linux)
├── config/
│   ├── nav2_params.yaml           Nav2: AMCL, costmaps, NavFn, DWB, velocity_smoother
│   ├── mission_bt.yaml            parâmetros do nó de missão
│   ├── ekf_galpao.yaml            EKF da tarefa final (rodas + IMU)
│   ├── ekf.yaml                   EKF das práticas 04/05.1 (rodas + IMU + GPS)
│   ├── mapper_params_*.yaml       slam_toolbox (mapeamento e localização)
│   ├── slam.rviz, sensores.rviz   configurações do RViz
│   ├── sensores.plotjuggler.xml   layout do PlotJuggler
│   └── pose_control.yaml, trajectory_eight.yaml, mission_waypoints.yaml,
│       diff_drive_controller.yaml práticas anteriores (registro histórico)
├── docs/
│   ├── PRATICA_05_2_SLAM.md       roteiro da Prática 05.2
│   ├── apresentacao.html          slides da apresentação do projeto (abrir no navegador)
│   └── media/                     banner, mapa, capturas, GIF e vídeo da execução oficial
├── launch/
│   ├── tarefa_final.launch.py     tarefa final completa (robô, Nav2 e missão)
│   ├── galpao.launch.py           robô no galpão com sensores ruidosos e EKF
│   ├── nav2_galpao.launch.py      mapa, AMCL, Nav2 e RViz
│   ├── slam.launch.py             slam_toolbox (mapeamento ou localização)
│   ├── teleop.launch.py           teleop pelo teclado em uma janela xterm
│   └── gazebo.launch.py, trajectory_eight.launch.py, slam_sim.launch.py   práticas
├── maps/                          mapa do galpão usado pelo Nav2 (galpao.yaml + galpao.pgm)
├── meu_robo_description/
│   ├── mission_bt_node.py         árvore de comportamentos da missão (executável mission_bt)
│   ├── mission_planner.py         ordem ótima das tarefas e validação do plano
│   ├── mission_state.py           estado da prova a partir das mensagens do avaliador
│   ├── sensor_prep_node.py        preparação das medidas para o EKF
│   └── gt_odom_node.py, pose_control_node.py, trajectory_eight_node.py   práticas
├── scripts/                       instalação e execução das práticas no WSL
├── test/
│   ├── test_mission_planner.py    testes do planejador
│   ├── test_mission_state.py      testes do estado da missão
│   └── integracao/                avaliador real + simulador falso, sem Gazebo
├── urdf/
│   ├── meu_robo.urdf.xacro        modelo do robô com sensores e ruídos (usado pelos launches)
│   └── meu_robo.urdf              modelo original da Prática 02 (registro histórico)
└── worlds/                        mundos das práticas 04 (sensores) e 05.2 (slam)
```

Todo o código está comentado em português, com a explicação das decisões tomadas em cada módulo.

</details>

---

## Referências

- [Desafio `warehouse_task_challenge`](https://github.com/davihdsantos/warehouse_task_challenge)
- [AWS RoboMaker Small Warehouse World](https://github.com/aws-robotics/aws-robomaker-small-warehouse-world)
- [Documentação do ROS 2 Humble](https://docs.ros.org/en/humble/)
- [Nav2: documentação oficial](https://docs.nav2.org/)
- [`py_trees`: documentação](https://py-trees.readthedocs.io/)
- [`robot_localization`: documentação](https://docs.ros.org/en/humble/p/robot_localization/)
- [`slam_toolbox`](https://github.com/SteveMacenski/slam_toolbox)
- [`gazebo_ros_pkgs` (plugins do Gazebo Classic para ROS 2)](https://github.com/ros-simulation/gazebo_ros_pkgs/wiki)
- SIEGWART, R.; NOURBAKHSH, I. R.; SCARAMUZZA, D. *Introduction to Autonomous Mobile Robots*. 2. ed. MIT Press, 2011.
- THRUN, S.; BURGARD, W.; FOX, D. *Probabilistic Robotics*. MIT Press, 2005.

---

## Licença

A licença do projeto ainda não foi definida (o campo `<license>` do `package.xml` está pendente). Até lá, o conteúdo é de uso acadêmico da equipe. Para definir uma licença, adicione o arquivo `LICENSE` na raiz e atualize o `package.xml`. O desafio `warehouse_task_challenge` e o mundo da AWS têm licenças próprias.

<div align="center">

<br>

<sub>Desenvolvido para a disciplina de Robótica · Centro de Informática · UFPB</sub>

</div>
