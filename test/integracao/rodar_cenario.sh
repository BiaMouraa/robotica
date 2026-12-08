#!/bin/bash
# Teste de integração da missão sem Gazebo: avaliador real + simulador falso
# + nó de missão (mission_bt). Requer o workspace compilado e carregado
# (source install/setup.bash) com meu_robo_description e warehouse_task_challenge.
#
# Uso:
#   bash test/integracao/rodar_cenario.sh
#
# Variáveis de ambiente opcionais (valores padrão entre parênteses):
#   MODO_MANUAL      true: equipe envia o plano; false: plano do avaliador (true)
#   ATRASO_EVENTO    segundos até o evento dinâmico (20.0)
#   ALEATORIO        true para sortear estações e tarefas (false)
#   SEMENTE          semente do sorteio e das falhas simuladas (1)
#   VELOCIDADE       velocidade do robô simulado em m/s (0.9)
#   ERRO_X, ERRO_Y   erro fixo da localização em metros (0.1, -0.05)
#   CHANCE_FALHA_NAV probabilidade de o Nav2 falso abortar um objetivo (0.1)
#   TEMPO_LIMITE     tempo máximo do teste em segundos (300)
#
# O teste roda em um ROS_DOMAIN_ID próprio (77) e só na máquina local, para
# não interferir em uma simulação que esteja aberta ao mesmo tempo.
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_TESTE:-77}
export ROS_LOCALHOST_ONLY=1

MODO_MANUAL=${MODO_MANUAL:-true}
ATRASO_EVENTO=${ATRASO_EVENTO:-20.0}
ALEATORIO=${ALEATORIO:-false}
SEMENTE=${SEMENTE:-1}
VELOCIDADE=${VELOCIDADE:-0.9}
ERRO_X=${ERRO_X:-0.1}
ERRO_Y=${ERRO_Y:--0.05}
CHANCE_FALHA_NAV=${CHANCE_FALHA_NAV:-0.1}
TEMPO_LIMITE=${TEMPO_LIMITE:-300}

DIR=$(cd "$(dirname "$0")" && pwd)
CHALLENGE_PREFIX=$(ros2 pkg prefix warehouse_task_challenge) || exit 1
ROBO_PREFIX=$(ros2 pkg prefix meu_robo_description) || exit 1
CHALLENGE_SHARE=$CHALLENGE_PREFIX/share/warehouse_task_challenge
LOGS=$(mktemp -d)
PIDS=()

TAIL=""
encerrar() {
  # SIGINT permite que cada nó encerre de forma limpa (o nó de missão
  # cancela o objetivo de navegação ativo antes de sair). O tail, que
  # ignora SIGINT quando roda em segundo plano, recebe SIGTERM.
  for pid in "${PIDS[@]}"; do kill -INT "$pid" 2>/dev/null; done
  [ -n "$TAIL" ] && kill "$TAIL" 2>/dev/null
  wait 2>/dev/null
}
trap encerrar EXIT

python3 "$DIR/simulador_falso.py" --ros-args \
  -p velocidade:="$VELOCIDADE" -p erro_x:="$ERRO_X" -p erro_y:="$ERRO_Y" \
  -p chance_falha_nav:="$CHANCE_FALHA_NAV" -p semente:="$SEMENTE" \
  > "$LOGS/simulador.log" 2>&1 &
PIDS+=($!)

# Executáveis chamados diretamente (sem o ros2 run) para que o SIGINT
# chegue ao próprio processo do nó.
"$CHALLENGE_PREFIX/lib/warehouse_task_challenge/evaluator" --ros-args \
  -p robot_name:=meu_robo \
  -p stations_file:="$CHALLENGE_SHARE/config/stations.json" \
  -p mission_file:="$CHALLENGE_SHARE/config/mission.json" \
  -p require_plan_submission:="$MODO_MANUAL" \
  -p dynamic_event_enabled:=true -p dynamic_event_delay_sec:="$ATRASO_EVENTO" \
  -p randomize_mission:="$ALEATORIO" -p random_seed:="$SEMENTE" \
  -p color_logs:=false -p visual_debug:=false \
  > "$LOGS/avaliador.log" 2>&1 &
PIDS+=($!)

python3 "$DIR/registrador_eventos.py" "$TEMPO_LIMITE" > "$LOGS/eventos.log" 2>&1 &
REGISTRADOR=$!
tail -f "$LOGS/eventos.log" &
TAIL=$!

sleep 1
"$ROBO_PREFIX/lib/meu_robo_description/mission_bt" --ros-args \
  --params-file "$ROBO_PREFIX/share/meu_robo_description/config/mission_bt.yaml" \
  > "$LOGS/missao.log" 2>&1 &
PIDS+=($!)

wait $REGISTRADOR
STATUS=$?
kill "$TAIL" 2>/dev/null
TAIL=""
echo
grep '^RESULTADO' "$LOGS/eventos.log"
echo "Logs completos em $LOGS (missao.log, avaliador.log, simulador.log, eventos.log)."
exit $STATUS
