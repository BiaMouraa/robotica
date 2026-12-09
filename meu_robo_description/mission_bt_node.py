#!/usr/bin/env python3
"""Nó de missão da tarefa final: árvore de comportamentos sobre o Nav2.

Este nó conduz o robô durante a prova do warehouse_task_challenge. Ele
conversa com o avaliador pelos tópicos e serviços /challenge04/*, decide a
ordem das tarefas com o planejador de mission_planner.py e desloca o robô com
a ação NavigateToPose do Nav2. A decisão de "o que fazer agora" fica em uma
árvore de comportamentos (py_trees), avaliada dez vezes por segundo:

    Missão (sequência)
    ├── Aguardar sistema       missão, avaliador, Nav2 e localização prontos
    ├── Iniciar prova          chama /challenge04/start e sincroniza o relógio
    └── Laço da missão (seletor, reavaliado a cada tick)
        ├── Missão encerrada?  FINISHED recebido -> fim
        ├── Replanejar         falta plano aceito para a fase atual?
        │   ├── Enviar plano               get_task + planejador + submit_plan
        │   └── Confirmar replanejamento   replan_ack após o evento dinâmico
        ├── Executar tarefa
        │   ├── Escolher próxima tarefa
        │   ├── Ir até a estação           navigate + Nav2 até o ARRIVED
        │   └── Concluir tarefa            complete até o TASK_COMPLETED
        └── Aguardar           nada a fazer (ex.: esperando o evento dinâmico)

Como o seletor é reavaliado a cada tick, a necessidade de replanejar (evento
DYNAMIC_CHANGE) interrompe na hora a tarefa em andamento: o objetivo do Nav2
é cancelado, um novo plano é enviado a partir da posição atual e só então a
execução recomeça.

Cuidados de segurança adotados, todos ligados às regras de pontuação:
  * nunca é enviado `navigate` para uma estação bloqueada (perderia os seis
    pontos de replanejamento de forma definitiva);
  * perto do instante previsto para o evento dinâmico, o comando `navigate`
    fica retido por alguns segundos, para não correr o risco de ele chegar ao
    avaliador logo depois do bloqueio; o robô continua andando nesse período;
  * todo comando espera a resposta correspondente em /challenge04/events,
    com tempo limite e reenvio, em vez de supor que deu certo;
  * o nó só começa depois de confirmar que o avaliador está ouvindo o tópico
    de comandos, evitando que a primeira mensagem se perca na descoberta DDS;
  * /challenge04/get_score nunca é chamado depois do fim da prova (no
    avaliador, essa chamada recalcularia o tempo e reduziria a nota).
"""
import json
import math
import time

import py_trees
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

try:
    from meu_robo_description import mission_planner as planner
    from meu_robo_description.mission_state import MissionState
except ImportError:  # execução direta a partir do código-fonte
    import mission_planner as planner
    from mission_state import MissionState

Status = py_trees.common.Status


# ----------------------------------------------------------------------
# Objetivo do Nav2
# ----------------------------------------------------------------------
class NavGoal:
    """Acompanha um objetivo enviado ao Nav2 sem bloquear o tick da árvore.

    O estado evolui por callbacks: 'pending' (aguardando aceite), 'active',
    e por fim 'succeeded', 'aborted', 'canceled' ou 'rejected'.
    """

    def __init__(self, client, pose, logger):
        self.status = 'pending'
        self.sent_at = time.monotonic()
        self._handle = None
        self._cancel_requested = False
        self._logger = logger
        goal = NavigateToPose.Goal()
        goal.pose = pose
        client.send_goal_async(goal).add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        try:
            handle = future.result()
        except Exception as exc:  # falha de comunicação com o Nav2
            self._logger.warning('Nav2 não respondeu ao envio do objetivo: %s' % exc)
            self.status = 'rejected'
            return
        if not handle.accepted:
            self.status = 'rejected'
            return
        self._handle = handle
        self.status = 'active'
        if self._cancel_requested:
            handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future):
        try:
            code = future.result().status
        except Exception as exc:
            self._logger.warning('Falha ao obter o resultado do Nav2: %s' % exc)
            self.status = 'aborted'
            return
        if code == GoalStatus.STATUS_SUCCEEDED:
            self.status = 'succeeded'
        elif code == GoalStatus.STATUS_CANCELED:
            self.status = 'canceled'
        else:
            self.status = 'aborted'

    @property
    def done(self):
        return self.status in ('succeeded', 'aborted', 'canceled', 'rejected')

    def cancel(self):
        """Cancela o objetivo; se o aceite ainda não chegou, cancela assim que chegar."""
        self._cancel_requested = True
        if self._handle is not None and self.status == 'active':
            self._handle.cancel_goal_async()


# ----------------------------------------------------------------------
# Comportamentos
# ----------------------------------------------------------------------
class MissionBehaviour(py_trees.behaviour.Behaviour):
    """Base dos comportamentos: dá acesso ao nó (ctx) e ao estado da prova."""

    def __init__(self, name, ctx):
        super().__init__(name)
        self.ctx = ctx

    @property
    def state(self):
        return self.ctx.state

    def info(self, text):
        self.ctx.get_logger().info('[%s] %s' % (self.name, text))

    def warn(self, text):
        self.ctx.get_logger().warning('[%s] %s' % (self.name, text))

    def error(self, text):
        self.ctx.get_logger().error('[%s] %s' % (self.name, text))

    def events_since(self, seq):
        """Eventos do avaliador recebidos depois do número de sequência `seq`."""
        return self.state.events_after(seq)


class WaitSystemReady(MissionBehaviour):
    """Espera até que todas as peças necessárias para a prova estejam no ar."""

    def initialise(self):
        self.last_report = 0.0

    def update(self):
        checks = [
            ('missão publicada pelo avaliador', self.state.mission_received),
            ('serviços /challenge04/*', self.ctx.services_ready()),
            ('avaliador ouvindo /challenge04/commands', self.ctx.commands_ready()),
            ('Nav2 ativo (bt_navigator)', self.ctx.nav_ready()),
            ('localização (TF %s -> %s)' % (self.ctx.map_frame, self.ctx.robot_frame),
             self.ctx.robot_xy() is not None),
        ]
        missing = [label for label, ok in checks if not ok]
        if not missing:
            self.info('Sistema pronto: avaliador, Nav2 e localização disponíveis.')
            return Status.SUCCESS
        now = time.monotonic()
        if now - self.last_report > 5.0:
            self.last_report = now
            self.info('Aguardando: %s.' % '; '.join(missing))
        return Status.RUNNING


class StartChallenge(MissionBehaviour):
    """Inicia a prova (ou espera o início manual) e estima o instante de partida.

    O instante de início é necessário para prever o evento dinâmico, que o
    avaliador dispara por tempo de relógio. Se o evento STARTED não for
    observado (por exemplo, porque a prova já tinha sido iniciada), o tempo
    decorrido é lido uma única vez em /challenge04/get_score.
    """

    def initialise(self):
        self.start_future = None
        self.start_ok = not self.ctx.auto_start
        self.start_ok_at = time.monotonic()
        self.next_try = 0.0
        self.score_future = None

    def update(self):
        now = time.monotonic()
        if self.state.finished:
            return Status.SUCCESS
        if self.state.started:
            self._fill_dynamic_delay()
            self.info('Prova em andamento; evento dinâmico %s.' % (
                'previsto para %.0f s após o início' % self.state.dynamic_delay
                if self.state.dynamic_enabled else 'desativado'))
            return Status.SUCCESS
        if not self.start_ok:
            return self._call_start(now)
        return self._sync_with_score(now)

    def _call_start(self, now):
        """Chama /challenge04/start, repetindo a cada 2 s em caso de recusa."""
        if self.start_future is None:
            if now < self.next_try:
                return Status.RUNNING
            self.start_future = self.ctx.call_trigger('start')
            return Status.RUNNING
        if not self.start_future.done():
            return Status.RUNNING
        response = self.start_future.result()
        self.start_future = None
        if response is not None and response.success:
            self.info('Avaliador iniciou a prova: %s' % response.message)
            self.start_ok = True
            self.start_ok_at = now
        else:
            detail = response.message if response is not None else 'sem resposta'
            self.warn('Início recusado (%s); nova tentativa em 2 s.' % detail)
            self.next_try = now + 2.0
        return Status.RUNNING

    def _sync_with_score(self, now):
        """Estima o início da prova pelo tempo decorrido informado em get_score."""
        # Dá um segundo para o STARTED chegar antes de consultar a pontuação.
        if now - self.start_ok_at < 1.0:
            return Status.RUNNING
        last = self.state.last_score or {}
        if last.get('finished'):
            self.state.finished = True
            self.state.finish_reason = 'ALREADY_FINISHED'
            return Status.SUCCESS
        if self.score_future is None:
            if now < self.next_try:
                return Status.RUNNING
            self.score_future = self.ctx.call_trigger('get_score')
            return Status.RUNNING
        if not self.score_future.done():
            return Status.RUNNING
        response = self.score_future.result()
        self.score_future = None
        self.next_try = now + 1.0
        if response is None or not response.success:
            return Status.RUNNING
        score = json.loads(response.message)
        if score.get('finished'):
            self.state.finished = True
            self.state.finish_reason = 'ALREADY_FINISHED'
        elif score.get('elapsed_sec', 0.0) > 0.0:
            self.state.mark_started(now - float(score['elapsed_sec']))
        return Status.RUNNING

    def _fill_dynamic_delay(self):
        """Usa o atraso padrão do evento quando o STARTED não informou o valor."""
        if self.state.dynamic_enabled and self.state.dynamic_delay is None:
            self.state.dynamic_delay = self.ctx.dynamic_event_delay_default


class MissionFinished(MissionBehaviour):
    """Condição: a prova terminou (FINISHED, reset ou já encerrada)."""

    def update(self):
        return Status.SUCCESS if self.state.finished else Status.FAILURE


class ReplanNeeded(MissionBehaviour):
    """Condição: no modo com submissão de plano, a fase atual ainda não tem plano válido."""

    def update(self):
        if not self.state.plan_pending():
            return Status.FAILURE
        if self.ctx.plan_failures.get(self.state.phase, 0) >= self.ctx.max_plan_attempts:
            # Depois de várias recusas, segue executando com o plano local,
            # pois as tarefas concluídas ainda valem pontos.
            return Status.FAILURE
        return Status.SUCCESS


class SubmitPlan(MissionBehaviour):
    """Consulta as tarefas pendentes, calcula a melhor ordem e submete ao avaliador."""

    def initialise(self):
        self.step = 'fetch'
        self.future = self.ctx.call_trigger('get_task')
        self.order = None
        self.phase = None
        self.seq = None
        self.sent_at = None

    def update(self):
        if self.step == 'fetch':
            return self._fetch_and_submit()
        return self._wait_answer()

    def _fail(self, reason):
        """Contabiliza uma tentativa frustrada de plano para a fase atual."""
        phase = self.phase or self.state.phase
        self.ctx.plan_failures[phase] = self.ctx.plan_failures.get(phase, 0) + 1
        self.warn('%s (tentativa %d de %d).' % (
            reason, self.ctx.plan_failures[phase], self.ctx.max_plan_attempts))
        return Status.FAILURE

    def _fetch_and_submit(self):
        """Com a resposta do get_task em mãos, planeja e envia submit_plan."""
        if not self.future.done():
            return Status.RUNNING
        response = self.future.result()
        if response is None or not response.success:
            return self._fail('Falha ao consultar /challenge04/get_task')
        payload = json.loads(response.message)
        self.state.on_mission(payload)
        robot = self.ctx.robot_xy()
        if robot is None:
            return self._fail('Posição do robô indisponível para planejar')
        robot = self._snap_to_station(robot, payload['stations'])
        tasks = payload['tasks']
        completed = set(payload.get('completed_tasks', []))
        order, cost = planner.plan_route(tasks, payload['stations'], completed, robot)
        if order is None:
            return self._fail('Não existe ordem que respeite as dependências')
        valid, reason = planner.validate_plan(order, tasks, completed)
        if not valid:
            return self._fail('Plano local inválido: %s' % reason)
        self.order = order
        self.phase = payload.get('phase', 'INITIAL')
        self.seq = self.state.event_seq
        self.sent_at = time.monotonic()
        self.ctx.send_command({'action': 'submit_plan', 'task_order': order})
        self.info('Plano %s enviado: %s (%.1f m em linha reta a partir de (%.2f, %.2f)).' % (
            self.phase, ' -> '.join(order), cost, robot[0], robot[1]))
        self.step = 'wait'
        return Status.RUNNING

    def _snap_to_station(self, robot, stations):
        # O avaliador mede a eficiência a partir da pose real. Se o robô está
        # parado sobre uma estação (como HOME, no início), a coordenada dela é
        # uma referência melhor do que a estimativa da localização.
        for name in stations:
            point = planner.station_xy(stations, name)
            if planner.distance(robot, point) <= self.ctx.snap_to_station:
                return point
        return robot

    def _wait_answer(self):
        """Aguarda PLAN_ACCEPTED (ou a recusa) para o plano enviado."""
        for event in self.events_since(self.seq):
            kind = event.get('event')
            if kind == 'PLAN_ACCEPTED' and event.get('phase') == self.phase:
                self.info('Plano aceito (eficiência informada: %s).' %
                          event.get('route_efficiency_ratio'))
                return Status.SUCCESS
            if kind in ('PLAN_INVALID', 'PLAN_REJECTED'):
                return self._fail('Plano recusado pelo avaliador: %s' % json.dumps(event))
            if kind == 'PLAN_SUBMISSION_IGNORED':
                self.warn('O avaliador está no modo automático; seguindo a ordem dele.')
                self.state.manual = False
                return Status.FAILURE
        if self.state.phase != self.phase:
            self.warn('A fase mudou enquanto o plano era avaliado; replanejando.')
            return Status.FAILURE
        if time.monotonic() - self.sent_at > self.ctx.command_timeout:
            return self._fail('Sem resposta ao plano enviado')
        return Status.RUNNING


class AckReplan(MissionBehaviour):
    """Confirma ao avaliador (replan_ack) que o plano dinâmico foi adotado."""

    def initialise(self):
        self.seq = None
        self.sent_at = None

    def update(self):
        if self.state.phase != 'DYNAMIC' or self.state.replan_acked:
            return Status.SUCCESS
        now = time.monotonic()
        if self.seq is None:
            blocked = ', '.join(sorted(self.state.blocked)) or '-'
            reason = 'Plano refeito apos o bloqueio de %s; nova ordem: %s' % (
                blocked, ' -> '.join(self.state.accepted_plan.get('DYNAMIC', [])))
            self.seq = self.state.event_seq
            self.sent_at = now
            self.ctx.send_command({'action': 'replan_ack', 'reason': reason})
            return Status.RUNNING
        for event in self.events_since(self.seq):
            kind = event.get('event')
            if kind == 'REPLAN_ACKNOWLEDGED':
                self.info('Replanejamento confirmado pelo avaliador.')
                return Status.SUCCESS
            if kind == 'REPLAN_ACK_REJECTED':
                self.ctx.plan_failures['DYNAMIC'] = self.ctx.plan_failures.get('DYNAMIC', 0) + 1
                self.error('Confirmação de replanejamento recusada pelo avaliador.')
                return Status.FAILURE
            if kind == 'REPLAN_ACK_NOT_REQUIRED':
                self.state.manual = False
                return Status.SUCCESS
        if now - self.sent_at > self.ctx.command_timeout:
            self.warn('Sem resposta ao replan_ack; reenviando.')
            self.seq = None
        return Status.RUNNING


class SelectNextTask(MissionBehaviour):
    """Escolhe a próxima tarefa a executar e a guarda em ctx.task."""

    def update(self):
        now = time.monotonic()
        if now < self.ctx.backoff_until:
            return Status.FAILURE
        state = self.state
        order = state.current_order()
        if not order:
            # Sem plano aceito (submissão recusada repetidas vezes): usa o
            # planejador local apenas para decidir a sequência de execução.
            robot = self.ctx.robot_xy() or (0.0, 0.0)
            order, _ = planner.plan_route(state.tasks, state.stations, state.completed, robot)
            order = order or sorted(t['id'] for t in state.pending_tasks())
        task = None
        if state.manual:
            # No modo manual o avaliador aceita qualquer tarefa liberada; se uma
            # estação acabou de falhar, tenta antes as outras tarefas do plano.
            cooling = {s for s, until in self.ctx.station_cooldown.items() if until > now}
            task = planner.next_task(order, state.tasks, state.completed, state.blocked | cooling)
        if task is None:
            task = planner.next_task(order, state.tasks, state.completed, state.blocked)
        if task is None:
            return Status.FAILURE
        self.ctx.task = dict(task)
        self.ctx.task_plan_version = state.plan_version
        if self.ctx.last_announced != task['id']:
            self.ctx.last_announced = task['id']
            self.info('Próxima tarefa: %s (%s%s) em %s.' % (
                task['id'], task['type'],
                ' ' + task['item'] if task.get('item') else '', task['station']))
        return Status.SUCCESS


class GoToStation(MissionBehaviour):
    """Leva o robô até a estação da tarefa e espera o ARRIVED do avaliador.

    Dois processos andam juntos: o pedido `navigate` ao avaliador (que define
    a estação-alvo e passa a verificar a chegada) e o objetivo enviado ao
    Nav2. O comportamento termina com sucesso somente quando o avaliador
    confirma a chegada (ARRIVED), que é o que de fato libera o `complete`.
    """

    def initialise(self):
        task = self.ctx.task
        self.station = task['station']
        self.goal_xy = planner.station_xy(self.state.stations, self.station)
        self.plan_version = self.ctx.task_plan_version
        robot = self.ctx.robot_xy() or self.goal_xy
        self.candidates = planner.approach_points(
            self.goal_xy, robot, self.ctx.approach_radius, self.ctx.approach_count)
        self.candidate_index = -1
        self.nav = None
        self.nav_succeeded_at = None
        self.request_seq = None
        self.request_sent_at = None
        self.request_confirmed = False
        self.guard_logged = False
        self.started_at = time.monotonic()
        # Se o robô já está praticamente na estação, primeiro espera o ARRIVED.
        self.wait_before_nav = planner.distance(robot, self.goal_xy) <= self.ctx.near_station

    def update(self):
        state = self.state
        if state.finished:
            return Status.FAILURE
        if state.plan_version != self.plan_version:
            self.info('Plano alterado durante o deslocamento; tarefa interrompida.')
            return Status.FAILURE
        if self.station in state.blocked:
            self.warn('Estação %s bloqueada; deslocamento cancelado.' % self.station)
            return Status.FAILURE
        if self.ctx.task['id'] in state.completed:
            return Status.SUCCESS

        result = self._handle_request()
        if result is not None:
            return result
        return self._handle_motion()

    # --- pedido ao avaliador -------------------------------------------
    def _handle_request(self):
        now = time.monotonic()
        if self.request_seq is None:
            if self.ctx.in_dynamic_event_guard(now):
                if not self.guard_logged:
                    self.guard_logged = True
                    self.info('Evento dinâmico iminente: o pedido navigate para %s fica '
                              'retido até o evento (o robô segue se deslocando).' % self.station)
                return None
            self.request_seq = self.state.event_seq
            self.request_sent_at = now
            self.ctx.send_command({'action': 'navigate', 'station': self.station})
            return None
        for event in self.events_since(self.request_seq):
            kind = event.get('event')
            if kind == 'NAVIGATION_REQUESTED' and event.get('station') == self.station:
                self.request_confirmed = True
            elif kind == 'ARRIVED' and event.get('station') == self.station and self.request_confirmed:
                self.info('Chegada confirmada em %s (%.2f m da estação).' % (
                    self.station, event.get('distance_m', float('nan'))))
                return Status.SUCCESS
            elif kind == 'NAVIGATION_REJECTED' and event.get('station') == self.station:
                self.warn('Pedido navigate recusado: %s.' % event.get('reason'))
                self.ctx.backoff_until = now + 1.0
                return Status.FAILURE
            elif kind == 'COMMAND_REJECTED':
                self.warn('Comando recusado pelo avaliador: %s.' % event.get('reason'))
                self.ctx.backoff_until = now + 1.0
                return Status.FAILURE
        if not self.request_confirmed and now - self.request_sent_at > self.ctx.command_timeout:
            self.warn('Sem confirmação do navigate para %s; reenviando.' % self.station)
            self.request_seq = None
        return None

    # --- deslocamento com o Nav2 ---------------------------------------
    def _handle_motion(self):
        now = time.monotonic()
        if self.wait_before_nav:
            if now - self.started_at < self.ctx.arrival_wait:
                return Status.RUNNING
            self.wait_before_nav = False
        if self.nav is None:
            return self._next_candidate()
        if not self.nav.done:
            if now - self.nav.sent_at > self.ctx.nav_timeout:
                self.warn('Nav2 excedeu %.0f s; tentando outro ponto de aproximação.' %
                          self.ctx.nav_timeout)
                self.nav.cancel()
                self.nav = None
            return Status.RUNNING
        if self.nav.status == 'succeeded':
            if not self.request_confirmed:
                # O navigate ainda não foi registrado (por exemplo, retido
                # perto do evento dinâmico): o robô espera parado no ponto.
                return Status.RUNNING
            # O Nav2 chegou pela localização estimada; o avaliador mede pela
            # pose real. Dá alguns segundos para o ARRIVED antes de ajustar.
            if self.nav_succeeded_at is None:
                self.nav_succeeded_at = now
            if now - self.nav_succeeded_at < self.ctx.arrival_wait:
                return Status.RUNNING
            self.warn('Nav2 concluiu, mas o avaliador não confirmou a chegada em %s.' % self.station)
        else:
            self.warn('Nav2 terminou com status %s rumo a %s.' % (self.nav.status, self.station))
        self.nav = None
        return Status.RUNNING

    def _next_candidate(self):
        """Envia ao Nav2 o próximo ponto de aproximação da estação."""
        self.candidate_index += 1
        self.nav_succeeded_at = None
        if self.candidate_index >= len(self.candidates):
            self.error('Nenhum ponto de aproximação de %s foi alcançado; '
                       'a tarefa será tentada novamente.' % self.station)
            self.ctx.station_cooldown[self.station] = time.monotonic() + self.ctx.station_cooldown_sec
            return Status.FAILURE
        target = self.candidates[self.candidate_index]
        robot = self.ctx.robot_xy() or (0.0, 0.0)
        yaw = planner.heading(robot, target) if planner.distance(robot, target) > 0.05 else 0.0
        if self.candidate_index > 0:
            self.info('Tentando ponto alternativo %d/%d de %s em (%.2f, %.2f).' % (
                self.candidate_index, len(self.candidates) - 1, self.station, target[0], target[1]))
        self.nav = self.ctx.send_nav_goal(target[0], target[1], yaw)
        return Status.RUNNING

    def terminate(self, new_status):
        # Ao sair (sucesso, falha ou preempção pelo replanejamento), o
        # objetivo do Nav2 é cancelado para o robô não seguir sozinho.
        if getattr(self, 'nav', None) is not None and not self.nav.done:
            self.nav.cancel()
        self.nav = None


class CompleteTask(MissionBehaviour):
    """Envia `complete` para a tarefa atual e espera o TASK_COMPLETED."""

    def initialise(self):
        self.task_id = self.ctx.task['id']
        self.seq = None
        self.sent_at = None
        self.resends = 0

    def update(self):
        now = time.monotonic()
        if self.task_id in self.state.completed:
            return Status.SUCCESS
        if self.seq is None:
            self.seq = self.state.event_seq
            self.sent_at = now
            self.ctx.send_command({'action': 'complete', 'task_id': self.task_id})
            return Status.RUNNING
        for event in self.events_since(self.seq):
            kind = event.get('event')
            if kind == 'TASK_COMPLETED' and event.get('task_id') == self.task_id:
                self.info('Tarefa %s concluída.' % self.task_id)
                return Status.SUCCESS
            if kind == 'TASK_REJECTED' and event.get('task_id') == self.task_id:
                reason = event.get('reason')
                if reason == 'already_completed':
                    self.state.completed.add(self.task_id)
                    return Status.SUCCESS
                self.warn('complete %s recusado: %s.' % (self.task_id, reason))
                self.ctx.backoff_until = now + 0.5
                return Status.FAILURE
            if kind == 'COMMAND_REJECTED':
                self.warn('Comando recusado pelo avaliador: %s.' % event.get('reason'))
                return Status.FAILURE
        if now - self.sent_at > self.ctx.command_timeout:
            if self.resends >= 2:
                self.warn('Sem resposta ao complete %s.' % self.task_id)
                return Status.FAILURE
            self.resends += 1
            self.seq = None
        return Status.RUNNING


class Idle(MissionBehaviour):
    """Fica parado quando não há tarefa liberada (ex.: aguardando o evento dinâmico)."""

    def initialise(self):
        self.since = time.monotonic()
        self.reported = False

    def update(self):
        if not self.reported and time.monotonic() - self.since > 2.0:
            self.reported = True
            if self.state.pending_tasks():
                self.info('Aguardando liberação de tarefas ou resposta do avaliador.')
            else:
                self.info('Todas as tarefas conhecidas foram concluídas; aguardando o avaliador.')
        return Status.RUNNING


def build_tree(ctx):
    """Monta a árvore de comportamentos descrita no cabeçalho do módulo."""
    replan = py_trees.composites.Sequence('Replanejar', memory=True, children=[
        ReplanNeeded('Precisa de plano?', ctx),
        SubmitPlan('Enviar plano', ctx),
        AckReplan('Confirmar replanejamento', ctx),
    ])
    execute = py_trees.composites.Sequence('Executar tarefa', memory=True, children=[
        SelectNextTask('Escolher próxima tarefa', ctx),
        GoToStation('Ir até a estação', ctx),
        CompleteTask('Concluir tarefa', ctx),
    ])
    # SuccessIsRunning faz cada ramo devolver RUNNING ao terminar, para que o
    # laço só se encerre quando a própria prova terminar.
    loop = py_trees.composites.Selector('Laço da missão', memory=False, children=[
        MissionFinished('Missão encerrada?', ctx),
        py_trees.decorators.SuccessIsRunning('Replanejar (contínuo)', replan),
        py_trees.decorators.SuccessIsRunning('Executar (contínuo)', execute),
        Idle('Aguardar', ctx),
    ])
    return py_trees.composites.Sequence('Missão', memory=True, children=[
        WaitSystemReady('Aguardar sistema', ctx),
        StartChallenge('Iniciar prova', ctx),
        loop,
    ])


# ----------------------------------------------------------------------
# Nó ROS 2
# ----------------------------------------------------------------------
class MissionBtNode(Node):
    """Interface entre a árvore de comportamentos, o avaliador e o Nav2."""

    def __init__(self):
        super().__init__('mission_bt')
        p = self._declare_parameters()
        self.auto_start = p['auto_start']
        self.map_frame = p['map_frame']
        self.robot_frame = p['robot_frame']
        self.approach_radius = p['approach_radius']
        self.approach_count = p['approach_count']
        self.near_station = p['near_station_m']
        self.nav_timeout = p['nav_timeout_sec']
        self.arrival_wait = p['arrival_wait_sec']
        self.command_timeout = p['command_timeout_sec']
        self.event_guard = p['event_guard_sec']
        self.event_guard_max_hold = p['event_guard_max_hold_sec']
        self.dynamic_event_delay_default = p['dynamic_event_delay_default_sec']
        self.station_cooldown_sec = p['station_cooldown_sec']
        self.max_plan_attempts = p['max_plan_attempts']
        self.snap_to_station = p['snap_to_station_m']

        # Estado compartilhado pelos comportamentos.
        self.state = MissionState()
        self.task = None
        self.task_plan_version = -1
        self.last_announced = None
        self.backoff_until = 0.0
        self.station_cooldown = {}
        self.plan_failures = {}
        self.active_goals = []
        self.last_progress_log = time.monotonic()

        # Comunicação com o avaliador.
        latched = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        events_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=50,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.command_pub = self.create_publisher(String, '/challenge04/commands', events_qos)
        self.create_subscription(String, '/challenge04/events', self._on_event, events_qos)
        self.create_subscription(String, '/challenge04/mission', self._on_mission, latched)
        self.create_subscription(String, '/challenge04/score', self._on_score, latched)
        self.trigger_clients = {
            name: self.create_client(Trigger, '/challenge04/%s' % name)
            for name in ('start', 'get_task', 'get_score')
        }

        # Nav2 e localização.
        self.nav_client = ActionClient(self, NavigateToPose, p['nav_action'])
        self.lifecycle_client = self.create_client(
            GetState, '/%s/get_state' % p['nav_lifecycle_node'])
        self.nav_active = False
        self.lifecycle_future = None
        self.lifecycle_polled_at = 0.0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Árvore de comportamentos, avaliada por um timer de relógio monotônico
        # (o avaliador também mede o tempo da prova pelo relógio de parede).
        self.tree = py_trees.trees.BehaviourTree(build_tree(self))
        if p['print_tree']:
            self.get_logger().info('Árvore de comportamentos:\n%s' %
                                   py_trees.display.unicode_tree(self.tree.root))
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(1.0 / p['tick_rate_hz'], self._tick, clock=steady)

    def _declare_parameters(self):
        """Declara os parâmetros (valores padrão iguais aos de mission_bt.yaml)."""
        defaults = {
            'tick_rate_hz': 10.0,
            'auto_start': True,
            'map_frame': 'map',
            'robot_frame': 'base_footprint',
            'nav_action': 'navigate_to_pose',
            'nav_lifecycle_node': 'bt_navigator',
            'approach_radius': 0.35,
            'approach_count': 8,
            'near_station_m': 0.3,
            'nav_timeout_sec': 180.0,
            'arrival_wait_sec': 3.0,
            'command_timeout_sec': 3.0,
            'event_guard_sec': 2.0,
            'event_guard_max_hold_sec': 15.0,
            'dynamic_event_delay_default_sec': 45.0,
            'station_cooldown_sec': 20.0,
            'max_plan_attempts': 3,
            'snap_to_station_m': 0.3,
            'print_tree': True,
        }
        return {name: self.declare_parameter(name, value).value
                for name, value in defaults.items()}

    # --- callbacks dos tópicos do avaliador ----------------------------
    def _on_event(self, msg):
        """Recebe um evento do avaliador e registra os mais importantes no log."""
        try:
            payload = json.loads(msg.data)
        except ValueError:
            return
        self.state.on_event(payload, time.monotonic())
        kind = payload.get('event')
        if kind == 'DYNAMIC_CHANGE':
            self.get_logger().warning(
                'Evento dinâmico: %s bloqueada, tarefas redirecionadas %s, novas tarefas %s.' % (
                    payload.get('blocked_station'), payload.get('rerouted_pending_tasks'),
                    payload.get('added_tasks')))
        elif kind == 'NAVIGATION_REJECTED' and payload.get('reason') == 'station_blocked':
            self.get_logger().error('navigate para estação bloqueada: %s.' % payload.get('station'))
        elif kind == 'FINISHED':
            self._log_final_score(payload)

    def _on_mission(self, msg):
        """Atualiza o estado com o retrato latched da missão."""
        try:
            self.state.on_mission(json.loads(msg.data))
        except (ValueError, KeyError):
            self.get_logger().warning('Mensagem de missão inválida ignorada.')

    def _on_score(self, msg):
        """Guarda a pontuação parcial publicada pelo avaliador."""
        try:
            self.state.on_score(json.loads(msg.data))
        except ValueError:
            pass

    # --- serviços usados pelos comportamentos --------------------------
    def send_command(self, command):
        """Publica um comando JSON em /challenge04/commands."""
        msg = String()
        msg.data = json.dumps(command, ensure_ascii=False)
        self.command_pub.publish(msg)

    def call_trigger(self, name):
        """Chama um serviço Trigger do avaliador sem bloquear (devolve o future)."""
        return self.trigger_clients[name].call_async(Trigger.Request())

    def services_ready(self):
        """Indica se os serviços do avaliador já foram descobertos."""
        return all(client.service_is_ready() for client in self.trigger_clients.values())

    def commands_ready(self):
        """Indica se o avaliador já assina o tópico de comandos."""
        return self.command_pub.get_subscription_count() > 0

    def nav_ready(self):
        """Nav2 pronto: servidor de ação visível e bt_navigator no estado 'active'."""
        if self.nav_active:
            return True
        if not self.nav_client.server_is_ready() or not self.lifecycle_client.service_is_ready():
            return False
        if self.lifecycle_future is not None and self.lifecycle_future.done():
            result = self.lifecycle_future.result()
            self.lifecycle_future = None
            self.nav_active = result is not None and result.current_state.label == 'active'
        now = time.monotonic()
        if self.lifecycle_future is None and not self.nav_active and now - self.lifecycle_polled_at > 1.0:
            self.lifecycle_polled_at = now
            self.lifecycle_future = self.lifecycle_client.call_async(GetState.Request())
        return self.nav_active

    def robot_xy(self):
        """Posição estimada do robô no frame do mapa (AMCL + EKF), ou None."""
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.robot_frame, Time())
        except TransformException:
            return None
        return tf.transform.translation.x, tf.transform.translation.y

    def send_nav_goal(self, x, y, yaw):
        """Envia um objetivo ao Nav2 no frame do mapa e devolve o NavGoal."""
        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        goal = NavGoal(self.nav_client, pose, self.get_logger())
        self.active_goals = [g for g in self.active_goals if not g.done] + [goal]
        return goal

    def in_dynamic_event_guard(self, now):
        """Indica se `navigate` deve ser retido por causa do evento dinâmico iminente."""
        expected = self.state.dynamic_event_expected_at()
        if expected is None:
            return False
        return expected - self.event_guard <= now <= expected + self.event_guard_max_hold

    # --- laço principal -------------------------------------------------
    def _tick(self):
        """Avalia a árvore uma vez e registra o progresso a cada 30 s."""
        self.tree.tick()
        root = self.tree.root
        now = time.monotonic()
        if self.state.started and not self.state.finished and now - self.last_progress_log > 30.0:
            self.last_progress_log = now
            total = len(self.state.tasks)
            self.get_logger().info('Progresso: %d/%d tarefas, fase %s, %.0f s de prova.' % (
                len(self.state.completed), total, self.state.phase, now - self.state.start_wall))
        if root.status == Status.SUCCESS:
            self.timer.cancel()
            self.get_logger().info('Missão encerrada (%s). O nó permanece ativo apenas '
                                   'para consulta dos logs.' % self.state.finish_reason)
        elif root.status == Status.FAILURE:  # não deveria ocorrer; registrado por segurança
            self.get_logger().error('A árvore terminou em falha:\n%s' %
                                    py_trees.display.unicode_tree(root, show_status=True))
            self.timer.cancel()

    def _log_final_score(self, payload):
        """Mostra no log a pontuação final, componente por componente."""
        score = payload.get('score') or {}
        lines = ['Prova finalizada (%s): %.2f de %.1f pontos.' % (
            payload.get('reason'), score.get('total', 0.0), score.get('maximum', 30.0))]
        for name, value in (score.get('components') or {}).items():
            lines.append('  %-40s %6.2f' % (name, value))
        lines.append('  tarefas concluídas: %s' % ', '.join(score.get('completed_tasks', [])))
        self.get_logger().info('\n'.join(lines))

    def cancel_all_goals(self):
        """Cancela todos os objetivos do Nav2 ainda em andamento."""
        for goal in self.active_goals:
            if not goal.done:
                goal.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = MissionBtNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ao encerrar (Ctrl+C ou fim do launch), o robô não deve continuar
        # indo sozinho ao último objetivo: o cancelamento é enviado ao Nav2.
        if rclpy.ok():
            node.cancel_all_goals()
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
