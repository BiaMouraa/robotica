"""Espelho local do estado da prova, montado a partir das mensagens do avaliador.

O warehouse_task_challenge informa o andamento da prova por três canais:
o tópico latched /challenge04/mission (estado completo da missão), o tópico
/challenge04/events (eventos pontuais, como ARRIVED ou DYNAMIC_CHANGE) e o
tópico latched /challenge04/score. Como mensagens de tópicos diferentes podem
chegar fora de ordem, esta classe consolida tudo em um único estado coerente,
que a árvore de comportamentos consulta a cada tick.

O módulo não depende do ROS: recebe dicionários já decodificados do JSON e o
instante atual (time.monotonic) quando precisa registrar algum horário.
Assim, a lógica pode ser testada isoladamente (test/test_mission_state.py).
"""
import collections


class MissionState:
    """Tudo o que o robô sabe sobre a prova em um dado instante."""

    def __init__(self, event_history=500):
        # Dados da missão, atualizados pelo tópico /challenge04/mission.
        self.mission_received = False
        self.stations = {}
        self.tasks = []
        self.completed = set()
        self.blocked = set()
        self.phase = 'INITIAL'
        self.version = 0
        self.manual = True              # require_plan_submission do avaliador
        self.dynamic_enabled = False
        self.auto_order = []            # ordem calculada pelo avaliador (modo automático)

        # Andamento da prova.
        self.started = False
        self.start_wall = None          # instante (monotonic) estimado do início
        self.dynamic_delay = None       # atraso do evento dinâmico informado em STARTED
        self.finished = False
        self.finish_reason = None
        self.final_score = None
        self.last_score = None

        # Planos aceitos pelo avaliador, por fase ('INITIAL' ou 'DYNAMIC').
        self.accepted_plan = {}
        self.replan_acked = False
        self.blocked_navigation_attempt = False

        # Qualquer mudança que invalide a tarefa em andamento incrementa este
        # contador; os comportamentos guardam o valor e abortam se ele mudar.
        self.plan_version = 0

        # Histórico de eventos com número de sequência, para que cada
        # comportamento possa esperar apenas pelas respostas aos seus comandos.
        self.event_seq = 0
        self.events = collections.deque(maxlen=event_history)

    # ------------------------------------------------------------------
    # Entrada de dados
    # ------------------------------------------------------------------
    def on_mission(self, payload):
        """Incorpora um retrato da missão (tópico mission ou serviço get_task)."""
        version = int(payload.get('version', 0))
        phase = payload.get('phase', 'INITIAL')
        # Um retrato da fase inicial que chega depois do evento dinâmico é
        # antigo (foi publicado antes dele) e não pode desfazer o replanejamento.
        if version < self.version or (self.phase == 'DYNAMIC' and phase != 'DYNAMIC'):
            return False
        self.mission_received = True
        self.version = version
        self.stations = payload.get('stations', self.stations)
        self.tasks = payload.get('tasks', self.tasks)
        # Concluídas e bloqueadas só crescem durante a prova; a união evita
        # regressões quando um retrato mais antigo chega atrasado.
        self.completed |= set(payload.get('completed_tasks', []))
        self.blocked |= set(payload.get('blocked_stations', []))
        self.manual = bool(payload.get('require_plan_submission', self.manual))
        self.dynamic_enabled = bool(payload.get('dynamic_event_enabled', self.dynamic_enabled))
        if phase == 'DYNAMIC' and self.phase != 'DYNAMIC':
            self._enter_dynamic_phase()
        order = payload.get('automatic_reference_order')
        if not self.manual and isinstance(order, list) and order != self.auto_order:
            self.auto_order = list(order)
            self.plan_version += 1
        return True

    def on_score(self, payload):
        """Guarda a última pontuação publicada (usada apenas para relatórios)."""
        self.last_score = payload
        if payload.get('blocked_navigation_attempt'):
            self.blocked_navigation_attempt = True

    def on_event(self, payload, now):
        """Registra um evento do avaliador e atualiza o estado correspondente."""
        self.event_seq += 1
        self.events.append((self.event_seq, payload))
        kind = payload.get('event')
        if kind == 'STARTED':
            self.mark_started(now)
            self.dynamic_enabled = bool(payload.get('dynamic_event_enabled', self.dynamic_enabled))
            if payload.get('dynamic_event_delay_sec') is not None:
                self.dynamic_delay = float(payload['dynamic_event_delay_sec'])
        elif kind == 'PLAN_ACCEPTED':
            phase = payload.get('phase', 'INITIAL')
            order = list(payload.get('task_order', []))
            if phase == self.phase or (phase == 'DYNAMIC' and self.phase == 'INITIAL'):
                if phase == 'DYNAMIC' and self.phase != 'DYNAMIC':
                    self._enter_dynamic_phase()
                if self.accepted_plan.get(phase) != order:
                    self.plan_version += 1
                self.accepted_plan[phase] = order
                if phase == 'DYNAMIC':
                    # O avaliador zera a confirmação a cada novo plano dinâmico.
                    self.replan_acked = False
        elif kind == 'PLAN_AUTO_ACCEPTED':
            self.manual = False
            order = list(payload.get('task_order', []))
            if payload.get('phase') == 'DYNAMIC' and self.phase != 'DYNAMIC':
                self._enter_dynamic_phase()
            if order != self.auto_order:
                self.auto_order = order
                self.plan_version += 1
        elif kind == 'DYNAMIC_CHANGE':
            if self.phase != 'DYNAMIC':
                self._enter_dynamic_phase()
            station = payload.get('blocked_station')
            if station:
                self.blocked.add(station)
            # Aplica o redirecionamento já conhecido; as tarefas novas chegam
            # pelo tópico de missão (ou pelo get_task feito no replanejamento).
            for task in self.tasks:
                new_station = payload.get('rerouted_pending_tasks', {}).get(task['id'])
                if new_station:
                    task['station'] = new_station
        elif kind == 'TASK_COMPLETED':
            self.completed.add(payload.get('task_id'))
        elif kind == 'REPLAN_ACKNOWLEDGED':
            self.replan_acked = True
        elif kind == 'NAVIGATION_REJECTED' and payload.get('reason') == 'station_blocked':
            self.blocked.add(payload.get('station'))
            self.blocked_navigation_attempt = True
        elif kind == 'FINISHED':
            self.finished = True
            self.finish_reason = payload.get('reason')
            self.final_score = payload.get('score')
        elif kind == 'RESET':
            # Um reset no meio da execução deixa o robô sem referência segura;
            # a missão é encerrada e o nó precisa ser reiniciado.
            self.finished = True
            self.finish_reason = 'RESET'

    def mark_started(self, start_wall):
        """Registra o início da prova (pelo evento STARTED ou por get_score)."""
        if not self.started:
            self.started = True
            self.start_wall = start_wall

    def _enter_dynamic_phase(self):
        self.phase = 'DYNAMIC'
        self.plan_version += 1

    # ------------------------------------------------------------------
    # Consultas usadas pela árvore
    # ------------------------------------------------------------------
    def events_after(self, seq):
        """Eventos recebidos depois do número de sequência `seq`, em ordem."""
        return [payload for number, payload in self.events if number > seq]

    def task_table(self):
        return {task['id']: task for task in self.tasks}

    def pending_tasks(self):
        return [task for task in self.tasks if task['id'] not in self.completed]

    def current_order(self):
        """Ordem de execução vigente: plano aceito (manual) ou do avaliador (automático)."""
        if self.manual:
            return list(self.accepted_plan.get(self.phase, []))
        return list(self.auto_order)

    def plan_pending(self):
        """No modo manual, indica se ainda falta plano aceito ou confirmação da fase."""
        if not self.manual or self.finished:
            return False
        if self.phase not in self.accepted_plan:
            return True
        return self.phase == 'DYNAMIC' and not self.replan_acked

    def dynamic_event_expected_at(self):
        """Instante (monotonic) previsto para o evento dinâmico, ou None."""
        if not self.dynamic_enabled or self.phase == 'DYNAMIC' or self.start_wall is None:
            return None
        if self.dynamic_delay is None:
            return None
        return self.start_wall + self.dynamic_delay
