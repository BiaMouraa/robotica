"""Planejamento das tarefas da missão do galpão (tarefa final).

Este módulo reúne a parte "de raciocínio" da missão, sem nenhuma dependência
do ROS, para que possa ser testado isoladamente (ver test/test_mission_planner.py).

A missão do warehouse_task_challenge é um conjunto de tarefas PICK, DELIVER e
INSPECT, cada uma associada a uma estação do galpão e, eventualmente, a
dependências (por exemplo, só se entrega um item depois de coletá-lo). O
avaliador pontua a eficiência do plano comparando o comprimento da rota
proposta, medido em linha reta entre as estações, com o da menor rota que
respeita as dependências. Por isso o planejador abaixo usa exatamente esse
critério: com no máximo sete tarefas, é possível encontrar a ordem ótima por
busca exaustiva com memorização, em poucos milissegundos.

Formato esperado (o mesmo publicado pelo avaliador em /challenge04/mission):
    tasks    = [{'id': 'T1', 'type': 'PICK', 'station': 'RACK_A',
                 'depends_on': [], 'item': 'SKU-A'}, ...]
    stations = {'RACK_A': {'x': -3.9, 'y': -0.96, 'kind': 'pickup'}, ...}
"""
import math


def station_xy(stations, name):
    """Devolve as coordenadas (x, y) de uma estação no frame do mapa."""
    data = stations[name]
    return float(data['x']), float(data['y'])


def distance(a, b):
    """Distância euclidiana entre dois pontos (x, y)."""
    return math.hypot(b[0] - a[0], b[1] - a[1])


def dependencies_met(task, done):
    """Indica se todas as dependências da tarefa já constam no conjunto `done`."""
    return set(task.get('depends_on', [])).issubset(done)


def plan_route(tasks, stations, completed, start_xy):
    """Calcula a ordem de menor percurso para as tarefas ainda pendentes.

    A rota parte de `start_xy` (a posição atual do robô) e visita a estação de
    cada tarefa pendente uma única vez, sempre respeitando as dependências.
    Tarefas já concluídas contam como dependências satisfeitas.

    Retorna a tupla (ordem, comprimento). Se não existir ordem viável (por
    exemplo, uma dependência que não está nem concluída nem pendente), a
    ordem retornada é None.
    """
    table = {task['id']: task for task in tasks}
    completed = set(completed)
    pending = frozenset(tid for tid in table if tid not in completed)
    memo = {}

    def solve(remaining, last_id):
        # Estado da busca: tarefas que ainda faltam e a última visitada.
        key = (remaining, last_id)
        if key in memo:
            return memo[key]
        if not remaining:
            return 0.0, []
        here = start_xy if last_id is None else station_xy(stations, table[last_id]['station'])
        done = completed | (pending - remaining)
        best_cost, best_order = math.inf, None
        # A ordenação dos identificadores torna o desempate determinístico.
        for task_id in sorted(remaining):
            task = table[task_id]
            if not dependencies_met(task, done):
                continue
            leg = distance(here, station_xy(stations, task['station']))
            rest_cost, rest_order = solve(remaining - {task_id}, task_id)
            if rest_order is not None and leg + rest_cost < best_cost:
                best_cost, best_order = leg + rest_cost, [task_id] + rest_order
        memo[key] = (best_cost, best_order)
        return memo[key]

    cost, order = solve(pending, None)
    return order, cost


def route_length(order, tasks, stations, start_xy):
    """Comprimento, em linha reta, da rota que segue `order` a partir de `start_xy`."""
    table = {task['id']: task for task in tasks}
    here, total = start_xy, 0.0
    for task_id in order:
        point = station_xy(stations, table[task_id]['station'])
        total += distance(here, point)
        here = point
    return total


def validate_plan(order, tasks, completed):
    """Confere um plano com as mesmas regras do avaliador.

    O plano precisa conter cada tarefa pendente exatamente uma vez, não pode
    citar tarefas desconhecidas e deve colocar cada dependência pendente antes
    da tarefa que depende dela. Retorna (válido, motivo).
    """
    table = {task['id']: task for task in tasks}
    completed = set(completed)
    expected = {tid for tid in table if tid not in completed}
    if len(set(order)) != len(order):
        return False, 'tarefa repetida no plano'
    if not set(order).issubset(table):
        return False, 'tarefa desconhecida no plano'
    if set(order) != expected:
        return False, 'o plano não cobre exatamente as tarefas pendentes'
    position = {tid: i for i, tid in enumerate(order)}
    for tid in order:
        for dep in table[tid].get('depends_on', []):
            if dep in completed:
                continue
            if dep not in position or position[dep] > position[tid]:
                return False, '%s aparece antes da dependência %s' % (tid, dep)
    return True, 'ok'


def next_task(order, tasks, completed, blocked=()):
    """Escolhe a próxima tarefa executável seguindo a ordem do plano.

    É a primeira tarefa do plano que ainda não foi concluída, cujas
    dependências já foram cumpridas e cuja estação não está bloqueada.
    Retorna o dicionário da tarefa ou None.
    """
    table = {task['id']: task for task in tasks}
    completed = set(completed)
    blocked = set(blocked)
    for task_id in order:
        task = table.get(task_id)
        if task is None or task_id in completed:
            continue
        if not dependencies_met(task, completed):
            continue
        if task['station'] in blocked:
            continue
        return task
    return None


def heading(from_xy, to_xy):
    """Ângulo (rad) da reta que vai de `from_xy` até `to_xy`."""
    return math.atan2(to_xy[1] - from_xy[1], to_xy[0] - from_xy[0])


def approach_points(goal_xy, robot_xy, radius, count=8):
    """Gera pontos de aproximação alternativos ao redor de uma estação.

    Quando o Nav2 não consegue chegar ao ponto exato (por exemplo, porque ele
    caiu na área de segurança de uma estante), vale tentar pontos vizinhos:
    a chegada é aceita pelo avaliador a até 0,65 m da estação. A lista começa
    pelo próprio objetivo e segue com `count` pontos sobre um círculo de raio
    `radius`, ordenados pela proximidade do robô.
    """
    ring = []
    for k in range(count):
        angle = 2.0 * math.pi * k / count
        ring.append((goal_xy[0] + radius * math.cos(angle),
                     goal_xy[1] + radius * math.sin(angle)))
    ring.sort(key=lambda point: distance(point, robot_xy))
    return [tuple(goal_xy)] + ring
