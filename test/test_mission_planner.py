"""Testes do planejador de tarefas (não precisam do ROS).

Execução, a partir da raiz do repositório:
    python3 -m pytest test/test_mission_planner.py
"""
import itertools
import math

from meu_robo_description.mission_planner import (
    approach_points, next_task, plan_route, route_length, validate_plan)

# Cenário estático do warehouse_task_challenge (config/stations.json e mission.json).
STATIONS = {
    'HOME': {'x': 0.0, 'y': 0.0}, 'RACK_A': {'x': -3.9, 'y': -0.96},
    'RACK_B': {'x': 3.25, 'y': -1.24}, 'RACK_C': {'x': 3.25, 'y': -6.75},
    'RACK_D': {'x': 3.25, 'y': -8.665}, 'PACK_A': {'x': 0.0, 'y': -3.0},
    'PACK_B': {'x': 1.5, 'y': -7.6}, 'AUDIT': {'x': 0.8, 'y': -0.8},
}
INITIAL = [
    {'id': 'T1', 'type': 'PICK', 'station': 'RACK_A', 'depends_on': []},
    {'id': 'T2', 'type': 'DELIVER', 'station': 'PACK_A', 'depends_on': ['T1']},
    {'id': 'T3', 'type': 'PICK', 'station': 'RACK_B', 'depends_on': []},
    {'id': 'T4', 'type': 'DELIVER', 'station': 'PACK_A', 'depends_on': ['T3']},
    {'id': 'T5', 'type': 'INSPECT', 'station': 'AUDIT', 'depends_on': []},
]
# Missão depois do evento dinâmico: entregas redirecionadas e T6/T7 incluídas.
DYNAMIC = [dict(t, station='PACK_B') if t['id'] in ('T2', 'T4') else dict(t) for t in INITIAL] + [
    {'id': 'T6', 'type': 'PICK', 'station': 'RACK_D', 'depends_on': []},
    {'id': 'T7', 'type': 'DELIVER', 'station': 'PACK_B', 'depends_on': ['T6']},
]


def brute_force(tasks, completed, start):
    """Menor rota viável por força bruta, para comparar com o planejador."""
    pending = [t['id'] for t in tasks if t['id'] not in completed]
    best = math.inf
    for perm in itertools.permutations(pending):
        if validate_plan(list(perm), tasks, completed)[0]:
            best = min(best, route_length(perm, tasks, STATIONS, start))
    return best


def test_initial_plan_is_valid_and_optimal():
    order, cost = plan_route(INITIAL, STATIONS, set(), (0.0, 0.0))
    assert validate_plan(order, INITIAL, set()) == (True, 'ok')
    assert math.isclose(cost, brute_force(INITIAL, set(), (0.0, 0.0)))
    assert math.isclose(cost, route_length(order, INITIAL, STATIONS, (0.0, 0.0)))


def test_dynamic_plan_with_completed_tasks():
    completed = {'T1', 'T5'}
    start = (-3.9, -0.96)
    order, cost = plan_route(DYNAMIC, STATIONS, completed, start)
    assert set(order) == {'T2', 'T3', 'T4', 'T6', 'T7'}
    assert validate_plan(order, DYNAMIC, completed)[0]
    assert math.isclose(cost, brute_force(DYNAMIC, completed, start))


def test_deliveries_to_same_station_are_grouped():
    order, _ = plan_route(INITIAL, STATIONS, set(), (0.0, 0.0))
    stations = [next(t['station'] for t in INITIAL if t['id'] == tid) for tid in order]
    # Ir duas vezes a PACK_A seria mais longo: as duas entregas ficam juntas.
    first = stations.index('PACK_A')
    assert stations[first + 1] == 'PACK_A'


def test_infeasible_dependency_returns_none():
    tasks = [{'id': 'T9', 'type': 'DELIVER', 'station': 'PACK_A', 'depends_on': ['T8']}]
    order, _ = plan_route(tasks, STATIONS, set(), (0.0, 0.0))
    assert order is None


def test_validate_plan_rejects_bad_orders():
    assert not validate_plan(['T2', 'T1', 'T3', 'T4', 'T5'], INITIAL, set())[0]
    assert not validate_plan(['T1', 'T2', 'T3', 'T4'], INITIAL, set())[0]
    assert not validate_plan(['T1', 'T1', 'T2', 'T3', 'T4', 'T5'], INITIAL, set())[0]
    assert validate_plan(['T2', 'T3', 'T4', 'T5'], INITIAL, {'T1'})[0]


def test_next_task_skips_completed_waiting_and_blocked():
    order = ['T1', 'T3', 'T2', 'T4', 'T5']
    assert next_task(order, INITIAL, set())['id'] == 'T1'
    assert next_task(order, INITIAL, {'T1'})['id'] == 'T3'
    assert next_task(order, INITIAL, {'T1', 'T3'}, blocked={'PACK_A'})['id'] == 'T5'
    assert next_task(order, INITIAL, {'T1', 'T2', 'T3', 'T4', 'T5'}) is None


def test_approach_points_stay_close_to_station():
    goal = (3.25, -1.24)
    points = approach_points(goal, (0.0, 0.0), radius=0.35, count=8)
    assert points[0] == goal and len(points) == 9
    assert all(math.dist(p, goal) <= 0.35 + 1e-9 for p in points)
    # Depois do objetivo, o primeiro alternativo é o mais próximo do robô.
    assert math.dist(points[1], (0.0, 0.0)) == min(math.dist(p, (0.0, 0.0)) for p in points[1:])
