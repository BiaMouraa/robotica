"""Testes do espelho de estado da prova (meu_robo_description/mission_state.py).

Execução, a partir da raiz do repositório:
    python3 -m pytest test/
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from meu_robo_description.mission_state import MissionState  # noqa: E402

STATIONS = {'HOME': {'x': 0.0, 'y': 0.0}, 'RACK_A': {'x': -3.9, 'y': -0.96},
            'PACK_A': {'x': 0.0, 'y': -3.0}, 'PACK_B': {'x': 1.5, 'y': -7.6}}
TASKS = [
    {'id': 'T1', 'type': 'PICK', 'item': 'SKU-A', 'station': 'RACK_A', 'depends_on': []},
    {'id': 'T2', 'type': 'DELIVER', 'item': 'SKU-A', 'station': 'PACK_A', 'depends_on': ['T1']},
]


def mission(phase='INITIAL', version=1, completed=(), blocked=(), manual=True, order=None, tasks=None):
    return {'phase': phase, 'version': version, 'stations': STATIONS,
            'tasks': [dict(t) for t in (tasks or TASKS)], 'completed_tasks': list(completed),
            'blocked_stations': list(blocked), 'require_plan_submission': manual,
            'dynamic_event_enabled': True, 'automatic_reference_order': order}


def test_started_event_sets_clock_and_delay():
    state = MissionState()
    state.on_mission(mission())
    state.on_event({'event': 'STARTED', 'dynamic_event_enabled': True,
                    'dynamic_event_delay_sec': 45.0}, now=100.0)
    assert state.started and state.start_wall == 100.0
    assert state.dynamic_event_expected_at() == 145.0


def test_plan_pending_until_initial_plan_is_accepted():
    state = MissionState()
    state.on_mission(mission())
    assert state.plan_pending()
    state.on_event({'event': 'PLAN_ACCEPTED', 'phase': 'INITIAL', 'task_order': ['T1', 'T2']}, 1.0)
    assert not state.plan_pending()
    assert state.current_order() == ['T1', 'T2']


def test_dynamic_change_requires_new_plan_and_ack():
    state = MissionState()
    state.on_mission(mission())
    state.on_event({'event': 'PLAN_ACCEPTED', 'phase': 'INITIAL', 'task_order': ['T1', 'T2']}, 1.0)
    version = state.plan_version
    state.on_event({'event': 'DYNAMIC_CHANGE', 'blocked_station': 'PACK_A',
                    'rerouted_pending_tasks': {'T2': 'PACK_B'}, 'added_tasks': []}, 2.0)
    assert state.phase == 'DYNAMIC' and 'PACK_A' in state.blocked
    assert state.plan_version > version
    assert state.task_table()['T2']['station'] == 'PACK_B'
    assert state.plan_pending()
    state.on_event({'event': 'PLAN_ACCEPTED', 'phase': 'DYNAMIC', 'task_order': ['T1', 'T2']}, 3.0)
    assert state.plan_pending()          # ainda falta o replan_ack
    state.on_event({'event': 'REPLAN_ACKNOWLEDGED'}, 4.0)
    assert not state.plan_pending()
    # Um novo plano dinâmico zera a confirmação, como no avaliador.
    state.on_event({'event': 'PLAN_ACCEPTED', 'phase': 'DYNAMIC', 'task_order': ['T2', 'T1']}, 5.0)
    assert state.plan_pending()
    assert state.dynamic_event_expected_at() is None


def test_stale_initial_mission_does_not_undo_dynamic_phase():
    state = MissionState()
    state.on_mission(mission(completed=['T1']))
    state.on_event({'event': 'DYNAMIC_CHANGE', 'blocked_station': 'PACK_A',
                    'rerouted_pending_tasks': {}, 'added_tasks': []}, 1.0)
    assert not state.on_mission(mission(phase='INITIAL', version=1))
    assert state.phase == 'DYNAMIC' and 'PACK_A' in state.blocked
    assert state.completed == {'T1'}


def test_completed_and_blocked_only_grow():
    state = MissionState()
    state.on_mission(mission(version=2, phase='DYNAMIC', completed=['T1'], blocked=['PACK_A']))
    state.on_mission(mission(version=2, phase='DYNAMIC', completed=[], blocked=[]))
    assert state.completed == {'T1'} and state.blocked == {'PACK_A'}


def test_automatic_mode_follows_evaluator_order():
    state = MissionState()
    state.on_mission(mission(manual=False, order=['T1', 'T2']))
    assert not state.plan_pending()
    assert state.current_order() == ['T1', 'T2']
    version = state.plan_version
    state.on_event({'event': 'PLAN_AUTO_ACCEPTED', 'phase': 'DYNAMIC', 'task_order': ['T2']}, 1.0)
    assert state.current_order() == ['T2'] and state.plan_version > version


def test_events_after_returns_only_new_events():
    state = MissionState()
    state.on_event({'event': 'READY'}, 0.0)
    mark = state.event_seq
    state.on_event({'event': 'NAVIGATION_REQUESTED', 'station': 'RACK_A'}, 1.0)
    state.on_event({'event': 'ARRIVED', 'station': 'RACK_A'}, 2.0)
    assert [e['event'] for e in state.events_after(mark)] == ['NAVIGATION_REQUESTED', 'ARRIVED']


def test_blocked_navigation_and_finish_are_recorded():
    state = MissionState()
    state.on_event({'event': 'NAVIGATION_REJECTED', 'reason': 'station_blocked',
                    'station': 'PACK_A'}, 1.0)
    assert state.blocked_navigation_attempt and 'PACK_A' in state.blocked
    state.on_event({'event': 'FINISHED', 'reason': 'COMPLETED', 'score': {'total': 30.0}}, 2.0)
    assert state.finished and state.final_score['total'] == 30.0


def test_reset_ends_the_mission():
    state = MissionState()
    state.on_event({'event': 'RESET'}, 1.0)
    assert state.finished and state.finish_reason == 'RESET'
