#!/usr/bin/env python3
"""Registra os eventos do avaliador e resume o resultado da prova.

Uso: registrador_eventos.py [tempo_limite_s]

Imprime cada evento relevante enquanto a prova acontece e, ao receber
FINISHED (ou ao esgotar o tempo limite), uma linha 'RESULTADO {...}' com a
pontuação e a contagem de comandos recusados. O código de saída é 0 apenas
quando a prova termina completa e sem tentativa de ir a estação bloqueada.
"""
import json
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class RegistradorEventos(Node):

    def __init__(self):
        super().__init__('registrador_eventos')
        self.events = []
        self.finished = None
        self.create_subscription(String, '/challenge04/events', self._on_event, 100)

    def _on_event(self, msg):
        event = json.loads(msg.data)
        self.events.append(event)
        if event.get('event') != 'ARRIVED':
            shown = {k: v for k, v in event.items() if k not in ('score', 'scenario', 'stamp_wall_sec')}
            print('EVENTO', time.strftime('%H:%M:%S'), json.dumps(shown, ensure_ascii=False), flush=True)
        if event.get('event') == 'FINISHED':
            self.finished = event


def main():
    limit = float(sys.argv[1]) if len(sys.argv) > 1 else 300.0
    rclpy.init()
    node = RegistradorEventos()
    start = time.monotonic()
    while rclpy.ok() and node.finished is None and time.monotonic() - start < limit:
        rclpy.spin_once(node, timeout_sec=0.1)
    kinds = [event.get('event') for event in node.events]
    score = node.finished['score'] if node.finished else {}
    summary = {
        'motivo_fim': node.finished.get('reason') if node.finished else None,
        'total': score.get('total'),
        'componentes': score.get('components'),
        'tempo_s': score.get('elapsed_sec'),
        'navegacao_para_bloqueada': any(
            e.get('event') == 'NAVIGATION_REJECTED' and e.get('reason') == 'station_blocked'
            for e in node.events),
        'navigate_recusados': kinds.count('NAVIGATION_REJECTED'),
        'complete_recusados': kinds.count('TASK_REJECTED'),
        'planos_invalidos': kinds.count('PLAN_INVALID'),
    }
    print('RESULTADO ' + json.dumps(summary, ensure_ascii=False), flush=True)
    ok = summary['motivo_fim'] in ('COMPLETED', 'COMPLETED_INITIAL_MISSION') \
        and not summary['navegacao_para_bloqueada']
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
