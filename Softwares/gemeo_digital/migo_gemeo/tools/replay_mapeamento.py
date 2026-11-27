#!/usr/bin/env python3
"""Replay do mapeamento sobre o CSV de uma volta real do mapeia.py.

    python3 tools/replay_mapeamento.py ~/ros2_ws/logs/mapeia_AAAAMMDD_HHMMSS.csv

O caminho do robo e o que ele fez de verdade (as decisoes do replay nao o
mudam); serve para ver o que o robot_bringup/mapeamento.py ATUAL concluiria
-- juncoes, trechos, marcas -- sem gastar uma volta na pista.

    --vies W   tira W rad/s do giroscopio (rumo - W*t) e refaz x, y pela
               distancia andada: o que a volta daria com o giro calibrado
"""
import csv
import math
import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', '..', '..', 'ros2_ws', 'src', 'robot_bringup'))
from robot_bringup.mapeamento import Explorador  # noqa: E402
from robot_bringup.rotas import ConfirmaMarca  # noqa: E402

arq = sys.argv[1]
vies = float(sys.argv[sys.argv.index('--vies') + 1]) if '--vies' in sys.argv else 0.0
rows = list(csv.DictReader(open(arq)))
t0 = float(rows[0]['t'])
if vies:
    x = float(rows[0]['x']); y = float(rows[0]['y']); d0 = 0.0
    for r in rows:
        th = math.radians(float(r['rumo_deg'])) - vies * (float(r['t']) - t0)
        dd = float(r['dist']) - d0; d0 = float(r['dist'])
        x += dd * math.cos(th); y += dd * math.sin(th)
        r['x'], r['y'], r['rumo_deg'] = x, y, math.degrees(math.atan2(math.sin(th), math.cos(th)))
ex = Explorador(); conf = ConfirmaMarca(); n = 0
ultimo_fr = None
r0 = rows[0]
ex.comeca(float(r0['x']), float(r0['y']), math.radians(float(r0['rumo_deg'])))
for r in rows:
    d = float(r['dist']); est = r['estado']
    ex.odometria(float(r['x']), float(r['y']), math.radians(float(r['rumo_deg'])), d,
                 seguindo=est in ('FOLLOWING', 'DEGRADED'))
    fr = (r['f_cruz'], r['f_lados'], r['f_cruz_m'])
    if fr != ultimo_fr and r['f_cruz'] != '':
        # o CSV repete a ultima deteccao da superior em cada quadro da inferior
        ex.superior(r['f_cruz'] == '1', int(r['f_lados']), float(r['f_cruz_m']))
        ultimo_fr = fr
    ex.deteccao(r['cruz'] == '1', int(r['lados']), float(r['cruz_m']), r['valid'] == '1',
                float(r['conf']), math.radians(float(r['head_deg'])))
    if r['marca'] and est == 'FOLLOWING' and abs(float(r['servo'])) <= 8.0:
        for lei in r['marca'].split():
            conf.quadro(lei, 0.35, d)
            ex.marca_perto.vista(d, 0.35)
    m = conf.atualiza(d)
    if m: ex.marca(*m)
    if '--politica' in sys.argv and ex.politica != r['politica']:
        print('%6.1f  %6.2f  politica: replay %s, robo %s' % (float(r['t']) - t0, d, ex.politica, r['politica']))
    for e in ex.eventos[n:]:
        if e.tipo != 'quina' or 'reflexo' in e.texto:
            print('%6.1f  %s' % (float(r['t']) - t0, e.texto))
    n = len(ex.eventos)
print(ex.resumo())
