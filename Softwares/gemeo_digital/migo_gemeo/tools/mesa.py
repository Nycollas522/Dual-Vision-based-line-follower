#!/usr/bin/env python3
"""Simulador de mesa (sem ROS): roda a pilha do robo numa pista e mede.

    python3 tools/mesa.py                                  # laboratorio, 60 s, RAPIDA
    python3 tools/mesa.py --duracao 180 --csv /tmp/m.csv
    python3 tools/mesa.py --set k_lateral=7 --set v_min=0.10
    python3 tools/mesa.py --robo fator_giro=1.0 --camera real --superior corrigida
    python3 tools/mesa.py --seeds 1,2,3                     # media de varias sementes

Precisa de robot_bringup no PYTHONPATH (source install/setup.bash ou
PYTHONPATH=Softwares/ros2_ws/src/robot_bringup).
"""
import argparse
import ast
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from migo_gemeo import mesa, metricas  # noqa: E402


def kv(lista):
    out = {}
    for item in lista or []:
        k, v = item.split('=', 1)
        try:
            out[k] = ast.literal_eval(v)
        except (ValueError, SyntaxError):
            out[k] = v
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pista', default='laboratorio')
    ap.add_argument('--duracao', type=float, default=60.0)
    ap.add_argument('--perfil', default='RAPIDA')
    ap.add_argument('--camera', default='modelo', choices=('modelo', 'real'))
    ap.add_argument('--superior', default='robo', choices=('robo', 'corrigida'))
    ap.add_argument('--set', action='append', help='parametro do controlador k=v')
    ap.add_argument('--cabeca', action='append', help='parametro da cabeca k=v')
    ap.add_argument('--robo', action='append', help='parametro da fisica k=v (ParamsRobo)')
    ap.add_argument('--seeds', default='1')
    ap.add_argument('--obstaculos', action='store_true')
    ap.add_argument('--csv')
    ap.add_argument('--extra', action='append', default=[], help='YAML de parametros (overlay)')
    a = ap.parse_args()
    cache = {}
    for seed in [int(s) for s in a.seeds.split(',')]:
        c = mesa.Cenario(pista=a.pista, duracao=a.duracao, perfil=a.perfil, camera=a.camera,
                         superior=a.superior, controlador=kv(a.set), cabeca=kv(a.cabeca),
                         robo=kv(a.robo), seed=seed, obstaculos=a.obstaculos,
                         extras=tuple(os.path.abspath(x) for x in a.extra))
        t0 = time.time()
        linhas, sim = mesa.simula(c, cache)
        m = metricas.resumo(linhas, sim.ref)
        metricas.imprime('mesa %s seed %d (%.1f s de parede)' % (a.pista, seed, time.time() - t0), m)
        if a.csv:
            caminho = a.csv if len(a.seeds.split(',')) == 1 else a.csv.replace('.csv', '_s%d.csv' % seed)
            mesa.salva_csv(linhas, caminho)


if __name__ == '__main__':
    main()
