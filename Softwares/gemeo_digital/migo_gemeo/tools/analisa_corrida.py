#!/usr/bin/env python3
"""Metricas de uma ou mais corridas (CSV do scripts/corrida.py, real ou --sim).

    python3 tools/analisa_corrida.py dados/corrida_20260924_133532.csv
    python3 tools/analisa_corrida.py corrida_X_sim.csv --pista laboratorio   # + erro do centro
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from migo_gemeo import metricas, pistas  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv', nargs='+')
    ap.add_argument('--pista', help='nome da pista (so para CSV do gemeo, com gt_x/gt_y)')
    ap.add_argument('--v-min', type=float)
    a = ap.parse_args()
    ref = pistas.Referencia(pistas.carrega(a.pista)) if a.pista else None
    for c in a.csv:
        m = metricas.resumo(metricas.le_csv(c), ref, a.v_min)
        metricas.imprime(os.path.basename(c), m)


if __name__ == '__main__':
    main()
