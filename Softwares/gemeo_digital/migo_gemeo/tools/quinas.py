#!/usr/bin/env python3
"""Quina a quina: velocidade de entrada, erro do centro, perda de linha.

Para CSVs do gemeo/mesa (colunas gt_s, gt_lat_mm). As quinas saem dos
vertices da rota da pista com giro > 15 graus.

    python3 tools/quinas.py corrida.csv --pista laboratorio
"""
import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from migo_gemeo import metricas as M, pistas as P  # noqa: E402


def quinas_da_pista(pista, minimo=15.0):
    """(s, giro) de cada quina: giros acumulados em janelas de 25 cm."""
    ref = P.Referencia(pista, passo=0.005)
    h = np.unwrap(ref.dir)
    s = ref.s
    out = []
    i = 0
    while i < len(s):
        j = np.searchsorted(s, s[i] + 0.25)
        if j >= len(s):
            break
        g = math.degrees(h[j] - h[i])
        if abs(g) > minimo:
            # centro da quina: onde a curvatura e maxima dentro da janela
            k = i + int(np.argmax(np.abs(np.diff(h[i:j + 1])))) if j > i else i
            out.append((float(s[k]), g))
            i = j
        else:
            i += 5
    return out, ref.perimetro


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('--pista', default='laboratorio')
    a = ap.parse_args()
    pista = P.carrega(a.pista)
    qs, per = quinas_da_pista(pista)
    L = M.le_csv(a.csv)
    g = lambda k: M._col(L, k)  # noqa: E731
    t, s, lat, vx, est = g('t'), g('gt_s'), g('gt_lat_mm'), g('odom_vx'), g('estado')
    print('quina   giro   passagem  t      v_entrada  v_min_na_quina  |lat|max  recuperou')
    for sq, giro in qs:
        # passagens: instantes em que s cruza sq
        d = (s - sq + per / 2) % per - per / 2
        cruz = np.flatnonzero((d[:-1] < 0) & (d[1:] >= 0))
        for c in cruz:
            janela = (t > t[c] - 1.5) & (t < t[c] + 1.5)
            antes = (t > t[c] - 1.0) & (t < t[c] - 0.6)
            perto = np.abs(d) < 0.25
            w = janela & perto
            print('s=%5.2f %+6.1f   %d    %6.1f   %6.3f     %6.3f       %6.1f     %s'
                  % (sq, giro, list(cruz).index(c), t[c],
                     np.mean(vx[antes]) if antes.any() else float('nan'),
                     np.min(vx[w]) if w.any() else float('nan'),
                     np.max(np.abs(lat[w])) if w.any() else float('nan'),
                     'SIM' if np.any(est[janela] == 4) else '-'))


if __name__ == '__main__':
    main()
