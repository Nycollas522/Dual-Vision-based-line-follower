#!/usr/bin/env python3
"""Identifica fator_giro e tau_roda do robo real a partir de um CSV de corrida.

Reproduz o COMANDO gravado (vx, wz de /cmd_vel_auto, reamostrado a 20 ms)
no modelo de mesa (mesa.Robo: rampa de wz do firmware, K = 0,165, atraso
de roda, fator de giro, yaw fundido 85/15) e procura os parametros que
fazem a odometria prevista bater com a medida (odom_vx, odom_wz). Atraso
de transporte (serial + janela de velocidade do firmware) entra junto.

    python3 tools/identifica_dinamica.py ../../ros2_ws/dados/corrida_20260924_133532.csv
"""
import itertools
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from sigo_gemeo import metricas as M  # noqa: E402
from sigo_gemeo.mesa import ParamsRobo, Robo  # noqa: E402


def prevê(t, vx, wz, fator, tau, atraso, passo=0.005):
    p = ParamsRobo(fator_giro=fator, tau_roda=tau, ruido_gyro=0.0, watchdog=1e9)
    r = Robo(p, 0, 0, 0, np.random.default_rng(0))
    tt = np.arange(t[0], t[-1], passo)
    cvx = np.interp(tt - atraso, t, vx)
    cwz = np.interp(tt - atraso, t, wz)
    ovx, owz = [], []
    for ti, a, b in zip(tt, cvx, cwz):
        r.comanda(a, 0.0, b, ti)
        r.passo(passo, ti)
        ovx.append(r.odom_v[0])
        owz.append(r.odom_v[2])
    return tt, np.array(ovx), np.array(owz)


def main():
    L = M.le_csv(sys.argv[1])
    t = M._col(L, 't')
    tt, vx = M.reamostra(t, M._col(L, 'vx'))
    _, wz = M.reamostra(t, M._col(L, 'wz'))
    _, ovx = M.reamostra(t, M._col(L, 'odom_vx'))
    _, owz = M.reamostra(t, M._col(L, 'odom_wz'))
    melhor = None
    for fator, tau, atraso in itertools.product(
            (0.70, 0.75, 0.80, 0.85, 0.90, 0.95, 1.0), (0.03, 0.06, 0.10, 0.15, 0.20),
            (0.0, 0.04, 0.08, 0.12)):
        tp, pvx, pwz = prevê(tt, vx, wz, fator, tau, atraso)
        mvx = np.interp(tp, tt, ovx)
        mwz = np.interp(tp, tt, owz)
        e_wz = float(np.sqrt(np.mean((pwz - mwz) ** 2)))
        e_vx = float(np.sqrt(np.mean((pvx - mvx) ** 2)))
        custo = e_wz + 4 * e_vx
        if melhor is None or custo < melhor[0]:
            melhor = (custo, fator, tau, atraso, e_wz, e_vx)
    _, fator, tau, atraso, e_wz, e_vx = melhor
    print('fator_giro %.2f  tau_roda %.3f s  atraso %.3f s  |  RMS wz %.3f rad/s  RMS vx %.4f m/s'
          % (fator, tau, atraso, e_wz, e_vx))
    print('(RMS de wz medido: %.3f rad/s; de vx: %.3f m/s)'
          % (np.sqrt(np.mean(owz ** 2)), np.sqrt(np.mean(ovx ** 2))))


if __name__ == '__main__':
    main()
