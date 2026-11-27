#!/usr/bin/env python3
"""Planta de montagem de um mapa com cruzamentos (para colar a fita no chao).

    python3 tools/planta_mapa.py                 # bairro -> docs/planta_bairro.png + texto
    python3 tools/planta_mapa.py --mapa outro

Le o MESMO config/mapa_<nome>.yaml do navegador e do gemeo. Desenha a
pista com cotas em cm (origem no canto de baixo a esquerda), os
cruzamentos, as marcas coloridas (com o lado e o sentido) e os pontos de
destino, e imprime a lista do que medir e colar.
"""
import argparse
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(AQUI))
from migo_gemeo.pistas import CORES_MARCA, _mapa_rotas  # noqa: E402

NOME_COR = {'R': 'vermelho', 'G': 'verde', 'B': 'azul'}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mapa', default='bairro')
    ap.add_argument('--saida')
    a = ap.parse_args()
    m = _mapa_rotas(a.mapa)
    saida = a.saida or os.path.join(os.path.dirname(AQUI), 'docs', 'planta_%s.png' % a.mapa)

    fig, ax = plt.subplots(figsize=(13, 8.5))
    # linhas (a faixa de 20 mm entre fitas de 19 mm, desenhada em escala)
    for nome, t in m.trechos.items():
        xs = [p[0] for p in t.pts]
        ys = [p[1] for p in t.pts]
        ax.plot(xs, ys, color='black', lw=7, solid_capstyle='butt', zorder=1)
        ax.plot(xs, ys, color='white', lw=2.2, solid_capstyle='butt', zorder=2)
        meio = t.ponto(t.comprimento * 0.30)
        ax.annotate('', xy=t.ponto(t.comprimento * 0.30 + 0.12)[:2], xytext=meio[:2],
                    arrowprops=dict(arrowstyle='->', color='0.45', lw=1.2), zorder=3)
        ax.text(meio[0] - 0.13 * math.sin(meio[2]), meio[1] + 0.13 * math.cos(meio[2]),
                'trecho %s (+)' % nome, color='0.35', fontsize=8, ha='center', va='center')
    # cruzamentos
    for nome, (x, y) in m.cruzamentos.items():
        ax.plot(x, y, 'o', ms=16, mfc='none', mec='tab:orange', mew=2, zorder=4)
        ax.text(x + 0.07, y + 0.07, '%s\n(%.0f; %.0f) cm' % (nome, 100 * x, 100 * y),
                color='tab:orange', fontsize=9, fontweight='bold', zorder=5)
    # marcas
    for trecho, (leitura, s) in m.marcas_por_trecho.items():
        x, y, rumo = m.trechos[trecho].ponto(s)
        nx, ny = -math.sin(rumo), math.cos(rumo)
        for cor, sinal in ((leitura[0], +1), (leitura[1], -1)):
            if cor not in CORES_MARCA:
                continue
            d = sinal * m.marca_afastamento
            cx, cy = x + d * nx, y + d * ny
            L = m.marca_lado
            ax.add_patch(plt.Rectangle((cx - L / 2, cy - L / 2), L, L,
                                       color=[c / 255 for c in CORES_MARCA[cor]], zorder=6))
            ax.text(cx + 0.05, cy + (0.05 if sinal > 0 else -0.09),
                    '(%.0f; %.0f)' % (100 * cx, 100 * cy), fontsize=7, zorder=7)
        lado = -1 if leitura[0] == '-' else 1          # do lado onde ha quadrado
        dist = m.marca_afastamento + 0.15
        ax.text(x + lado * dist * nx, y + lado * dist * ny,
                'marca de %s\nleitura "%s"' % (trecho, leitura),
                fontsize=7, ha='center', va='center', color='0.25')
    # pontos de destino
    for nome, (trecho, s) in m.objetivos.items():
        x, y, rumo = m.trechos[trecho].ponto(s)
        ax.plot(x, y, marker='*', ms=17, color='tab:purple', zorder=8)
        ax.text(x + 0.06, y - 0.12, nome, fontsize=15, fontweight='bold',
                color='tab:purple', zorder=8)
    lx, ly, lyaw = m.largada
    ax.annotate('largada\n(gemeo)', xy=(lx, ly), xytext=(lx - 0.35, ly - 0.35),
                fontsize=8, arrowprops=dict(arrowstyle='->', color='0.5'))
    ax.set_aspect('equal')
    ax.grid(True, color='0.85', lw=0.6)
    ax.set_xticks([i * 0.2 for i in range(-2, 22)])
    ax.set_yticks([i * 0.2 for i in range(-2, 14)])
    ax.set_xticklabels(['%d' % round(20 * i) for i in range(-2, 22)], fontsize=7)
    ax.set_yticklabels(['%d' % round(20 * i) for i in range(-2, 14)], fontsize=7)
    xs = [p[0] for t in m.trechos.values() for p in t.pts]
    ys = [p[1] for t in m.trechos.values() for p in t.pts]
    ax.set_xlim(min(xs) - 0.35, max(xs) + 0.35)
    ax.set_ylim(min(ys) - 0.35, max(ys) + 0.35)
    ax.set_xlabel('x (cm)')
    ax.set_ylabel('y (cm)')
    ax.set_title('Mapa "%s" -- planta de montagem (grade de 20 cm; quadrados de %.0f cm, '
                 'centro a %.0f cm do centro da linha)'
                 % (m.nome, 100 * m.marca_lado, 100 * m.marca_afastamento), fontsize=10)
    os.makedirs(os.path.dirname(saida), exist_ok=True)
    fig.tight_layout()
    fig.savefig(saida, dpi=130)
    print('planta em %s\n' % saida)

    print('LINHAS (faixa clara de 20 mm entre fitas pretas de 19 mm, quinas secas):')
    for nome, t in m.trechos.items():
        print('  trecho %s: %s  (%.2f m)' % (nome, ' -> '.join(
            '(%.0f; %.0f)' % (100 * p[0], 100 * p[1]) for p in t.pts), t.comprimento))
    print('  Os cruzamentos sao X a 90 graus: a faixa clara atravessa a outra.')
    print('\nMARCAS (quadrados de %.0f x %.0f cm, centro a %.0f cm do centro da linha):'
          % (100 * m.marca_lado, 100 * m.marca_lado, 100 * m.marca_afastamento))
    for trecho, (leitura, s) in m.marcas_por_trecho.items():
        x, y, rumo = m.trechos[trecho].ponto(s)
        lados = []
        for cor, nome_lado in ((leitura[0], 'a esquerda'), (leitura[1], 'a direita')):
            if cor in NOME_COR:
                lados.append('%s %s' % (NOME_COR[cor], nome_lado))
        print('  trecho %s, na linha em (%.0f; %.0f) cm: %s de quem anda no sentido +'
              % (trecho, 100 * x, 100 * y, ' e '.join(lados)))
    print('\nPONTOS:')
    for nome, (trecho, s) in m.objetivos.items():
        x, y, _ = m.trechos[trecho].ponto(s)
        print('  %s: (%.0f; %.0f) cm, no trecho %s' % (nome, 100 * x, 100 * y, trecho))


if __name__ == '__main__':
    main()
