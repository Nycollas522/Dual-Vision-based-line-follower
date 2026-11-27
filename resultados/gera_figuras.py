#!/usr/bin/env python3
"""Gera as figuras de resultados/figuras/ a partir dos CSVs de resultados/corridas/.

    python3 resultados/gera_figuras.py

Usa as mesmas metricas da ferramenta de analise do projeto
(Softwares/gemeo_digital/migo_gemeo/migo_gemeo/metricas.py).
"""
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(AQUI, '..', 'Softwares', 'gemeo_digital', 'migo_gemeo'))
from migo_gemeo import metricas as M  # noqa: E402

CORRIDAS = os.path.join(AQUI, 'corridas')
SAIDA = os.path.join(AQUI, 'figuras')

AZUL = '#257de0'
LARANJA = '#f47230'
TEXTO = '#191919'
TEXTO2 = '#666666'
GRADE = '#e6e6e6'

# Etapas na ordem em que entraram no robo (pista do laboratorio, RAPIDA, 3 min).
ETAPAS = [
    ('Referência\n24/09', ['20260924_133532']),
    ('Câmeras\nremedidas', ['20260928_133911']),
    ('+ freio\nativo', ['20260928_160733']),
    ('+ T', ['20260928_180913']),
    ('+ V', ['20261001_095848']),
    ('+ K', ['20261001_100506', '20261001_102730']),
    ('+ S', ['20261005_133343', '20261005_133928']),
]


def _csv(nome):
    return os.path.join(CORRIDAS, 'corrida_%s.csv' % nome)


def _estilo(ax):
    for lado in ('top', 'right'):
        ax.spines[lado].set_visible(False)
    for lado in ('left', 'bottom'):
        ax.spines[lado].set_color(TEXTO2)
    ax.tick_params(colors=TEXTO2, labelcolor=TEXTO)
    ax.grid(axis='y', color=GRADE, linewidth=0.8)
    ax.set_axisbelow(True)


def evolucao():
    voltas, p90 = [], []
    for _, corridas in ETAPAS:
        v, p = [], []
        for c in corridas:
            m = M.resumo(M.le_csv(_csv(c)))
            v += m['tempos_volta_s']
            p.append(m['cam_lat_p90_mm'])
        voltas.append(v)
        p90.append(p)

    x = np.arange(len(ETAPAS))
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(13, 4.6))
    for i, v in enumerate(voltas):
        jit = np.linspace(-0.12, 0.12, len(v)) if len(v) > 1 else [0]
        a1.scatter(i + np.asarray(jit), v, s=36, color=AZUL, zorder=3,
                   edgecolor='white', linewidth=1)
        a1.hlines(np.mean(v), i - 0.25, i + 0.25, color=TEXTO, linewidth=2, zorder=4)
        a1.annotate('%.1f s' % np.mean(v), (i + 0.27, np.mean(v)), va='center',
                    fontsize=8.5, color=TEXTO)
    a1.set_title('Tempo de cada volta (traço = média)', loc='left', color=TEXTO)
    a1.set_ylabel('s', color=TEXTO2)
    a1.set_ylim(35, 60)

    for i, p in enumerate(p90):
        jit = np.linspace(-0.08, 0.08, len(p)) if len(p) > 1 else [0]
        a2.scatter(i + np.asarray(jit), p, s=44, color=AZUL, zorder=3,
                   edgecolor='white', linewidth=1)
    a2.set_title('Erro lateral da linha, percentil 90 (cada ponto = uma corrida)',
                 loc='left', color=TEXTO)
    a2.set_ylabel('mm', color=TEXTO2)
    a2.set_ylim(0, 20)

    for a in (a1, a2):
        _estilo(a)
        a.set_xticks(x)
        a.set_xticklabels([e[0] for e in ETAPAS], fontsize=9)
    fig.suptitle('Pista do laboratório (9,7 m, 7 quinas), perfil RÁPIDA, 3 min por corrida, '
                 '0 paradas de segurança em todas', x=0.01, ha='left', fontsize=10,
                 color=TEXTO2)
    fig.tight_layout()
    fig.savefig(os.path.join(SAIDA, 'evolucao.png'), dpi=150, facecolor='white')
    plt.close(fig)


def trajetoria(nome='20261005_133343'):
    linhas = M.le_csv(_csv(nome))
    x = np.array([float(r['x_m']) for r in linhas])
    y = np.array([float(r['y_m']) for r in linhas])
    fig, ax = plt.subplots(figsize=(6.4, 5.2))
    ax.plot(x, y, color=AZUL, linewidth=1.4)
    ax.plot(x[0], y[0], 'o', color=TEXTO, markersize=8)
    ax.annotate('largada', (x[0], y[0]), xytext=(8, -14), textcoords='offset points',
                fontsize=9, color=TEXTO)
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)', color=TEXTO2)
    ax.set_ylabel('y (m)', color=TEXTO2)
    ax.set_title('Trajetória pela odometria do robô: 4,5 voltas em 3 min', loc='left',
                 color=TEXTO, fontsize=10.5)
    _estilo(ax)
    ax.grid(color=GRADE, linewidth=0.8)
    fig.tight_layout()
    fig.savefig(os.path.join(SAIDA, 'trajetoria.png'), dpi=150, facecolor='white')
    plt.close(fig)


def _frenagem(nome, janela=(-0.4, 1.6)):
    """Primeira queda forte do comando de vx: comando e medido em volta dela."""
    linhas = M.le_csv(_csv(nome))
    t = np.array([float(r['t']) for r in linhas])
    cmd = np.array([float(r['vx']) for r in linhas])
    med = np.array([float(r['odom_vx']) for r in linhas])
    tt, c = M.reamostra(t, cmd)
    _, m = M.reamostra(t, med)
    passo = tt[1] - tt[0]
    k = int(0.3 / passo)
    for i in range(int(10 / passo), len(c) - k):
        if c[i] > 0.3 and c[i] - c[i + k] > 0.15:
            sel = (tt >= tt[i] + janela[0]) & (tt <= tt[i] + janela[1])
            return tt[sel] - tt[i], c[sel], m[sel]
    raise RuntimeError('sem frenagem em %s' % nome)


def frenagem():
    casos = [('Sem freio (28/09, manhã): a roda só perde velocidade no atrito',
              '20260928_133911'),
             ('Com freio ativo no firmware (28/09, tarde)', '20260928_160733')]
    fig, eixos = plt.subplots(1, 2, figsize=(12, 3.9), sharey=True)
    for ax, (titulo, nome) in zip(eixos, casos):
        t, c, m = _frenagem(nome)
        ax.plot(t, c, color=TEXTO2, linewidth=2, linestyle='--', label='comando')
        ax.plot(t, m, color=AZUL, linewidth=2, label='medido (odometria)')
        ax.set_title(titulo, loc='left', color=TEXTO, fontsize=10)
        ax.set_xlabel('s desde o início da frenagem', color=TEXTO2)
        _estilo(ax)
    eixos[0].set_ylabel('velocidade à frente (m/s)', color=TEXTO2)
    eixos[0].legend(frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(SAIDA, 'frenagem.png'), dpi=150, facecolor='white')
    plt.close(fig)


def mapa(arquivo=os.path.join(AQUI, 'mapeamento_20261009', 'mapa_mapa091004.yaml')):
    import yaml
    m = yaml.safe_load(open(arquivo, encoding='utf-8'))
    fig, ax = plt.subplots(figsize=(6.8, 6.2))
    for nome, pts in m['trechos'].items():
        p = np.array(pts)
        ax.plot(p[:, 0], p[:, 1], color=AZUL, linewidth=2.2, solid_capstyle='round')
        d = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
        meio = np.array([np.interp(d[-1] / 2, d, p[:, 0]), np.interp(d[-1] / 2, d, p[:, 1])])
        ax.annotate(nome, meio, xytext=(5, 5), textcoords='offset points', fontsize=8.5,
                    color=TEXTO2)
        marca = m.get('marcas', {}).get(nome)
        if marca:
            px = np.interp(marca['s'], d, p[:, 0])
            py = np.interp(marca['s'], d, p[:, 1])
            ax.plot(px, py, 'D', color=LARANJA, markersize=8, markeredgecolor='white')
            ax.annotate(marca['leitura'], (px, py), xytext=(6, -12), textcoords='offset points',
                        fontsize=8.5, color=TEXTO)
    for nome, (x, y) in m['cruzamentos'].items():
        ax.plot(x, y, 'o', color=TEXTO, markersize=9, markeredgecolor='white', zorder=5)
        ax.annotate(nome, (x, y), xytext=(-18, 6), textcoords='offset points', fontsize=9,
                    color=TEXTO, fontweight='bold')
    ax.plot([], [], 'o', color=TEXTO, label='junção (T)')
    ax.plot([], [], 'D', color=LARANJA, label='marca colorida')
    ax.legend(frameon=False, fontsize=9, loc='lower right')
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)', color=TEXTO2)
    ax.set_ylabel('y (m)', color=TEXTO2)
    ax.set_title('Mapa montado pelo robô (09/10): 6 junções, 9 trechos', loc='left',
                 color=TEXTO, fontsize=10.5)
    _estilo(ax)
    ax.grid(color=GRADE, linewidth=0.8)
    fig.tight_layout()
    fig.savefig(os.path.join(SAIDA, 'mapa_robo.png'), dpi=150, facecolor='white')
    plt.close(fig)


if __name__ == '__main__':
    os.makedirs(SAIDA, exist_ok=True)
    evolucao()
    trajetoria()
    frenagem()
    mapa()
    print('figuras em', SAIDA)
