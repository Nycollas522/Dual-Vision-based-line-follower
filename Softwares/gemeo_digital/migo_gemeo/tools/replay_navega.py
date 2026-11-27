#!/usr/bin/env python3
"""Replay da navegacao sobre o CSV de uma volta real do navega.py.

    python3 tools/replay_navega.py ~/ros2_ws/logs/navega_AAAAMMDD_HHMMSS.csv MAPA.yaml

Os destinos (cliques) saem do .txt ao lado do CSV. O caminho do robo e o
que ele fez de verdade (as decisoes do replay nao o mudam): serve para ver
o que o robot_bringup/rotas.py ATUAL concluiria -- onde acha que esta,
quando relocaliza, o que pediria em cada juncao.

    --antigo         sem a posicao no navegador nem a guarda do encaixe (antes de 26/10)
    --mapa-png ARQ   desenha o caminho no mapa, ancorado na 1a localizacao
                     (o rumo que andou com o robo parado e descontado)
"""
import csv
import math
import os
import re
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', '..', '..', 'ros2_ws', 'src', 'robot_bringup'))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', '..', '..', 'ros2_ws', 'scripts'))
from robot_bringup.mapeamento import ObservaJuncao  # noqa: E402
from robot_bringup.rotas import ConfirmaMarca, Mapa, Navegador  # noqa: E402

GIRO_M = 0.25           # o mesmo do navega.py
# encaixe do desenho no trecho, os mesmos do navega.py
ENCAIXE_CONF = 0.6
ENCAIXE_RUMO = math.radians(5.0)
ENCAIXE_LAT = 0.015
ENCAIXE_LONGE = 0.15
ENCAIXE_PASSO = 0.05
ENCAIXE_CONSISTE = math.radians(30.0)   # o mesmo do navega.py (26/10)
ANTIGO = '--antigo' in sys.argv          # o navega.py de antes de 26/10


def correcao(mapa_xyr, odom_xyr):
    mx, my, mth = mapa_xyr
    ox, oy, oth = odom_xyr
    dth = math.atan2(math.sin(mth - oth), math.cos(mth - oth))
    c, s = math.cos(dth), math.sin(dth)
    return (mx - (c * ox - s * oy), my - (s * ox + c * oy), dth)


def aplica(cor, pose):
    dx, dy, dth = cor
    c, s = math.cos(dth), math.sin(dth)
    x, y, r = pose
    return (dx + c * x - s * y, dy + s * x + c * y, r + dth)



def reto_no_mapa(mapa, nav):
    """O mapa e reto em volta de onde o navegador poe o robo (numa curva a
    polilinha do mapa e grosseira e o rumo dela nao e o da linha)."""
    trecho, sentido = nav.local
    t = mapa.trechos[trecho]
    prog = nav.progresso()
    s = prog if sentido > 0 else t.comprimento - prog
    a0 = t.ponto(s - ENCAIXE_LONGE)[2]
    a1 = t.ponto(s + ENCAIXE_LONGE)[2]
    return abs(math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))) <= ENCAIXE_RUMO

def pose_no_mapa(mapa, nav):
    trecho, sentido = nav.local
    t = mapa.trechos[trecho]
    prog = max(0.0, min(t.comprimento, nav.progresso()))
    x, y, ang = t.ponto(prog if sentido > 0 else t.comprimento - prog)
    return x, y, ang if sentido > 0 else ang + math.pi


arq, arq_mapa = sys.argv[1], sys.argv[2]
png = sys.argv[sys.argv.index('--mapa-png') + 1] if '--mapa-png' in sys.argv else None
rows = list(csv.DictReader(open(arq)))
t0 = float(rows[0]['t'])
destinos = []           # (t relativo, trecho, s)
for linha in open(arq.replace('.csv', '.txt')):
    m = re.match(r'\s*([\d.]+) s .*destino: trecho (\S+) a ([\d.]+) m', linha)
    if m:
        destinos.append((float(m.group(1)), m.group(2), float(m.group(3))))
# o t do .txt conta do inicio do script; o CSV, do 1o quadro gravado (= 1o destino)
dt_txt = destinos[0][0] if destinos else 0.0

mapa = Mapa.de_arquivo(arq_mapa)
nav = Navegador(mapa)
conf = ConfirmaMarca()
obs = ObservaJuncao()
ignora_ate = -math.inf
n_ev = 0
cor = None              # mapa -> odom, refeita a cada marca e no encaixe (como o navega.py)
encaixe_d = -math.inf
cor0 = None             # a da 1a localizacao (menos o giro parado): o desenho
caminho = []
t_espera = d_espera = None
anterior = None         # (t, pose) da linha anterior do CSV
for r in rows:
    t = float(r['t']) - t0
    d = float(r['dist'])
    pose = (float(r['x']), float(r['y']), math.radians(float(r['rumo_deg'])))
    if anterior is None or t - anterior[0] > 2.0:
        t_espera, d_espera = t, d     # o lote do 1o ciclo depois da espera
    parado = t - t_espera < 0.3 and d - d_espera < 0.01
    if anterior is not None and t - anterior[0] > 2.0:
        # o CSV nao grava parado esperando: o rumo que andou na espera e
        # vies do giroscopio, descontado como o navega.py faz
        giro = math.degrees(math.atan2(math.sin(pose[2] - anterior[1][2]),
                                       math.cos(pose[2] - anterior[1][2])))
        print('%6.1f  %6.2f  parado %.0f s: o rumo andou %+.1f graus'
              % (t, d, t - anterior[0], giro))
        if cor is not None:
            cor = correcao(aplica(cor, anterior[1]), pose)
            cor0 = correcao(aplica(cor0, anterior[1]), pose)
    anterior = (t, pose)
    nav.rumo = pose[2] + cor[2] if cor is not None else None
    if not ANTIGO:
        # como o navega.py desde 26/10: posicao no mapa e seguidor em cima da linha
        nav.pos = aplica(cor, pose)[:2] if cor is not None else None
        nav.seguindo = r['estado'] in ('FOLLOWING', 'DEGRADED')
    while destinos and destinos[0][0] - dt_txt <= t + 1e-6:
        _, tr, s = destinos.pop(0)
        mapa.objetivos['clique'] = (tr, s)
        nav.define_objetivo('clique')
        print('%6.1f  %6.2f  destino %s a %.2f m' % (t, d, tr, s))
    # 1o quadro depois de uma espera: o CSV antigo junta nele tudo que chegou
    # com o robo parado (o navega.py descarta desde 09/10)
    cruz = r['cruz'] == '1' and d >= ignora_ate and not parado
    nav.lados_faixa = int(r['lados']) if cruz else 0
    p = obs.quadro(d, *pose, cruz, int(r['lados']), float(r['cruz_m']), r['valid'] == '1',
                   float(r['conf']), math.radians(float(r['head_deg'])))
    if p is not None and p.tipo not in ('quina', 'espuria'):
        print('%6.1f  %6.2f  juncao vista: %s' % (t, d, p.tipo))
        nav.cruzamento(p.dist)
        ignora_ate = p.dist + GIRO_M
    if r['marca'] and not parado and r['estado'] == 'FOLLOWING' and abs(float(r['servo'])) <= 8.0:
        for lei in r['marca'].split():
            conf.quadro(lei, 0.35, d)
    m = conf.atualiza(d)
    if m is not None:
        if nav.marca(*m):
            cor = correcao(pose_no_mapa(mapa, nav), pose)
            if cor0 is None:
                cor0 = cor
    nav.atualiza(d)
    if (nav.localizado and not parado and r['estado'] == 'FOLLOWING' and r['valid'] == '1'
            and float(r['conf']) >= ENCAIXE_CONF
            and abs(math.radians(float(r['head_deg']))) <= ENCAIXE_RUMO
            and abs(float(r['lat_mm'])) / 1000.0 <= ENCAIXE_LAT
            and d - encaixe_d >= ENCAIXE_PASSO
            and ENCAIXE_LONGE <= nav.progresso()
            <= mapa.trechos[nav.local[0]].comprimento - ENCAIXE_LONGE
            and reto_no_mapa(mapa, nav)
            and (ANTIGO or (nav.saida_conferida and cor is not None and abs(math.atan2(
                math.sin(aplica(cor, pose)[2] - pose_no_mapa(mapa, nav)[2]),
                math.cos(aplica(cor, pose)[2] - pose_no_mapa(mapa, nav)[2])))
                <= ENCAIXE_CONSISTE))):
        cor = correcao(pose_no_mapa(mapa, nav), pose)
        encaixe_d = d
    for ev in nav.eventos[n_ev:]:
        print('%6.1f  %6.2f  %s' % (t, d, ev.texto))
    n_ev = len(nav.eventos)
    if cor0 is not None:
        c, s = math.cos(cor0[2]), math.sin(cor0[2])
        caminho.append((t, cor0[0] + c * pose[0] - s * pose[1],
                        cor0[1] + s * pose[0] + c * pose[1]))

if png and caminho:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(10, 10))
    for nome, tr in mapa.trechos.items():
        xs, ys = zip(*tr.pts)
        ax.plot(xs, ys, 'k-', lw=5, alpha=0.2)
        ax.annotate(nome, tr.pts[len(tr.pts) // 2], color='gray')
    for nome, c in mapa.cruzamentos.items():
        ax.plot(*c, 'ks')
        ax.annotate(nome, c, fontsize=12)
    T, X, Y = zip(*caminho)
    ax.scatter(X, Y, c=T, s=3, cmap='jet')
    ult = -99
    for t, x, y in caminho:
        if t - ult >= 5:
            ax.annotate('%.0f' % t, (x, y), fontsize=7)
            ult = t
    ax.set_aspect('equal')
    ax.grid()
    fig.savefig(png, dpi=70)
