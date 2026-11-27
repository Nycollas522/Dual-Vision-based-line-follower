#!/usr/bin/env python3
"""Mapeamento na mesa: o laco do scripts/mapeia.py sem ROS, no simulador de mesa.

    python3 tools/mapeia_mesa.py --pista labt --perfil SUAVE --seeds 1,2,3
    python3 tools/mapeia_mesa.py --pista labt --perfil RAPIDA --seeds 1 --log /tmp/m.txt

Mesma pilha do robo (percepcao, seguidor, cabeca) com os parametros que o
mapeia.py liga (navega.Navega.liga_juncoes), e o MESMO Explorador
(robot_bringup/mapeamento.py) decidindo a crossing_policy. A mesa e em
cinza: as marcas sao lidas pela geometria -- quadrado da pista entre 0,30
e 0,40 m a frente e 5-15 cm ao lado da linha, com o seguidor em
FOLLOWING e a cabeca centrada (as condicoes do navega.marca_vale).

No fim compara o mapa montado com o da pista (config/mapa_<pista>.yaml):
numero de juncoes e trechos, juncao mais longe da verdade, trechos com
comprimento errado.
"""
import argparse
import math
import os
import sys
import time

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from migo_gemeo import mesa, pistas  # noqa: E402
from robot_bringup.line_controller import State  # noqa: E402
from robot_bringup.mapeamento import Explorador  # noqa: E402
from robot_bringup.rotas import ConfirmaMarca  # noqa: E402

# os parametros que o mapeia.py liga (navega.Navega.liga_juncoes)
CONTROLADOR = dict(crossing_brake=1.0, crossing_align_enabled=True,
                   crossing_front_enabled=True, preview_follow_enabled=True,
                   crossing_straight_check=True, crossing_policy='reto')
DETECTOR = dict(crossing_enabled=True)
SEGUINDO = (State.FOLLOWING, State.DEGRADED)
MARCA_PROF = (0.30, 0.40)
MARCA_LADO = (0.05, 0.15)


class PerdeFaixa:
    """Detector que perde a faixa atravessada em parte dos quadros.

    A mesa ve a juncao bem demais: grupos de 10-44 quadros na superior, no
    robo real 1-13 (CSVs do mapeia.py de 09/10 e 23/10). Cada quadro com
    faixa a perde com probabilidade p (sorteio por quadro), antes do
    seguidor e do explorador -- como no robo, os dois veem o mesmo quadro.
    """

    def __init__(self, det, p, rng):
        self.det, self.p, self.rng = det, p, rng
        self.config = det.config

    def process(self, img):
        o = self.det.process(img)
        if o.crossing and self.rng.random() < self.p:
            o.crossing = False
            o.crossing_sides = 0
        return o

    def reset(self):
        self.det.reset()


class MapeiaMesa(mesa.Simulador):
    def __init__(self, c, cache=None, controlador_extra=None, ex=None, perde=(0.0, 0.0)):
        super().__init__(c, cache)
        for k, v in (controlador_extra or {}).items():
            setattr(self.ctl.config, k, v)
        rng = np.random.default_rng(1000 + c.seed)
        if perde[0] > 0:
            self.det_inf = PerdeFaixa(self.det_inf, perde[0], rng)
        if perde[1] > 0:
            self.det_sup = PerdeFaixa(self.det_sup, perde[1], rng)
        self.ex = ex or Explorador()
        self.conf = ConfirmaMarca()
        self.dist = 0.0
        self.n_ev = 0
        self.log = []
        self.quadros = []         # (seguindo, cruz inferior, cruz superior, dist superior)

    def _entrega(self):
        antes_inf, antes_sup = self.obs_inf, self.obs_sup
        super()._entrega()
        if self.obs_sup is not antes_sup and self.obs_sup is not None:
            o = self.obs_sup
            self.ex.superior(o.crossing, o.crossing_sides, o.crossing_distance)
        if self.obs_inf is not antes_inf and self.obs_inf is not None:
            o = self.obs_inf
            # o que o CSV do mapeia.py grava, para comparar com o robo real
            seg = self.cmd is not None and self.cmd.state in SEGUINDO
            f = self.obs_sup
            self.quadros.append((seg, bool(o.crossing and o.crossing_sides),
                                 bool(f is not None and f.crossing and f.crossing_sides),
                                 None if f is None else round(f.crossing_distance, 3)))
            self.ex.deteccao(o.crossing, o.crossing_sides, o.crossing_distance,
                             o.valid, o.confidence, o.heading_error)

    def _marcas(self):
        """Leitura (cor esquerda, cor direita) dos quadrados a frente, como o le_marca."""
        r = self.robo
        x, y, yaw = r.x, r.y, r.yaw
        c, s = math.cos(yaw), math.sin(yaw)
        esq = dir_ = '-'
        achou = False
        for mx, my, _rumo, _lado, cor in self.pista.marcas:
            dx, dy = mx - x, my - y
            fx, ly = c * dx + s * dy, -s * dx + c * dy
            if MARCA_PROF[0] <= fx <= MARCA_PROF[1] and MARCA_LADO[0] <= abs(ly) <= MARCA_LADO[1]:
                nome = {v: k for k, v in pistas.CORES_MARCA.items()}.get(cor, '?')
                achou = True
                if ly > 0:
                    esq = nome
                else:
                    dir_ = nome
        return (esq + dir_) if achou else None

    def passo_mapeamento(self):
        ox, oy, oyaw = self.robo.odom
        self.ex.odometria(ox, oy, oyaw, self.dist,
                          seguindo=self.cmd is not None and self.cmd.state in SEGUINDO)
        if (self.cmd is not None and self.cmd.state == State.FOLLOWING
                and abs(self.eco_servo) <= 8.0):
            lei = self._marcas()
            if lei:
                self.conf.quadro(lei, 0.35, self.dist)
                self.ex.marca_perto.vista(self.dist, 0.35)
        m = self.conf.atualiza(self.dist)
        if m:
            self.ex.marca(*m)
        for e in self.ex.eventos[self.n_ev:]:
            self.log.append('%6.1f s %6.2f m  %s' % (self.t, self.dist, e.texto))
        self.n_ev = len(self.ex.eventos)
        if self.ctl.config.crossing_policy != self.ex.politica:
            self.ctl.config.crossing_policy = self.ex.politica

    def roda_mapeamento(self, tempo_max):
        """O laco do mesa.Simulador.roda + o do mapeia.py. Devolve 'completo' | 'tempo'."""
        pr = self.pr
        dt = self.DT
        periodo_cam = 1.0 / pr.cam_fps
        t_completo = None
        self.ex.comeca(*self.robo.odom)
        while self.t < tempo_max:
            self.t += dt
            self.robo.passo(dt, self.t)
            self.dist += abs(self.robo.odom_v[0]) * dt
            self.servo.passo(dt)
            for qual in ('inf', 'sup'):
                if self.t >= self._prox[qual]:
                    self._prox[qual] += periodo_cam
                    self._captura(qual)
            self._entrega()
            if self.t >= self._prox['eco']:
                self._prox['eco'] += 1.0 / pr.servo_eco_hz
                self.eco_servo = self.servo.comando
            if self.t >= self._prox['cab']:
                self._prox['cab'] += self.cabeca.period
                ang = self.cabeca.tick(self.t)
                enviado = self.cabeca.filtra_envio(ang)
                if enviado is not None:
                    self.servo.comando = max(-60.0, min(60.0, enviado))
            if self.t >= self._prox['ctl']:
                self._prox['ctl'] += 0.02
                self._controle()
                self.passo_mapeamento()
                if self.cmd is not None and self.cmd.state == State.SAFE_STOP:
                    self.log.append('%6.1f s  SAFE_STOP' % self.t)
                if self.ex.completo and t_completo is None:
                    t_completo = self.t
                if t_completo is not None and (self.ex._saida is None
                                               or self.t - t_completo > 5.0):
                    return 'completo'
        return 'tempo'


def _runs(flags, gap):
    out, n, falta = [], 0, 0
    for f in flags:
        if f:
            n, falta = n + 1, 0
        elif n:
            falta += 1
            if falta > gap:
                out.append(n)
                n = falta = 0
    if n:
        out.append(n)
    return out


def imprime_runs(quadros, rotulo):
    """Mesma conta do CSV real: grupos de quadros com faixa, seguindo a linha."""
    inf = [seg and ci for seg, ci, _, _ in quadros]
    sup, ult = [], None
    for seg, _, cs, dsup in quadros:
        sup.append(seg and cs and dsup != ult)
        ult = dsup
    ri, rs = _runs(inf, 2), _runs(sup, 4)
    print('  %s: inferior %d grupos, quadros/grupo %s | superior %d grupos, %s' % (
        rotulo, len(ri), np.bincount(ri)[1:].tolist() if ri else [],
        len(rs), np.bincount(rs)[1:].tolist() if rs else []))


def mapa_para_chao(ex, verdade, x, y):
    """Ponto do mapa exportado (para_mapa) -> chao da pista."""
    g = getattr(ex, 'giro_mapa', 0.0)
    c, s = math.cos(-g), math.sin(-g)
    x, y = c * x - s * y, s * x + c * y
    lx, ly, lth = verdade.largada
    th = math.radians(lth)
    c, s = math.cos(th), math.sin(th)
    return lx + c * x - s * y, ly + s * x + c * y


def chao_para_mapa(ex, verdade, x, y):
    """Ponto do chao da pista -> mapa exportado (o inverso de mapa_para_chao)."""
    lx, ly, lth = verdade.largada
    th = math.radians(lth)
    c, s = math.cos(-th), math.sin(-th)
    dx, dy = x - lx, y - ly
    x, y = c * dx - s * dy, s * dx + c * dy
    g = getattr(ex, 'giro_mapa', 0.0)
    c, s = math.cos(g), math.sin(g)
    return c * x - s * y, s * x + c * y


def compara(ex, verdade, nome='mesa'):
    """Mapa montado x mapa da pista: (texto, ok)."""
    dados = ex.para_mapa(nome)
    nos = [tuple(v) for v in dados['cruzamentos'].values()]
    nv = [tuple(v) for v in verdade.cruzamentos.values()]
    # o mapa montado comeca em (0,0) rumo 0 na largada e o para_mapa o gira
    # de giro_mapa: desfaz o giro e leva para a pista
    nos_p = [mapa_para_chao(ex, verdade, x, y) for x, y in nos]
    dist = []
    for p in nv:
        dist.append(min((math.hypot(p[0] - q[0], p[1] - q[1]) for q in nos_p), default=9.9))
    comp_v = sorted(t.comprimento for t in verdade.trechos.values())
    comp_m = sorted(dados.get('comprimentos', {}).values())
    ok = (len(nos) == len(nv) and len(dados['trechos']) == len(verdade.trechos)
          and max(dist) < 0.30)
    txt = ('juncoes %d (verdade %d), trechos %d (verdade %d); juncao da verdade mais longe '
           'do mapa: %.2f m; comprimentos mapa %s / verdade %s' % (
               len(nos), len(nv), len(dados['trechos']), len(verdade.trechos), max(dist),
               [round(x, 2) for x in comp_m], [round(x, 2) for x in comp_v]))
    return txt, ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pista', default='labt')
    ap.add_argument('--perfil', default='SUAVE')
    ap.add_argument('--seeds', default='1')
    ap.add_argument('--tempo', type=float, default=600.0)
    ap.add_argument('--set', action='append', default=[], help='parametro do seguidor k=v')
    ap.add_argument('--robo', action='append', default=[], help='parametro da fisica k=v')
    ap.add_argument('--log', help='eventos do explorador (um arquivo por semente)')
    ap.add_argument('--perde-inf', type=float, default=0.0,
                    help='probabilidade de a inferior perder a faixa num quadro')
    ap.add_argument('--perde-sup', type=float, default=0.0,
                    help='idem, superior')
    ap.add_argument('--runs', action='store_true',
                    help='quadros seguidos com faixa por camera (comparar com o real)')
    a = ap.parse_args()
    from robot_bringup.rotas import Mapa
    verdade = Mapa.de_arquivo(os.path.join(mesa.RAIZ_PKG, '..', '..', 'ros2_ws', 'src',
                                           'robot_bringup', 'config', 'mapa_%s.yaml' % a.pista))
    extra = {}
    for kv in a.set:
        k, v = kv.split('=', 1)
        extra[k] = eval(v)  # noqa: S307 - linha de comando do proprio usuario
    robo = {}
    for kv in a.robo:
        k, v = kv.split('=', 1)
        robo[k] = eval(v)  # noqa: S307
    cache = {}
    oks = 0
    for seed in [int(x) for x in a.seeds.split(',')]:
        c = mesa.Cenario(pista=a.pista, duracao=a.tempo, perfil=a.perfil, seed=seed,
                         controlador=dict(CONTROLADOR), detector=dict(DETECTOR), robo=robo)
        sim = MapeiaMesa(c, cache, extra, perde=(a.perde_inf, a.perde_sup))
        t0 = time.time()
        fim = sim.roda_mapeamento(a.tempo)
        txt, ok = compara(sim.ex, verdade)
        oks += ok
        print('seed %d: %s em %.0f s (%.0f s de parede); %s -> %s' % (
            seed, fim, sim.t, time.time() - t0, txt, 'OK' if ok else 'ERRADO'))
        if a.runs:
            imprime_runs(sim.quadros, 'seed %d' % seed)
        if a.log:
            caminho = a.log.replace('.txt', '_s%d.txt' % seed)
            with open(caminho, 'w') as fh:
                fh.write('\n'.join(sim.log) + '\n' + sim.ex.resumo() + '\n')
    print('mapas certos: %d de %d' % (oks, len(a.seeds.split(','))))


if __name__ == '__main__':
    main()
