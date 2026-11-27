#!/usr/bin/env python3
"""Navegacao na mesa: o laco do scripts/navega.py sem ROS, no simulador de mesa.

    python3 tools/navega_mesa.py --pista labt --perfil SUAVE --rota A,B,C,D --seeds 1,2
    python3 tools/navega_mesa.py --pista labt --perfil RAPIDA --perde-inf 0.5 --perde-sup 0.7

Mesma pilha do robo e o MESMO Navegador / ObservaJuncao / ConfirmaMarca
(robot_bringup/rotas.py, mapeamento.py), com o mapa da pista
(config/mapa_<pista>.yaml) -- o que o robo usaria depois de um mapeamento
perfeito. O robo parte localizado na largada (como com a ultima_pose do
mapeia.py) e vai de ponto em ponto da --rota, parando 3 s em cada um.
Marcas pela geometria, como no tools/mapeia_mesa.py.

Mede: pontos alcancados, distancia de verdade (chao) do robo parado ao
ponto, e se o navegador se perdeu ("perdido no mapa").
"""
import argparse
import math
import os
import sys
import time

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
sys.path.insert(0, os.path.join(RAIZ, 'tools'))
from mapeia_mesa import CONTROLADOR, DETECTOR, SEGUINDO, MapeiaMesa  # noqa: E402
from migo_gemeo import mesa  # noqa: E402
from robot_bringup.line_controller import State  # noqa: E402
from robot_bringup.mapeamento import ObservaJuncao  # noqa: E402
from robot_bringup.rotas import ConfirmaMarca, Mapa, Navegador  # noqa: E402

# os mesmos do navega.py
GIRO_M = 0.25
ENCAIXE_CONF = 0.6
ENCAIXE_RUMO = math.radians(5.0)
ENCAIXE_LAT = 0.015
ENCAIXE_LONGE = 0.15
ENCAIXE_PASSO = 0.05
ENCAIXE_CONSISTE = math.radians(30.0)
PAUSA = 3.0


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


def _dif(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def pose_no_mapa(mapa, nav):
    trecho, sentido = nav.local
    t = mapa.trechos[trecho]
    prog = max(0.0, min(t.comprimento, nav.progresso()))
    x, y, ang = t.ponto(prog if sentido > 0 else t.comprimento - prog)
    return x, y, ang if sentido > 0 else ang + math.pi


def reto_no_mapa(mapa, nav):
    trecho, sentido = nav.local
    t = mapa.trechos[trecho]
    prog = nav.progresso()
    s = prog if sentido > 0 else t.comprimento - prog
    a0 = t.ponto(s - ENCAIXE_LONGE)[2]
    a1 = t.ponto(s + ENCAIXE_LONGE)[2]
    return abs(math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))) <= ENCAIXE_RUMO


class NavegaMesa(MapeiaMesa):
    """Reaproveita o laco fisico do MapeiaMesa; troca o explorador pelo navegador."""

    def __init__(self, c, mapa, rota, cache=None, extra=None, perde=(0.0, 0.0)):
        super().__init__(c, cache, extra, perde=perde)
        self.mapa = mapa
        self.rota = list(rota)
        self.nav = Navegador(mapa, self.rota.pop(0))
        self.conf = ConfirmaMarca()
        self.obs = ObservaJuncao()
        self.ignora_ate = -math.inf
        self.virando = False
        self.encaixe_d = -math.inf
        self.cor = (0.0, 0.0, 0.0)
        self.cor_ok = False
        self.chegadas = []        # (ponto, erro no chao m, tempo)
        self.perdido = False
        self._pausa_ate = None
        self._estado_ant = None
        self._alvo = None
        self._t_alvo = 0.0
        self.verboso = False
        self.com_posicao = True      # False = o navega.py de antes de 26/10
        # destinos no chao (x, y) quando o mapa nao e o da pista (mapa montado)
        self.alvos_chao = None

    # o explorador do MapeiaMesa nao existe aqui: deteccoes vao para o navegador
    def _entrega(self):
        antes_inf = self.obs_inf
        mesa.Simulador._entrega(self)
        if self.obs_inf is not antes_inf and self.obs_inf is not None:
            o = self.obs_inf
            ox, oy, oyaw = self.robo.odom
            cruz = o.crossing and self.dist >= self.ignora_ate
            self.nav.lados_faixa = o.crossing_sides if cruz else 0
            if self.verboso and (o.crossing or (self.obs_sup is not None and self.obs_sup.crossing)):
                f = self.obs_sup
                self.log.append('%6.1f s %6.2f m      faixa: inferior %s lados %d a %.2f | '
                                'superior %s lados %d a %.2f' % (
                                    self.t, self.dist, o.crossing, o.crossing_sides,
                                    o.crossing_distance, f.crossing, f.crossing_sides,
                                    f.crossing_distance))
            p = self.obs.quadro(self.dist, ox, oy, oyaw, cruz, o.crossing_sides,
                                o.crossing_distance, o.valid, o.confidence, o.heading_error)
            if p is not None and p.tipo not in ('quina', 'espuria'):
                self.log.append('%6.1f s  juncao vista: %s' % (self.t, p.tipo))
                self.nav.cruzamento(p.dist)
                self.ignora_ate = p.dist + GIRO_M

    def passo_navegacao(self):
        ox, oy, oyaw = self.robo.odom
        nav = self.nav
        if self._pausa_ate is not None:
            if self.t < self._pausa_ate:
                return None
            self._pausa_ate = None
            self.armado = False          # re-arma no proximo _controle (ctl.reset)
            self.c.armar_em = self.t
            self._t_alvo = self.t
        nav.rumo = oyaw + self.cor[2] if self.cor_ok else None
        if self.com_posicao:
            nav.pos = aplica(self.cor, (ox, oy, oyaw))[:2] if self.cor_ok else None
            nav.seguindo = self.cmd is not None and self.cmd.state in SEGUINDO
        if (self.cmd is not None and self.cmd.state == State.FOLLOWING
                and abs(self.eco_servo) <= 8.0):
            lei = self._marcas()
            if lei:
                self.conf.quadro(lei, 0.35, self.dist)
                nav.marca_perto.vista(self.dist, 0.35)
        r = self.conf.atualiza(self.dist)
        if r is not None and nav.marca(*r):
            self.cor = correcao(pose_no_mapa(self.mapa, nav), (ox, oy, oyaw))
            self.cor_ok = True
        est = self.cmd.state if self.cmd is not None else None
        if self.verboso and est != self._estado_ant:
            self.log.append('%6.1f s %6.2f m    seguidor: %s (politica %s) chao (%.2f, %.2f) %.0f graus' % (
                self.t, self.dist, est.name if est is not None else '-', nav.politica,
                self.robo.x, self.robo.y, math.degrees(self.robo.yaw)))
        if est != self._estado_ant:
            if est == State.CORNERING:
                self.virando = True
            elif self.virando and est in SEGUINDO:
                self.virando = False
                nav.giro_terminou()
            self._estado_ant = est
        estava = nav.localizado
        chegou = nav.atualiza(self.dist)
        b = self.obs_inf
        if (nav.localizado and est == State.FOLLOWING and b is not None and b.valid
                and b.confidence >= ENCAIXE_CONF and abs(b.heading_error) <= ENCAIXE_RUMO
                and abs(b.lateral_error) <= ENCAIXE_LAT
                and self.dist - self.encaixe_d >= ENCAIXE_PASSO
                and ENCAIXE_LONGE <= nav.progresso()
                <= self.mapa.trechos[nav.local[0]].comprimento - ENCAIXE_LONGE
                and reto_no_mapa(self.mapa, nav)
                and (not self.com_posicao or (
                    nav.saida_conferida
                    and abs(_dif(aplica(self.cor, (ox, oy, oyaw))[2],
                                 pose_no_mapa(self.mapa, nav)[2])) <= ENCAIXE_CONSISTE))):
            self.cor = correcao(pose_no_mapa(self.mapa, nav), (ox, oy, oyaw))
            self.cor_ok = True
            self.encaixe_d = self.dist
        for e in nav.eventos[self.n_ev:]:
            self.log.append('%6.1f s %6.2f m  %s' % (self.t, self.dist, e.texto))
        self.n_ev = len(nav.eventos)
        if estava and not nav.localizado:
            self.log.append('%6.1f s  perdido no mapa: parando' % self.t)
            self.perdido = True
            return 'perdido'
        if self.ctl.config.crossing_policy != nav.politica:
            self.ctl.config.crossing_policy = nav.politica
        if chegou:
            return 'chegou'
        return None

    def roda_navegacao(self, tempo_por_ponto):
        pr = self.pr
        dt = self.DT
        periodo_cam = 1.0 / pr.cam_fps
        trecho, sentido, s = self.mapa.onde(*self._largada_mapa())
        self.nav.posiciona(trecho, sentido, s, 0.0)
        self.cor = correcao(self._largada_mapa(), self.robo.odom)
        self.cor_ok = True
        self._t_alvo = 0.0
        self._medir_em = None
        while True:
            if self.t - self._t_alvo > tempo_por_ponto and self._pausa_ate is None:
                self.log.append('%6.1f s  tempo esgotado sem chegar' % self.t)
                return 'tempo'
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
                enviado = self.cabeca.filtra_envio(self.cabeca.tick(self.t))
                if enviado is not None:
                    self.servo.comando = max(-60.0, min(60.0, enviado))
            if self.t >= self._prox['ctl']:
                self._prox['ctl'] += 0.02
                if self._pausa_ate is not None and self.armado:
                    self.armado = False
                    self.ctl.reset()
                self._controle()
                if self._medir_em is not None and self.t >= self._medir_em:
                    ponto, t_cheg = self._alvo
                    if self.alvos_chao is not None:
                        px, py = self.alvos_chao[ponto]
                    else:
                        tr = self.mapa.objetivos[ponto]
                        px, py, _ = self.mapa.trechos[tr[0]].ponto(tr[1])
                    erro = math.hypot(self.robo.x - px, self.robo.y - py)
                    self.chegadas.append((ponto, erro, t_cheg))
                    self.log.append('%6.1f s  em %s: %.2f m do ponto (chao)' % (self.t, ponto, erro))
                    self._medir_em = None
                    if not self.rota:
                        return 'fim'
                    self.nav.define_objetivo(self.rota.pop(0))
                r = self.passo_navegacao()
                if r == 'perdido':
                    return 'perdido'
                if r == 'chegou':
                    self._alvo = (self.nav.objetivo, self.t - self._t_alvo)
                    self._pausa_ate = self.t + PAUSA
                    self._medir_em = self.t + 1.0      # o robo termina de parar
                    self.armado = False
                    self.ctl.reset()
                    self.c.armar_em = 1e9

    def _largada_mapa(self):
        lx, ly, lth = self.mapa.largada
        return lx, ly, math.radians(lth)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pista', default='labt')
    ap.add_argument('--perfil', default='SUAVE')
    ap.add_argument('--rota', default='A,B,C,D')
    ap.add_argument('--seeds', default='1')
    ap.add_argument('--tempo', type=float, default=120.0, help='limite por ponto (s)')
    ap.add_argument('--perde-inf', type=float, default=0.0)
    ap.add_argument('--perde-sup', type=float, default=0.0)
    ap.add_argument('--set', action='append', default=[])
    ap.add_argument('--log')
    ap.add_argument('--verboso', action='store_true', help='estados do seguidor e faixas no log')
    ap.add_argument('--antigo', action='store_true',
                    help='sem posicao/seguindo no navegador e sem a guarda do encaixe (antes de 26/10)')
    a = ap.parse_args()
    mapa = Mapa.de_arquivo(os.path.join(mesa.RAIZ_PKG, '..', '..', 'ros2_ws', 'src',
                                        'robot_bringup', 'config', 'mapa_%s.yaml' % a.pista))
    extra = {}
    for kv in a.set:
        k, v = kv.split('=', 1)
        extra[k] = eval(v)  # noqa: S307
    rota = a.rota.split(',')
    cache = {}
    tot = ok = 0
    for seed in [int(x) for x in a.seeds.split(',')]:
        c = mesa.Cenario(pista=a.pista, duracao=1e9, perfil=a.perfil, seed=seed,
                         controlador=dict(CONTROLADOR), detector=dict(DETECTOR))
        sim = NavegaMesa(c, mapa, rota, cache, extra, perde=(a.perde_inf, a.perde_sup))
        sim.verboso = a.verboso
        sim.com_posicao = not a.antigo
        t0 = time.time()
        fim = sim.roda_navegacao(a.tempo)
        bons = [p for p, e, _ in sim.chegadas if e <= 0.15]
        tot += len(rota)
        ok += len(bons)
        print('seed %d: %s; pontos %s (%.0f s de parede)' % (
            seed, fim, ', '.join('%s %.2f m %.0f s' % (p, e, t) for p, e, t in sim.chegadas) or '-',
            time.time() - t0))
        if a.log:
            with open(a.log.replace('.txt', '_s%d.txt' % seed), 'w') as fh:
                fh.write('\n'.join(sim.log) + '\n')
    print('pontos alcancados a <= 0,15 m: %d de %d' % (ok, tot))


if __name__ == '__main__':
    np.seterr(all='ignore')
    main()
