#!/usr/bin/env python3
"""Pistas do gemeo: uma definicao so para o Gazebo e para o simulador de mesa.

Cada pista e uma lista de LINHAS (polilinhas abertas ou fechadas, com
tracejado opcional), OBSTACULOS (caixas sobre o chao), ZONAS DE LUZ
(reflexo assado na textura) e um ponto de largada. Daqui saem:

  - a textura do chao (PNG) que o Gazebo aplica no plano e que o
    simulador de mesa amostra com projecao pinhole -- a MESMA imagem
    nos dois, entao o que a camera ve e comparavel;
  - a verdade de chao para as metricas (distancia do centro do robo a
    linha, progresso ao longo da rota, volta).

A linha segue o desenho do laboratorio: faixa CLARA de 20 mm com fita
PRETA de 19 mm de cada lado, sobre piso claro. As bordas sao desenhadas
com cobertura parcial (anti-serrilhado): com borda binaria a 2 mm/px uma
reta levemente inclinada virava escada de 2 mm na imagem da camera --
ruido lateral que a pista real nao tem.

So numpy.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import os

import numpy as np

FAIXA = 0.020        # faixa clara (line_width_m)
FITA = 0.019         # fita isolante preta de cada lado
COR_PISO = 205
COR_FAIXA = 245
COR_FITA = 25
# arredondamento das quinas (chute, ver arredonda_quinas); MESA_RAIO_QUINA
# no ambiente sobrescreve, para medir o efeito sem editar o codigo
RAIO_QUINA = float(os.environ.get('MESA_RAIO_QUINA', '0.06'))


@dataclass
class Linha:
    pts: list                      # [(x, y), ...] em metros, no mundo
    fechada: bool = True
    tracejado: tuple | None = None  # (cheio_m, vazio_m) ou None


@dataclass
class Obstaculo:
    x: float
    y: float
    yaw: float = 0.0
    lx: float = 0.10
    ly: float = 0.10
    lz: float = 0.12
    cinza: int = 150               # 0-255; cor chapada (papelao ~150)


@dataclass
class Luz:
    """Reflexo/ponto de luz assado na textura: clareia ate 'ganho'."""

    x: float
    y: float
    raio: float = 0.15
    ganho: float = 0.55


@dataclass
class Pista:
    nome: str
    linhas: list
    largada: tuple                  # (x, y, yaw)
    obstaculos: list = field(default_factory=list)
    luzes: list = field(default_factory=list)
    # rota esperada (para progresso/volta). None = primeira linha.
    rota: list | None = None
    rota_fechada: bool = True
    margem: float = 0.6
    descricao: str = ''
    # quadrados coloridos no chao (navegacao por mapa): (x, y, rumo, lado_m, (r, g, b))
    marcas: list = field(default_factory=list)

    # --------------------------------------------------------------
    def limites(self):
        xs, ys = [], []
        for linha in self.linhas:
            xs += [p[0] for p in linha.pts]
            ys += [p[1] for p in linha.pts]
        for ob in self.obstaculos:
            xs.append(ob.x)
            ys.append(ob.y)
        return (min(xs) - self.margem, max(xs) + self.margem,
                min(ys) - self.margem, max(ys) + self.margem)

    def pontos_rota(self):
        if self.rota is not None:
            return list(self.rota), self.rota_fechada
        return list(self.linhas[0].pts), self.linhas[0].fechada

    def perimetro_rota(self) -> float:
        pts, fechada = self.pontos_rota()
        segs = list(zip(pts, pts[1:] + ([pts[0]] if fechada else [])))
        return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in segs)


# ------------------------------------------------------------------ geometria
def arredonda_quinas(pts, raio, fechado=True):
    """Troca cada vertice por um arco de raio fixo (fillet).

    Nenhuma quina real e um canto matematico: a fita colada tem um raio
    minimo. `raio` e um CHUTE (nao medido na pista real); reduz se comer
    mais de 45% de um dos segmentos vizinhos.
    """
    n = len(pts)
    if raio <= 0 or n < 3:
        return list(pts)
    novo = []
    for i in range(n):
        if not fechado and (i == 0 or i == n - 1):
            novo.append(pts[i])
            continue
        p0, p1, p2 = pts[i - 1], pts[i], pts[(i + 1) % n]
        v1 = (p0[0] - p1[0], p0[1] - p1[1])
        v2 = (p2[0] - p1[0], p2[1] - p1[1])
        l1, l2 = math.hypot(*v1), math.hypot(*v2)
        if l1 < 1e-6 or l2 < 1e-6:
            novo.append(p1)
            continue
        u1 = (v1[0] / l1, v1[1] / l1)
        u2 = (v2[0] / l2, v2[1] / l2)
        cos_a = max(-1.0, min(1.0, u1[0] * u2[0] + u1[1] * u2[1]))
        ang = math.acos(cos_a)
        if ang < math.radians(2) or ang > math.radians(178):
            novo.append(p1)
            continue
        t = min(raio / math.tan(ang / 2), 0.45 * l1, 0.45 * l2)
        r_ef = t * math.tan(ang / 2)
        t1 = (p1[0] + u1[0] * t, p1[1] + u1[1] * t)
        t2 = (p1[0] + u2[0] * t, p1[1] + u2[1] * t)
        bis = (u1[0] + u2[0], u1[1] + u2[1])
        lb = math.hypot(*bis)
        if lb < 1e-9:
            novo.append(p1)
            continue
        bis = (bis[0] / lb, bis[1] / lb)
        d_c = r_ef / math.sin(ang / 2)
        c = (p1[0] + bis[0] * d_c, p1[1] + bis[1] * d_c)
        a1 = math.atan2(t1[1] - c[1], t1[0] - c[0])
        a2 = math.atan2(t2[1] - c[1], t2[0] - c[0])
        d = (a2 - a1 + math.pi) % (2 * math.pi) - math.pi
        passos = 10
        novo.extend((c[0] + r_ef * math.cos(a1 + d * k / passos),
                     c[1] + r_ef * math.sin(a1 + d * k / passos))
                    for k in range(passos + 1))
    return novo


def arco(cx, cy, r, a0, a1, passo=0.02):
    """Pontos de um arco de circulo (angulos em rad, sentido de a0 para a1)."""
    n = max(2, int(abs(a1 - a0) * r / passo) + 1)
    return [(cx + r * math.cos(a0 + (a1 - a0) * k / (n - 1)),
             cy + r * math.sin(a0 + (a1 - a0) * k / (n - 1))) for k in range(n)]


def giro_nos_vertices(pts, fechado=True):
    """Giro (graus, + = esquerda) em cada vertice de um poligono."""
    n = len(pts)
    out = []
    for i in range(n):
        if not fechado and (i == 0 or i == n - 1):
            out.append(0.0)
            continue
        a, b, c = pts[i - 1], pts[i], pts[(i + 1) % n]
        h1 = math.atan2(b[1] - a[1], b[0] - a[0])
        h2 = math.atan2(c[1] - b[1], c[0] - b[0])
        out.append(math.degrees((h2 - h1 + math.pi) % (2 * math.pi) - math.pi))
    return out


# ------------------------------------------------------------------ textura
def renderiza(pista: Pista, mm_por_px: float = 1.0, irregular_mm: float = 0.0, seed: int = 7):
    """Textura do chao em tons de cinza (uint8).

    irregular_mm: bordas das fitas onduladas (ruido de baixa frequencia,
    ~1-3 cm), como fita colada a mao. 0 = bordas perfeitas.

    Devolve (img, x0, y1, res): o pixel (linha r, coluna c) cobre o
    ponto x = x0 + (c + 0.5) * res, y = y1 - (r + 0.5) * res.
    """
    x0, x1, y0, y1 = pista.limites()
    res = mm_por_px / 1000.0
    largura = int(math.ceil((x1 - x0) / res))
    altura = int(math.ceil((y1 - y0) / res))
    borda = FAIXA / 2 + FITA
    # distancia a linha mais proxima; inf onde nao ha linha (ou no vazio
    # do tracejado)
    dist = np.full((altura, largura), np.inf, dtype=np.float32)
    for linha in pista.linhas:
        pts = linha.pts
        segs = list(zip(pts, pts[1:] + ([pts[0]] if linha.fechada else [])))
        s_acum = 0.0
        for (ax, ay), (bx, by) in segs:
            vx, vy = bx - ax, by - ay
            comp = math.hypot(vx, vy)
            if comp < 1e-9:
                continue
            m = borda + 3 * res
            c0 = max(0, int((min(ax, bx) - m - x0) / res))
            c1 = min(largura, int((max(ax, bx) + m - x0) / res) + 2)
            r0 = max(0, int((y1 - (max(ay, by) + m)) / res))
            r1 = min(altura, int((y1 - (min(ay, by) - m)) / res) + 2)
            if c0 >= c1 or r0 >= r1:
                s_acum += comp
                continue
            xx = x0 + (np.arange(c0, c1) + 0.5) * res
            yy = y1 - (np.arange(r0, r1) + 0.5) * res
            X, Y = np.meshgrid(xx, yy)
            t = np.clip(((X - ax) * vx + (Y - ay) * vy) / (comp * comp), 0.0, 1.0)
            dx = X - (ax + t * vx)
            dy = Y - (ay + t * vy)
            d = np.sqrt(dx * dx + dy * dy).astype(np.float32)
            if linha.tracejado is not None:
                cheio, vazio = linha.tracejado
                s = s_acum + t * comp
                # Corte do tracejado tambem com borda suave: soma a
                # distancia ate o fim do traco (ao longo da linha).
                fase = np.mod(s, cheio + vazio)
                fora = np.where(fase < cheio, 0.0,
                                np.minimum(fase - cheio, cheio + vazio - fase))
                d = np.sqrt(d * d + (fora * fora).astype(np.float32))
                d = np.where(fora > borda + 2 * res, np.inf, d).astype(np.float32)
            janela = dist[r0:r1, c0:c1]
            np.minimum(janela, d, out=janela)
            s_acum += comp

    d_fora = dist
    d_dentro = dist
    if irregular_mm > 0:
        import cv2
        rng = np.random.default_rng(seed)
        campos = []
        for _ in range(2):
            n = max(2, int(largura * res / 0.012))
            m = max(2, int(altura * res / 0.012))
            base = rng.normal(0, 1, (m, n)).astype(np.float32)
            campos.append(cv2.resize(base, (largura, altura), interpolation=cv2.INTER_CUBIC))
        d_fora = dist + irregular_mm / 1000.0 * campos[0]
        d_dentro = dist + irregular_mm / 1000.0 * campos[1]
    cob_fora = np.clip((borda - d_fora) / res + 0.5, 0.0, 1.0)
    cob_dentro = np.clip((FAIXA / 2 - d_dentro) / res + 0.5, 0.0, 1.0)
    img = (COR_PISO + (COR_FITA - COR_PISO) * cob_fora
           + (COR_FAIXA - COR_FITA) * cob_dentro).astype(np.float32)

    for luz in pista.luzes:
        m = 3 * luz.raio
        c0 = max(0, int((luz.x - m - x0) / res))
        c1 = min(largura, int((luz.x + m - x0) / res) + 1)
        r0 = max(0, int((y1 - (luz.y + m)) / res))
        r1 = min(altura, int((y1 - (luz.y - m)) / res) + 1)
        xx = x0 + (np.arange(c0, c1) + 0.5) * res
        yy = y1 - (np.arange(r0, r1) + 0.5) * res
        X, Y = np.meshgrid(xx, yy)
        g = luz.ganho * np.exp(-((X - luz.x) ** 2 + (Y - luz.y) ** 2)
                               / (2 * luz.raio ** 2))
        bloco = img[r0:r1, c0:c1]
        img[r0:r1, c0:c1] = bloco * (1 - g) + 255.0 * g

    return np.clip(img + 0.5, 0, 255).astype(np.uint8), x0, y1, res


CORES_MARCA = {'R': (200, 30, 35), 'G': (30, 150, 60), 'B': (30, 70, 190)}


def renderiza_cor(pista: Pista, mm_por_px: float = 1.0, irregular_mm: float = 0.0, seed: int = 7):
    """Como renderiza(), em RGB, com as marcas coloridas pintadas."""
    cinza, x0, y1, res = renderiza(pista, mm_por_px, irregular_mm, seed)
    img = np.repeat(cinza[..., None], 3, axis=2)
    alt, larg = cinza.shape
    for (mx, my, rumo, lado, rgb) in pista.marcas:
        m = lado * 0.75
        c0 = max(0, int((mx - m - x0) / res))
        c1 = min(larg, int((mx + m - x0) / res) + 1)
        r0 = max(0, int((y1 - (my + m)) / res))
        r1 = min(alt, int((y1 - (my - m)) / res) + 1)
        xx = x0 + (np.arange(c0, c1) + 0.5) * res
        yy = y1 - (np.arange(r0, r1) + 0.5) * res
        X, Y = np.meshgrid(xx, yy)
        # coordenadas no referencial da marca (ao longo, de lado)
        u = (X - mx) * math.cos(rumo) + (Y - my) * math.sin(rumo)
        w = -(X - mx) * math.sin(rumo) + (Y - my) * math.cos(rumo)
        cob = (np.clip((lado / 2 - np.abs(u)) / res + 0.5, 0, 1)
               * np.clip((lado / 2 - np.abs(w)) / res + 0.5, 0, 1))[..., None]
        bloco = img[r0:r1, c0:c1].astype(np.float32)
        img[r0:r1, c0:c1] = (bloco * (1 - cob) + np.array(rgb, np.float32) * cob + 0.5).astype(np.uint8)
    return img, x0, y1, res


def _mapa_rotas(nome):
    """Le config/mapa_<nome>.yaml do robot_bringup (a mesma fonte do navegador)."""
    import sys
    raiz = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                         '..', '..', '..', 'ros2_ws', 'src', 'robot_bringup'))
    try:
        from robot_bringup.rotas import Mapa
    except ImportError:
        sys.path.insert(0, raiz)
        from robot_bringup.rotas import Mapa
    return Mapa.de_arquivo(os.path.join(raiz, 'config', 'mapa_%s.yaml' % nome))


def pista_de_mapa(nome: str, raio: float = 0.02) -> Pista:
    """Pista com cruzamentos a partir do mapa do navegador.

    Cada trecho vira uma polilinha aberta; quinas secas (raio 2 cm, como a
    fita). Os cruzamentos saem sozinhos do desenho (duas linhas que se
    atravessam). As marcas sao quadrados de lado marca_lado_m a
    marca_afastamento_m do centro da linha.
    """
    mapa = _mapa_rotas(nome)
    linhas = []
    for t in mapa.trechos.values():
        linhas.append(Linha(arredonda_quinas(list(t.pts), raio, fechado=False), fechada=False))
    marcas = []
    for trecho, (leitura, s) in mapa.marcas_por_trecho.items():
        x, y, rumo = mapa.trechos[trecho].ponto(s)
        nx, ny = -math.sin(rumo), math.cos(rumo)      # esquerda de quem anda no sentido +
        for cor, sinal in ((leitura[0], +1), (leitura[1], -1)):
            if cor in CORES_MARCA:
                d = sinal * mapa.marca_afastamento
                marcas.append((x + d * nx, y + d * ny, rumo, mapa.marca_lado, CORES_MARCA[cor]))
    lx, ly, lyaw = mapa.largada
    rota = list(mapa.trechos[next(iter(mapa.trechos))].pts)
    return Pista(nome, linhas, (lx, ly, math.radians(lyaw)), rota=rota, rota_fechada=False,
                 marcas=marcas, descricao=mapa.nome)


# ------------------------------------------------------------------ metricas
class Referencia:
    """Verdade de chao: distancia a linha e progresso ao longo da rota."""

    def __init__(self, pista: Pista, passo: float = 0.005):
        pts, fechada = pista.pontos_rota()
        segs = list(zip(pts, pts[1:] + ([pts[0]] if fechada else [])))
        amostras = []
        s = 0.0
        for (ax, ay), (bx, by) in segs:
            comp = math.hypot(bx - ax, by - ay)
            n = max(1, int(comp / passo))
            for k in range(n):
                f = k / n
                amostras.append((ax + f * (bx - ax), ay + f * (by - ay), s + f * comp,
                                 math.atan2(by - ay, bx - ax)))
            s += comp
        self.xy = np.array([(a[0], a[1]) for a in amostras])
        self.s = np.array([a[2] for a in amostras])
        self.dir = np.array([a[3] for a in amostras])
        self.perimetro = s
        self.fechada = fechada
        # todas as linhas (para distancia em cruzamento/ramais)
        todas = []
        for linha in pista.linhas:
            lp = linha.pts
            for (ax, ay), (bx, by) in zip(lp, lp[1:] + ([lp[0]] if linha.fechada else [])):
                comp = math.hypot(bx - ax, by - ay)
                n = max(1, int(comp / passo))
                todas += [(ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(n)]
        self.todas = np.array(todas)

    def erro(self, x, y, s_prev=None, janela=0.5):
        """(erro lateral com sinal -- + = linha a DIREITA do ponto --, s, rumo da linha).

        Com s_prev procura so perto do progresso anterior (evita saltar
        para outro trecho da pista num cruzamento).
        """
        if s_prev is None:
            idx = np.arange(len(self.s))
        else:
            ds = np.abs(self.s - s_prev)
            if self.fechada:
                ds = np.minimum(ds, self.perimetro - ds)
            idx = np.flatnonzero(ds < janela)
            if idx.size == 0:
                idx = np.arange(len(self.s))
        d2 = (self.xy[idx, 0] - x) ** 2 + (self.xy[idx, 1] - y) ** 2
        k = idx[int(np.argmin(d2))]
        dx, dy = self.xy[k, 0] - x, self.xy[k, 1] - y
        h = self.dir[k]
        # linha a direita do ponto, olhando no sentido da rota
        lateral = -(-math.sin(h) * dx + math.cos(h) * dy)
        return lateral, float(self.s[k]), float(h)

    def distancia_qualquer_linha(self, x, y):
        d2 = (self.todas[:, 0] - x) ** 2 + (self.todas[:, 1] - y) ** 2
        return float(math.sqrt(d2.min()))


# ------------------------------------------------------------------ pistas
def _json_lab(caminho=None):
    if caminho is None:
        aqui = os.path.dirname(os.path.realpath(__file__))
        for c in (os.path.join(aqui, '..', '..', '..', 'ros2_ws', 'dados',
                               'pista_laboratorio.json'),
                  os.path.join(aqui, '..', 'worlds', 'pista_laboratorio.json')):
            if os.path.exists(c):
                caminho = c
                break
    return json.load(open(caminho, encoding='utf-8'))


def pista_laboratorio(caminho_json=None, raio=None, nome='laboratorio') -> Pista:
    """Pista do laboratorio, pela posicao de cada quina medida (track_map).

    Poligono (0,0) + 7 quinas. Todas as quinas saem 4-22% mais fechadas
    que o giro gravado no JSON (o giro gravado vem do yaw fundido, que
    le a menos -- ver README); a de s=5,53 fica em -88,6 graus. Mantido
    como esta: e o caso de regressao, e a quina fechada e um bom teste.
    """
    d = _json_lab(caminho_json)
    pts = [(0.0, 0.0)] + [(float(q['x']), float(q['y'])) for q in d['quinas']]
    pts_r = arredonda_quinas(pts, RAIO_QUINA if raio is None else raio)
    segs = list(zip(pts, pts[1:] + [pts[0]]))
    (ax, ay), (bx, by) = max(segs, key=lambda s: math.hypot(s[1][0] - s[0][0],
                                                          s[1][1] - s[0][1]))
    largada = ((ax + bx) / 2, (ay + by) / 2, math.atan2(by - ay, bx - ax))
    return Pista(nome, [Linha(pts_r)], largada,
                 descricao='laboratorio (9,56 m, 7 quinas a direita)')


def pista_laboratorio_seca(caminho_json=None) -> Pista:
    """Laboratorio com quinas de fita (raio 2 cm, nao os 6 cm do chute).

    Com a quina seca a inferior ve o que o robo real ve antes de perder a
    linha (heading ~0 e as bandas morrendo da mais longe para a mais
    perto; corridas de 28/09). Ver README, "Calibracao pelo real".
    """
    return pista_laboratorio(caminho_json, raio=0.02, nome='laboratorio_seca')


def de_quinas(perimetro, quinas):
    """Poligono por (s, giro_graus) andando reto entre as quinas.

    Fecha distribuindo o erro de posicao entre os vertices.
    """
    quinas = sorted(quinas)
    pts = [(0.0, 0.0)]
    h = x = y = s_prev = 0.0
    for s, g in quinas:
        x += (s - s_prev) * math.cos(h)
        y += (s - s_prev) * math.sin(h)
        pts.append((x, y))
        h += math.radians(g)
        s_prev = s
    ex = x + (perimetro - s_prev) * math.cos(h)
    ey = y + (perimetro - s_prev) * math.sin(h)
    n = len(pts)
    return [(px - ex * k / n, py - ey * k / n) for k, (px, py) in enumerate(pts)]


def pista_laboratorio_giros(caminho_json=None) -> Pista:
    """Laboratorio pelos GIROS gravados (s e angulo de cada quina).

    Os giros gravados somam -315 graus; com a quina de -24 que sumiu na
    emenda entre voltas (PLANO.md), -339. Aqui todos sao escalados para
    fechar -360 (x1,06), a de -24 fica na largada do JSON (s = 0), e o
    erro de posicao de fechamento e distribuido. A quina de s = 5,53 sai
    com -77 graus (no poligono x,y: -88,6). Serve para comparar com as
    corridas reais; a 'laboratorio' continua sendo a regressao.
    """
    d = _json_lab(caminho_json)
    qs = [(0.5 * (q['s_ini'] + q['s_fim']), float(q['angulo_deg'])) for q in d['quinas']]
    qs.append((0.02, -24.0))
    k = -360.0 / sum(g for _, g in qs)
    qs = [(s_, g * k) for s_, g in qs]
    pts = de_quinas(float(d['perimetro_m']), qs)
    segs = list(zip(pts, pts[1:] + [pts[0]]))
    (ax, ay), (bx, by) = max(segs, key=lambda s_: math.hypot(s_[1][0] - s_[0][0],
                                                           s_[1][1] - s_[0][1]))
    largada = ((ax + bx) / 2, (ay + by) / 2, math.atan2(by - ay, bx - ax))
    return Pista('laboratorio_giros', [Linha(arredonda_quinas(pts, RAIO_QUINA))], largada,
                 descricao='laboratorio pelos giros gravados (fecha 360)')


def pista_retangulo() -> Pista:
    pts = [(0.0, 0.0), (3.20, 0.0), (3.20, -1.64), (0.0, -1.64)]
    return Pista('retangulo', [Linha(arredonda_quinas(pts, RAIO_QUINA))],
                 (1.6, 0.0, 0.0), descricao='retangulo 3,20 x 1,64 m')


class Tartaruga:
    """Constroi um tracado por comandos (reta, curva, quina) com atributos.

    Cada ponto guarda o atributo do trecho ('cheio', 'tracejado', 'vazio'),
    para a linha ser dividida em pedacos na hora de desenhar.
    """

    def __init__(self, x=0.0, y=0.0, h=0.0):
        self.x, self.y, self.h = x, y, h
        self.pts = [(x, y, 'cheio')]

    def reta(self, comp, tipo='cheio', passo=0.02):
        n = max(1, int(round(comp / passo)))
        x0, y0 = self.x, self.y
        for k in range(1, n + 1):
            self.pts.append((x0 + math.cos(self.h) * comp * k / n,
                             y0 + math.sin(self.h) * comp * k / n, tipo))
        self.x, self.y = self.pts[-1][0], self.pts[-1][1]
        return self

    def curva(self, raio, graus, tipo='cheio'):
        sinal = 1.0 if graus > 0 else -1.0
        cx = self.x - sinal * raio * math.sin(self.h)
        cy = self.y + sinal * raio * math.cos(self.h)
        a0 = math.atan2(self.y - cy, self.x - cx)
        for px, py in arco(cx, cy, raio, a0, a0 + math.radians(graus))[1:]:
            self.pts.append((px, py, tipo))
        self.x, self.y = self.pts[-1][0], self.pts[-1][1]
        self.h += math.radians(graus)
        return self

    def quina(self, graus):
        self.h += math.radians(graus)
        return self


def _fecha(prog, livres, alvo, h0):
    """Acha os comprimentos das duas retas livres para o programa chegar em alvo.

    prog: lista de ('reta', L, tipo) | ('curva', R, graus, tipo) | ('quina', g)
    com exatamente duas retas de comprimento None (as livres).
    """
    def roda(ls):
        t = Tartaruga(0.0, 0.0, h0)
        it = iter(ls)
        for cmd in prog:
            if cmd[0] == 'reta':
                t.reta(cmd[1] if cmd[1] is not None else next(it), cmd[2])
            elif cmd[0] == 'curva':
                t.curva(cmd[1], cmd[2], cmd[3])
            else:
                t.quina(cmd[1])
        return t
    t0 = roda([0.0, 0.0])
    t1 = roda([1.0, 0.0])
    t2 = roda([0.0, 1.0])
    u1 = (t1.x - t0.x, t1.y - t0.y)
    u2 = (t2.x - t0.x, t2.y - t0.y)
    bx, by = alvo[0] - t0.x, alvo[1] - t0.y
    det = u1[0] * u2[1] - u1[1] * u2[0]
    l1 = (bx * u2[1] - by * u2[0]) / det
    l2 = (u1[0] * by - u1[1] * bx) / det
    if l1 < 0.15 or l2 < 0.15:
        raise ValueError('tracado nao fecha com retas positivas: %.2f %.2f' % (l1, l2))
    return roda([l1, l2])


def _pedacos(pts_attr, fechada=True):
    """Divide a rota em Linhas por atributo (tracejado e vazio)."""
    linhas = []
    atual = [pts_attr[0]]
    for p in pts_attr[1:]:
        if p[2] == atual[-1][2]:
            atual.append(p)
        else:
            atual.append((p[0], p[1], atual[-1][2]))
            linhas.append(atual)
            atual = [p]
    linhas.append(atual)
    out = []
    for pedaco in linhas:
        tipo = pedaco[0][2]
        xy = [(p[0], p[1]) for p in pedaco]
        if tipo == 'vazio' or len(xy) < 2:
            continue
        out.append(Linha(xy, fechada=False,
                         tracejado=(0.05, 0.04) if tipo == 'tracejado' else None))
    return out


def pista_teste() -> Pista:
    """Pista de teste (fase 6): um 8 com um pouco de tudo, nos dois sentidos.

    Cruzamento a 90 graus na origem, percorrido RETO nas duas passagens.
    Lobulo direito (giros a DIREITA, 270 graus no total):
      reta com reflexo, curva R 0,50 / 45, quina de 70 graus, reta,
      interrupcao de 10 cm, curva fechada R 0,25 / 90, S (R 0,35),
      quina de 65 graus.
    Lobulo esquerdo (giros a ESQUERDA, 270 graus):
      reta TRACEJADA (5 cm / 4 cm), curva R 0,60 / 90, quina de 100 graus,
      curva R 0,30 / 45, quina de 35 graus.
    As duas retas que chegam ao cruzamento tem o comprimento resolvido
    para o tracado fechar exatamente.
    """
    d45 = math.radians(45.0)
    direito = [
        ('reta', 0.35, 'cheio'), ('reta', 0.5, 'cheio'),        # reflexo aqui
        ('curva', 0.50, -45, 'cheio'), ('reta', 0.50, 'cheio'),
        ('quina', -70), ('reta', 0.30, 'cheio'), ('reta', 0.10, 'vazio'),
        ('reta', 0.30, 'cheio'), ('curva', 0.25, -90, 'cheio'), ('reta', 0.25, 'cheio'),
        ('curva', 0.35, 40, 'cheio'), ('curva', 0.35, -40, 'cheio'),
        ('reta', None, 'cheio'), ('quina', -65), ('reta', None, 'cheio'),
    ]
    t1 = _fecha(direito, 2, (0.0, 0.0), d45)
    assert abs(math.degrees(t1.h) % 360 - 135) < 1e-6
    esquerdo = [
        ('reta', 0.30, 'cheio'), ('reta', 0.70, 'tracejado'), ('reta', 0.15, 'cheio'),
        ('curva', 0.60, 90, 'cheio'), ('reta', None, 'cheio'), ('quina', 100),
        ('reta', 0.45, 'cheio'), ('curva', 0.30, 45, 'cheio'), ('reta', None, 'cheio'),
        ('quina', 35), ('reta', 0.40, 'cheio'),
    ]
    t2 = _fecha_de(esquerdo, math.radians(135.0))
    rota_attr = t1.pts + t2.pts[1:]
    rota = [(p[0], p[1]) for p in rota_attr]
    # o reflexo fica no meio da primeira reta do lobulo direito
    luz = Luz(0.6 * math.cos(d45), 0.6 * math.sin(d45), 0.10, 0.55)
    linhas = _pedacos(arredonda_quinas_attr(rota_attr, 0.03))
    rota_r = arredonda_quinas(rota, 0.03)
    return Pista('teste', linhas, (-0.25 * math.cos(d45), -0.25 * math.sin(d45), d45),
                 rota=rota_r, luzes=[luz],
                 obstaculos=[_caixa_na_rota(rota_r, -1.3)],
                 descricao='8 com cruzamento, quinas nos dois sentidos, tracejado, '
                           'interrupcao, reflexo')


def _fecha_de(prog, h0):
    return _fecha(prog, 2, (0.0, 0.0), h0)


def arredonda_quinas_attr(pts_attr, raio):
    """arredonda_quinas preservando o atributo de cada ponto (o do vizinho)."""
    xy = [(p[0], p[1]) for p in pts_attr]
    novo = arredonda_quinas(xy, raio)
    # reatribui pelo ponto original mais proximo (as quinas so ganham arcos)
    arr = np.array(xy)
    out = []
    for q in novo:
        k = int(np.argmin((arr[:, 0] - q[0]) ** 2 + (arr[:, 1] - q[1]) ** 2))
        out.append((q[0], q[1], pts_attr[k][2]))
    return out


def _caixa_na_rota(rota, s_alvo, lx=0.10, ly=0.10, lz=0.12):
    """Caixa centrada na linha a s_alvo metros da largada (negativo = do fim)."""
    segs = list(zip(rota, rota[1:] + rota[:1]))
    comp = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in segs]
    total = sum(comp)
    s_alvo = s_alvo % total
    for (a, b), c in zip(segs, comp):
        if s_alvo <= c and c > 0:
            f = s_alvo / c
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
            return Obstaculo(a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), yaw, lx, ly, lz)
        s_alvo -= c
    return Obstaculo(rota[0][0], rota[0][1])


def _limpa(pts, dmin=1e-4):
    out = [pts[0]]
    for p in pts[1:]:
        if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > dmin:
            out.append(p)
    return out


def pista_fim_de_linha() -> Pista:
    """Reta de 1,8 m que simplesmente acaba (fase 4: fim de linha)."""
    pts = [(0.0, 0.0), (1.8, 0.0)]
    return Pista('fim_de_linha', [Linha(pts, fechada=False)], (0.15, 0.0, 0.0),
                 rota_fechada=False, descricao='reta aberta de 1,8 m')


PISTAS = {
    'laboratorio': pista_laboratorio,
    'laboratorio_seca': pista_laboratorio_seca,
    'laboratorio_giros': pista_laboratorio_giros,
    'retangulo': pista_retangulo,
    'teste': pista_teste,
    'fim_de_linha': pista_fim_de_linha,
    'bairro': lambda: pista_de_mapa('bairro'),
    'vila': lambda: pista_de_mapa('vila'),
    'labt': lambda: pista_de_mapa('labt'),
}


def carrega(nome: str, obstaculos: bool = False) -> Pista:
    pista = PISTAS[nome]()
    if not obstaculos:
        pista.obstaculos = []
    return pista
