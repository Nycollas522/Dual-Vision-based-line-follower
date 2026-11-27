"""Desenho do mapa de juncoes no RViz (frame "mapa"), para mapeia.py e navega.py.

So monta mensagens; quem publica e o script. O frame "mapa" e o do arquivo
do mapa: o script publica a TF mapa -> odom com a correcao que as marcas
deram, e o RViz mostra o robo (odom -> base_link) por cima do mapa.
"""
import math

from geometry_msgs.msg import Point, TransformStamped
from visualization_msgs.msg import Marker, MarkerArray

COR_MARCA = {'R': (0.85, 0.1, 0.1), 'G': (0.1, 0.7, 0.2), 'B': (0.15, 0.3, 0.9)}
BRANCO = (0.95, 0.95, 0.95)


def tf_mapa_odom(stamp, cor):
    """mapa = R(cor[2]) * odom + (cor[0], cor[1])."""
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = 'mapa'
    t.child_frame_id = 'odom'
    t.transform.translation.x = float(cor[0])
    t.transform.translation.y = float(cor[1])
    t.transform.rotation.z = math.sin(cor[2] / 2.0)
    t.transform.rotation.w = math.cos(cor[2] / 2.0)
    return t


def correcao(mapa_xyr, odom_xyr):
    """(dx, dy, dth) que leva a pose de odometria na pose do mapa."""
    mx, my, mth = mapa_xyr
    ox, oy, oth = odom_xyr
    dth = math.atan2(math.sin(mth - oth), math.cos(mth - oth))
    c, s = math.cos(dth), math.sin(dth)
    return (mx - (c * ox - s * oy), my - (s * ox + c * oy), dth)


def ponto(x, y, z=0.0):
    return Point(x=float(x), y=float(y), z=float(z))


class Desenho:
    def __init__(self, stamp):
        self.arr = MarkerArray()
        apaga = Marker()
        apaga.action = Marker.DELETEALL
        self.arr.markers.append(apaga)
        self.stamp = stamp

    def novo(self, tipo, cor, ns, escala=(0.02, 0.02, 0.02), alfa=1.0):
        m = Marker()
        m.header.frame_id = 'mapa'
        m.header.stamp = self.stamp
        m.ns = ns
        m.id = len(self.arr.markers)
        m.type = tipo
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = (float(v) for v in escala)
        m.color.r, m.color.g, m.color.b = (float(v) for v in cor)
        m.color.a = float(alfa)
        self.arr.markers.append(m)
        return m

    def linha(self, pts, cor, ns, largura=0.025, z=0.01):
        if len(pts) < 2:
            return
        m = self.novo(Marker.LINE_STRIP, cor, ns, (largura, 0, 0))
        m.points = [ponto(x, y, z) for x, y in pts]

    def texto(self, x, y, txt, ns='nomes', altura=0.09, z=0.15):
        m = self.novo(Marker.TEXT_VIEW_FACING, BRANCO, ns, (0, 0, altura))
        m.pose.position = ponto(x, y, z)
        m.text = txt

    def juncao(self, x, y, nome, tipo):
        cor = (0.2, 0.5, 1.0) if tipo == 'X' else (0.2, 0.85, 0.3)
        m = self.novo(Marker.SPHERE, cor, 'juncoes', (0.12, 0.12, 0.04))
        m.pose.position = ponto(x, y, 0.02)
        self.texto(x, y, '%s (%s)' % (nome, tipo), z=0.2, altura=0.1)

    def seta(self, x, y, rumo, cor, ns, comp=0.25, z=0.03):
        m = self.novo(Marker.ARROW, cor, ns, (0.015, 0.035, 0.04))
        m.points = [ponto(x, y, z), ponto(x + comp * math.cos(rumo), y + comp * math.sin(rumo), z)]

    def marca(self, x, y, rumo, leitura, afastamento=0.10, lado_m=0.06):
        """Quadrados de uma marca no ponto da linha (x, y), lida andando em `rumo`."""
        for lado, cor in ((1, leitura[0]), (-1, leitura[1])):
            if cor not in COR_MARCA:
                continue
            m = self.novo(Marker.CUBE, COR_MARCA[cor], 'marcas', (lado_m, lado_m, 0.01))
            m.pose.position = ponto(x - lado * afastamento * math.sin(rumo),
                                    y + lado * afastamento * math.cos(rumo), 0.005)

    def alvo(self, x, y, nome):
        m = self.novo(Marker.CYLINDER, (0.9, 0.2, 0.9), 'alvo', (0.10, 0.10, 0.08), alfa=0.8)
        m.pose.position = ponto(x, y, 0.04)
        self.texto(x, y, nome, ns='alvo', z=0.22, altura=0.11)


def desenha_explorador(stamp, ex):
    """O grafo que o mapeia.py esta montando: abertos em vermelho."""
    d = Desenho(stamp)
    for k, t in enumerate(ex.trechos):
        d.linha(t.pts, BRANCO, 'trechos')
        meio = t.pts[len(t.pts) // 2]
        d.texto(meio[0], meio[1], 't%d' % (k + 1) + ('' if not t.marcas else ' ' + t.marcas[0][0]))
    d.linha(ex._pts, (1.0, 0.85, 0.1), 'em_curso', 0.02, 0.015)
    for n in ex.nos:
        d.juncao(n.x, n.y, n.nome, n.tipo)
        for r in n.ramos:
            d.seta(n.x, n.y, r.rumo, (1.0, 0.15, 0.1) if r.trecho is None else (0.6, 0.6, 0.6), 'ramos')
    for leitura, (x, y, rumo) in ex._marcas_vistas.items():
        d.marca(x, y, rumo, leitura)
    return d.arr


def desenha_mapa(stamp, mapa, nav=None):
    """Mapa do navega.py: trechos, juncoes, marcas, alvo e a rota planejada."""
    d = Desenho(stamp)
    rota = set()
    if nav is not None and nav.localizado:
        rota.add(nav.local[0])
        rota.update(p.trecho for p in nav.passos)
    for nome, t in mapa.trechos.items():
        d.linha(t.pts, (0.2, 1.0, 0.4) if nome in rota else BRANCO, 'trechos',
                0.04 if nome in rota else 0.025)
        x, y, _ = t.ponto(t.comprimento / 2)
        d.texto(x, y, nome)
    for trecho, (leitura, s) in mapa.marcas_por_trecho.items():
        x, y, rumo = mapa.trechos[trecho].ponto(s)
        d.marca(x, y, rumo, leitura, mapa.marca_afastamento, mapa.marca_lado)
    tipos = {}
    for t in mapa.trechos.values():
        for j in (t.de, t.para):
            tipos[j] = tipos.get(j, 0) + 1
    for nome, (x, y) in mapa.cruzamentos.items():
        d.juncao(x, y, nome, 'X' if tipos.get(nome, 0) >= 4 else 'T')
    if nav is not None and nav.objetivo in mapa.objetivos:
        trecho, s = mapa.objetivos[nav.objetivo]
        x, y, _ = mapa.trechos[trecho].ponto(s)
        d.alvo(x, y, nav.objetivo)
    return d.arr


def mais_perto(mapa, x, y):
    """(trecho, s, distancia) do ponto da linha mais perto de (x, y)."""
    melhor = (None, 0.0, math.inf)
    for nome, t in mapa.trechos.items():
        for i in range(len(t.pts) - 1):
            (ax, ay), (bx, by) = t.pts[i], t.pts[i + 1]
            vx, vy = bx - ax, by - ay
            L2 = vx * vx + vy * vy
            u = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / L2))
            d = math.hypot(x - ax - u * vx, y - ay - u * vy)
            if d < melhor[2]:
                melhor = (nome, t.s_acum[i] + u * math.sqrt(L2), d)
    return melhor
