"""Mapa da pista a partir da trajetoria: quinas, retas e fechamento de volta.

POR QUE PELA TRAJETORIA E NAO PELA CAMERA: o robo tem de funcionar em
qualquer pista -- fita branca no laboratorio, fita preta em casa, luz
diferente. A pose integrada pelo firmware (encoders + giroscopio) nao
depende de nada disso: uma quina e onde o robo muda de direcao rapido em
pouca distancia. MEDIDO (corrida RAPIDA de 24/09/2026, 30 m): nas retas a
curvatura fica abaixo de ~0.8 rad/m (so o bamboleio do controle); nas
quinas passa de 2 rad/m e chega a ~6 rad/m (raio de 17 cm).

Puro (so numpy): testavel sem ROS, usado pela ferramenta
logs/reconhece_pista.py e, depois, pelo no que vai reconhecer a pista na
primeira volta.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field

import numpy as np


@dataclass
class ConfigMapa:
    passo_m: float = 0.01          # reamostragem por distancia percorrida
    janela_m: float = 0.05         # suavizacao da curvatura
    k_entra: float = 2.0           # rad/m: acima disto comeca uma quina
    k_sai: float = 0.8             # rad/m: abaixo disto a quina acabou
    angulo_min_deg: float = 20.0   # giro minimo para contar como quina
    # Fechamento: giro acumulado perto de 360 e distancia minima andada.
    tolerancia_giro_deg: float = 25.0
    distancia_min_m: float = 1.0


@dataclass
class Quina:
    s_ini: float        # m desde o inicio da volta
    s_fim: float
    angulo_deg: float   # giro total (+ esquerda, - direita; REP-103)
    x: float            # posicao no meio da quina (m, referencial da volta)
    y: float

    @property
    def s_meio(self) -> float:
        return 0.5 * (self.s_ini + self.s_fim)


@dataclass
class MapaVolta:
    perimetro_m: float
    quinas: list[Quina] = field(default_factory=list)
    erro_fechamento_m: float = float('nan')
    erro_giro_deg: float = float('nan')

    def retas(self) -> list[tuple[float, float]]:
        """Trechos entre quinas: (s_ini, comprimento), incluindo o que
        passa pela largada (fim da ultima quina ate a primeira)."""
        if not self.quinas:
            return [(0.0, self.perimetro_m)]
        saida = []
        for a, b in zip(self.quinas, self.quinas[1:]):
            saida.append((a.s_fim, b.s_ini - a.s_fim))
        ultima, primeira = self.quinas[-1], self.quinas[0]
        saida.append((ultima.s_fim,
                      self.perimetro_m - ultima.s_fim + primeira.s_ini))
        return saida

    def para_dict(self) -> dict:
        return {
            'perimetro_m': round(self.perimetro_m, 4),
            'erro_fechamento_m': round(self.erro_fechamento_m, 4),
            'erro_giro_deg': round(self.erro_giro_deg, 2),
            'quinas': [
                {k: round(v, 4) for k, v in asdict(q).items()}
                for q in self.quinas
            ],
        }


# ----------------------------------------------------------------------
def percurso(x, y, yaw_rad, cfg: ConfigMapa = ConfigMapa()):
    """Reamostra a trajetoria por distancia percorrida.

    Devolve (s, x, y, yaw, curvatura) a cada cfg.passo_m. O yaw e
    desenrolado (sem o salto de +/-180 do firmware). Giro parado no
    lugar (pivo de recuperacao) vira curvatura alta num trecho curto --
    e isso mesmo que uma quina e.
    """
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    yaw = np.unwrap(np.asarray(yaw_rad, float))
    ds = np.hypot(np.diff(x), np.diff(y))
    s = np.concatenate([[0.0], np.cumsum(ds)])
    # Amostras paradas (ds = 0) repetem s; a interpolacao exige s
    # crescente, entao fica a ULTIMA de cada grupo (a que tem o yaw ja
    # girado de um pivo parado).
    manter = np.append(np.diff(s) > 1e-6, True)
    s, x, y, yaw = s[manter], x[manter], y[manter], yaw[manter]
    if len(s) < 2 or s[-1] < cfg.passo_m:
        vazio = np.zeros(1)
        return vazio, x[:1], y[:1], yaw[:1], vazio
    sg = np.arange(0.0, s[-1], cfg.passo_m)
    xg = np.interp(sg, s, x)
    yg = np.interp(sg, s, y)
    yawg = np.interp(sg, s, yaw)
    k = np.gradient(yawg, cfg.passo_m)
    n = max(1, int(round(cfg.janela_m / cfg.passo_m)))
    ks = np.convolve(k, np.ones(n) / n, mode='same')
    return sg, xg, yg, yawg, ks


def detecta_quinas(s, x, y, yaw, curvatura,
                   cfg: ConfigMapa = ConfigMapa()) -> list[Quina]:
    """Quinas por histerese na curvatura, com giro minimo."""
    quinas = []
    dentro = False
    ini = 0
    for i, k in enumerate(np.abs(curvatura)):
        if not dentro and k > cfg.k_entra:
            dentro, ini = True, i
            # recua ate onde a curvatura ainda estava acima de k_sai: o
            # inicio real da quina, nao o ponto em que ela ficou forte
            while ini > 0 and abs(curvatura[ini - 1]) > cfg.k_sai:
                ini -= 1
        elif dentro and k < cfg.k_sai:
            dentro = False
            _fecha(quinas, s, x, y, yaw, ini, i, cfg)
    if dentro:
        _fecha(quinas, s, x, y, yaw, ini, len(s) - 1, cfg)
    return quinas


def _fecha(quinas, s, x, y, yaw, ini, fim, cfg):
    angulo = math.degrees(yaw[fim] - yaw[ini])
    if abs(angulo) < cfg.angulo_min_deg:
        return
    meio = (ini + fim) // 2
    quinas.append(Quina(float(s[ini]), float(s[fim]), angulo,
                        float(x[meio]), float(y[meio])))


def fecha_volta(s, x, y, yaw, cfg: ConfigMapa = ConfigMapa()):
    """Indice em que o robo volta ao ponto de partida depois de uma volta.

    Candidatos: giro acumulado a menos de tolerancia_giro_deg de 360
    (apontando para o mesmo lado que na largada) e mais de
    distancia_min_m andados. Dentre eles, o mais perto da largada.
    So a posicao nao basta: numa quina de raio pequeno o robo passa perto
    da largada ANTES de terminar de girar, e a volta era cortada no meio
    da ultima quina. Devolve (indice, erro_m, erro_giro_deg) ou None.
    """
    giro = np.abs(yaw - yaw[0])
    tol = math.radians(cfg.tolerancia_giro_deg)
    candidatos = np.where((np.abs(giro - 2 * math.pi) < tol)
                          & (s > cfg.distancia_min_m))[0]
    if len(candidatos) == 0:
        return None
    dist = np.hypot(x[candidatos] - x[0], y[candidatos] - y[0])
    i = int(candidatos[int(np.argmin(dist))])
    erro_giro = math.degrees(abs(yaw[i] - yaw[0]) - 2 * math.pi)
    return i, float(dist.min()), erro_giro


def mapa_da_volta(x, y, yaw_rad, cfg: ConfigMapa = ConfigMapa()):
    """Mapa da PRIMEIRA volta completa, com origem e yaw zerados na partida.

    Devolve MapaVolta, ou None se a trajetoria nao fecha uma volta.
    """
    s, xg, yg, yawg, k = percurso(x, y, yaw_rad, cfg)
    fecha = fecha_volta(s, xg, yg, yawg, cfg)
    if fecha is None:
        return None
    i, erro_m, erro_giro = fecha
    # Referencial da volta: origem na largada, x apontando para a frente.
    c, sn = math.cos(-yawg[0]), math.sin(-yawg[0])
    dx, dy = xg - xg[0], yg - yg[0]
    xr, yr = c * dx - sn * dy, sn * dx + c * dy
    quinas = detecta_quinas(s[:i + 1], xr[:i + 1], yr[:i + 1],
                            yawg[:i + 1] - yawg[0], k[:i + 1], cfg)
    return MapaVolta(float(s[i]), quinas, erro_m, erro_giro)


def alinha_voltas(a: MapaVolta, b: MapaVolta):
    """Compara duas voltas da MESMA pista com largadas diferentes.

    Procura o deslocamento circular das quinas de b que melhor casa com
    as de a, pelo ANGULO de cada quina e pela DISTANCIA ate a proxima --
    so o angulo e ambiguo numa pista simetrica (retangulo: quatro quinas
    de -90). Devolve (deslocamento, diffs), com diffs = lista de
    (distancia ate a proxima quina em a - em b [m], angulo em a - em b
    [graus]): a medida de repetibilidade do mapa. None se o numero de
    quinas difere.
    """
    n = len(a.quinas)
    if n == 0 or n != len(b.quinas):
        return None

    def gaps_e_angulos(m: MapaVolta, desl: int):
        qs = m.quinas[desl:] + m.quinas[:desl]
        mids = [q.s_meio for q in qs]
        gaps = [(mids[(j + 1) % n] - mids[j]) % m.perimetro_m
                for j in range(n)]
        return np.array(gaps), np.array([q.angulo_deg for q in qs])

    ga, aa = gaps_e_angulos(a, 0)

    def custo(desl: int) -> float:
        gb, ab = gaps_e_angulos(b, desl)
        # 1 cm de distancia pesa como 1 grau de angulo
        return float(np.sum(np.abs(aa - ab)) + 100.0 * np.sum(np.abs(ga - gb)))

    melhor = min(range(n), key=custo)
    gb, ab = gaps_e_angulos(b, melhor)
    return melhor, [(float(ga[j] - gb[j]), float(aa[j] - ab[j]))
                    for j in range(n)]
