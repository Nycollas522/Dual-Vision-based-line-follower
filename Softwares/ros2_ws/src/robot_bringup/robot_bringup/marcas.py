"""Marcas coloridas ao lado da linha, lidas pela camera superior (puro).

Cada marca do mapa (config/mapa_*.yaml) sao quadrados de cor (vermelho,
verde ou azul) no chao, a ~10 cm do centro da linha, de um lado ou dos
dois. A leitura de UM quadro e (cor a esquerda, cor a direita) da linha,
ex. "-R" (nada a esquerda, vermelho a direita). Quem confirma a leitura
(varios quadros iguais) e decide o que ela significa e o navegador.

Por que estas cores: no cinza que o detector de linha usa, vermelho, verde
e azul ficam entre a fita preta e o piso; amarelo e branco ficariam com o
cinza da faixa clara e poderiam virar uma "linha". Por que a 10 cm: mais
perto, o vao de piso entre a fita e o quadrado fica com a largura da faixa
(20 mm) e confunde o detector de linha.

Sem valor fino: a cor e uma faixa larga de matiz com saturacao alta; o
lado e so o sinal da posicao em relacao a linha (com folga de 5 cm).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math

import cv2
import numpy as np

from .line_geometry import CameraGeometry


@dataclass
class ConfigMarcas:
    # matiz (OpenCV, 0-180) de cada cor; vermelho da a volta no 0
    cores: dict = field(default_factory=lambda: {
        # vermelho impresso puxa para o laranja: matiz 8 na 1a foto da pista
        # real (05/10); ate 15 da folga sem chegar no amarelo (~25-30)
        'R': ((0, 15), (170, 180)),
        'G': ((40, 85),),
        'B': ((95, 130),),
    })
    sat_min: int = 110
    val_min: int = 50
    area_min: float = 0.0015      # fracao da imagem (6x6 cm a 0,4 m ~ 0,8%)
    lado_min_m: float = 0.05      # |centro da marca - linha| minimo
    # marcas a 10 cm do centro da linha; 0,22 pegava a marca de uma linha
    # paralela a ~30 cm (vermelha vista de dentro do desvio, robo real 05/10)
    lado_max_m: float = 0.16
    reduz: int = 2                # processa a imagem reduzida por este fator


@dataclass
class Blob:
    cor: str
    u: float          # pixel (imagem cheia)
    v: float
    area: float       # fracao da imagem
    lateral_m: float  # no chao, + = direita
    prof_m: float     # a frente do centro do robo


@dataclass
class LeituraMarca:
    leitura: str = ''             # '' = nenhuma marca
    prof_m: float = 0.0           # distancia a frente (media dos quadrados)
    blobs: list = field(default_factory=list)


def acha_blobs(frame_bgr: np.ndarray, geo: CameraGeometry, roi_top: float,
               roi_bottom: float, cfg: ConfigMarcas) -> list[Blob]:
    h, w = frame_bgr.shape[:2]
    k = max(1, int(cfg.reduz))
    img = frame_bgr[::k, ::k] if k > 1 else frame_bgr
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    hh, ss, vv = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    forte = (ss >= cfg.sat_min) & (vv >= cfg.val_min)
    area_px = cfg.area_min * img.shape[0] * img.shape[1]
    blobs = []
    for cor, faixas in cfg.cores.items():
        m = np.zeros(hh.shape, bool)
        for lo, hi in faixas:
            m |= (hh >= lo) & (hh <= hi)
        m = (m & forte).astype(np.uint8)
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, _, stats, cent = cv2.connectedComponentsWithStats(m, 8)
        for i in range(1, n):
            if stats[i, cv2.CC_STAT_AREA] < area_px:
                continue
            u, v = cent[i][0] * k, cent[i][1] * k
            y_ratio = (v / h - roi_top) / max(1e-6, roi_bottom - roi_top)
            if not 0.0 <= y_ratio <= 1.0:
                continue
            x_norm = 2.0 * u / w - 1.0
            blobs.append(Blob(cor, u, v, stats[i, cv2.CC_STAT_AREA] / m.size,
                              geo.to_ground_x(x_norm, y_ratio),
                              geo.depth_at(y_ratio)))
    return blobs


def le_marca(frame_bgr: np.ndarray, geo: CameraGeometry, roi_top: float,
             roi_bottom: float, cfg: ConfigMarcas, linha_lat: float = 0.0,
             linha_rumo: float = 0.0, linha_prof: float = 0.0) -> LeituraMarca:
    """Leitura (esquerda, direita) de um quadro.

    linha_lat/linha_rumo/linha_prof: onde a linha esta (erro lateral,
    inclinacao e a profundidade do erro lateral, da propria camera); sem
    linha valida, 0 = linha no centro da imagem.
    """
    blobs = acha_blobs(frame_bgr, geo, roi_top, roi_bottom, cfg)
    lados = {'E': None, 'D': None}
    for b in blobs:
        linha = linha_lat + (b.prof_m - linha_prof) * math.tan(linha_rumo)
        rel = b.lateral_m - linha
        if not cfg.lado_min_m <= abs(rel) <= cfg.lado_max_m:
            continue
        lado = 'D' if rel > 0 else 'E'
        if lados[lado] is None or b.area > lados[lado].area:
            lados[lado] = b
    if lados['E'] is None and lados['D'] is None:
        return LeituraMarca(blobs=blobs)
    leitura = ((lados['E'].cor if lados['E'] else '-')
               + (lados['D'].cor if lados['D'] else '-'))
    usados = [b for b in lados.values() if b is not None]
    return LeituraMarca(leitura, float(np.mean([b.prof_m for b in usados])), blobs)
