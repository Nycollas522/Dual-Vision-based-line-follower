#!/usr/bin/env python3
"""Deteccao de obstaculo sobre a linha pela camera superior. Sem ROS.

Um objeto sobre a pista (caixa, pe de mesa, garrafa) aparece na imagem
da superior como um trecho LARGO que nao e piso nem faixa clara. A pista
tem fita preta, mas de 19 mm e sempre separada pela faixa clara de 20 mm,
entao nenhuma linha da imagem tem 5 cm CONTINUOS de "nao piso" por causa
dela -- um objeto de 10 cm tem.

Em cada linha da imagem (reduzida a work_width): o piso e estimado pela
mediana dos pixels da propria linha que nao sao muito escuros nem muito
claros; "anomalia" e o que se afasta do piso mais que min_diff e nao e
claro como a faixa. Uma linha e de obstaculo se tiver um trecho continuo
de anomalia com largura de chao >= min_width_m (a largura de cada linha
da imagem vem da mesma CameraGeometry do detector de linha). O objeto e
o maior bloco de linhas assim; a linha mais BAIXA dele e onde ele toca o
chao, e dela sai a distancia -- o chao por tras do objeto nao aparece.

Convencao igual a line_geometry: x > 0 = direita, profundidade a partir
do centro cinematico do robo, com a camera olhando para a frente.
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from robot_bringup.line_geometry import CameraGeometry, _runs


@dataclass
class ObstacleConfig:
    """Parametros do detector de obstaculo (camera superior)."""

    work_width: int = 160
    roi_top: float = 0.05
    roi_bottom: float = 1.00
    min_diff: float = 18.0        # contagens de cinza longe do piso
    bright_margin: float = 0.25   # fracao da faixa piso->branco que ainda e "faixa"
    min_width_m: float = 0.05     # largura continua minima no chao
    # Bloco minimo, em fracao da altura da ROI. Objeto tem ALTURA; o ramo de
    # saida de uma quina fechada tambem deixa fita horizontal larga, mas
    # ela ocupa poucas linhas (19 mm de chao). 0.18 zerou os falsos
    # positivos das tres pistas da mesa (ver README do sigo_gemeo).
    min_rows: float = 0.18
    floor_rows: float = 0.15      # linhas de baixo usadas para medir o piso
    min_edge: float = 14.0        # salto de cinza em 3 px nas bordas do trecho
    geometry: CameraGeometry = None


@dataclass
class ObstacleObservation:
    detected: bool = False
    distance: float = 0.0         # m, contato com o chao (profundidade)
    left: float = 0.0             # m, borda esquerda (x, + = direita)
    right: float = 0.0            # m, borda direita
    rows: int = 0


def _borda(linha: np.ndarray, i: int, lado: int, minimo: float) -> bool:
    """Salto de brilho entre o pixel i (dentro) e 2-3 px para fora."""
    j = i + 3 * lado
    if j < 0 or j >= linha.size:
        # Encostou no quadro: nao da para provar que e objeto. Um objeto
        # de 10 cm a 20-47 cm cabe inteiro na largura vista (14-34 cm).
        return False
    dentro = linha[max(0, min(i, i - lado)):max(i, i - lado) + 1].mean()
    fora = linha[min(j, j - lado):max(j, j - lado) + 1].mean()
    return abs(float(dentro) - float(fora)) >= minimo


def detect_obstacle(gray: np.ndarray, config: ObstacleConfig) -> ObstacleObservation:
    """gray: imagem em tons de cinza da camera superior (qualquer tamanho)."""
    cfg = config
    geo = cfg.geometry or CameraGeometry()
    out = ObstacleObservation()
    h = gray.shape[0]
    top = int(round(h * cfg.roi_top))
    bot = max(top + 2, int(round(h * cfg.roi_bottom)))
    roi = gray[top:bot]
    escala = cfg.work_width / float(roi.shape[1])
    small = cv2.resize(roi, (cfg.work_width, max(8, int(round(roi.shape[0] * escala)))),
                       interpolation=cv2.INTER_AREA).astype(np.float32)
    rows, cols = small.shape
    # Piso pelas linhas de BAIXO (perto): o objeto so chega nelas quando ja
    # esta a menos de depth_near -- ai o desvio ja comecou. Tira os
    # extremos (fita escura, faixa clara) antes da mediana.
    baixo = small[int(rows * (1.0 - cfg.floor_rows)):].ravel()
    lo, hi = np.percentile(baixo, [25, 75])
    piso_ref = float(np.median(baixo[(baixo >= lo) & (baixo <= hi)]))
    marcadas = np.zeros(rows, dtype=bool)
    bordas = np.zeros((rows, 2))
    for r in range(rows):
        linha = small[r]
        lo_r, hi_r = np.percentile(linha, [10, 97])
        meio = linha[(linha > lo_r) & (linha < hi_r)]
        piso = float(np.median(meio)) if meio.size else piso_ref
        # Linha tomada pelo objeto: a mediana dela E o objeto. Ai vale o
        # piso medido embaixo.
        if abs(piso - piso_ref) > cfg.min_diff:
            piso = piso_ref
        branco = max(float(hi_r), piso + 1.0)
        claro = linha > piso + cfg.bright_margin * (branco - piso)
        anomalia = (np.abs(linha - piso) > cfg.min_diff) & ~claro
        y_ratio = r / max(rows - 1, 1)
        largura_linha = geo.width_at(y_ratio)
        melhor = None
        for a, b in _runs(anomalia):
            larg = (b - a) / cols * largura_linha
            if larg < cfg.min_width_m:
                continue
            # BORDA NITIDA nas duas pontas (ou a borda do quadro): mancha de
            # piso e reflexo mudam devagar, objeto nao.
            if not (_borda(linha, a, -1, cfg.min_edge) and _borda(linha, b - 1, +1, cfg.min_edge)):
                continue
            if melhor is None or b - a > melhor[1] - melhor[0]:
                melhor = (a, b)
        if melhor is not None:
            marcadas[r] = True
            xa = (2.0 * melhor[0] / cols - 1.0)
            xb = (2.0 * melhor[1] / cols - 1.0)
            bordas[r] = (geo.to_ground_x(xa, y_ratio), geo.to_ground_x(xb, y_ratio))
    blocos = _runs(marcadas)
    if not blocos:
        return out
    a, b = max(blocos, key=lambda ab: ab[1] - ab[0])
    if (b - a) < cfg.min_rows * rows:
        return out
    base = b - 1                       # linha mais baixa = mais perto
    y_ratio = base / max(rows - 1, 1)
    out.detected = True
    out.distance = float(geo.depth_at(y_ratio))
    perto = bordas[max(a, base - 2):base + 1]
    out.left = float(perto[:, 0].min())
    out.right = float(perto[:, 1].max())
    out.rows = int(b - a)
    return out
