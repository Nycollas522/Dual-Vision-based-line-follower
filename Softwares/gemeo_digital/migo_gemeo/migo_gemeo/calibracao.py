#!/usr/bin/env python3
"""Calibracao da geometria do detector para uma camera simulada.

O detector (robot_bringup/line_geometry.py) converte pixel em metro com
quatro numeros por camera: profundidade e largura de chao vistas nas
bordas perto/longe da ROI, interpoladas LINEARMENTE entre elas. No robo
esses numeros saem de regua + largura da fita na imagem. Aqui saem de
duas formas, para comparar:

  bordas   -- a conta pinhole nas linhas de borda da ROI (o que a regua
              mede no real);
  ajuste   -- minimos quadrados: poses conhecidas sobre uma reta (erro
              lateral e orientacao de verdade), o detector roda, e os
              quatro numeros sao ajustados para o que ele publica bater
              com a verdade.

A diferenca entre os dois e o custo da interpolacao linear -- na camera
inferior quase nada, na superior (inclinada 40 graus, perspectiva forte)
bastante.
"""

from __future__ import annotations

import math

import numpy as np

from migo_gemeo.camera_mesa import CameraMesa, Textura
from migo_gemeo.pistas import Linha, Pista, renderiza


def bordas_da_roi(cam: CameraMesa, roi_top: float, roi_bottom: float = 1.0):
    """(depth_near, depth_far, width_near, width_far) pela conta pinhole."""
    X, Y, *_ = cam.pontos_no_chao(0.0)
    H = cam.H

    def linha(frac):
        r = int(min(H - 1, max(0, round(frac * H - 0.5))))
        xs, ys = X[r], Y[r]
        return float(np.nanmean(xs)), float(abs(ys[0] - ys[-1]) * cam.W / (cam.W - 1))
    dn, wn = linha(roi_bottom)
    df, wf = linha(roi_top)
    return dn, df, wn, wf


def _textura_reta():
    """Reta longa no eixo x do mundo, linha em y = 0."""
    pista = Pista('reta', [Linha([(-1.0, 0.0), (3.0, 0.0)], fechada=False)], (0, 0, 0),
                  margem=0.8)
    img, x0, y1, res = renderiza(pista, 0.5)
    return Textura(img, x0, y1, res)


def verdade(e, theta, d):
    """Posicao lateral (+ = direita) da reta a d metros a frente do centro.

    Robo em (0, e) com yaw -theta, reta em y = 0 no mundo: a linha fica a
    direita por e e, a frente, se afasta para a ESQUERDA por theta -- ou
    seja, heading_error de verdade = -theta (ver mede()).
    """
    # ponto a frente: (d cos(-th), e + d sin(-th)) -> lateral relativo a reta
    # e do ponto do robo (0, e) na direcao -theta; a reta cruza x_r = d em
    # y_r tal que  e + d*sin(-th) + y_r*cos(-th) = 0  (y_r a esquerda)
    y_r = -(e - d * math.sin(theta)) / math.cos(theta)
    return -y_r


def amostras(cam: CameraMesa, poses, tex=None):
    tex = tex or _textura_reta()
    out = []
    for e, th in poses:
        img = cam.renderiza(tex, 0.0, e, -th)
        out.append((e, th, img))
    return out


def mede(detector_cls, config, imgs):
    """Roda o detector e devolve (lat_med, look, head_med, lat_verd, head_verd)."""
    res = []
    for e, th, img in imgs:
        det = detector_cls(config)
        obs = det.process(img)
        if not obs.valid or not obs.heading_valid:
            continue
        res.append((obs.lateral_error, obs.lookahead_distance, obs.heading_error,
                    verdade(e, th, obs.lookahead_distance), -th, obs.line_width))
    return np.array(res)


def erro(res):
    if len(res) == 0:
        return float('inf'), float('inf'), float('nan')
    lat = res[:, 0] - res[:, 3]
    head = res[:, 2] - res[:, 4]
    return (float(np.sqrt(np.mean(lat ** 2))), float(np.sqrt(np.mean(head ** 2))),
            float(np.median(res[:, 5])))


def poses_padrao():
    return [(e, math.radians(th)) for e in (-0.012, -0.006, 0.0, 0.006, 0.012)
            for th in (-20, -10, -4, 0, 4, 10, 20)]


def ajusta(detector_cls, config_fn, imgs, x0, passos=(0.004, 0.004, 0.003, 0.003),
           iteracoes=40):
    """Busca coordenada simples nos 4 numeros (depth_near, depth_far, w_near, w_far).

    Custo: RMS lateral (m) + 0.02 * RMS heading (rad) -- 1 grau vale ~0.35 mm.
    """
    def custo(p):
        lat, head, _ = erro(mede(detector_cls, config_fn(*p), imgs))
        return lat + 0.02 * head
    p = list(x0)
    melhor = custo(p)
    passo = list(passos)
    for _ in range(iteracoes):
        mudou = False
        for i in range(4):
            for sinal in (1, -1):
                q = list(p)
                q[i] += sinal * passo[i]
                c = custo(q)
                if c < melhor - 1e-7:
                    p, melhor, mudou = q, c, True
                    break
        if not mudou:
            passo = [s * 0.5 for s in passo]
            if max(passo) < 2e-4:
                break
    return p, melhor
