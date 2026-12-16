#!/usr/bin/env python3
"""Camera pinhole do simulador de mesa: amostra a MESMA textura do Gazebo.

Geometria (pose de cada camera, campo de visao) sai do mesmo lugar que o
modelo do Gazebo: modelo/frames_fusion.json via tools/gera_modelo.py.
Convencao ROS: base_link no centro cinematico, x frente, y esquerda, z
cima; chao em z = -0.03975. A camera olha ao longo do +x dela; a imagem
tem o topo para cima (igual a camera do Gazebo), entao a linha 0 e o
LONGE e a ultima linha e o PERTO -- a orientacao que o detector espera
com rotate_180: false.

Obstaculos (caixas) sao tracados raio a raio, com sombreamento simples
por face, para a fase de desvio.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
import sys

import cv2
import numpy as np

CHAO_Z = -0.03975
CEU = 190.0


@dataclass
class PoseCamera:
    """Pose de uma camera no frame do robo (ou do pan, se no_pan)."""

    x: float
    y: float
    z: float
    pitch: float            # rad, positivo = olhando para baixo
    hfov_deg: float = 53.5
    no_pan: bool = False     # True: x,y,z sao no frame do pan_link
    pan_xyz: tuple = (0.0, 0.0, 0.0)


def poses_do_modelo(dx_inferior: float = 0.0):
    """(inferior, superior) com a geometria do Fusion (gera_modelo.py).

    dx_inferior desloca a camera inferior no eixo x do robo -- a
    variante "camera real" usa -0.0365 para ela ver 0,098 -> 0,163 m
    como diz o line_follower.yaml.
    """
    aqui = os.path.dirname(os.path.abspath(__file__))
    raiz = os.path.dirname(aqui)
    sys.path.insert(0, os.path.join(raiz, 'tools'))
    import gera_modelo as G  # noqa: E402
    fr = json.load(open(os.path.join(raiz, 'modelo', 'frames_fusion.json'),
                        encoding='utf-8'))
    links, cam_front, cam_bottom, chao = G.geometria(fr)
    (xb, yb, zb), (_, pb, _) = cam_bottom
    (xf, yf, zf), (_, pf, _) = cam_front
    hfov = G.P['hfov_deg']
    inferior = PoseCamera(xb + dx_inferior, yb, zb, pb, hfov)
    superior = PoseCamera(xf, yf, zf, pf, hfov, no_pan=True,
                          pan_xyz=tuple(links['pan_link']))
    return inferior, superior


class Textura:
    """Chao em tons de cinza + mapeamento metro -> pixel."""

    def __init__(self, img: np.ndarray, x0: float, y1: float, res: float):
        self.img = img
        self.x0 = x0
        self.y1 = y1
        self.res = res

    @classmethod
    def da_pista(cls, pista, mm_por_px: float = 1.0, irregular_mm: float = 0.0):
        from sigo_gemeo.pistas import renderiza
        img, x0, y1, res = renderiza(pista, mm_por_px, irregular_mm)
        return cls(img, x0, y1, res)


class CameraMesa:
    """Renderiza uma camera numa pose do robo (x, y, yaw) e angulo de pan."""

    def __init__(self, pose: PoseCamera, largura: int = 320, altura: int = 240,
                 ruido: float = 2.0, desfoque: float = 0.6, seed: int = 0):
        self.pose = pose
        self.W = largura
        self.H = altura
        self.ruido = ruido
        self.desfoque = desfoque
        self.rng = np.random.default_rng(seed)
        fx = (largura / 2.0) / math.tan(math.radians(pose.hfov_deg) / 2.0)
        u = np.arange(largura) + 0.5
        v = np.arange(altura) + 0.5
        U, V = np.meshgrid(u, v)
        # raio no frame da camera (x frente, y esquerda, z cima)
        d = np.stack([np.ones_like(U), -(U - largura / 2.0) / fx,
                      -(V - altura / 2.0) / fx], axis=-1)
        # pitch: gira em torno de y (positivo = nariz para baixo)
        c, s = math.cos(pose.pitch), math.sin(pose.pitch)
        rx = c * d[..., 0] + s * d[..., 2]
        rz = -s * d[..., 0] + c * d[..., 2]
        self._raio = np.stack([rx, d[..., 1], rz], axis=-1).astype(np.float64)

    @staticmethod
    def _gira(r, rx, ry, rz):
        """Gira raios (..., 3) por pequenos angulos (rad) em x, y, z."""
        if rx == 0 and ry == 0 and rz == 0:
            return r
        cx, sx = math.cos(rx), math.sin(rx)
        cy, sy = math.cos(ry), math.sin(ry)
        cz, sz = math.cos(rz), math.sin(rz)
        R = (np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
             @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
             @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]]))
        return r @ R.T

    def _origem_e_raios(self, pan_deg: float, tremor=(0.0, 0.0, 0.0)):
        p = self.pose
        if not p.no_pan:
            return np.array([p.x, p.y, p.z]), self._gira(self._raio, *tremor)
        yaw = -math.radians(pan_deg)          # + = direita = yaw negativo
        c, s = math.cos(yaw), math.sin(yaw)
        o = np.array([p.pan_xyz[0] + c * p.x - s * p.y,
                      p.pan_xyz[1] + s * p.x + c * p.y,
                      p.pan_xyz[2] + p.z])
        r = self._gira(self._raio, *tremor)
        rr = np.stack([c * r[..., 0] - s * r[..., 1],
                       s * r[..., 0] + c * r[..., 1], r[..., 2]], axis=-1)
        return o, rr

    def pontos_no_chao(self, pan_deg: float = 0.0, tremor=(0.0, 0.0, 0.0)):
        """(X, Y) no frame do robo para cada pixel; NaN acima do horizonte."""
        o, r = self._origem_e_raios(pan_deg, tremor)
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (CHAO_Z - o[2]) / r[..., 2]
        t = np.where(r[..., 2] < -1e-9, t, np.nan)
        return o[0] + t * r[..., 0], o[1] + t * r[..., 1], o, r, t

    def renderiza(self, textura: Textura, x: float, y: float, yaw: float,
                  pan_deg: float = 0.0, obstaculos=(), luz: float = 1.0,
                  tremor=(0.0, 0.0, 0.0)):
        X, Y, o, r, t = self.pontos_no_chao(pan_deg, tremor)
        c, s = math.cos(yaw), math.sin(yaw)
        wx = x + c * X - s * Y
        wy = y + s * X + c * Y
        mapa_c = ((wx - textura.x0) / textura.res - 0.5).astype(np.float32)
        mapa_r = ((textura.y1 - wy) / textura.res - 0.5).astype(np.float32)
        ceu = ~np.isfinite(mapa_c)
        mapa_c[ceu] = -10
        mapa_r[ceu] = -10
        img = cv2.remap(textura.img, mapa_c, mapa_r, cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_CONSTANT, borderValue=205).astype(np.float32)
        img[ceu] = CEU
        if obstaculos:
            img = self._obstaculos(img, obstaculos, x, y, yaw, o, r, t)
        if luz != 1.0:
            img *= luz
        if self.desfoque > 0:
            img = cv2.GaussianBlur(img, (0, 0), self.desfoque)
        if self.ruido > 0:
            img += self.rng.normal(0.0, self.ruido, img.shape).astype(np.float32)
        return np.clip(img, 0, 255).astype(np.uint8)

    def _obstaculos(self, img, obstaculos, x, y, yaw, o, r, t_chao):
        """Caixas (Obstaculo de pistas.py) por intersecao raio-caixa."""
        c, s = math.cos(yaw), math.sin(yaw)
        # raios e origem no MUNDO (z medido do chao)
        ow = np.array([x + c * o[0] - s * o[1], y + s * o[0] + c * o[1], o[2] - CHAO_Z])
        rw = np.stack([c * r[..., 0] - s * r[..., 1], s * r[..., 0] + c * r[..., 1],
                       r[..., 2]], axis=-1)
        melhor = np.where(np.isfinite(t_chao), t_chao, np.inf)
        for ob in obstaculos:
            # para o frame da caixa
            cb, sb = math.cos(-ob.yaw), math.sin(-ob.yaw)
            px, py = ow[0] - ob.x, ow[1] - ob.y
            oxb = cb * px - sb * py
            oyb = sb * px + cb * py
            dxb = cb * rw[..., 0] - sb * rw[..., 1]
            dyb = sb * rw[..., 0] + cb * rw[..., 1]
            dzb = rw[..., 2]
            lo = np.array([-ob.lx / 2, -ob.ly / 2, 0.0])
            hi = np.array([ob.lx / 2, ob.ly / 2, ob.lz])
            tmin = np.full(dzb.shape, -np.inf)
            tmax = np.full(dzb.shape, np.inf)
            face = np.zeros(dzb.shape, dtype=np.int8)
            for eixo, (orig, dirs) in enumerate(((oxb, dxb), (oyb, dyb), (ow[2], dzb))):
                with np.errstate(divide='ignore', invalid='ignore'):
                    t1 = (lo[eixo] - orig) / dirs
                    t2 = (hi[eixo] - orig) / dirs
                tn = np.minimum(t1, t2)
                tf = np.maximum(t1, t2)
                paralelo = np.abs(dirs) < 1e-12
                dentro = (orig >= lo[eixo]) & (orig <= hi[eixo])
                tn = np.where(paralelo, np.where(dentro, -np.inf, np.inf), tn)
                tf = np.where(paralelo, np.where(dentro, np.inf, -np.inf), tf)
                face = np.where(tn > tmin, eixo, face)
                tmin = np.maximum(tmin, tn)
                tmax = np.minimum(tmax, tf)
            acerto = (tmax >= tmin) & (tmin > 0) & (tmin < melhor)
            if np.any(acerto):
                # sombreamento: topo claro, laterais pela orientacao
                tom = np.where(face == 2, 1.0, np.where(face == 0, 0.75, 0.6))
                img = np.where(acerto, ob.cinza * tom, img)
                melhor = np.where(acerto, tmin, melhor)
        return img
