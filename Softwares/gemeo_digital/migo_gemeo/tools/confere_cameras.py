#!/usr/bin/env python3
"""Etapa 4, conta de mesa: que regiao do chao cada camera do modelo ve.

Usa a mesma geometria do gera_modelo.py (frames do Fusion) e uma camera pinhole
640x480. Compara com a regiao do line_follower.yaml (profundidade a partir do
centro cinematico). Rodar antes de abrir o Gazebo; depois confirmar no simulador
com tools/calibra_camera.py do robo.

    python3 tools/confere_cameras.py              # hfov 53,5 (OV5647)
    python3 tools/confere_cameras.py --hfov 62.2  # outra lente
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gera_modelo as G  # noqa: E402

YAML = {  # profundidade perto, longe; largura perto, longe (m) -- config/line_follower.yaml
    'cam_bottom': (0.1365, 0.2015, 0.0776, 0.1002),
    'cam_front': (0.2045, 0.4265, 0.1365, 0.3225),
}


def rot_y(v, a):
    c, s = math.cos(a), math.sin(a)
    return (c * v[0] + s * v[2], v[1], -s * v[0] + c * v[2])


def rot_z(v, a):
    c, s = math.cos(a), math.sin(a)
    return (c * v[0] - s * v[1], s * v[0] + c * v[1], v[2])


def pose_camera(nome, fr, pan_deg=0.0):
    L, cf, cb, chao = G.geometria(fr)
    if nome == 'cam_bottom':
        (xyz, rpy) = cb
        return xyz, rpy[1], 0.0, chao
    (xyz, rpy) = cf
    yaw = -math.radians(pan_deg)          # eixo do pan e -z: + = direita
    p = rot_z(xyz, yaw)
    pan = L['pan_link']
    return (pan[0] + p[0], pan[1] + p[1], pan[2] + p[2]), rpy[1], yaw, chao


def raio(nome, fr, u, v, hfov, W=640, H=480, pan_deg=0.0):
    """Ponto no chao visto pelo pixel (u, v). None se acima do horizonte."""
    o, pitch, yaw, chao = pose_camera(nome, fr, pan_deg)
    fx = (W / 2.0) / math.tan(math.radians(hfov) / 2.0)
    d = (1.0, -(u - W / 2.0) / fx, -(v - H / 2.0) / fx)   # frame da camera (x frente, y esq, z cima)
    d = rot_z(rot_y(d, pitch), yaw)
    if d[2] >= -1e-9:
        return None
    t = (chao - o[2]) / d[2]
    return (o[0] + t * d[0], o[1] + t * d[1])


def tabela(nome, fr, hfov):
    W, H = 640, 480
    print('\n== %s (hfov %.1f, vfov %.1f) ==' % (nome, hfov, math.degrees(2 * math.atan(math.tan(math.radians(hfov) / 2) * H / W))))
    print('  linha   profundidade   largura vista')
    linhas = {}
    for v in list(range(0, H + 1, 40)):
        a = raio(nome, fr, 0, v, hfov)
        b = raio(nome, fr, W, v, hfov)
        c = raio(nome, fr, W / 2, v, hfov)
        if a and b and c:
            linhas[v] = (c[0], math.hypot(a[0] - b[0], a[1] - b[1]))
            print('  %5d   %8.3f m    %8.4f m' % (v, c[0], linhas[v][1]))
        else:
            print('  %5d   (acima do horizonte)' % v)
    y = YAML[nome]
    print('  YAML: profundidade %.3f -> %.3f m, largura %.4f -> %.4f m' % y)
    for alvo, rot in ((y[0], 'perto'), (y[1], 'longe')):
        melhor = None
        for v in range(0, H + 1):
            c = raio(nome, fr, W / 2, v, hfov)
            if c and (melhor is None or abs(c[0] - alvo) < abs(melhor[1] - alvo)):
                melhor = (v, c[0])
        if melhor:
            a = raio(nome, fr, 0, melhor[0], hfov)
            b = raio(nome, fr, W, melhor[0], hfov)
            larg = math.hypot(a[0] - b[0], a[1] - b[1])
            print('  profundidade %s %.3f -> linha %d da imagem, largura no modelo %.4f m' % (rot, alvo, melhor[0], larg))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--hfov', type=float, default=G.P['hfov_deg'])
    a = ap.parse_args()
    fr = json.load(open(os.path.join(G.RAIZ, 'modelo', 'frames_fusion.json'), encoding='utf-8'))
    for n in ('cam_bottom', 'cam_front'):
        tabela(n, fr, a.hfov)


if __name__ == '__main__':
    main()
