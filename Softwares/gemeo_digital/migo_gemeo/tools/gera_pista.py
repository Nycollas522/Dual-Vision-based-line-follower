#!/usr/bin/env python3
"""Gera a textura da pista (PNG) e o mundo do Gazebo a partir de migo_gemeo/pistas.py.

A definicao da pista (tracado, tracejado, reflexo, obstaculos) mora em
migo_gemeo/pistas.py e e a MESMA que o simulador de mesa usa.

    python3 tools/gera_pista.py                        # laboratorio -> worlds/pista.*
    python3 tools/gera_pista.py --pista teste          # -> worlds/teste.*
    python3 tools/gera_pista.py --pista teste --obstaculos   # -> worlds/teste_obst.*
    python3 tools/gera_pista.py --csv dados/corrida_X.csv    # pose de uma corrida como linha

Textura a 1 mm/px com borda suave (ver pistas.py). So usa numpy.
Depois: colcon build --packages-select migo_gemeo.
"""
import argparse
import csv
import json
import math
import os
import struct
import sys
import zlib

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
sys.path.insert(0, RAIZ)
from migo_gemeo import pistas as P  # noqa: E402


def ler_csv(p):
    pts = []
    with open(p, newline='') as fh:
        r = csv.DictReader(fh)
        kx = next(k for k in r.fieldnames if k.lower() in ('x', 'odom_x', 'pose_x', 'x_m'))
        ky = next(k for k in r.fieldnames if k.lower() in ('y', 'odom_y', 'pose_y', 'y_m'))
        for row in r:
            try:
                pts.append((float(row[kx]), float(row[ky])))
            except ValueError:
                pass
    dec = [pts[0]]
    for q in pts[1:]:
        if math.hypot(q[0] - dec[-1][0], q[1] - dec[-1][1]) > 0.01:
            dec.append(q)
    return dec


def salva_png(caminho, img):
    h, w = img.shape[:2]
    tipo = 2 if img.ndim == 3 else 0          # RGB ou cinza
    raw = b''.join(b'\x00' + img[i].tobytes() for i in range(h))

    def chunk(t, dados):
        c = struct.pack('>I', len(dados)) + t + dados
        return c + struct.pack('>I', zlib.crc32(t + dados) & 0xffffffff)
    png = b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, tipo, 0, 0, 0))
    png += chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b'')
    open(caminho, 'wb').write(png)


def caixas(obstaculos):
    out = []
    for i, ob in enumerate(obstaculos):
        c = ob.cinza / 255.0
        cor = '%.2f %.2f %.2f 1' % (c, c * 0.8, c * 0.6)   # papelao
        tam = '%.3f %.3f %.3f' % (ob.lx, ob.ly, ob.lz)
        out.append(
            '  <model name="obstaculo_%d"><static>true</static>'
            '<pose>%.4f %.4f %.4f 0 0 %.4f</pose>\n'
            '    <link name="l"><collision name="c"><geometry><box><size>%s</size></box></geometry></collision>\n'
            '      <visual name="v"><geometry><box><size>%s</size></box></geometry>\n'
            '        <material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual></link></model>\n'
            % (i, ob.x, ob.y, ob.lz / 2, ob.yaw, tam, tam, cor, cor))
    return ''.join(out)


def mundo(tam, centro, largada, png, nome, extra=''):
    w, h = tam
    return """<?xml version="1.0"?>
<!-- GERADO por tools/gera_pista.py (pista %(nome)s) -->
<sdf version="1.10">
<world name="pista">
  <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <scene><ambient>0.8 0.8 0.8 1</ambient><background>0.7 0.75 0.8 1</background><shadows>false</shadows></scene>
  <light type="directional" name="sol"><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
    <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.1 0.1 0.1 1</specular><direction>-0.2 0.1 -0.95</direction></light>
  <model name="pista"><static>true</static><pose>%(cx).4f %(cy).4f 0 0 0 0</pose>
    <link name="piso">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>%(w).3f %(h).3f</size></plane></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
      <visual name="v"><geometry><plane><normal>0 0 1</normal><size>%(w).3f %(h).3f</size></plane></geometry>
        <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular>
          <pbr><metal><albedo_map>model://migo_gemeo/worlds/%(png)s</albedo_map><roughness>0.9</roughness><metalness>0</metalness></metal></pbr>
        </material></visual>
    </link>
  </model>
%(extra)s  <!-- largada (lida pelo launch no _spawn.json): x %(sx).3f y %(sy).3f yaw %(syaw).3f -->
</world>
</sdf>
""" % dict(w=w, h=h, cx=centro[0], cy=centro[1], sx=largada[0], sy=largada[1],
           syaw=largada[2], png=png, nome=nome, extra=extra)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pista', default='laboratorio', choices=sorted(P.PISTAS))
    ap.add_argument('--json', help='outro pista_laboratorio.json (para --pista laboratorio)')
    ap.add_argument('--csv', help='usa a pose de uma corrida como linha (aberta)')
    ap.add_argument('--obstaculos', action='store_true', help='poe as caixas da pista no mundo')
    ap.add_argument('--mm-por-px', type=float, default=1.0)
    ap.add_argument('--espelhar', action='store_true',
                    help='inverte a textura em y (se no Gazebo a pista aparecer espelhada)')
    a = ap.parse_args()
    if a.csv:
        pts = ler_csv(a.csv)
        pista = P.Pista('csv', [P.Linha(pts, fechada=False)],
                        (pts[0][0], pts[0][1],
                         math.atan2(pts[5][1] - pts[0][1], pts[5][0] - pts[0][0])))
    elif a.json:
        pista = P.pista_laboratorio(a.json)
    else:
        pista = P.carrega(a.pista, obstaculos=a.obstaculos)
    if pista.marcas:
        img, x0, y1, res = P.renderiza_cor(pista, a.mm_por_px)
    else:
        img, x0, y1, res = P.renderiza(pista, a.mm_por_px)
    H, W = img.shape[:2]
    x1, y0 = x0 + W * res, y1 - H * res
    if a.espelhar:
        img = img[::-1].copy()
    base = 'pista' if pista.nome == 'laboratorio' else pista.nome
    if a.obstaculos:
        base += '_obst'
    os.makedirs(os.path.join(RAIZ, 'worlds'), exist_ok=True)
    salva_png(os.path.join(RAIZ, 'worlds', base + '.png'), img)
    centro = ((x0 + x1) / 2, (y0 + y1) / 2)
    open(os.path.join(RAIZ, 'worlds', base + '.sdf'), 'w').write(
        mundo((x1 - x0, y1 - y0), centro, pista.largada, base + '.png', pista.nome,
              caixas(pista.obstaculos)))
    json.dump({'x': pista.largada[0], 'y': pista.largada[1], 'yaw': pista.largada[2],
               'pista': pista.nome, 'obstaculos': bool(a.obstaculos),
               'perimetro_m': pista.perimetro_rota()},
              open(os.path.join(RAIZ, 'worlds', base + '_spawn.json'), 'w'), indent=2)
    print('pista %s -> worlds/%s.{png,sdf} | %.2f x %.2f m | png %dx%d | largada x %.3f y %.3f '
          'yaw %.1f graus | rota %.2f m'
          % (pista.nome, base, x1 - x0, y1 - y0, W, H, pista.largada[0], pista.largada[1],
             math.degrees(pista.largada[2]), pista.perimetro_rota()))


if __name__ == '__main__':
    main()
