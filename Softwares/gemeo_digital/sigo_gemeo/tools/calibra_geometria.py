#!/usr/bin/env python3
"""Numeros de geometria do detector para as cameras do gemeo (overlay).

Para cada camera (inferior do modelo, inferior na posicao "real", e
superior), imprime:
  - o que o line_follower.yaml do ROBO usa, e o erro que ele da nesta camera;
  - a conta pinhole nas bordas da ROI (equivalente a regua);
  - o ajuste por minimos quadrados contra a verdade de chao;
com o erro lateral e de orientacao que o detector publica em cada caso.

    python3 tools/calibra_geometria.py
Precisa de robot_bringup no PYTHONPATH (source install/setup.bash).
"""
import math
import os
import sys

import yaml

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from sigo_gemeo import calibracao as C  # noqa: E402
from sigo_gemeo.camera_mesa import CameraMesa, poses_do_modelo  # noqa: E402

from robot_bringup.line_geometry import CameraGeometry, DetectorConfig, LineDetector  # noqa: E402

YAML_ROBO = os.path.join(RAIZ, '..', '..', 'ros2_ws', 'src', 'robot_bringup', 'config',
                         'line_follower.yaml')


def config_de(secao):
    campos = DetectorConfig.__dataclass_fields__
    base = {k: v for k, v in secao.items() if k in campos}
    geo = CameraGeometry(**{k: secao[k] for k in ('depth_near_m', 'depth_far_m',
                                                   'width_near_m', 'width_far_m')})
    base['geometry'] = geo
    return DetectorConfig(**base)


def main():
    par = yaml.safe_load(open(YAML_ROBO))
    casos = [
        ('inferior (modelo)', 'line_perception_bottom', 0.0),
        ('inferior (posicao real, dx -36,5 mm)', 'line_perception_bottom', -0.0365),
        ('superior (cabeca centrada)', 'line_perception_front', None),
    ]
    inf, sup = poses_do_modelo()
    for titulo, secao, dx in casos:
        p = dict(par[secao]['ros__parameters'])
        if dx is None:
            cam = CameraMesa(sup, 320, 240, ruido=0.0, desfoque=0.6)
        else:
            inf_dx, _ = poses_do_modelo(dx)
            cam = CameraMesa(inf_dx, 320, 240, ruido=0.0, desfoque=0.6)
        imgs = C.amostras(cam, C.poses_padrao())

        def cfg(dn, df, wn, wf, p=p):
            q = dict(p)
            q.update(depth_near_m=dn, depth_far_m=df, width_near_m=wn, width_far_m=wf)
            return config_de(q)

        robo = (p['depth_near_m'], p['depth_far_m'], p['width_near_m'], p['width_far_m'])
        bordas = C.bordas_da_roi(cam, p['roi_top'], p['roi_bottom'])
        ajuste, _ = C.ajusta(LineDetector, cfg, imgs, bordas)
        print('\n== %s ==' % titulo)
        print('  %-10s %8s %8s %8s %8s | %9s %9s %9s' % ('', 'd_perto', 'd_longe', 'w_perto',
                                                         'w_longe', 'RMS lat', 'RMS head',
                                                         'larg fita'))
        for nome, g in (('YAML robo', robo), ('bordas', bordas), ('ajuste', ajuste)):
            lat, head, larg = C.erro(C.mede(LineDetector, cfg(*g), imgs))
            print('  %-10s %8.4f %8.4f %8.4f %8.4f | %7.2fmm %7.2fdeg %7.1fmm'
                  % (nome, *g, lat * 1000, math.degrees(head), larg * 1000))


if __name__ == '__main__':
    main()
