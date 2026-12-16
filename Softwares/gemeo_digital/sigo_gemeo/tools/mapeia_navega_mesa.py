#!/usr/bin/env python3
"""Mapeia e depois navega pelo mapa MONTADO, tudo na mesa (sem ROS).

    python3 tools/mapeia_navega_mesa.py --pista labt --seeds 1,2 --perde-inf 0.5 --perde-sup 0.7

1. tools/mapeia_mesa.py: o robo mapeia a pista (perfil --perfil-mapa);
2. os destinos da pista (config/mapa_<pista>.yaml, objetivos) sao levados
   para o referencial do mapa montado e postos no trecho mais perto;
3. tools/navega_mesa.py: o robo navega pelo mapa montado (perfil
   --perfil-nav), partindo da largada; o erro de cada chegada e medido no
   chao de verdade.
"""
import argparse
import math
import os
import sys
import time

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
sys.path.insert(0, os.path.join(RAIZ, 'tools'))
from mapeia_mesa import (CONTROLADOR, DETECTOR, MapeiaMesa, chao_para_mapa,  # noqa: E402
                         compara, mapa_para_chao)
from sigo_gemeo import mesa  # noqa: E402
from navega_mesa import NavegaMesa  # noqa: E402
from robot_bringup.rotas import Mapa  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pista', default='labt')
    ap.add_argument('--perfil-mapa', default='SUAVE')
    ap.add_argument('--perfil-nav', default='RAPIDA')
    ap.add_argument('--rota', default='A,B,C,D')
    ap.add_argument('--seeds', default='1')
    ap.add_argument('--perde-inf', type=float, default=0.0)
    ap.add_argument('--perde-sup', type=float, default=0.0)
    ap.add_argument('--log')
    ap.add_argument('--verboso', action='store_true')
    a = ap.parse_args()
    verdade = Mapa.de_arquivo(os.path.join(mesa.RAIZ_PKG, '..', '..', 'ros2_ws', 'src',
                                           'robot_bringup', 'config', 'mapa_%s.yaml' % a.pista))
    rota = a.rota.split(',')
    cache = {}
    tot = ok = 0
    for seed in [int(x) for x in a.seeds.split(',')]:
        t0 = time.time()
        c = mesa.Cenario(pista=a.pista, duracao=600, perfil=a.perfil_mapa, seed=seed,
                         controlador=dict(CONTROLADOR), detector=dict(DETECTOR))
        mm = MapeiaMesa(c, cache, perde=(a.perde_inf, a.perde_sup))
        fim_m = mm.roda_mapeamento(600.0)
        txt, ok_m = compara(mm.ex, verdade)
        dados = mm.ex.para_mapa('mesa')
        mapa = Mapa(dados)
        alvos_chao = {}
        for nome in rota:
            tr, s = verdade.objetivos[nome]
            x, y, _ = verdade.trechos[tr].ponto(s)
            alvos_chao[nome] = (x, y)
            mx, my = chao_para_mapa(mm.ex, verdade, x, y)
            t_m, s_m, d = mapa.mais_perto(mx, my)
            mapa.objetivos[nome] = (t_m, s_m)
            px, py, _ = mapa.trechos[t_m].ponto(s_m)
            gx, gy = mapa_para_chao(mm.ex, verdade, px, py)
            mm.log.append('destino %s: verdade %s s=%.2f (%.2f, %.2f) -> mapa montado %s s=%.2f, '
                          'a %.2f m do desenho; o ponto do mapa fica no chao em (%.2f, %.2f), '
                          '%.2f m da verdade' % (nome, tr, s, x, y, t_m, s_m, d, gx, gy,
                                                 math.hypot(gx - x, gy - y)))
        mapa.largada = (0.0, 0.0, math.degrees(getattr(mm.ex, 'giro_mapa', 0.0)))
        c2 = mesa.Cenario(pista=a.pista, duracao=1e9, perfil=a.perfil_nav, seed=seed + 100,
                          controlador=dict(CONTROLADOR), detector=dict(DETECTOR))
        nv = NavegaMesa(c2, mapa, rota, cache, perde=(a.perde_inf, a.perde_sup))
        nv.alvos_chao = alvos_chao
        nv.verboso = a.verboso
        fim_n = nv.roda_navegacao(120.0)
        bons = [p for p, e, _ in nv.chegadas if e <= 0.15]
        tot += len(rota)
        ok += len(bons)
        print('seed %d: mapa %s (%s; %s) | navegacao %s: %s (%.0f s de parede)' % (
            seed, fim_m, 'certo' if ok_m else 'ERRADO', txt.split(';')[0], fim_n,
            ', '.join('%s %.2f m' % (p, e) for p, e, _ in nv.chegadas) or '-', time.time() - t0))
        if a.log:
            with open(a.log.replace('.txt', '_s%d.txt' % seed), 'w') as fh:
                fh.write('\n'.join(mm.log) + '\n--- navegacao ---\n' + '\n'.join(nv.log) + '\n')
    print('pontos alcancados a <= 0,15 m: %d de %d' % (ok, tot))


if __name__ == '__main__':
    main()
