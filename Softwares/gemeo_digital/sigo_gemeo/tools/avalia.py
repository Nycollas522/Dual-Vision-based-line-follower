#!/usr/bin/env python3
"""Banco de ensaio: mesma bateria de corridas de mesa para cada variante.

Cada variante e um dicionario de parametros do controlador (--set k=v).
Roda pistas x sementes em paralelo e imprime uma linha agregada por
variante, para comparar UMA mudanca por vez.

    python3 tools/avalia.py                          # so a base
    python3 tools/avalia.py --var "recovery_wz=1.2"  # base contra a variante
    python3 tools/avalia.py --pistas laboratorio,laboratorio_giros --seeds 1,2,3 --duracao 90
"""
import argparse
import ast
import multiprocessing as mp
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from sigo_gemeo import mesa, metricas  # noqa: E402

_CACHE = {}


def _roda(args):
    pista, seed, dur, ctl, robo, extra = args
    c = mesa.Cenario(pista=pista, duracao=dur, seed=seed, controlador=ctl, robo=robo, **extra)
    m_col = None
    linhas, sim = mesa.simula(c, _CACHE)
    m = metricas.resumo(linhas, sim.ref)
    m['colisoes'] = sim.colisoes
    return pista, seed, m


def kv(texto):
    out = {}
    for item in [x for x in (texto or '').split(';') if x.strip()]:
        k, v = item.split('=', 1)
        try:
            out[k.strip()] = ast.literal_eval(v.strip())
        except (ValueError, SyntaxError):
            out[k.strip()] = v.strip()
    return out


def agrega(res):
    ms = [m for _, _, m in res]
    dist = [m.get('distancia_m', 0) for m in ms]
    voltas = [t for m in ms for t in m.get('tempos_volta_s', [])]
    rec = [d for m in ms for d in m.get('recuperacoes_dur_s', [])]
    return {
        'dist': np.mean(dist),
        'safe': sum(m.get('safe_stops', 0) for m in ms),
        'rec': sum(m.get('recuperacoes', 0) for m in ms) / len(ms),
        'rec_s': np.mean(rec) if rec else 0.0,
        'piv': sum(m.get('pivos', 0) for m in ms) / len(ms),
        'piv_s': np.mean([d for m in ms for d in m.get('pivos_dur_s', [])] or [0.0]),
        'volta': np.mean(voltas) if voltas else float('nan'),
        'centro_rms': np.mean([m.get('centro_rms_mm', np.nan) for m in ms]),
        'centro_p90': np.mean([m.get('centro_p90_mm', np.nan) for m in ms]),
        'v_min': np.mean([m.get('frac_em_v_min', np.nan) for m in ms]),
        'dwz': np.mean([m.get('rms_dwz_dt', np.nan) for m in ms]),
        'rev': np.mean([m.get('reversoes_wz_por_min', np.nan) for m in ms]),
        'col': sum(m.get('colisoes', 0) for m in ms),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pistas', default='laboratorio,laboratorio_giros')
    ap.add_argument('--seeds', default='1,2,3')
    ap.add_argument('--duracao', type=float, default=90.0)
    ap.add_argument('--base', default='', help='parametros comuns a todas (k=v;k=v)')
    ap.add_argument('--var', action='append', default=[], help='variante (k=v;k=v)')
    ap.add_argument('--robo', default='', help='ParamsRobo comuns (k=v;k=v)')
    ap.add_argument('--camera', default='modelo')
    ap.add_argument('--superior', default='robo')
    ap.add_argument('--perfil', default='RAPIDA')
    ap.add_argument('--extra', action='append', default=[],
                    help='YAML de parametros aplicado as variantes (ex. config/gemeo_controle_novo.yaml)')
    ap.add_argument('--extra-base', action='store_true',
                    help='aplica os --extra tambem na base')
    ap.add_argument('--extra-var', action='append', default=[],
                    help='YAML aplicado SO as variantes (depois dos --extra)')
    ap.add_argument('--obstaculos', action='store_true')
    ap.add_argument('--detalhe', action='store_true')
    ap.add_argument('--proc', type=int, default=4)
    a = ap.parse_args()
    base = kv(a.base)
    robo = kv(a.robo)
    extra = {'camera': a.camera, 'superior': a.superior, 'perfil': a.perfil,
             'obstaculos': a.obstaculos}
    extras = tuple(os.path.abspath(x) for x in a.extra)
    extras_var = extras + tuple(os.path.abspath(x) for x in a.extra_var)
    variantes = [('base', base, extras if a.extra_base else ())]
    variantes += [(v or 'extra', {**base, **kv(v)}, extras_var)
                  for v in (a.var or ([''] if extras_var else []))]
    pistas_ = a.pistas.split(',')
    seeds = [int(s) for s in a.seeds.split(',')]
    print('%-40s %5s %4s %4s %5s %4s %5s %5s %5s %5s %5s %5s %5s %4s'
          % ('variante', 'dist', 'SAFE', 'rec', 'rec_s', 'piv', 'piv_s', 'volta', 'c_rms',
             'c_p90', 'vmin', 'dwz', 'rev', 'col'))
    with mp.Pool(a.proc) as pool:
        for nome, ctl, ext in variantes:
            jobs = [(p, s, a.duracao, ctl, robo, {**extra, 'extras': ext})
                    for p in pistas_ for s in seeds]
            res = pool.map(_roda, jobs)
            g = agrega(res)
            print('%-40s %5.1f %4d %4.1f %5.2f %4.1f %5.2f %5.1f %5.1f %5.1f %5.2f %5.2f %5.1f %4d'
                  % (nome[:40], g['dist'], g['safe'], g['rec'], g['rec_s'], g['piv'], g['piv_s'],
                     g['volta'], g['centro_rms'], g['centro_p90'], g['v_min'], g['dwz'],
                     g['rev'], g['col']))
            if a.detalhe:
                for p, s, m in res:
                    print('    %-18s s%d dist %5.1f safe %d rec %d %s piv %s volta %s rms %.1f'
                          % (p, s, m.get('distancia_m', 0), m.get('safe_stops', 0),
                             m.get('recuperacoes', 0), m.get('recuperacoes_dur_s', []),
                             m.get('pivos_dur_s', []),
                             m.get('tempos_volta_s', []), m.get('centro_rms_mm', np.nan)))
            sys.stdout.flush()


if __name__ == '__main__':
    main()
