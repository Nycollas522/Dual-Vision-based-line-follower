#!/usr/bin/env python3
"""Metricas no formato da proposta da IC (secao 5.5), uma coluna por corrida.

    python3 tools/metricas_proposta.py ../../ros2_ws/dados/corrida_20261001_*.csv
    python3 tools/metricas_proposta.py a.csv b.csv --m 3 --rotulos "sem K,com K"
    python3 tools/metricas_proposta.py corrida_X_sim.csv --pista laboratorio_seca   # + erro do centro

Erro lateral = o da camera inferior, nos quadros novos e validos com o robo
seguindo. Perda = >= m quadros novos seguidos sem linha (padrao 3 = 0,1 s).
Ver metricas.proposta().
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from migo_gemeo import metricas, pistas  # noqa: E402

LINHAS = [
    ('duracao_s', 'duracao (s)', '%.0f'),
    ('n_quadros', 'quadros usados', '%d'),
    ('mae_mm', 'MAE (mm)', '%.2f'),
    ('rmse_mm', 'RMSE (mm)', '%.2f'),
    ('sigma_mm', 'desvio padrao (mm)', '%.2f'),
    ('vies_mm', 'vies (mm, + = linha a direita)', '%+.2f'),
    ('max_mm', 'erro maximo (mm)', '%.1f'),
    ('centro_rms_mm', 'CENTRO RMS (mm, so gemeo)', '%.1f'),
    ('centro_p90_mm', 'CENTRO p90 (mm, so gemeo)', '%.1f'),
    ('perdas', 'perdas de linha (>= m quadros)', '%d'),
    ('perdas_volta', 'perdas por volta', '%.2f'),
    ('trec_medio_s', 'Trec medio (s)', '%.2f'),
    ('trec_max_s', 'Trec maximo (s)', '%.2f'),
    ('safe_stops', 'SAFE_STOP', '%d'),
    ('eta_c', 'taxa de conclusao eta_c', '%.2f'),
    ('volta_media_s', 'tempo de volta medio (s)', '%.1f'),
    ('volta_sigma_s', 'tempo de volta, desvio (s)', '%.1f'),
    ('fps_andando', 'quadros novos/s andando', '%.1f'),
    ('fps_p50', 'FPS medido pelo seguidor (p50)', '%.1f'),
    ('lat_pipe_ms_p50', 'latencia imagem->deteccao p50 (ms)', '%.1f'),
    ('lat_ctrl_ms_p50', 'latencia deteccao->controle p50 (ms)', '%.1f'),
    ('lat_total_ms_p50', 'latencia total p50 (ms)', '%.1f'),
    ('loop_ms_p50', 'periodo do laco p50 (ms)', '%.1f'),
    ('loop_ms_p90', 'periodo do laco p90 (ms)', '%.1f'),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv', nargs='+')
    ap.add_argument('--m', type=int, default=3, help='quadros seguidos sem linha = perda')
    ap.add_argument('--pista', help='pista do gemeo (CSV com gt_x/gt_y): erro do centro')
    ap.add_argument('--rotulos', help='nomes das colunas, separados por virgula')
    a = ap.parse_args()
    ref = pistas.Referencia(pistas.carrega(a.pista)) if a.pista else None
    res = []
    for c in a.csv:
        m = metricas.proposta(metricas.le_csv(c), a.m, referencia=ref)
        if m.get('voltas'):
            m['perdas_volta'] = m['perdas'] / m['voltas']
        res.append(m)
    nomes = (a.rotulos.split(',') if a.rotulos
             else [os.path.basename(c).replace('corrida_', '').replace('.csv', '') for c in a.csv])
    larg = max(14, max(len(n) for n in nomes) + 2)
    print('%-38s' % 'metrica' + ''.join('%*s' % (larg, n) for n in nomes))
    for k, rot, fmt in LINHAS:
        if not any(k in m for m in res):
            continue
        print('%-38s' % rot + ''.join('%*s' % (larg, (fmt % m[k]) if k in m else '-') for m in res))
    print('\nvoltas (s): ' + ' | '.join('%s %s' % (n, m.get('tempos_volta_s', [])) for n, m in zip(nomes, res)))


if __name__ == '__main__':
    main()
