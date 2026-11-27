"""Reconhece a pista a partir de CSVs da corrida.py: quinas por volta.

Separa as voltas de cada corrida (fechamento pela pose do firmware),
detecta as quinas pela curvatura da trajetoria e compara as voltas entre
si -- dentro da mesma corrida e entre corridas com largadas diferentes.
E a medida de que o mapa se repete o bastante para guiar a velocidade.

Uso:
    python3 logs/reconhece_pista.py logs/corrida_A.csv [logs/corrida_B.csv ...]
    python3 logs/reconhece_pista.py ... --json logs/pista.json   # salva o mapa
"""
import csv
import json
import math
import os
import sys

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/robot_bringup'))
from robot_bringup.track_map import (  # noqa: E402
    ConfigMapa, alinha_voltas, fecha_volta, mapa_da_volta, percurso,
)


def voltas_do_csv(caminho, cfg=ConfigMapa()):
    with open(caminho) as fh:
        linhas = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(fh)]
    if 'x_m' not in linhas[0]:
        return []
    x = [r['x_m'] for r in linhas]
    y = [r['y_m'] for r in linhas]
    yaw = [math.radians(r['yaw_deg']) for r in linhas]
    s, xg, yg, yawg, _ = percurso(x, y, yaw, cfg)
    mapas, ini = [], 0
    while True:
        fecha = fecha_volta(s[ini:], xg[ini:], yg[ini:], yawg[ini:], cfg)
        if fecha is None:
            break
        i = ini + fecha[0]
        mapa = mapa_da_volta(xg[ini:i + 60], yg[ini:i + 60], yawg[ini:i + 60], cfg)
        if mapa is None:
            break
        mapas.append(mapa)
        ini = i
    return mapas


def mostra(nome, n, mapa):
    print(f'  {nome} volta {n}: perimetro {mapa.perimetro_m:.2f} m, '
          f'fecha {100 * mapa.erro_fechamento_m:.1f} cm / '
          f'{mapa.erro_giro_deg:+.1f} graus, {len(mapa.quinas)} quinas')
    print('     s(m)   giro(graus)  comprimento da quina (cm)')
    for q in mapa.quinas:
        print(f'    {q.s_meio:5.2f}   {q.angulo_deg:+7.1f}     '
              f'{100 * (q.s_fim - q.s_ini):5.1f}')


def main():
    args = sys.argv[1:]
    saida = None
    if '--json' in args:
        k = args.index('--json')
        saida = args[k + 1]
        args = args[:k] + args[k + 2:]
    todos = []
    for caminho in args:
        nome = os.path.basename(caminho)[8:21]
        mapas = voltas_do_csv(caminho)
        print(f'\n== {os.path.basename(caminho)}: {len(mapas)} volta(s) completa(s)')
        for n, m in enumerate(mapas, 1):
            mostra(nome, n, m)
            todos.append((f'{nome}#{n}', m))
    if len(todos) >= 2:
        ref_nome, ref = todos[0]
        print(f'\n== Repetibilidade contra {ref_nome} '
              '(distancia ate a proxima quina e giro, por quina)')
        for nome, m in todos[1:]:
            al = alinha_voltas(ref, m)
            if al is None:
                print(f'  {nome}: numero de quinas diferente '
                      f'({len(m.quinas)} x {len(ref.quinas)})')
                continue
            _, diffs = al
            dg = max(abs(d[0]) for d in diffs)
            da = max(abs(d[1]) for d in diffs)
            print(f'  {nome}: pior diferenca {100 * dg:.1f} cm entre quinas, '
                  f'{da:.1f} graus de giro')
    if saida and todos:
        with open(saida, 'w') as fh:
            json.dump(todos[0][1].para_dict(), fh, indent=2)
        print(f'\nmapa ({todos[0][0]}) salvo em {saida}')


if __name__ == '__main__':
    main()
