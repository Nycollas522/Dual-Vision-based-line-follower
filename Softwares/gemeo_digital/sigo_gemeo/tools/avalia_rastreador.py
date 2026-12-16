#!/usr/bin/env python3
"""Avalia o rastreador de juncoes (robot_bringup/rastreador.py) nos CSVs reais.

    python3 tools/avalia_rastreador.py PASTA [PASTA ...] [-v]

PASTA com navega_*.csv / mapeia_*.csv do robo (~/ros2_ws/logs).
  A: cada giro de juncao real (CORNERING): o rastreador tinha uma juncao
     confirmada no ponto em que o robo comecou a girar (+-0,10 m)?
  B: mapeamentos que o mapeador atual fecha completos: passagens por juncao
     (pose ancorada do mapeador a < 0,20 m de um no) vistas pelo rastreador,
     e faixas paradas fora das juncoes (quinas, marcas, outras).
"""
import csv, glob, math, sys, collections
import os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', '..', '..', 'ros2_ws', 'src', 'robot_bringup'))
import importlib, robot_bringup.rastreador as RM
from robot_bringup.mapeamento import Explorador
from robot_bringup.rotas import ConfirmaMarca
PASTAS = [a for a in sys.argv[1:] if not a.startswith('-')]
verb = '-v' in sys.argv

def le(fn):
    try:
        r = list(csv.DictReader(open(fn)))
    except Exception:
        return None
    if not r or 'f_cruz_m' not in r[0]:
        return None
    return r

def roda_rastreador(r, ate=None):
    """Roda o rastreador; devolve lista de (Juncao) e o rastreador."""
    tr = RM.Rastreador()
    ult = None
    for i, x in enumerate(r):
        if ate is not None and i > ate: break
        d = float(x['dist']); th = math.radians(float(x['rumo_deg']))
        fr = (x['f_cruz'], x['f_lados'], x['f_cruz_m'], x.get('f_conf'), x.get('f_head_deg'))
        if fr != ult and x['f_cruz'] != '':
            tr.quadro(RM.SUP, d, th, x['f_cruz'] == '1', int(x['f_lados']), float(x['f_cruz_m']))
            tr.linha(RM.SUP, d, th, x['f_valid'] == '1', float(x.get('f_conf') or 0),
                     math.radians(float(x.get('f_head_deg') or 0) + float(x['servo'] or 0)))
            ult = fr
        tr.quadro(RM.INF, d, th, x['cruz'] == '1', int(x['lados']), float(x['cruz_m']))
        tr.linha(RM.INF, d, th, x['valid'] == '1', float(x['conf']), math.radians(float(x['head_deg'])))
    return tr

# ---------------- A
bit = {'esquerda': 1, 'direita': 2}
arqs = sorted({f for p in PASTAS for f in glob.glob(p + '/*.csv')}, key=lambda f: f.split('/')[-1])
vistos = set(); A = collections.Counter(); margens = []; desacordo = []
for fn in arqs:
    base = fn.split('/')[-1]
    if base in vistos: continue
    vistos.add(base)
    r = le(fn)
    if r is None: continue
    ev = []
    for i in range(1, len(r)):
        if r[i]['estado'] == 'CORNERING' and r[i - 1]['estado'] != 'CORNERING':
            b = bit.get(r[i]['politica'])
            if not b: continue
            rumo0 = float(r[i]['rumo_deg']); dg = None
            for j in range(i, min(len(r), i + 600)):
                if r[j]['estado'] != 'CORNERING': break
                if abs((float(r[j]['rumo_deg']) - rumo0 + 180) % 360 - 180) > 8:
                    dg = float(r[j]['dist']); break
            if dg is not None: ev.append((float(r[i]['dist']), dg, b))
    if not ev: continue
    tr = roda_rastreador(r)
    for d0, dg, b in ev:
        js = [j for j in tr.juncoes if abs(j.s - dg) <= 0.10 and j.confirmada_em <= dg + 1e-6]
        A['concorda' if js else 'discorda'] += 1
        if js:
            margens.append(js[0].s - js[0].confirmada_em)
            A['lado_ok' if js[0].lados & b else 'lado_errado'] += 1
            A['tipo_' + js[0].tipo] += 1
        else:
            perto = [('%.2f' % j.s) for j in tr.juncoes if abs(j.s - dg) < 0.6]
            desacordo.append('%s giro em %.2f (disparo %.2f); juncoes do rastreador perto: %s' % (base, dg, d0, perto))
print('A) giros de juncao reais (%d): rastreador com juncao confirmada no ponto do giro (+-0,10 m): %d' % (A['concorda'] + A['discorda'], A['concorda']))
print('   lado pedido entre os lados: %d de %d; tipos: %s' % (A['lado_ok'], A['concorda'], {k[5:]: v for k, v in A.items() if k.startswith('tipo_')}))
if margens:
    ms = sorted(margens)
    print('   juncao a frente do robo ao confirmar: min %.3f p10 %.3f mediana %.3f m' % (ms[0], ms[len(ms) // 10], ms[len(ms) // 2]))
for t in desacordo: print('   sem juncao no giro:', t)

# ---------------- B
B = collections.Counter(); fp_lista = []
bons = sorted({f.split('/')[-1] for p in PASTAS for f in glob.glob(p + '/mapeia_*.csv')})
onde = {f.split('/')[-1]: f for p in PASTAS for f in glob.glob(p + '/mapeia_*.csv')}
n_bons = 0
for nome in bons:
    r = le(onde[nome])
    if r is None: continue
    ex = Explorador(); conf = ConfirmaMarca(); ultimo_fr = None
    r0 = r[0]; ex.comeca(float(r0['x']), float(r0['y']), math.radians(float(r0['rumo_deg'])))
    traj = []; ate = len(r) - 1; marcas_d = []; n_ev = 0; vistas_hoje = []
    for i, x in enumerate(r):
        d = float(x['dist']); est = x['estado']
        ex.odometria(float(x['x']), float(x['y']), math.radians(float(x['rumo_deg'])), d, seguindo=est in ('FOLLOWING', 'DEGRADED'))
        fr = (x['f_cruz'], x['f_lados'], x['f_cruz_m'])
        if fr != ultimo_fr and x['f_cruz'] != '':
            ex.superior(x['f_cruz'] == '1', int(x['f_lados']), float(x['f_cruz_m'])); ultimo_fr = fr
        ex.deteccao(x['cruz'] == '1', int(x['lados']), float(x['cruz_m']), x['valid'] == '1', float(x['conf']), math.radians(float(x['head_deg'])))
        if x['marca']:
            marcas_d.append(d)
            if est == 'FOLLOWING' and abs(float(x['servo'])) <= 8.0:
                for lei in x['marca'].split():
                    conf.quadro(lei, 0.35, d); ex.marca_perto.vista(d, 0.35)
        m = conf.atualiza(d)
        if m: ex.marca(*m)
        traj.append((d, ex.x, ex.y, ex.rumo))
        for e in ex.eventos[n_ev:]:
            if (' nova (' in e.texto or ' reconhecida (' in e.texto) and e.tipo == 'no':
                vistas_hoje.append(d)
        n_ev = len(ex.eventos)
        if ex.completo and ex._saida is None:
            ate = i; break
    if not ex.completo:
        continue              # so mapeamentos que fecham: o grafo e a referencia
    n_bons += 1
    # passagens: minimo local da distancia ao no < 0.20 m
    pas = []
    for n in ex.nos:
        dd = [math.hypot(p[1] - n.x, p[2] - n.y) for p in traj]
        k = 0
        while k < len(dd):
            if dd[k] < 0.20:
                j = k
                while j < len(dd) and dd[j] < 0.20: j += 1
                m = min(range(k, j), key=lambda q: dd[q])
                pas.append((traj[m][0], n, traj[m][3]))
                k = j
            else:
                k += 1
    pas = [p for p in pas if p[0] > 0.40]       # largada em cima da juncao
    pas.sort(key=lambda p: p[0])
    tr = roda_rastreador(r, ate)
    usados = set()
    for d, n, rumo in pas:
        B['hoje_vista' if any(abs(v - d) <= 0.30 for v in vistas_hoje) else 'hoje_perdida'] += 1
        js = [j for j in tr.juncoes if abs(j.s - d) <= 0.15 and j.tipo != 'quina']
        qs = [j for j in tr.juncoes if abs(j.s - d) <= 0.15 and j.tipo == 'quina']
        if qs:
            B['juncao_vista_como_quina'] += 1
            if verb: print('  B quina_real', nome, n.nome, 'dist %.2f' % d, 'votos', qs[0].votos, 'lados', qs[0].lados, 'inf %d sup %d' % (qs[0].n_inf, qs[0].n_sup))
        if js:
            B['passagem_vista'] += 1
            usados.add(id(js[0]))
            B['a_tempo' if js[0].s - js[0].confirmada_em >= 0.05 else 'tarde'] += 1
        else:
            B['passagem_perdida'] += 1
            if verb: print('  B perdida', nome, n.nome, 'dist %.2f' % d)
    for j in tr.juncoes:
        if id(j) in usados or any(abs(j.s - d) <= 0.15 for d, _, _ in pas): continue
        B['tipo_falsa_' + j.tipo] += 1
        if j.tipo == 'quina': continue
        perto_marca = any(abs(j.s - md) < 0.45 for md in marcas_d)
        B['falsa_marca' if perto_marca else 'falsa'] += 1
        if verb: print('  B falsa', nome, 's %.2f' % j.s, 'lados', j.lados, 'inf %d sup %d' % (j.n_inf, j.n_sup), '(marca perto)' if perto_marca else '')
    B['metros'] += float(r[ate]['dist'])
    B['sombras'] += tr.descartados
print('B) mapeamentos que fecham completos (%d corridas, %.0f m):' % (n_bons, B['metros']))
print('   passagens por juncao vistas: %d de %d (a tempo de girar: %d, tarde: %d)' % (
    B['passagem_vista'], B['passagem_vista'] + B['passagem_perdida'], B['a_tempo'], B['tarde']))
print('   (mapeador de hoje: %d de %d)' % (B['hoje_vista'], B['hoje_vista'] + B['hoje_perdida']))
print('   juncoes confirmadas onde nao ha juncao: %d (+%d perto de marca)' % (B['falsa'], B['falsa_marca']))
print('   candidatos descartados por andar junto (sombra): %d' % B['sombras'])
print('   faixas paradas fora de juncao por tipo:', {k[11:]: v for k, v in B.items() if k.startswith('tipo_falsa_')})
print('   juncao de verdade classificada como quina:', B['juncao_vista_como_quina'])
