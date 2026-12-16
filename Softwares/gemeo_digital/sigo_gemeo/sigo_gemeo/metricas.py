#!/usr/bin/env python3
"""Metricas de corrida, iguais para o robo real, o Gazebo e a mesa.

Entrada: linhas no formato do scripts/corrida.py (dicts com t, valid,
lat_mm, vx, wz, odom_vx, yaw_deg, perfil, ...). Colunas opcionais:
  gt_x, gt_y, gt_yaw_deg  -- verdade de chao (gemeo) -> erro do CENTRO
  estado                  -- estado do seguidor (line_controller.State)

Regras (as mesmas do dados/README.md):
  - taxas so depois de reamostrar a 20 ms (o CSV grava a taxa da camera);
  - volta = cada 360 graus de giro acumulado (a pista e fechada);
  - recuperacao = trecho com comando parado (vx < 0,02) e girando
    (|wz| > 0,3) -- a assinatura de RECOVERING -- ou estado == 4.
"""

from __future__ import annotations

import csv
import math

import numpy as np

V_MIN_PERFIL = {0: 0.08, 1: 0.10, 2: 0.12}
RECOVERING = 4


def le_csv(caminho):
    with open(caminho, newline='') as fh:
        linhas = []
        for r in csv.DictReader(fh):
            linha = {}
            for k, v in r.items():
                try:
                    linha[k] = float(v)
                except (TypeError, ValueError):
                    linha[k] = v
            linhas.append(linha)
    return linhas


def _col(linhas, k, padrao=np.nan):
    return np.array([float(r.get(k, padrao)) if r.get(k, '') != '' else padrao
                     for r in linhas])


def reamostra(t, y, passo=0.02):
    tt = np.arange(t[0], t[-1], passo)
    return tt, np.interp(tt, t, y)


def episodios(t, mascara, dur_min=0.0):
    """Lista de (inicio, duracao) dos trechos onde mascara e True."""
    out = []
    ini = None
    for ti, m in zip(t, mascara):
        if m and ini is None:
            ini = ti
        elif not m and ini is not None:
            if ti - ini >= dur_min:
                out.append((ini, ti - ini))
            ini = None
    if ini is not None and t[-1] - ini >= dur_min:
        out.append((ini, t[-1] - ini))
    return out


def voltas(t, yaw_deg, sentido=None):
    """Tempos de volta por giro acumulado de 360 graus."""
    yaw = np.unwrap(np.radians(yaw_deg))
    giro = yaw - yaw[0]
    if sentido is None:
        sentido = -1.0 if giro[-1] < 0 else 1.0
    marcas = []
    alvo = 2 * math.pi
    for ti, g in zip(t, giro * sentido):
        if g >= alvo:
            marcas.append(ti)
            alvo += 2 * math.pi
    tempos = np.diff([t[0]] + marcas) if marcas else np.array([])
    return list(tempos), float(abs(giro[-1]) / (2 * math.pi))


def resumo(linhas, referencia=None, v_min=None, t_ini=1.0):
    """Dicionario com as metricas. referencia: pistas.Referencia (gemeo)."""
    t = _col(linhas, 't')
    ok = t >= t_ini
    L = [r for r, o in zip(linhas, ok) if o]
    t = t[ok]
    out = {'duracao_s': float(t[-1] - t[0]) if len(t) else 0.0}
    if len(t) < 10:
        return out
    vx = _col(L, 'vx')
    wz = _col(L, 'wz')
    ovx = _col(L, 'odom_vx', 0.0)
    valid = _col(L, 'valid', 1.0) > 0.5
    estado = _col(L, 'estado')

    # distancia e velocidade media (medida)
    dt = np.diff(t, prepend=t[0])
    out['distancia_m'] = float(np.sum(np.abs(ovx) * dt))
    out['vx_medio'] = out['distancia_m'] / max(out['duracao_s'], 1e-6)

    # voltas
    yaw_k = 'gt_yaw_deg' if 'gt_yaw_deg' in L[0] else 'yaw_deg'
    tempos, n_voltas = voltas(t, _col(L, yaw_k))
    out['voltas'] = n_voltas
    out['tempos_volta_s'] = [round(x, 1) for x in tempos]

    # perdas de percepcao e recuperacoes do controle
    perdas = episodios(t, ~valid)
    out['perdas_visao'] = len(perdas)
    out['perdas_visao_s'] = float(sum(d for _, d in perdas))
    if np.isfinite(estado).any():
        rec = episodios(t, estado == RECOVERING)
    else:
        rec = episodios(t, (np.abs(vx) < 0.02) & (np.abs(wz) > 0.3), 0.1)
    out['recuperacoes'] = len(rec)
    out['recuperacoes_dur_s'] = [round(d, 2) for _, d in rec]
    if np.isfinite(estado).any():
        out['safe_stops'] = len(episodios(t, estado == 5))
        out['vaos'] = len(episodios(t, estado == 8))
        piv = episodios(t, estado == 7)
        out['pivos'] = len(piv)
        out['pivos_dur_s'] = [round(d, 2) for _, d in piv]
        # 1a perda: seguindo -> COASTING/RECOVERING/CORNERING com >= 2 s
        # seguindo antes. As re-perdas logo depois de recuperar sao devagar
        # por definicao e confundem a velocidade de chegada na quina.
        perdido = np.isin(estado, (3, 4, 5, 7))
        seguindo = np.isin(estado, (1, 2))
        v_prim, ult = [], -1e9
        for i in range(1, len(t)):
            if perdido[i - 1] and not perdido[i]:
                ult = t[i]
            # CORNERING so conta se a inferior ja estava sem linha: a quina
            # pelo ponto de visao entra nele ainda vendo a linha
            if (perdido[i] and seguindo[i - 1] and t[i] - ult >= 2.0
                    and (estado[i] != 7 or not valid[i])):
                v_prim.append(ovx[i])
        out['primeiras_perdas'] = len(v_prim)
        out['v_primeira_perda'] = float(np.median(v_prim)) if v_prim else float('nan')
    # inferior sem linha >= 0,1 s em qualquer estado (o criterio e nunca
    # perder a linha: um pivo cego tambem conta)
    out['inferior_cega'] = len(episodios(t, ~valid, 0.1))
    # frenagem: inclinacao da odometria (+-5 linhas) onde o comando esta
    # 0,08 m/s abaixo dela, andando. Roda livre (sem freio ativo): ~0,29.
    dec = []
    for i in range(5, len(t) - 5):
        d = t[i + 5] - t[i - 5]
        if 0 < d <= 0.4 and vx[i] < ovx[i] - 0.08 and ovx[i] > 0.15:
            dec.append((ovx[i + 5] - ovx[i - 5]) / d)
    if len(dec) >= 10:
        out['desaceleracao'] = float(-np.median(dec))
    anda = ovx > 0.15
    if anda.any():
        out['frac_sem_frear'] = float(np.mean(vx[anda] < ovx[anda] - 0.08))
    por_volta = out['distancia_m'] / 9.56   # perimetro da pista do laboratorio
    out['voltas_dist'] = por_volta

    # v_min
    if v_min is None:
        perfil = _col(L, 'perfil', -1)
        p = int(np.nanmedian(perfil)) if np.isfinite(perfil).any() else -1
        v_min = V_MIN_PERFIL.get(p)
    andando = vx > 0.02
    if v_min is not None and andando.any():
        out['v_min'] = v_min
        out['frac_em_v_min'] = float(np.mean(vx[andando] <= v_min + 0.005))

    # suavidade (reamostrado a 20 ms)
    tt, wzr = reamostra(t, wz)
    dwz = np.diff(wzr) / 0.02
    out['rms_dwz_dt'] = float(np.sqrt(np.mean(dwz ** 2)))
    sinal = np.sign(np.where(np.abs(wzr) > 0.1, wzr, 0.0))
    nz = sinal[sinal != 0]
    out['reversoes_wz_por_min'] = float(np.sum(nz[1:] != nz[:-1]) / (out['duracao_s'] / 60))

    # erro da camera (medido a frente, so quadros validos)
    lat = np.abs(_col(L, 'lat_mm'))[valid]
    if lat.size:
        out['cam_lat_p50_mm'] = float(np.percentile(lat, 50))
        out['cam_lat_p90_mm'] = float(np.percentile(lat, 90))
        out['cam_lat_max_mm'] = float(lat.max())

    # erro do CENTRO pela verdade de chao
    if referencia is not None and 'gt_x' in L[0]:
        gx, gy = _col(L, 'gt_x'), _col(L, 'gt_y')
        erros = []
        s_prev = None
        for x, y in zip(gx, gy):
            e, s_prev, _ = referencia.erro(x, y, s_prev)
            erros.append(e)
        e = np.abs(np.array(erros)) * 1000
        out['centro_rms_mm'] = float(np.sqrt(np.mean(e ** 2)))
        out['centro_p90_mm'] = float(np.percentile(e, 90))
        out['centro_max_mm'] = float(e.max())
    return out


def imprime(nome, m):
    def f(k, fmt='%.3f'):
        return (fmt % m[k]) if k in m else '-'
    print('== %s ==' % nome)
    print('  %.0f s, %s m, vx medio %s m/s, %s voltas %s'
          % (m.get('duracao_s', 0), f('distancia_m', '%.2f'), f('vx_medio'),
             f('voltas', '%.2f'), m.get('tempos_volta_s', '')))
    print('  recuperacoes %s %s | perdas de visao %s (%s s)%s'
          % (m.get('recuperacoes', '-'), m.get('recuperacoes_dur_s', ''),
             m.get('perdas_visao', '-'), f('perdas_visao_s', '%.2f'),
             (' | SAFE_STOP %d' % m['safe_stops']) if 'safe_stops' in m else '')
          + ((' | pivos %d %s' % (m['pivos'], m['pivos_dur_s'])) if m.get('pivos') else ''))
    if 'primeiras_perdas' in m and m.get('voltas_dist', 0) > 0.3:
        v = m['voltas_dist']
        print('  1as perdas %d (%.2f/volta, %.2f m/s na perda) | inferior cega >= 0,1 s %d (%.2f/volta)'
              % (m['primeiras_perdas'], m['primeiras_perdas'] / v, m['v_primeira_perda'],
                 m['inferior_cega'], m['inferior_cega'] / v))
    if 'frac_sem_frear' in m:
        print('  frenagem: odometria > comando + 0,08 em %.1f%% do tempo andando%s'
              % (100 * m['frac_sem_frear'],
                 (', desacelerando a %.2f m/s2' % m['desaceleracao']) if 'desaceleracao' in m
                 else ' (acompanha o comando)'))
    print('  em v_min %s | RMS dwz/dt %s rad/s2 | reversoes de wz %s /min'
          % (f('frac_em_v_min', '%.0f%%' if False else '%.2f'), f('rms_dwz_dt', '%.2f'),
             f('reversoes_wz_por_min', '%.1f')))
    print('  camera |lat| p50 %s p90 %s max %s mm'
          % (f('cam_lat_p50_mm', '%.1f'), f('cam_lat_p90_mm', '%.1f'), f('cam_lat_max_mm', '%.1f')))
    if 'centro_rms_mm' in m:
        print('  CENTRO (verdade de chao) RMS %s p90 %s max %s mm'
              % (f('centro_rms_mm', '%.1f'), f('centro_p90_mm', '%.1f'), f('centro_max_mm', '%.1f')))


def proposta(linhas, m_quadros=3, t_ini=1.0, referencia=None):
    """Metricas no formato da proposta da IC (secao 5.5).

    - erro lateral: o da camera inferior (no ponto que ela olha), so
      quadros NOVOS e validos com o robo seguindo (estado 1/2): MAE, RMSE,
      desvio padrao, maximo. Com verdade de chao (gemeo), tambem o do centro;
    - perda de linha: >= m_quadros quadros novos seguidos sem linha
      (3 quadros = 0,1 s a 30 Hz); tempo de recuperacao (Trec) = do 1o
      quadro sem linha ate o 1o com linha;
    - taxa de conclusao (eta_c): voltas completas sem SAFE_STOP / voltas
      completas (corrida por tempo: cada volta e uma tentativa);
    - tempo de volta (media e desvio); taxa de quadros novos andando;
      latencias e periodo do laco quando o CSV tem as colunas
      (corrida.py de 01/10/2026 em diante).
    """
    t = _col(linhas, 't')
    ok = t >= t_ini
    L = [r for r, o in zip(linhas, ok) if o]
    t = t[ok]
    out = {'duracao_s': float(t[-1] - t[0]) if len(t) else 0.0}
    if len(t) < 10:
        return out
    nova = _col(L, 'det_nova', 1.0) > 0.5
    valid = _col(L, 'valid', 1.0) > 0.5
    estado = _col(L, 'estado')
    lat = _col(L, 'lat_mm')
    ovx = _col(L, 'odom_vx', 0.0)

    seguindo = np.isin(estado, (1, 2)) if np.isfinite(estado).any() else np.ones(len(t), bool)
    sel = nova & valid & seguindo
    e = lat[sel]
    if e.size:
        out['n_quadros'] = int(e.size)
        out['mae_mm'] = float(np.mean(np.abs(e)))
        out['rmse_mm'] = float(np.sqrt(np.mean(e ** 2)))
        out['sigma_mm'] = float(np.std(e))
        out['vies_mm'] = float(np.mean(e))
        out['max_mm'] = float(np.max(np.abs(e)))

    # perdas pela sequencia de quadros novos
    tq, vq = t[nova], valid[nova]
    perdas, ini, n = [], None, 0
    for ti, v in zip(tq, vq):
        if not v:
            if ini is None:
                ini, n = ti, 0
            n += 1
        elif ini is not None:
            if n >= m_quadros:
                perdas.append(ti - ini)
            ini = None
    out['m_quadros'] = m_quadros
    out['perdas'] = len(perdas)
    out['trec_s'] = [round(x, 2) for x in perdas]
    if perdas:
        out['trec_medio_s'] = float(np.mean(perdas))
        out['trec_max_s'] = float(np.max(perdas))

    # voltas, conclusao
    yaw_k = 'gt_yaw_deg' if 'gt_yaw_deg' in L[0] else 'yaw_deg'
    tempos, n_voltas = voltas(t, _col(L, yaw_k))
    out['voltas'] = n_voltas
    out['tempos_volta_s'] = [round(x, 1) for x in tempos]
    if tempos:
        out['volta_media_s'] = float(np.mean(tempos))
        out['volta_sigma_s'] = float(np.std(tempos))
    safe = episodios(t, estado == 5) if np.isfinite(estado).any() else []
    out['safe_stops'] = len(safe)
    if tempos:
        marcas = np.cumsum([t[0]] + list(tempos))
        boas = sum(1 for a, b in zip(marcas[:-1], marcas[1:])
                   if not any(a <= s0 < b for s0, _ in safe))
        out['eta_c'] = boas / len(tempos)

    # taxas e latencias
    andando = ovx > 0.05
    if andando.sum() > 10:
        dt = np.diff(t, prepend=t[0])
        out['fps_andando'] = float(np.sum(nova & andando) / np.sum(dt[andando]))
    for k in ('lat_pipe_ms', 'lat_ctrl_ms', 'loop_ms', 'fps'):
        if k in L[0]:
            v = _col(L, k)
            v = v[np.isfinite(v) & (v > 0)]
            if v.size:
                out[k + '_p50'] = float(np.percentile(v, 50))
                out[k + '_p90'] = float(np.percentile(v, 90))
    if 'lat_pipe_ms_p50' in out and 'lat_ctrl_ms_p50' in out:
        out['lat_total_ms_p50'] = out['lat_pipe_ms_p50'] + out['lat_ctrl_ms_p50']

    if referencia is not None and 'gt_x' in L[0]:
        r = resumo(linhas, referencia)
        for k in ('centro_rms_mm', 'centro_p90_mm', 'centro_max_mm'):
            if k in r:
                out[k] = r[k]
    return out
