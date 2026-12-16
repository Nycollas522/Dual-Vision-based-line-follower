#!/usr/bin/env python3
"""Mapeamento: o robo percorre todos os ramos de uma pista com X e T e grava o mapa.

    python3 scripts/mapeia.py --sim --nome vila      # gemeo (dominio 42)
    python3 scripts/mapeia.py --nome lab             # robo REAL (o robo anda)

O robo continua seguindo a linha; este script so decide para onde ele vai
em cada juncao (crossing_policy do seguidor) e anota o que viu
(robot_bringup/mapeamento.py):

  1. liga a faixa atravessada nas duas cameras (crossing_enabled; a
     superior freia o robo antes da juncao, crossing_brake) e as marcas na
     superior; poe em SEGUIDOR e ARMA;
  2. em cada juncao: a inferior diz de que lado(s) sai a faixa e se a
     linha continua em frente -> X, T ou quina (quina nao e juncao); a
     superior ve a juncao chegando e cobre a inferior quando uma sombra
     esconde a faixa;
  3. sai por um ramo ainda nao percorrido daquela juncao, ou pelo caminho
     mais curto ate uma juncao que ainda tem um;
  4. cada marca revista e cada juncao reconhecida corrigem a odometria;
  5. com todos os ramos percorridos: para, apita e grava o mapa em
     ~/ros2_ws/mapas/mapa_<nome>.yaml (mesmo formato do config/mapa_*.yaml),
     pronto para o navega.py --mapa <nome>.

RViz (frame "mapa"): ros2 launch sigo_gemeo monitor.launch.py real:=false rviz:=mapa
-- juncoes, trechos, ramos ainda abertos (vermelho) e o trecho em curso.
"""
import argparse
import math
import os
import signal
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import UInt16
import yaml

from desenho_mapa import desenha_explorador, tf_mapa_odom
from navega import SEGUE, Navega, _sigterm

try:
    from robot_bringup.mapeamento import Explorador
    from robot_bringup.rotas import ConfirmaMarca
except ImportError:      # rodando do repositorio sem o install
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                    '..', 'src', 'robot_bringup'))
    from robot_bringup.mapeamento import Explorador
    from robot_bringup.rotas import ConfirmaMarca


class Mapeia(Navega):
    def publica(self, ex: Explorador, so_tf=False):
        agora = self.get_clock().now().to_msg()
        self.tf.sendTransform(tf_mapa_odom(agora, ex._cor))
        if not so_tf:
            self.desenho.publish(desenha_explorador(agora, ex))


def grava(ex: Explorador, nome: str, caminho: str):
    dados = ex.para_mapa(nome)
    os.makedirs(os.path.dirname(caminho), exist_ok=True)
    with open(caminho, 'w') as fh:
        fh.write('# Mapa "%s" montado pelo robo (scripts/mapeia.py), %s.\n'
                 % (nome, time.strftime('%d/%m/%Y %H:%M')))
        fh.write('# Coordenadas = odometria da exploracao, corrigida nas marcas e juncoes.\n')
        fh.write('# Pontos de destino: acrescentar em "objetivos" (trecho, s) ou clicar\n'
                 '# no RViz com o navega.py --clique.\n')
        yaml.safe_dump(dados, fh, sort_keys=False, default_flow_style=None)
    return dados


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--nome', default='pista', help='nome do mapa (mapa_<nome>.yaml)')
    ap.add_argument('--saida', default='~/ros2_ws/mapas', help='pasta do mapa gravado')
    ap.add_argument('--tempo', type=float, default=600.0, help='limite (s)')
    ap.add_argument('--sim', action='store_true')
    ap.add_argument('--v-max', type=float, default=0.25,
                    help='velocidade maxima do mapeamento (m/s; 0.25 = SUAVE). 0 = a do perfil')
    ap.add_argument('--v-min', type=float, default=0.08)
    ap.add_argument('--rastreador', action='store_true',
                    help='giro de juncao pela juncao rastreada (crossing_tracker; em teste)')
    ap.add_argument('--dir', default='~/ros2_ws/logs')
    a = ap.parse_args()
    if a.sim and os.environ.get('ROS_DOMAIN_ID', '0') in ('', '0'):
        sys.exit('--sim no dominio ROS 0 (o do robo real): recusado. '
                 'source Softwares/gemeo_digital/sigo_gemeo/sim_env.sh')
    saida = os.path.join(os.path.expanduser(a.saida), 'mapa_%s.yaml' % a.nome)
    # mapa incompleto (interrompido, tempo) nao apaga um mapa completo de mesmo
    # nome: 09/10 16:53 um mapeamento parcial gravou por cima do mapa bom
    parcial = saida.replace('.yaml', '_parcial.yaml')
    ex = Explorador()
    conf = ConfirmaMarca()

    os.makedirs(os.path.expanduser(a.dir), exist_ok=True)
    log = os.path.join(os.path.expanduser(a.dir), time.strftime('mapeia_%Y%m%d_%H%M%S')
                       + ('_sim' if a.sim else '') + '.txt')
    fh = open(log, 'w')

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _sigterm)
    node = Mapeia(a.sim, 'mapeia')
    node.abre_csv(log.replace('.txt', '.csv'))
    t0 = None

    def escreve(texto):
        t = 0.0 if t0 is None else node.agora() - t0
        extra = ''
        if node.gt is not None:
            p = node.gt.pose.pose.position
            extra = '  [chao x %.2f y %.2f]' % (p.x, p.y)
        linha = '%6.1f s  %6.2f m  %s%s' % (t, node.dist, texto, extra)
        print(linha, flush=True)
        fh.write(linha + '\n')
        fh.flush()

    restaura = []
    try:
        node.liga_juncoes(restaura, a.rastreador)
        politica = 'reto'
        node.seguidor()
        if a.v_max > 0:
            # depois do SEGUIDOR: o perfil do menu nao volta sozinho por cima
            node.limita_velocidade(restaura, a.v_min, a.v_max)
        print('mapeando "%s". >>> AUTONOMIA LIGADA -- mao no botao do ESP32 <<<' % a.nome)
        node.enable(True)
        t0 = node.agora()
        escreve('partindo; explorando ate percorrer todos os ramos')
        escreve('giro de juncao: %s' % ('RASTREADOR (crossing_tracker)' if a.rastreador
                                          else 'quadros da inferior + superior (padrao)'))
        n_ev = 0
        prox_desenho = 0.0
        t_completo = None
        ex.comeca(*node.pose)
        while node.agora() - t0 < a.tempo:
            node.gira()
            ex.odometria(*node.pose, node.dist, seguindo=node.no_trilho())
            for f in node.frentes:
                ex.superior(f.crossing, f.crossing_sides, f.crossing_distance)
            node.frentes.clear()
            for m in node.dets:
                ex.deteccao(m.crossing, m.crossing_sides, m.crossing_distance,
                            m.valid, m.confidence, m.heading_error)
                node.grava(m, politica, ' '.join(lei for lei, _ in node.marcas))
            node.dets.clear()
            for lei, prof in node.marcas:
                if node.marca_vale(lei):
                    conf.quadro(lei, prof, node.dist)
                    ex.marca_perto.vista(node.dist, prof)
            node.marcas.clear()
            r = conf.atualiza(node.dist)
            if r is not None:
                ex.marca(*r)
            for e in node.estados:
                if e in ('RECOVERING', 'SAFE_STOP'):
                    escreve('  seguidor: %s' % e)
            node.estados.clear()
            for ev in ex.eventos[n_ev:]:
                escreve(ev.texto)
            n_ev = len(ex.eventos)
            if ex.politica != politica:
                politica = ex.politica
                node.param(SEGUE, 'crossing_policy', politica, esperar=False)
            agora = node.agora()
            node.publica(ex, so_tf=agora < prox_desenho)
            if agora >= prox_desenho:
                prox_desenho = agora + 0.5
            if ex.completo and t_completo is None:
                t_completo = agora
                escreve('todos os ramos percorridos; saindo da juncao para parar em cima da linha')
            # para so depois de sair da juncao: parado no centro dela a
            # inferior nao ve linha e o seguidor nao arma de novo dali
            if t_completo is not None and (ex._saida is None or agora - t_completo > 5.0):
                node.enable(False)
                node.buzz.publish(UInt16(data=400))
                grava(ex, a.nome, saida)
                escreve('MAPA COMPLETO -> %s' % saida)
                if not a.sim:
                    # o navega.py parte localizado daqui (mesmo formato dele)
                    with open(os.path.join(os.path.dirname(saida),
                                           'ultima_pose_%s.yaml' % a.nome), 'w') as fu:
                        mx, my, mr = ex.no_mapa(ex.x, ex.y, ex.rumo)
                        yaml.safe_dump({'x': round(float(mx), 3), 'y': round(float(my), 3),
                                        'rumo_deg': round(math.degrees(mr), 1),
                                        'quando': time.strftime('%Y-%m-%d %H:%M')}, fu)
                for linha in ex.resumo().split('\n'):
                    escreve('  ' + linha)
                break
        else:
            escreve('tempo esgotado (%.0f s); mapa parcial em %s' % (a.tempo, parcial))
            grava(ex, a.nome, parcial)
    except KeyboardInterrupt:
        escreve('INTERROMPIDO; mapa parcial em %s' % parcial)
        try:
            grava(ex, a.nome, parcial)
            for linha in ex.resumo().split('\n'):
                escreve('  ' + linha)
        except Exception as e:  # noqa: BLE001
            escreve('mapa parcial nao gravado: %r' % e)
    finally:
        print('>>> DESLIGANDO AUTONOMIA <<<')
        try:
            node.enable(False)
        except Exception as e:  # noqa: BLE001
            print('!!! FALHOU desligar: %r -- aperte o B1' % e)
        try:
            node.parado()
            for no, nome, v in restaura:
                node.param(no, nome, v)
            node.publica(ex)
        except Exception as e:  # noqa: BLE001
            print('!!! %r' % e)
        fh.close()
        node.fecha_csv()
        print('eventos em %s (e .csv)' % log)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
