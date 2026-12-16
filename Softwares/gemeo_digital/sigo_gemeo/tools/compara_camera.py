#!/usr/bin/env python3
"""Confere a camera do simulador de mesa contra a do Gazebo, na MESMA pose.

Com o gemeo no ar (ros2 launch sigo_gemeo gemeo.launch.py), gira o robo
parado e vira a cabeca para sair da simetria, captura um quadro de cada
camera junto com a pose de verdade (/sim/ground_truth) e o angulo real
do pan (/joint_states), renderiza as duas cameras de mesa nessa pose e
compara, linha a linha da imagem, o CENTRO da faixa (meio entre as duas
fitas pretas). Tambem responde o CONFERIR "pista espelhada": com o robo
girado, a faixa inclina para o lado previsto ou para o oposto.

    python3 tools/compara_camera.py --giro 0.35 --pan 20 --saida /tmp/cmp
"""
import argparse
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float32

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from sigo_gemeo import camera_mesa as CM  # noqa: E402
from sigo_gemeo import pistas  # noqa: E402


def centros(img, escuro=110):
    """Centro das fitas pretas em cada linha (px), NaN se nao ha as duas."""
    out = np.full(img.shape[0], np.nan)
    for i, linha in enumerate(img):
        idx = np.flatnonzero(linha < escuro)
        if idx.size < 4:
            continue
        # duas fitas: separa no maior buraco entre pixels escuros
        buracos = np.diff(idx)
        k = int(np.argmax(buracos))
        if buracos[k] < 3:
            continue
        esq = idx[:k + 1]
        dir_ = idx[k + 1:]
        out[i] = 0.5 * (esq.mean() + dir_.mean())
    return out


def bordas(img, escuro=110):
    """Coluna da primeira transicao claro->escuro em cada linha (px, subpixel)."""
    out = np.full(img.shape[0], np.nan)
    limiar = 0.5 * (float(np.percentile(img, 5)) + float(np.percentile(img, 95)))
    for i, linha in enumerate(img.astype(np.float64)):
        abaixo = np.flatnonzero((linha[:-1] >= limiar) & (linha[1:] < limiar))
        if abaixo.size:
            j = abaixo[0]
            out[i] = j + (linha[j] - limiar) / max(linha[j] - linha[j + 1], 1e-6) + 0.5
    return out


class Captura(Node):
    def __init__(self):
        super().__init__('compara_camera',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.br = CvBridge()
        self.img = {}
        self.gt = None
        self.pan = None
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.servo = self.create_publisher(Float32, '/servo/command', 10)
        for nome in ('bottom', 'front'):
            self.create_subscription(Image, '/cam_%s/image_raw' % nome,
                                     lambda m, n=nome: self._img(n, m), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/sim/ground_truth', self._gt, 10)
        self.create_subscription(JointState, '/joint_states', self._js, 10)

    def _img(self, nome, m):
        self.img[nome] = (self.br.imgmsg_to_cv2(m, 'mono8'), self.gt, self.pan)

    def _gt(self, m):
        q = m.pose.pose.orientation
        self.gt = (m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(q.z, q.w))

    def _js(self, m):
        if 'pan_joint' in m.name:
            self.pan = math.degrees(m.position[m.name.index('pan_joint')])

    def espera(self, segundos):
        t0 = self.get_clock().now().nanoseconds * 1e-9
        fim = time.time() + 60
        while (self.get_clock().now().nanoseconds * 1e-9 - t0 < segundos
               and time.time() < fim):
            rclpy.spin_once(self, timeout_sec=0.02)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--giro', type=float, default=0.35, help='rad/s por 1 s (0 = nao gira)')
    ap.add_argument('--pan', type=float, default=20.0, help='graus da cabeca')
    ap.add_argument('--saida', default='/tmp/compara_camera')
    a = ap.parse_args()
    rclpy.init()
    n = Captura()
    tw = Twist()
    tw.angular.z = float(a.giro)
    t0 = time.time()
    while time.time() - t0 < 60:
        n.cmd.publish(tw)
        n.servo.publish(Float32(data=float(a.pan)))
        n.espera(0.05)
        if n.gt is not None and n.get_clock().now().nanoseconds > 0:
            break
    fim = n.get_clock().now().nanoseconds * 1e-9 + 1.0
    while n.get_clock().now().nanoseconds * 1e-9 < fim:
        n.cmd.publish(tw)
        n.servo.publish(Float32(data=float(a.pan)))
        n.espera(0.05)
    for _ in range(40):          # para e deixa assentar
        n.cmd.publish(Twist())
        n.servo.publish(Float32(data=float(a.pan)))
        n.espera(0.05)
    n.img = {}
    while len(n.img) < 2:
        n.servo.publish(Float32(data=float(a.pan)))
        n.espera(0.05)
    pista = pistas.carrega('laboratorio')
    tex = CM.Textura.da_pista(pista, 1.0)
    inf, sup = CM.poses_do_modelo()
    os.makedirs(a.saida, exist_ok=True)
    for nome, pose in (('bottom', inf), ('front', sup)):
        gz, gt, pan = n.img[nome]
        cam = CM.CameraMesa(pose, gz.shape[1], gz.shape[0], ruido=0.0, desfoque=0.0)
        mesa = cam.renderiza(tex, gt[0], gt[1], gt[2], pan_deg=pan or 0.0)
        cg, cm = centros(gz), centros(mesa)
        ok = np.isfinite(cg) & np.isfinite(cm)
        if ok.sum() < 10:       # uma fita so no quadro: compara a borda
            cg, cm = bordas(gz), bordas(mesa)
            ok = np.isfinite(cg) & np.isfinite(cm)
            nome_m = 'borda'
        else:
            nome_m = 'centro'
        print('%-6s tons gazebo p5 %.0f p50 %.0f p95 %.0f | mesa p5 %.0f p50 %.0f p95 %.0f'
              % (nome, *np.percentile(gz, [5, 50, 95]), *np.percentile(mesa, [5, 50, 95])))
        dif = (cg - cm)[ok]
        # inclinacao da faixa (px por linha, + = topo mais a direita)
        incl_g = np.polyfit(np.flatnonzero(ok), cg[ok], 1)[0] if ok.sum() > 10 else float('nan')
        incl_m = np.polyfit(np.flatnonzero(ok), cm[ok], 1)[0] if ok.sum() > 10 else float('nan')
        print('%-6s pose x %.3f y %.3f yaw %.1f pan %.1f | linhas comparadas %d | %s gz-mesa: '
              'media %+.2f px, max |%.2f| px | inclinacao gz %+.3f mesa %+.3f px/linha'
              % (nome, gt[0], gt[1], math.degrees(gt[2]), pan or 0.0, ok.sum(), nome_m,
                 dif.mean() if dif.size else float('nan'),
                 np.abs(dif).max() if dif.size else float('nan'), incl_g, incl_m))
        cv2.imwrite(os.path.join(a.saida, '%s_gazebo.png' % nome), gz)
        cv2.imwrite(os.path.join(a.saida, '%s_mesa.png' % nome), mesa)
        cv2.imwrite(os.path.join(a.saida, '%s_lado_a_lado.png' % nome), np.hstack([gz, mesa]))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
