#!/usr/bin/env python3
"""Mede quanto do vy (strafe) vira movimento de verdade no chao.

A odometria nao responde: os encoders veem o giro das RODAS, e no strafe
o que se perde e o escorregamento dos roletes. Quem responde e a camera
inferior: com o robo parado sobre uma reta, andar de lado desloca a
linha na imagem exatamente o quanto o robo andou.

    deslocamento real = variacao do erro do CENTRO
                      = lateral - lookahead * tan(heading)
    (descontar o heading tira o efeito de o robo girar um pouco)

Para que serve: a quina pelo ponto de visao (corner_look_*) gira somando
vy = -wz * 0,14. Na mesa, com o vy entregando 70%, a inferior pisca
durante o giro; perto de 100% ela nao perde a linha.

SEGURANCA: o robo ANDA (de lado, ~2,5 cm para cada lado, devagar).
Robo sobre uma RETA da pista, alinhado, com espaco dos dois lados.
Modo SEGUIDOR com a autonomia DESLIGADA (teleop): o seguidor nao dirige.
Ctrl-C ou linha perdida -> para na hora. No fim volta a PARADO.

Uso (no Pi, pilha no ar):
    python3 ~/ros2_ws/logs/mede_vy.py            # 0,05 m/s
    python3 ~/ros2_ws/logs/mede_vy.py 0.08

Grava TUDO (comando, linha, odometria, 4 rodas) em
~/ros2_ws/logs/mede_vy_AAAAMMDD_HHMMSS.csv, inclusive se abortar. 1a
tentativa (28/09, 0,03 m/s) abortou nas duas vezes sem registro: a 0,03
cada roda recebe ~142 PWM, colado no atrito estatico (138).
"""
import csv
import math
import os
import statistics as st
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from line_msgs.msg import LineDetection
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

C = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
               history=HistoryPolicy.KEEP_LAST, depth=10)
VY = float(sys.argv[1]) if len(sys.argv) > 1 else 0.05
# ~2,5 cm por trecho (1,2 cm acima de 0,08 m/s: a parada ainda desliza,
# e a janela da inferior vai so ate ~35 mm do centro)
PASSO_S = (0.025 if VY < 0.08 else 0.012) / VY
LIMITE_M = 0.035              # linha a mais que isso do centro: para


class Mede(Node):
    def __init__(self):
        super().__init__('mede_vy')
        self.cmd = self.create_publisher(Twist, '/cmd_vel', C)
        self.en = self.create_publisher(Bool, '/controle/enable', C)
        self.modo_pub = self.create_publisher(String, '/robot/mode_request', C)
        self.modo = '?'
        self.create_subscription(String, '/robot/mode',
                                 lambda m: setattr(self, 'modo', m.data), C)
        self.det = None
        self.create_subscription(LineDetection, '/line/detection',
                                 lambda m: setattr(self, 'det', m), C)
        self.ovy = 0.0
        self.owz = 0.0
        self.create_subscription(Odometry, '/odom', self._odom, C)
        self.rodas = [0.0] * 4
        self.create_subscription(
            JointState, '/wheel_states',
            lambda m: setattr(self, 'rodas', list(m.velocity[:4])), C)
        self.linhas = []          # tudo, para o CSV
        self.t_ini = time.time()

    def registra(self, fase, vy):
        d = self.det
        c = self.centro()
        self.linhas.append({
            't': round(time.time() - self.t_ini, 3), 'fase': fase, 'vy_cmd': vy,
            'valid': int(bool(d and d.valid)),
            'lat_mm': round(d.lateral_error * 1000, 2) if d else '',
            'head_deg': round(math.degrees(d.heading_error), 2) if d else '',
            'look_m': round(d.lookahead_distance, 4) if d else '',
            'centro_mm': round(c * 1000, 2) if c is not None else '',
            'odom_vy': round(self.ovy, 4), 'odom_wz': round(self.owz, 4),
            'fl': round(self.rodas[0], 4), 'fr': round(self.rodas[1], 4),
            'rl': round(self.rodas[2], 4), 'rr': round(self.rodas[3], 4),
        })

    def salva(self):
        if not self.linhas:
            return None
        pasta = os.path.expanduser('~/ros2_ws/logs')
        if not os.path.isdir(pasta):
            pasta = os.getcwd()
        nome = os.path.join(pasta, time.strftime('mede_vy_%Y%m%d_%H%M%S.csv'))
        with open(nome, 'w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=list(self.linhas[0]))
            w.writeheader()
            w.writerows(self.linhas)
        return nome

    def _odom(self, m):
        self.ovy = m.twist.twist.linear.y
        self.owz = m.twist.twist.angular.z

    def spin(self, s):
        fim = time.time() + s
        while time.time() < fim:
            rclpy.spin_once(self, timeout_sec=0.02)

    def pede_modo(self, alvo):
        fim = time.time() + 10.0
        while time.time() < fim and self.modo != alvo:
            self.modo_pub.publish(String(data=alvo))
            self.spin(0.1)
        return self.modo == alvo

    def autonomia_off(self):
        for _ in range(15):
            self.en.publish(Bool(data=False))
            self.spin(0.03)

    def centro(self):
        d = self.det
        if d is None or not d.valid:
            return None
        th = d.heading_error if d.heading_valid else 0.0
        return d.lateral_error - d.lookahead_distance * math.tan(th)

    def para(self):
        for _ in range(25):
            self.cmd.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.02)
            self.registra('para', 0.0)

    def trecho(self, vy):
        """Anda de lado PASSO_S e para; devolve (camera, encoders, pedido) em m.

        Deslocamento TOTAL do trecho (com a parada): a 0,10 m/s o trecho
        dura 0,25 s e nao ha quadros para uma inclinacao. Medido em 28/09
        (0,05 m/s): o chao anda 113-121% do que os encoders dizem (sem
        escorregamento); o que falta e a roda responder perto do atrito.
        """
        t = Twist()
        t.linear.y = float(vy)
        c0 = self.centro()
        enc_m = 0.0
        t_ant = time.time()
        t0 = time.time()
        while time.time() - t0 < PASSO_S:
            self.cmd.publish(t)
            rclpy.spin_once(self, timeout_sec=0.02)
            self.registra('strafe', vy)
            c = self.centro()
            if c is None or abs(c) > LIMITE_M:
                self.para()
                raise SystemExit(
                    'parei: ' + ('inferior perdeu a linha' if c is None else
                                 'linha a %+.1f mm do centro' % (c * 1000))
                    + ' com %.2f s de trecho (encoders vy %+.3f, giro %+.2f rad/s)'
                    % (time.time() - t0, self.ovy, self.owz))
            agora = time.time()
            enc_m += self.ovy * (agora - t_ant)
            t_ant = agora
        # para e espera assentar, integrando os encoders na parada tambem
        fim = time.time() + 0.6
        while time.time() < fim:
            self.cmd.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.02)
            self.registra('para', 0.0)
            agora = time.time()
            enc_m += self.ovy * (agora - t_ant)
            t_ant = agora
        c1 = self.centro()
        if c1 is None:
            raise SystemExit('inferior perdeu a linha na parada')
        # robo para a ESQUERDA (vy > 0) -> linha vai para a DIREITA na
        # imagem (erro do centro cresce): deslocamento do robo = c1 - c0
        return c1 - c0, enc_m, vy * PASSO_S


def main():
    rclpy.init()
    n = Mede()
    res = []
    try:
        print('>>> O ROBO VAI ANDAR DE LADO (~2,5 cm para cada lado). <<<')
        print('    Sobre uma RETA, alinhado. Ctrl-C para.')
        if not n.pede_modo('SEGUIDOR'):
            raise SystemExit(f'modo ficou em {n.modo}; abortando')
        n.autonomia_off()
        n.spin(2.0)                        # percepcao volta ao ar
        c = n.centro()
        if c is None:
            raise SystemExit('inferior nao ve a linha: alinhe o robo sobre a reta')
        if abs(c) > 0.012:
            raise SystemExit(f'linha a {c * 1000:+.1f} mm do centro: centralize o '
                             'robo sobre a reta (ate 12 mm) e rode de novo')
        print(f'    linha a {c * 1000:+.1f} mm do centro, comecando')
        for sinal in (+1, -1, +1, -1):
            cam, enc, ped = n.trecho(sinal * VY)
            res.append((ped, cam, enc))
            print(f'  {"esquerda" if sinal > 0 else "direita "} pedido '
                  f'{ped * 1000:+5.1f} mm | camera {cam * 1000:+5.1f} mm '
                  f'({100 * cam / ped:.0f}%) | encoders {enc * 1000:+5.1f} mm '
                  f'| chao/rodas {100 * cam / enc if abs(enc) > 1e-4 else 0:.0f}%')
    finally:
        n.para()
        n.autonomia_off()
        n.pede_modo('PARADO')
        nome = n.salva()
        if nome:
            print(f'registro: {nome}')
        n.destroy_node()
        rclpy.shutdown()

    if res:
        frac = st.median(r[1] / r[0] for r in res)
        roda = st.median(r[1] / r[2] for r in res if abs(r[2]) > 1e-4)
        print('=' * 60)
        print(f'vy entregue no chao: {100 * frac:.0f}% do pedido; chao/rodas '
              f'{100 * roda:.0f}% (mediana de {len(res)} trechos a {VY:.3f} m/s)')
        print('Na mesa: 100% -> quina pelo olho sem perder a linha; '
              '70% -> a inferior pisca no giro.')


if __name__ == '__main__':
    main()
