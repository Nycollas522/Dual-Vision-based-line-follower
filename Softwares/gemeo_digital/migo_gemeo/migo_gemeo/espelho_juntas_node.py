#!/usr/bin/env python3
"""/joint_states do modelo a partir do que o robo REAL publica (so para o monitor).

O robo real nao publica /joint_states: a cabeca vem do /servo/state
(graus, + = direita, mesma convencao do pan_joint) e as rodas giram pela
velocidade da PROPRIA /odom (cinematica do firmware), carimbadas com o
tempo dela. Sem isto o RViz nao monta o TF das rodas nem da cabeca. So LE
topicos do robo; o que publica (/joint_states) nenhum no do robo assina.

POR QUE /odom E NAO /wheel_states (28/09/2026): eram dois fluxos
separados pelo Wi-Fi, e as rodas eram carimbadas com o relogio do
notebook. Com a rede cheia (as duas cameras no RViz; SSH levando 1-3 s)
o corpo andava primeiro e as rodas depois. Pela mesma mensagem que move
o corpo, os dois ficam sempre juntos.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32

RODAS = ('wheel_fl', 'wheel_fr', 'wheel_rl', 'wheel_rr')


class EspelhoJuntas(Node):
    def __init__(self):
        super().__init__('espelho_juntas')
        self.declare_parameter('wheel_radius', 0.03975)
        # halfL + halfW do firmware (Config.h K): wz -> velocidade de roda
        self.declare_parameter('wheel_base_k', 0.165)
        self.pan = 0.0
        self.pos = dict.fromkeys(RODAS, 0.0)
        self.t_ant = None
        self.create_subscription(Float32, '/servo/state', self._servo, 10)
        self.create_subscription(Odometry, '/odom', self._odom, 10)
        self.pub = self.create_publisher(JointState, '/joint_states', 10)

    def _servo(self, m):
        self.pan = math.radians(float(m.data))

    def _odom(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.t_ant is not None and 0.0 < t - self.t_ant < 0.5:
            dt = t - self.t_ant
            vx = m.twist.twist.linear.x
            vy = m.twist.twist.linear.y
            wz = m.twist.twist.angular.z
            k = self.get_parameter('wheel_base_k').value
            r = self.get_parameter('wheel_radius').value
            # mesma matriz do firmware (main.cpp control())
            vel = {'wheel_fl': vx - vy - k * wz, 'wheel_fr': vx + vy + k * wz,
                   'wheel_rl': vx + vy - k * wz, 'wheel_rr': vx - vy + k * wz}
            for n in RODAS:
                self.pos[n] += vel[n] / r * dt
        self.t_ant = t
        js = JointState()
        js.header.stamp = m.header.stamp          # o mesmo tempo do corpo
        js.name = [n + '_joint' for n in RODAS] + ['pan_joint']
        js.position = [self.pos[n] for n in RODAS] + [self.pan]
        self.pub.publish(js)


def main():
    rclpy.init()
    n = EspelhoJuntas()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
