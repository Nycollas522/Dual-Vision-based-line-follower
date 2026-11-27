#!/usr/bin/env python3
"""sim_bridge_node - substitui motor_serial_node + ESP32 no gemeo digital.

Mesmos topicos do robo real (ver tabela no README). O resto da pilha
(percepcao, controlador, cabeca, modos, corrida.py) nao sabe que e simulador.

Lado Gazebo (via ros_gz_bridge, config/ponte.yaml):
  /sim/cmd_vel       Twist    -> /model/migo/cmd_vel     (MecanumDrive ou VelocityControl)
  /sim/pan_cmd       Float64  -> /model/migo/pan_cmd     (JointPositionController, rad, + = direita)
  /sim/odom_gz       Odometry <- /model/migo/odometry
  /joint_states      JointState <- /model/migo/joint_state (rodas + pan)

CONFERIDO contra o motor_serial_node e o firmware (27/09/2026):
  - /odom: frame odom -> base_link, com TF (publish_tf: true no real). No
    real a pose vem do ESP32 com o yaw FUNDIDO: 85% giroscopio, 15% encoder
    (YAW_ENCODER_WEIGHT). Aqui: giroscopio = verdade de chao do Gazebo,
    encoder = o que o MecanumDrive integra das rodas.
  - ERRO DE GIRO DO FIRMWARE: o ESP32 converte wz em roda com K = 0,165
    (HALF_L + HALF_W), a geometria pede ~0,184, entao o corpo gira
    fator_giro ~ 0,90 do pedido. O MecanumDrive do Gazebo e cinematica
    ideal (medido: 0,5 rad/s por 3 s -> 83,5 graus, a conta exata), por
    isso o fator e aplicado AQUI, no wz enviado ao Gazebo.
  - /wheel_states: nomes wheel_fl/fr/rl/rr, m/s, mesma ordem. OK.
  - /servo/state: no real e o ECO do ultimo SERVO,a (servoAngle do
    firmware), a 5 Hz (TELEMETRY_MS 200), nao o angulo medido. Idem aqui.
  - QoS: /robot/estop e /robot/speed_request TRANSIENT_LOCAL como no real.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, Float64, String

try:
    from tf2_ros import TransformBroadcaster
except ImportError:  # pragma: no cover
    TransformBroadcaster = None


class SimBridge(Node):
    def __init__(self):
        super().__init__('sim_bridge_node')
        dp = self.declare_parameter
        dp('watchdog_s', 0.3)
        dp('autonomia_inicial', False)
        dp('servo_limite_deg', 60.0)
        dp('servo_trim_deg', 0.0)          # imitar um desalinhamento da cabeca (graus)
        dp('half_l', 0.088)                # Firmware_Ippo/include/Config.h
        dp('half_w', 0.077)
        dp('wheel_radius', 0.03975)
        dp('bateria_v', 12.0)
        dp('perfil', 'RAPIDA')             # SUAVE / MEDIA / RAPIDA (no real vem do menu do ESP32)
        dp('odom_frame', 'odom')
        dp('base_frame', 'base_link')
        dp('publica_tf', True)
        dp('rodas_do_gazebo', True)        # /wheel_states pelas juntas; False = cinematica inversa do comando
        dp('fator_giro', 0.90)             # wz real / wz pedido (K firmware 0,165 / geometria ~0,184)
        dp('peso_encoder_yaw', 0.15)       # Config::YAW_ENCODER_WEIGHT
        dp('servo_state_hz', 5.0)          # Config::TELEMETRY_MS = 200

        g = lambda n: self.get_parameter(n).value
        self.armado = bool(g('autonomia_inicial'))
        self.cmd_auto = (Twist(), None)
        self.cmd_man = (Twist(), None)
        self.servo_deg = 0.0
        self.rodas_js = None
        self.gt = None                 # ultima verdade de chao (Odometry)
        self.pose = [0.0, 0.0, 0.0]    # odometria fundida, como o ESP32
        self.t_odom = None

        # --- assina (igual ao real)
        self.create_subscription(Twist, '/cmd_vel_auto', lambda m: self._cmd(m, True), 10)
        self.create_subscription(Twist, '/cmd_vel', lambda m: self._cmd(m, False), 10)
        self.create_subscription(Bool, '/controle/enable', self._enable, 10)
        self.create_subscription(Float32, '/servo/command', self._servo, 10)
        # --- lado Gazebo
        self.create_subscription(Odometry, '/sim/odom_gz', self._odom, 20)
        self.create_subscription(JointState, '/joint_states', self._js, 20)
        self.create_subscription(Odometry, '/sim/ground_truth', self._gt, 20)
        self.pub_gz_cmd = self.create_publisher(Twist, '/sim/cmd_vel', 10)
        self.pub_gz_pan = self.create_publisher(Float64, '/sim/pan_cmd', 10)
        # --- publica (igual ao real)
        latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_aut = self.create_publisher(Bool, '/autonomy/state', latch)
        self.pub_odom = self.create_publisher(Odometry, '/odom', 20)
        self.pub_wheels = self.create_publisher(JointState, '/wheel_states', 20)
        self.pub_servo = self.create_publisher(Float32, '/servo/state', 10)
        self.pub_bat = self.create_publisher(Float32, '/battery/voltage', 10)
        self.pub_estop = self.create_publisher(String, '/robot/estop', latch)
        self.pub_speed = self.create_publisher(String, '/robot/speed_request', latch)
        self.tf = TransformBroadcaster(self) if (TransformBroadcaster and g('publica_tf')) else None

        self.create_timer(0.02, self._laco)      # 50 Hz: comando + servo
        self.create_timer(1.0, self._lento)      # 1 Hz: bateria, estop, perfil
        self.create_timer(1.0 / max(0.5, g('servo_state_hz')), self._pub_servo_state)
        self._pub_autonomia()
        self._lento()
        self.get_logger().info('sim_bridge pronto (autonomia %s, perfil %s)' % (self.armado, g('perfil')))

    # ------------------------------------------------------------ entradas
    def _cmd(self, m, auto):
        t = self.get_clock().now()
        if auto:
            self.cmd_auto = (m, t)
        else:
            self.cmd_man = (m, t)

    def _enable(self, m):
        if bool(m.data) != self.armado:
            self.armado = bool(m.data)
            self.get_logger().info('autonomia %s' % ('ARMADA' if self.armado else 'desarmada'))
        self._pub_autonomia()

    def _servo(self, m):
        lim = self.get_parameter('servo_limite_deg').value
        self.servo_deg = max(-lim, min(lim, float(m.data)))

    def _js(self, m):
        self.rodas_js = m

    def _gt(self, m):
        self.gt = m

    def _odom(self, m):
        """Odometria do MecanumDrive (= encoders) fundida com a verdade (= giroscopio)."""
        g = lambda n: self.get_parameter(n).value
        tw = m.twist.twist
        agora = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self.t_odom is None else max(0.0, min(0.1, agora - self.t_odom))
        self.t_odom = agora
        fator = max(1e-3, g('fator_giro'))
        # o que os encoders do real diriam: giro das rodas / K do firmware
        wz_enc = tw.angular.z / fator
        wz_gyro = self.gt.twist.twist.angular.z if self.gt is not None else tw.angular.z
        peso = g('peso_encoder_yaw')
        wz = (1.0 - peso) * wz_gyro + peso * wz_enc
        yaw = self.pose[2] + 0.5 * wz * dt
        c, s_ = math.cos(yaw), math.sin(yaw)
        self.pose[0] += (c * tw.linear.x - s_ * tw.linear.y) * dt
        self.pose[1] += (s_ * tw.linear.x + c * tw.linear.y) * dt
        self.pose[2] += wz * dt
        m.header.frame_id = g('odom_frame')
        m.child_frame_id = g('base_frame')
        m.pose.pose.position.x = self.pose[0]
        m.pose.pose.position.y = self.pose[1]
        m.pose.pose.orientation.z = math.sin(self.pose[2] / 2)
        m.pose.pose.orientation.w = math.cos(self.pose[2] / 2)
        m.pose.pose.orientation.x = m.pose.pose.orientation.y = 0.0
        m.twist.twist.angular.z = wz
        self.pub_odom.publish(m)
        if self.tf:
            t = TransformStamped()
            t.header = m.header
            t.child_frame_id = m.child_frame_id
            p = m.pose.pose.position
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p.x, p.y, 0.0
            t.transform.rotation = m.pose.pose.orientation
            self.tf.sendTransform(t)
        self._pub_rodas(m.twist.twist)

    # ------------------------------------------------------------ saidas
    def _pub_autonomia(self):
        self.pub_aut.publish(Bool(data=self.armado))

    def _laco(self):
        agora = self.get_clock().now()
        msg, t = self.cmd_auto if self.armado else self.cmd_man
        wd = self.get_parameter('watchdog_s').value
        if t is None or (agora - t).nanoseconds * 1e-9 > wd:
            msg = Twist()
        out = Twist()
        out.linear.x = msg.linear.x
        out.linear.y = msg.linear.y
        out.angular.z = msg.angular.z * self.get_parameter('fator_giro').value
        self.pub_gz_cmd.publish(out)
        trim = self.get_parameter('servo_trim_deg').value
        self.pub_gz_pan.publish(Float64(data=math.radians(self.servo_deg + trim)))

    def _pub_servo_state(self):
        self.pub_servo.publish(Float32(data=float(self.servo_deg)))

    def _lento(self):
        self.pub_bat.publish(Float32(data=float(self.get_parameter('bateria_v').value)))
        self.pub_estop.publish(String(data=''))
        self.pub_speed.publish(String(data=str(self.get_parameter('perfil').value)))
        self._pub_autonomia()

    def _pub_rodas(self, tw):
        """Velocidade das 4 rodas (FL, FR, RL, RR) em m/s na borda da roda."""
        # Mesmos nomes do motor_serial_node real (WHEEL_NAMES).
        nomes = ['wheel_fl', 'wheel_fr', 'wheel_rl', 'wheel_rr']
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = nomes
        m = self.rodas_js
        if self.get_parameter('rodas_do_gazebo').value and m is not None and m.velocity:
            r = self.get_parameter('wheel_radius').value
            idx = {n: i for i, n in enumerate(m.name)}
            v = []
            for j in ('wheel_fl_joint', 'wheel_fr_joint', 'wheel_rl_joint', 'wheel_rr_joint'):
                v.append(float(m.velocity[idx[j]]) * r if j in idx and idx[j] < len(m.velocity) else 0.0)
            js.velocity = v
        else:
            k = self.get_parameter('half_l').value + self.get_parameter('half_w').value
            vx, vy, wz = tw.linear.x, tw.linear.y, tw.angular.z
            js.velocity = [vx - vy - k * wz, vx + vy + k * wz, vx + vy - k * wz, vx - vy + k * wz]
        self.pub_wheels.publish(js)


def main():
    rclpy.init()
    n = SimBridge()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
