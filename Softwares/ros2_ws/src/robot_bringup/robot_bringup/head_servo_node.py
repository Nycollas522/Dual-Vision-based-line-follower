#!/usr/bin/env python3
"""Politica de apontamento da camera superior.

UNICO publicador de /servo/command. Existe para que a seguranca do servo
(limite de angulo, limite de taxa, retorno a centro, watchdog) fique num
lugar so, e para que o loop rapido de direcao nunca dispute esse comando
com outro no.

Quem quer mover a cabeca publica um line_msgs/HeadRequest em /head/request.
Este no decide se e possivel e com que velocidade -- um pedido de varredura
nunca vira um salto de servo, porque o salto sacode a imagem e derruba a
deteccao no frame seguinte.

Regras de seguranca aplicadas aqui, sempre, independentemente do pedido:
  - angulo saturado em +/- max_angle_deg;
  - taxa saturada em max_rate_deg_s (e mais devagar ainda no seguimento);
  - sem pedido por request_timeout -> volta a centro;
  - autonomia desligada -> volta a centro e ignora pedidos;
  - so envia comando quando o alvo mudou de verdade, para nao saturar a
    serial com trafego redundante a 20 Hz.

MODE_TRACK: a cabeca rastreia a linha na camera superior por conta
propria (assina /line_front/detection direto, nao passa pelo controle
do corpo). E um servovisual classico: a TAXA de giro do pan e
proporcional ao erro lateral da imagem, integrada a cada ciclo -- nao um
angulo calculado direto. Sem deteccao fresca e confiavel, cai para o
mesmo comportamento de centralizar do MODE_CENTER.

O erro rastreado NAO e o lateral_error cru. Esse campo vem da banda mais
proxima do detector (line_geometry: xs[nearest]), a ~24 cm do robo, e
zera-lo aponta a cabeca para a tangente LOCAL da linha: a camera fica
paralela a pista em vez de olhar para onde ela vai. Numa curva isso
trava a cabeca no trecho reto perto do robo enquanto o vertice sai do
quadro -- que e o modo de falha observado na pista. Entao o erro e
extrapolado ate head_preview_distance_m usando o heading e a curvatura
que o proprio detector ja publica e valida:

    x(D) = lateral + tan(heading)*(D - d0) + curvatura*(D - d0)^2 / 2

Se heading ou curvatura vierem invalidos, os termos correspondentes
somem e o comportamento degrada para o de antes -- nunca para algo pior.
"""

from __future__ import annotations

from line_msgs.msg import HeadRequest, LineDetection

from rcl_interfaces.msg import SetParametersResult

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from robot_bringup.head_servo_logic import HeadServoConfig, HeadServoLogic
from std_msgs.msg import Bool, Float32, String


def control_qos(depth: int = 10) -> QoSProfile:
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
    )


class HeadServoNode(Node):
    def __init__(self) -> None:
        super().__init__('head_servo_node')

        # Limite mecanico/util do pan. O firmware ja satura em +/-90, mas
        # varrer ate o limite mecanico bate no batente e nao ajuda: a
        # linha nunca esta a 90 graus do eixo do robo.
        self.declare_parameter('max_angle_deg', 60.0)
        self.declare_parameter('max_rate_deg_s', 60.0)
        # Taxa reduzida enquanto a cabeca so precisa voltar/ficar no centro,
        # para nao introduzir vibracao no seguimento normal.
        self.declare_parameter('center_rate_deg_s', 25.0)
        self.declare_parameter('scan_amplitude_deg', 35.0)
        self.declare_parameter('scan_rate_deg_s', 40.0)
        self.declare_parameter('center_deadband_deg', 0.6)
        self.declare_parameter('request_timeout', 0.5)
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('autonomy_state_topic', '/autonomy/state')
        # MODE_TRACK: servovisual pan-only. A TAXA de giro (graus/s) e
        # proporcional ao erro lateral (metros) da camera superior --
        # converge sozinho, sem precisar calcular um angulo alvo direto.
        self.declare_parameter('track_gain_deg_s_per_m', 300.0)
        self.declare_parameter('track_confidence_min', 0.40)
        self.declare_parameter('track_timeout', 0.40)
        # Filtro passa-baixa (exponencial) no erro antes de virar taxa.
        # Sem isso, o ruido de frame a frame do ajuste de bandas vira
        # movimento em passos no servo (medido no robo: perceptivelmente
        # nao-liso). alpha=1.0 desliga o filtro (raw, sem suavizacao).
        self.declare_parameter('track_filter_alpha', 0.35)
        # Distancia (m, a frente do robo) para onde a cabeca mira. A
        # frontal ve de depth_near=0.205 ate depth_far=0.545, mas com
        # roi_top=0.45 so a parte de baixo entra: 0.205..0.358. Miramos
        # na ponta distante do que ela REALMENTE mede. 0.0 desliga a
        # extrapolacao e volta a mirar na banda mais proxima.
        self.declare_parameter('head_preview_distance_m', 0.34)
        # Vazamento do integrador visual (s). _tracked_angle e integral
        # pura: so o clamp de max_angle_deg o limita, e 45 graus e muito
        # permissivo. Na SAIDA da curva isso trava a cabeca no angulo que
        # ela tinha DENTRO da curva, e como esse angulo realimenta a
        # direcao do corpo (servo_bearing_gain em line_controller), corpo
        # e cabeca se prendem num laco. O vazamento garante que a parte
        # visual precise ser sustentada por erro real para persistir.
        # Constante longa: nao atrapalha o rastreio normal, so impede que
        # um desvio velho fique de pe sozinho. 0.0 desliga o vazamento.
        self.declare_parameter('track_leak_tau', 2.0)
        self.declare_parameter('track_hold_tau', 1.5)
        # Guarda: tan() explode perto de 90 graus. Alem disso um heading
        # tao grande e quase sempre deteccao ruim, nao pista real.
        self.declare_parameter('head_preview_max_heading_deg', 50.0)

        get = self.get_parameter
        # A politica mora em head_servo_logic (sem ROS), para o simulador
        # de mesa rodar exatamente a mesma logica. Este no so traduz
        # mensagens em chamadas e publica o resultado.
        self.logic = HeadServoLogic(HeadServoConfig(
            max_angle_deg=float(get('max_angle_deg').value),
            max_rate_deg_s=float(get('max_rate_deg_s').value),
            center_rate_deg_s=float(get('center_rate_deg_s').value),
            scan_amplitude_deg=float(get('scan_amplitude_deg').value),
            scan_rate_deg_s=float(get('scan_rate_deg_s').value),
            center_deadband_deg=float(get('center_deadband_deg').value),
            request_timeout=float(get('request_timeout').value),
            rate_hz=float(get('rate_hz').value),
            track_gain_deg_s_per_m=float(get('track_gain_deg_s_per_m').value),
            track_confidence_min=float(get('track_confidence_min').value),
            track_timeout=float(get('track_timeout').value),
            track_filter_alpha=float(get('track_filter_alpha').value),
            head_preview_distance_m=float(
                get('head_preview_distance_m').value
            ),
            track_leak_tau=float(get('track_leak_tau').value),
            track_hold_tau=float(get('track_hold_tau').value),
            head_preview_max_heading_deg=float(
                get('head_preview_max_heading_deg').value
            ),
        ))

        self.command_pub = self.create_publisher(
            Float32, '/servo/command', control_qos()
        )
        self.create_subscription(
            HeadRequest, '/head/request', self._on_request, control_qos()
        )
        self.create_subscription(
            Float32, '/servo/state', self._on_state, control_qos()
        )
        self.create_subscription(
            LineDetection, '/line_front/detection', self._on_front,
            control_qos(),
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter('autonomy_state_topic').value),
            self._on_autonomy,
            control_qos(),
        )
        self.create_subscription(
            Bool, '/controle/enable', self._on_autonomy, control_qos()
        )
        self.create_subscription(
            String, '/robot/mode', self._on_mode, control_qos()
        )

        self.create_timer(self.logic.period, self._tick)

        self._measured = 0.0
        self.add_on_set_parameters_callback(self._on_parameters)

        # Garante que o servo comeca em posicao conhecida, mesmo que o
        # ESP32 tenha sido reiniciado sem o Pi saber.
        self._send(0.0, force=True)
        self.get_logger().info(
            f'Cabeca: +/-{self.logic.max_angle:.0f} graus, '
            f'{self.logic.max_rate:.0f} graus/s, '
            f'varredura {self.logic.scan_amplitude:.0f} graus'
        )

    # ------------------------------------------------------------------
    def _on_parameters(self, parameters) -> SetParametersResult:
        """Aplica ajuste ao vivo dos ganhos/limites de ajuste fino.

        rate_hz fica de fora: muda o periodo do timer, que so e criado
        uma vez no __init__ -- mudar isso ao vivo exigiria destruir e
        recriar o timer, e nao vale a complexidade extra so por isso.
        Mude rate_hz no YAML e reinicie o no quando precisar ajustar.
        """
        floats = {
            'max_angle_deg': 'max_angle',
            'max_rate_deg_s': 'max_rate',
            'center_rate_deg_s': 'center_rate',
            'scan_amplitude_deg': 'scan_amplitude',
            'scan_rate_deg_s': 'scan_rate',
            'center_deadband_deg': 'deadband',
            'request_timeout': 'request_timeout',
            'track_gain_deg_s_per_m': 'track_gain',
            'track_confidence_min': 'track_confidence_min',
            'track_timeout': 'track_timeout',
            'track_filter_alpha': 'track_filter_alpha',
            'head_preview_distance_m': 'preview_distance',
            'track_leak_tau': 'track_leak_tau',
            'track_hold_tau': 'track_hold_tau',
        }
        for parameter in parameters:
            if parameter.name not in floats:
                continue
            if parameter.value < 0:
                return SetParametersResult(
                    successful=False,
                    reason=f'{parameter.name} nao pode ser negativo',
                )
        for parameter in parameters:
            attr = floats.get(parameter.name)
            if attr is not None:
                setattr(self.logic, attr, float(parameter.value))
        return SetParametersResult(successful=True)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_request(self, msg: HeadRequest) -> None:
        self.logic.on_request(msg.mode, float(msg.angle_deg), self._now())

    def _on_state(self, msg: Float32) -> None:
        # Ja chega em angulo VERDADEIRO: o offset do suporte e a
        # inversao de sinal moram os dois no motor_serial_node, a unica
        # fronteira com o hardware.
        self._measured = float(msg.data)

    def _on_front(self, msg: LineDetection) -> None:
        self.logic.on_front(msg, self._now())

    # Mantidos como atributos da classe: os testes exercitam as leis
    # puras por aqui (test_head_servo.py).
    _erro_de_mira = HeadServoLogic._erro_de_mira
    _clamp = HeadServoLogic._clamp

    def _on_mode(self, msg: String) -> None:
        self.logic.on_mode(msg.data)

    def _on_autonomy(self, msg: Bool) -> None:
        self.logic.on_autonomy(bool(msg.data))

    # ------------------------------------------------------------------
    def _tick(self) -> None:
        self._send(self.logic.tick(self._now()))

    def _send(self, angle: float, force: bool = False) -> None:
        angle = self.logic.filtra_envio(angle, force)
        if angle is None:
            return
        message = Float32()
        message.data = float(angle)
        self.command_pub.publish(message)

    def shutdown(self) -> None:
        try:
            self._send(0.0, force=True)
        except Exception:  # noqa: BLE001 - contexto pode ja estar fechado
            pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = HeadServoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
