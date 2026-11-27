#!/usr/bin/env python3
"""Ponte serial ROS 2 <-> ESP32 e arbitro entre teleoperacao e autonomia.

O PROTOCOLO SERIAL NAO FOI ALTERADO. Este no fala exatamente o que
SerialProtocol.cpp entende e le exatamente o que main.cpp imprime:

  Pi -> ESP32   TWIST,vx,vy,wz | SERVO,ang | STOP | CONTROL_STATE,0|1
                SET_PID,kp,ki,kd | SAVE_SETTINGS | STATUS
                BEEP,ms (do topico /buzzer: buzina do joystick, alarme)
  ESP32 -> Pi   ENC,4x | ODOM,6x | WHEEL,4x | TARGET,4x | PWM,4x
                IMU,6x | SERVO_STATE,1x | BATT,1x | READY,... |
                STATUS,... | MENU,CONTROL_TOGGLE

Mudancas em relacao a versao anterior, todas do lado do Pi:

1. Leitura por buffer de bytes em vez de readline() com timeout=0.
   Com timeout zero o readline() do pyserial retorna o que estiver no
   buffer do SO mesmo sem ter chegado o '\\n', o que partia linhas de
   telemetria ao meio -- era a origem dos avisos "Telemetria invalida".
   Agora os bytes sao acumulados e so linhas completas sao processadas.

2. Arbitragem explicita de autoridade. /controle/enable e COMANDO
   (qualquer um pode publicar, inclusive o teclado). /autonomy/state e
   ESTADO, publicado so por este no, que e quem tambem recebe o toggle do
   menu fisico do ESP32. Isso acaba com o no publicando e assinando o
   mesmo topico, que era o arranjo anterior.

3. Watchdog por fonte. Cada modo tem sua propria idade de comando; um
   /cmd_vel_auto velho nao mantem o robo andando so porque a teleoperacao
   esta ativa em outro topico (e vice-versa).

4. TARGET e PWM, que o firmware ja enviava e ninguem lia, viram topicos.
   Sao o que permite ver no rosbag se um PWM saturou ou se uma roda nao
   alcancou o alvo -- diagnostico que antes so existia no OLED.
"""

from __future__ import annotations

import math
import threading
import time

import rclpy
import serial
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
)
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, Float32, Int32MultiArray, String, UInt16
from tf2_ros import TransformBroadcaster

WHEEL_NAMES = ['wheel_fl', 'wheel_fr', 'wheel_rl', 'wheel_rr']


def control_qos(depth: int = 10) -> QoSProfile:
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
    )


def yaw_to_quaternion(yaw: float):
    return 0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)


class MotorSerialNode(Node):
    def __init__(self) -> None:
        super().__init__('motor_serial_node')

        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('serial_crc', True)
        # Segundos apos o inicio do no em que um pedido de
        # desligamento e IGNORADO. Protege contra ciclo de boot.
        self.declare_parameter('shutdown_grace', 60.0)
        self.declare_parameter('manual_cmd_topic', '/cmd_vel')
        self.declare_parameter('auto_cmd_topic', '/cmd_vel_auto')
        self.declare_parameter('enable_command_topic', '/controle/enable')
        self.declare_parameter('autonomy_state_topic', '/autonomy/state')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('publish_tf', True)
        # Limites finais, aplicados depois de qualquer controlador. O
        # firmware satura de novo por roda; esta e a primeira barreira.
        self.declare_parameter('max_vx', 0.45)
        self.declare_parameter('max_vy', 0.45)
        self.declare_parameter('max_wz', 2.5)
        # OFFSET DO SUPORTE. O suporte da camera superior nao aponta
        # exatamente ao longo do eixo do robo. Fica aqui, junto com a
        # inversao de sinal, porque esta e a UNICA fronteira entre a
        # convencao ROS e o hardware -- todo o resto do sistema
        # (HeadRequest, head_servo_node, line_controller) raciocina em
        # angulo verdadeiro, com 0 = reto a frente.
        # MEDIDO (10/09/2026) varrendo o pan e comparando a leitura da
        # camera superior com a da inferior: discordam -3.65mm por grau,
        # linear, cruzando zero em pan = -3.03 graus.
        self.declare_parameter('servo_offset_deg', -3.0)
        self.declare_parameter('min_servo_angle', -90.0)
        self.declare_parameter('max_servo_angle', 90.0)
        self.declare_parameter('cmd_timeout', 0.30)
        # Taxa de leitura da serial. O firmware manda telemetria a cada
        # 200ms (TELEMETRY_MS); checar o buffer bem mais rapido que isso
        # so gasta CPU -- medido no robo real: a 200Hz (5ms) este no
        # sozinho consumia ~40% de uma CPU do Pi e derrubava o FPS das
        # cameras por contencao de escalonamento. 50Hz (20ms) ainda da
        # folga de sobra (10x a taxa real de chegada de dados) por uma
        # fracao do custo.
        self.declare_parameter('serial_read_rate', 50.0)
        self.declare_parameter('twist_rate', 50.0)
        self.declare_parameter('state_rate', 5.0)
        self.declare_parameter('start_autonomy_enabled', False)

        self.max_vx = float(self.get_parameter('max_vx').value)
        self.max_vy = float(self.get_parameter('max_vy').value)
        self.max_wz = float(self.get_parameter('max_wz').value)
        self.servo_offset = float(
            self.get_parameter('servo_offset_deg').value
        )
        self.min_servo = float(self.get_parameter('min_servo_angle').value)
        self.max_servo = float(self.get_parameter('max_servo_angle').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.imu_frame = str(self.get_parameter('imu_frame').value)

        self._lock = threading.Lock()
        self._rx = bytearray()
        self._manual = (0.0, 0.0, 0.0)
        self._manual_time: float | None = None
        self._auto = (0.0, 0.0, 0.0)
        self._auto_time: float | None = None
        self._autonomy = bool(
            self.get_parameter('start_autonomy_enabled').value
        )
        self._last_servo = 0.0
        self._battery = 0.0
        self._last_telemetry: float | None = None
        self._bad_lines = 0

        # --- publicadores -------------------------------------------
        self.autonomy_pub = self.create_publisher(
            Bool, str(self.get_parameter('autonomy_state_topic').value),
            control_qos(),
        )
        self.encoder_pub = self.create_publisher(
            Int32MultiArray, '/wheel_encoder_ticks', control_qos()
        )
        self.wheel_pub = self.create_publisher(
            JointState, '/wheel_states', control_qos()
        )
        self.wheel_target_pub = self.create_publisher(
            JointState, '/wheel_targets', control_qos()
        )
        self.wheel_pwm_pub = self.create_publisher(
            Int32MultiArray, '/wheel_pwm', control_qos()
        )
        self.imu_pub = self.create_publisher(
            Imu, '/imu/data_raw', control_qos()
        )
        self.odom_pub = self.create_publisher(
            Odometry, '/odom', control_qos()
        )
        # Patinagem MEDIDA: wz dos encoders menos wz do giroscopio. Num
        # mecanum os roletes patinam por projeto, e ate agora nao havia
        # como separar "patinou" de "o motor nao entregou" -- as duas
        # coisas aparecem igual na odometria de roda. Agora aparecem
        # separadas, e isso alimenta direto a analise de corrida.
        self.slip_pub = self.create_publisher(
            Float32, '/wheel_slip', control_qos()
        )
        # Ponte do menu do ESP32 para o gerente de modo. O firmware PEDE
        # (MENU,MODE,n) e o Pi CONFIRMA (MODE_STATE,n) -- assim o OLED
        # nunca anuncia um modo que o Pi nao esta executando de fato.
        self.mode_req_pub = self.create_publisher(
            String, '/robot/mode_request', control_qos()
        )
        # Perfil de velocidade escolhido no menu do ESP32 (vperfil na
        # linha SETTINGS). TRANSIENT_LOCAL: o mode_manager pode subir
        # depois deste no e ainda assim recebe o ultimo perfil.
        self.speed_req_pub = self.create_publisher(
            String, '/robot/speed_request',
            QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST, depth=1,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        # Estado da trava de emergencia do ESP32 ('' livre, 'MENU' pelo B1
        # longo, 'BATERIA' por bateria critica). TRANSIENT_LOCAL: quem
        # assinar depois (corrida.py, rqt) ve o estado atual.
        self.estop_pub = self.create_publisher(
            String, '/robot/estop',
            QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST, depth=1,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.servo_state_pub = self.create_publisher(
            Float32, '/servo/state', control_qos()
        )
        self.battery_pub = self.create_publisher(
            Float32, '/battery/voltage', control_qos()
        )
        self.tf_broadcaster = (
            TransformBroadcaster(self)
            if bool(self.get_parameter('publish_tf').value)
            else None
        )

        # --- assinaturas --------------------------------------------
        self.create_subscription(
            Twist, str(self.get_parameter('manual_cmd_topic').value),
            self._on_manual, control_qos(),
        )
        self.create_subscription(
            Twist, str(self.get_parameter('auto_cmd_topic').value),
            self._on_auto, control_qos(),
        )
        self.create_subscription(
            Bool, str(self.get_parameter('enable_command_topic').value),
            self._on_enable_command, control_qos(),
        )
        self.create_subscription(
            Float32, '/servo/command', self._on_servo_command, control_qos()
        )
        # Buzzer: ms ligado (10-10000). O firmware toca SEM bloquear o
        # controle (desde 29/09/2026). Quem usa: a buzina do joystick e o
        # alarme de SAFE_STOP do seguidor.
        self.create_subscription(
            UInt16, '/buzzer', self._on_buzzer, control_qos()
        )

        self._open_serial()
        # Registra no log as configuracoes que o ESP32 tem em vigor, sem
        # esperar um reboot dele.
        self._write('GET_SETTINGS\n')
        # E quem responde no I2C (IMU): o ESP32 imprime isso no boot dele,
        # mas o boot cai no reset_input_buffer de _open_serial.
        self._write('I2C_SCAN\n')

        twist_period = 1.0 / max(
            1.0, float(self.get_parameter('twist_rate').value)
        )
        state_period = 1.0 / max(
            1.0, float(self.get_parameter('state_rate').value)
        )
        read_period = 1.0 / max(
            1.0, float(self.get_parameter('serial_read_rate').value)
        )
        self.create_timer(read_period, self._read_serial)
        self.create_timer(twist_period, self._send_twist)
        self.create_timer(state_period, self._publish_autonomy_state)
        self.create_timer(2.0, self._health_check)

    # ------------------------------------------------------------------
    def _open_serial(self) -> None:
        port = str(self.get_parameter('port').value)
        baudrate = int(self.get_parameter('baudrate').value)
        self.serial_crc = bool(self.get_parameter('serial_crc').value)
        # Inicio do no, para a carencia de desligamento. TEM de ser aqui:
        # criado so no primeiro pedido, a carencia contava a partir DELE
        # -- um pedido legitimo horas depois do boot era ignorado ("no
        # ar ha 0s"), e dois disparos espurios separados por mais que a
        # carencia desligavam o Pi.
        self._t0_node = time.monotonic()
        self.shutdown_grace = float(
            self.get_parameter('shutdown_grace').value
        )
        try:
            self.ser = serial.Serial(
                port, baudrate, timeout=0.0, write_timeout=0.2
            )
        except serial.SerialException as error:
            self.get_logger().fatal(f'Nao foi possivel abrir {port}: {error}')
            raise
        # O ESP32-S3 reinicia ao abrir a porta CDC; esperar antes de
        # limpar evita processar o lixo do boot como telemetria.
        time.sleep(1.5)
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()
        self.get_logger().info(f'ESP32 conectado em {port} @ {baudrate}')
        # Info do host no OLED. 5 s basta: IP e hostname mudam raramente,
        # e so escreve na serial o que de fato mudou.
        self._info_cache: dict = {}
        # Slot 3 reservado ao andamento do pareamento do controle ate aqui
        # (monotonic); fora disso mostra a saude do Pi.
        self._info3_fixo_ate = 0.0
        self._pareando = False
        # Trava de emergencia do ESP32 ('' livre, 'MENU', 'BATERIA').
        self._estop = ''
        self._estop_publicado = False
        self.create_timer(5.0, self._envia_info)
        self._modo_atual = ''
        self.create_subscription(
            String, '/robot/mode', self._on_mode, control_qos()
        )
        # Alinha o firmware ao estado que este no considera verdadeiro.
        self._write(f'CONTROL_STATE,{int(self._autonomy)}\n')

    @staticmethod
    def _crc8(data: bytes) -> int:
        """CRC-8 poly 0x07, igual ao SerialProtocol::crc8 do firmware."""
        c = 0
        for byte in data:
            c ^= byte
            for _ in range(8):
                c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        return c

    def _write(self, line: str) -> bool:
        # CRC so no sentido Pi -> ESP32. Telemetria corrompida o parser
        # ja descarta (cabecalho desconhecido); COMANDO corrompido vira
        # velocidade errada num robo que anda -- ex.: um byte trocado em
        # "TWIST,0.15,0.00,0.30" da "3.30", giro 10x maior, aceito calado.
        # O firmware aceita linha sem sufixo, entao da para depurar na mao.
        corpo = line.rstrip('\n')
        if self.serial_crc and corpo:
            linha = f'{corpo}*{self._crc8(corpo.encode("ascii")):02X}\n'
        else:
            linha = line
        try:
            with self._lock:
                self.ser.write(linha.encode('ascii'))
            return True
        except (serial.SerialException, OSError) as error:
            self.get_logger().error(
                f'Falha ao escrever na serial: {error}', throttle_duration_sec=2.0
            )
            return False

    @staticmethod
    def _ip_local() -> str:
        """IP da interface que sai para a rede.

        O truque do socket UDP nao envia pacote nenhum: so pergunta ao
        sistema qual origem ele usaria para aquele destino. Resolve o
        caso de varias interfaces (wlan + eth + docker) sem depender de
        parsear a saida de comando externo.
        """
        import socket
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                sock.connect(('8.8.8.8', 1))
                return sock.getsockname()[0]
            finally:
                sock.close()
        except OSError:
            return 'sem rede'

    def _envia_info(self) -> None:
        """Empurra IP, hostname e estado para o OLED do ESP32.

        Serve para uma coisa bem concreta: descobrir o IP para abrir SSH
        sem monitor, sem teclado e sem caçar no roteador. O firmware nao
        interpreta o conteudo -- so guarda e desenha -- entao acrescentar
        informacao aqui nao exige firmware novo.
        """
        import socket
        ip = self._ip_local()
        if ip != self._info_cache.get(0):
            self._info_cache[0] = ip
            self._write(f'SET_INFO,0,{ip[:21]}\n')
        nome = socket.gethostname()
        if nome != self._info_cache.get(1):
            self._info_cache[1] = nome
            self._write(f'SET_INFO,1,{nome[:21]}\n')
        estado = 'autonomia ON' if self._autonomy else 'autonomia OFF'
        if estado != self._info_cache.get(2):
            self._info_cache[2] = estado
            self._write(f'SET_INFO,2,{estado}\n')
        # Saude da Raspberry: temperatura da CPU e carga (1 min). Com o Pi
        # fechado dentro do robo, e o jeito de ver aquecimento sem SSH.
        saude = self._saude_do_pi()
        if time.monotonic() < self._info3_fixo_ate:
            return
        if saude != self._info_cache.get(3):
            self._info_cache[3] = saude
            self._write(f'SET_INFO,3,{saude[:21]}\n')

    @staticmethod
    def _saude_do_pi() -> str:
        import os
        try:
            with open('/sys/class/thermal/thermal_zone0/temp') as fh:
                temp = int(fh.read().strip()) / 1000.0
            texto = f'CPU {temp:.0f}C'
        except (OSError, ValueError):
            texto = 'CPU ?C'
        try:
            texto += f' carga {os.getloadavg()[0]:.1f}'
        except OSError:
            pass
        return texto

    # Acoes do menu RASPBERRY do ESP32 (MENU,PI,n). Cada uma e UM comando
    # com argumentos fixos, liberado sem senha por scripts/robo-poweroff
    # (sudoers); sem a regra, o sudo -n falha e o log diz o que falta.
    ACOES_PI = {
        0: ('reiniciar a pilha ROS',
            ['sudo', '-n', '/usr/bin/systemctl', '--no-block', 'restart',
             'robo']),
        1: ('reiniciar a Raspberry', ['sudo', '-n', '/sbin/reboot']),
        2: ('desligar a Raspberry',
            ['sudo', '-n', '/sbin/shutdown', '-h', 'now']),
    }

    def _acao_do_pi(self, codigo: int) -> None:
        """Executa um pedido do menu RASPBERRY, com carencia de boot.

        REGISTRA SEMPRE. A carencia (shutdown_grace, 60 s) vale para as
        tres acoes: a primeira versao do desligamento pelo menu disparou
        sozinha e a causa nunca foi achada -- um pedido espurio logo
        depois de ligar criaria um ciclo de reinicios. Este log, com
        hora, e o instrumento para achar a causa se voltar a acontecer.
        """
        if codigo == self.PAREAR_CONTROLE:
            self._pede_pareamento()
            return
        acao = self.ACOES_PI.get(codigo)
        if acao is None:
            self.get_logger().error(f'Menu do ESP32: acao {codigo} desconhecida')
            return
        nome, comando = acao
        agora = time.monotonic()
        # Chega repetido (3x): um pedido por janela de 3 s.
        ultimo = getattr(self, '_ultimo_pedido_pi', None)
        if ultimo and ultimo[0] == codigo and agora - ultimo[1] < 3.0:
            return
        self._ultimo_pedido_pi = (codigo, agora)
        no_ar = agora - self._t0_node
        self.get_logger().warn(
            f'PEDIDO do menu do ESP32: {nome} (no ar ha {no_ar:.0f}s).'
        )
        if no_ar < self.shutdown_grace:
            self.get_logger().error(
                f'IGNORADO: o no esta no ar ha so {no_ar:.0f}s (carencia de '
                f'{self.shutdown_grace:.0f}s). Se este pedido nao foi seu, '
                'ha um disparo espurio -- e esta linha e a prova, com o '
                'horario.'
            )
            return
        # Para os motores ANTES: qualquer das tres leva segundos.
        self._set_autonomy(False, source=f'menu: {nome}')
        for _ in range(5):
            self._write('TWIST,0.0000,0.0000,0.0000\n')
        self._write('STOP\n')
        import subprocess
        try:
            r = subprocess.run(comando, capture_output=True, text=True,
                               timeout=10)
            if r.returncode != 0:
                self.get_logger().error(
                    f'FALHA ao {nome}: {(r.stderr or r.stdout).strip()!r}. '
                    'Falta a regra /etc/sudoers.d/robo-poweroff? Ver '
                    'OPERACAO.md, secao "Desligar e reiniciar pelo menu".'
                )
        except Exception as erro:  # noqa: BLE001 - so registra
            self.get_logger().error(f'FALHA ao {nome}: {erro}')

    # Menu RASPBERRY -> "Parear controle" (MENU,PI,3). Nao para os motores
    # nem tem carencia: so abre a janela de pareamento do Bluetooth (60 s)
    # e mostra o andamento no OLED (slot 3 da tela HOST e tela do pedido).
    PAREAR_CONTROLE = 3
    PAREAR_S = 60.0

    def _pede_pareamento(self) -> None:
        if self._pareando:
            return                      # o pedido chega 3x; ja esta pareando
        self._pareando = True
        self.get_logger().warn('PEDIDO do menu do ESP32: parear controle '
                               f'({self.PAREAR_S:.0f} s; SHARE + PS no controle)')
        threading.Thread(target=self._pareia, daemon=True).start()

    def _aviso_controle(self, texto: str) -> None:
        self.get_logger().info(f'Pareamento: {texto}')
        self._info_cache[3] = texto
        self._write(f'SET_INFO,3,{texto[:21]}\n')

    def _pareia(self) -> None:
        from robot_bringup.pareia_controle import pareia
        self._info3_fixo_ate = float('inf')
        try:
            pareia(self._aviso_controle, self.PAREAR_S)
        except Exception as erro:  # noqa: BLE001 - so registra
            self.get_logger().error(f'Pareamento: {erro!r}')
            self._aviso_controle('CTRL erro')
        finally:
            self._info3_fixo_ate = time.monotonic() + 20.0   # resultado na tela
            self._pareando = False

    def _parada_do_esp32(self, texto: str, erro: bool = False) -> None:
        """O ESP32 parou e TRAVOU os motores; o Pi para de pedir movimento.

        Desarma a autonomia e volta o modo para PARADO (o que tambem cala
        o joystick). As mensagens chegam repetidas (3x); as duas acoes
        sao idempotentes e o log e limitado.
        """
        self._set_autonomy(False, source='parada de emergencia do ESP32')
        msg = String()
        msg.data = 'PARADO'
        self.mode_req_pub.publish(msg)
        # DUAS chamadas distintas, e nao uma com gravidade variavel: o
        # rclpy guarda a gravidade de cada linha de log e lanca ValueError
        # se ela mudar ('Logger severity cannot be changed between
        # calls') -- um B1 longo seguido de bateria critica derrubava este
        # no justamente na parada por bateria (reproduzido em 26/09/2026).
        if erro:
            self.get_logger().error(
                f'{texto}: autonomia desarmada, modo -> PARADO.',
                throttle_duration_sec=2.0)
        else:
            self.get_logger().warn(
                f'{texto}: autonomia desarmada, modo -> PARADO.',
                throttle_duration_sec=2.0)

    def _atualiza_estop(self, motivo: str) -> None:
        """Publica e registra a trava do ESP32 so quando ela muda."""
        if motivo == self._estop and self._estop_publicado:
            return
        mudou = self._estop_publicado and motivo != self._estop
        self._estop = motivo
        self._estop_publicado = True
        msg = String()
        msg.data = motivo
        self.estop_pub.publish(msg)
        if mudou or motivo:
            self.get_logger().warn(
                'ESP32: trava de emergencia '
                + (f'ATIVA ({motivo})' if motivo else 'LIBERADA'))

    def _repassa_perfil(self, linha: str) -> None:
        """Publica o perfil de velocidade (vperfil) para o mode_manager."""
        campos = dict(
            item.split('=', 1) for item in linha.split(',')[1:] if '=' in item
        )
        nome = {'0': 'SUAVE', '1': 'MEDIA', '2': 'RAPIDA'}.get(
            campos.get('vperfil', '')
        )
        if nome is None:
            return   # firmware sem perfil: fica o que o YAML definiu
        msg = String()
        msg.data = nome
        self.speed_req_pub.publish(msg)

    def _on_mode(self, msg: String) -> None:
        """Confirma no OLED o modo que o Pi esta de fato executando."""
        if msg.data == self._modo_atual:
            return
        self._modo_atual = msg.data
        codigo = {'PARADO': 0, 'SEGUIDOR': 1, 'RC': 2}.get(msg.data)
        if codigo is not None:
            self._write(f'MODE_STATE,{codigo}\n')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------
    def _clamp_twist(self, msg: Twist):
        # NaN/inf viram PARADA. max(-l, min(l, nan)) devolve +l -- um
        # comando NaN saia daqui como velocidade maxima.
        valores = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not all(math.isfinite(v) for v in valores):
            self.get_logger().error(
                f'Twist nao finito {valores}; enviando parada.',
                throttle_duration_sec=1.0,
            )
            return (0.0, 0.0, 0.0)
        return (
            max(-self.max_vx, min(self.max_vx, msg.linear.x)),
            max(-self.max_vy, min(self.max_vy, msg.linear.y)),
            max(-self.max_wz, min(self.max_wz, msg.angular.z)),
        )

    def _on_manual(self, msg: Twist) -> None:
        self._manual = self._clamp_twist(msg)
        self._manual_time = self._now()

    def _on_auto(self, msg: Twist) -> None:
        self._auto = self._clamp_twist(msg)
        self._auto_time = self._now()

    def _on_enable_command(self, msg: Bool) -> None:
        self._set_autonomy(bool(msg.data), source='topico')

    def _set_autonomy(self, enabled: bool, source: str) -> None:
        if enabled == self._autonomy:
            return
        if enabled and self._estop:
            # O ESP32 esta travado: arma aqui, mas avisa. Rearme solta a
            # trava do B1; a de BATERIA so sai com a tensao de volta.
            self.get_logger().warn(
                f'Armando com o ESP32 TRAVADO ({self._estop}). '
                + ('Por bateria o rearme e recusado ate a tensao voltar: '
                   'o robo NAO vai andar.' if self._estop == 'BATERIA'
                   else 'O rearme solta a trava do B1.'))
        self._autonomy = enabled
        # Ao trocar de modo, o comando da fonte que sai e descartado na
        # hora: nenhum valor antigo pode sobreviver a troca.
        self._auto = (0.0, 0.0, 0.0)
        self._auto_time = None
        self._manual = (0.0, 0.0, 0.0)
        self._manual_time = None
        self._write('TWIST,0.0000,0.0000,0.0000\n')
        self._write(f'CONTROL_STATE,{int(enabled)}\n')
        self._publish_autonomy_state()
        self.get_logger().warn(
            f'Autonomia {"HABILITADA" if enabled else "DESABILITADA"} ({source})'
        )

    def _publish_autonomy_state(self) -> None:
        message = Bool()
        message.data = self._autonomy
        self.autonomy_pub.publish(message)

    def _on_buzzer(self, msg: UInt16) -> None:
        ms = max(10, min(10000, int(msg.data)))
        self._write(f'BEEP,{ms}\n')

    def _on_servo_command(self, msg: Float32) -> None:
        angle = max(self.min_servo, min(self.max_servo, float(msg.data)))
        self._last_servo = angle
        # MEDIDO NO ROBO: o servo fisico gira para a ESQUERDA quando se
        # manda +angulo, invertido em relacao a convencao ROS do resto
        # do sistema (+ = direita, documentada em HeadRequest.msg). O
        # ajuste fica isolado aqui, na unica fronteira entre ROS e o
        # protocolo fisico -- ninguem mais no sistema (HeadRequest,
        # head_servo_node, line_controller) precisa saber disso.
        # Offset do suporte somado no angulo VERDADEIRO, antes da
        # inversao -- assim os dois ajustes ficam na mesma fronteira.
        physical_angle = -(angle + self.servo_offset)
        self._write(f'SERVO,{physical_angle:.2f}\n')

    def _send_twist(self) -> None:
        if self._autonomy:
            twist, stamp = self._auto, self._auto_time
        else:
            twist, stamp = self._manual, self._manual_time

        if stamp is None or (self._now() - stamp) > self.cmd_timeout:
            # Watchdog do Pi. O firmware tem o seu (CMD_TIMEOUT_MS = 200ms),
            # mas ele so dispara se a serial parar por completo. Este aqui
            # pega o caso de o no controlador morrer com a serial viva.
            twist = (0.0, 0.0, 0.0)

        vx, vy, wz = twist
        self._write(f'TWIST,{vx:.4f},{vy:.4f},{wz:.4f}\n')

    # ------------------------------------------------------------------
    def _read_serial(self) -> None:
        try:
            with self._lock:
                waiting = self.ser.in_waiting
                if waiting:
                    self._rx.extend(self.ser.read(waiting))
        except (serial.SerialException, OSError) as error:
            self.get_logger().error(
                f'Falha ao ler a serial: {error}', throttle_duration_sec=2.0
            )
            return

        # Só processa linhas completas. O resto fica no buffer para a
        # proxima chamada -- e isso que impede telemetria partida ao meio.
        while True:
            index = self._rx.find(b'\n')
            if index < 0:
                break
            raw = bytes(self._rx[:index])
            del self._rx[: index + 1]
            line = raw.decode('utf-8', errors='replace').strip()
            if line:
                self._process_line(line)

        if len(self._rx) > 4096:
            # Sem '\n' em 4 KB o fluxo esta corrompido; descartar e melhor
            # que crescer o buffer sem limite.
            self.get_logger().warn('Buffer serial sem terminador; descartando.')
            self._rx.clear()

    def _process_line(self, line: str) -> None:
        if line.startswith('READY'):
            self.get_logger().info(f'ESP32: {line}')
            # O ESP32 reiniciou: reenviar o estado, senao ele fica achando
            # que a autonomia e o modo estao no default dele. A trava de
            # emergencia mora na RAM dele, entao reiniciar a solta.
            self._write(f'CONTROL_STATE,{int(self._autonomy)}\n')
            codigo = {'PARADO': 0, 'SEGUIDOR': 1, 'RC': 2}.get(self._modo_atual)
            if codigo is not None:
                self._write(f'MODE_STATE,{codigo}\n')
            self._atualiza_estop('')
            # Os textos da tela HOST (IP, nome...) moram na RAM do ESP32 e
            # sumiram no reinicio; o cache daqui achava que ja tinham sido
            # mandados e nunca repetia -- o IP nao aparecia mais.
            self._info_cache.clear()
            self._envia_info()
            return
        if line.startswith('STATUS') or line.startswith('OK,'):
            self.get_logger().info(f'ESP32: {line}')
            return
        if line.startswith('I2C,'):
            # Quem responde no I2C do ESP32 (OLED 0x3C, IMU 0x68). Sai no
            # boot do ESP32; imu=ausente quer dizer odometria sem giroscopio.
            # Duas chamadas: o rclpy nao aceita a mesma linha de log com
            # gravidades diferentes (ver _parada_do_esp32).
            if 'imu=ok' in line:
                self.get_logger().info(f'ESP32: {line}')
            else:
                self.get_logger().error(f'ESP32: {line}')
            return
        if line.startswith('SETTINGS,'):
            # Configuracoes em vigor no ESP32 (NVS). O firmware manda no
            # boot, a pedido e depois de cada SALVAR -- entao este log
            # registra, com hora, qualquer ajuste feito pelo menu do OLED.
            self.get_logger().info(f'ESP32: {line}')
            self._repassa_perfil(line)
            return
        if line.startswith('ERROR') or line.startswith('ERR,'):
            self.get_logger().error(f'ESP32: {line}')
            return

        fields = line.split(',')
        head = fields[0]

        if len(fields) == 3 and fields[:2] == ['MENU', 'PI']:
            # Menu RASPBERRY: 0 reiniciar pilha, 1 reiniciar Pi, 2 desligar.
            try:
                self._acao_do_pi(int(fields[2]))
            except ValueError:
                pass
            return

        if len(fields) == 3 and fields[0] == 'MENU' and fields[1] == 'MODE':
            nome = {'0': 'PARADO', '1': 'SEGUIDOR', '2': 'RC'}.get(fields[2])
            if nome:
                msg = String()
                msg.data = nome
                self.mode_req_pub.publish(msg)
                self.get_logger().info(f'Menu do ESP32 pediu modo {nome}')
            return

        if fields == ['MENU', 'STOP']:
            # B1 longo no ESP32: parada de emergencia.
            self._parada_do_esp32(
                'PARADA DE EMERGENCIA pelo menu do ESP32 (B1 longo)'
            )
            return

        if head == 'BATT_CRIT':
            # Bateria critica sustentada: o ESP32 parou e travou; so
            # aceita rearme depois de a tensao voltar.
            tensao = fields[1] if len(fields) > 1 else '?'
            self._parada_do_esp32(
                f'BATERIA CRITICA ({tensao} V) -- troque ou carregue a bateria',
                erro=True,
            )
            return

        if head == 'ESTOP' and len(fields) == 2:
            # Estado da trava do ESP32: chega na transicao E a 5 Hz. So a
            # MUDANCA e publicada e registrada.
            self._atualiza_estop({'0': '', '3': 'MENU', '4': 'BATERIA'}.get(
                fields[1], fields[1]))
            return

        if fields == ['MENU', 'CONTROL_TOGGLE']:
            # O botao fisico do ESP32 e uma fonte legitima de comando.
            self._set_autonomy(not self._autonomy, source='menu do ESP32')
            return

        try:
            if head == 'BATT' and len(fields) == 2:
                self._battery = float(fields[1])
                self._publish_float(self.battery_pub, self._battery)
            elif head == 'SERVO_STATE' and len(fields) == 2:
                # Desfaz a mesma inversao no sentido contrario, para que
                # /servo/state volte a estar na convencao ROS (+ =
                # direita) igual ao que foi pedido em /servo/command.
                self._last_servo = -float(fields[1]) - self.servo_offset
                self._publish_float(self.servo_state_pub, self._last_servo)
            elif head == 'ENC' and len(fields) == 5:
                message = Int32MultiArray()
                message.data = [int(v) for v in fields[1:]]
                self.encoder_pub.publish(message)
            elif head == 'PWM' and len(fields) == 5:
                message = Int32MultiArray()
                message.data = [int(v) for v in fields[1:]]
                self.wheel_pwm_pub.publish(message)
            elif head == 'WHEEL' and len(fields) == 5:
                self._publish_wheels(
                    self.wheel_pub, [float(v) for v in fields[1:]]
                )
            elif head == 'TARGET' and len(fields) == 5:
                self._publish_wheels(
                    self.wheel_target_pub, [float(v) for v in fields[1:]]
                )
            elif head == 'SLIP' and len(fields) == 4:
                self._publish_float(self.slip_pub, float(fields[3]))
            elif head == 'IMU' and len(fields) in (7, 8):
                self._publish_imu([float(v) for v in fields[1:]])
            elif head == 'ODOM' and len(fields) == 7:
                self._publish_odom([float(v) for v in fields[1:]])
            else:
                return
            self._last_telemetry = self._now()
        except ValueError:
            self._bad_lines += 1
            self.get_logger().warn(
                f'Telemetria invalida: {line!r}', throttle_duration_sec=5.0
            )

    # ------------------------------------------------------------------
    def _publish_float(self, publisher, value: float) -> None:
        message = Float32()
        message.data = float(value)
        publisher.publish(message)

    def _publish_wheels(self, publisher, velocities) -> None:
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = WHEEL_NAMES
        message.velocity = [float(v) for v in velocities]
        publisher.publish(message)

    def _publish_imu(self, values) -> None:
        """Telemetria do MPU6050 -> sensor_msgs/Imu no frame do ROBO.

        O firmware manda os seis eixos CRUS do chip mais, no setimo
        campo, o yawRate ja no eixo certo e sem vies. A placa deste robo
        esta em pe, com o chip apontando para a frente, entao o eixo
        vertical e o X do chip -- publicar gz cru em angular_velocity.z
        seria mentira: em ROS (REP-103) z e o eixo vertical e .z E a
        taxa de guinada. Por isso o yawRate vai para .z.

        Aceita 6 valores tambem, para nao quebrar com firmware antigo.
        """
        if len(values) >= 7:
            ax, ay, az, gx, gy, gz, yaw_rate = values[:7]
        else:
            ax, ay, az, gx, gy, gz = values[:6]
            yaw_rate = gz
        message = Imu()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.imu_frame
        # O MPU6050 nao entrega orientacao absoluta aqui: -1 na primeira
        # covariancia e a forma padrao de dizer "sem orientacao".
        message.orientation_covariance[0] = -1.0
        message.angular_velocity.x = gx
        message.angular_velocity.y = gy
        message.angular_velocity.z = yaw_rate
        message.linear_acceleration.x = ax
        message.linear_acceleration.y = ay
        message.linear_acceleration.z = az
        message.angular_velocity_covariance = [
            0.02, 0.0, 0.0, 0.0, 0.02, 0.0, 0.0, 0.0, 0.02,
        ]
        message.linear_acceleration_covariance = [
            0.25, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.25,
        ]
        self.imu_pub.publish(message)

    def _publish_odom(self, values) -> None:
        x, y, yaw, vx, vy, wz = values
        stamp = self.get_clock().now().to_msg()
        qx, qy, qz, qw = yaw_to_quaternion(yaw)

        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = self.odom_frame
        message.child_frame_id = self.base_frame
        message.pose.pose.position.x = x
        message.pose.pose.position.y = y
        message.pose.pose.orientation.x = qx
        message.pose.pose.orientation.y = qy
        message.pose.pose.orientation.z = qz
        message.pose.pose.orientation.w = qw
        message.twist.twist.linear.x = vx
        message.twist.twist.linear.y = vy
        message.twist.twist.angular.z = wz
        message.pose.covariance = [
            0.03, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.03, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 99999.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 99999.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 99999.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.08,
        ]
        message.twist.covariance = [
            0.10, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.10, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 99999.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 99999.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 99999.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.20,
        ]
        self.odom_pub.publish(message)

        if self.tf_broadcaster is not None:
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = self.odom_frame
            transform.child_frame_id = self.base_frame
            transform.transform.translation.x = x
            transform.transform.translation.y = y
            transform.transform.rotation.x = qx
            transform.transform.rotation.y = qy
            transform.transform.rotation.z = qz
            transform.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(transform)

    # ------------------------------------------------------------------
    def _health_check(self) -> None:
        if self._last_telemetry is None:
            self.get_logger().warn(
                'Nenhuma telemetria do ESP32 ainda. Porta, baudrate ou firmware?',
                throttle_duration_sec=10.0,
            )
            return
        age = self._now() - self._last_telemetry
        if age > 1.0:
            self.get_logger().error(
                f'Telemetria do ESP32 parada ha {age:.1f}s. '
                'O firmware para os motores sozinho em 200 ms.',
                throttle_duration_sec=5.0,
            )

    def shutdown(self) -> None:
        try:
            self._write('TWIST,0.0000,0.0000,0.0000\n')
            self._write('STOP\n')
            time.sleep(0.05)
            with self._lock:
                if self.ser.is_open:
                    self.ser.close()
        except Exception:  # noqa: BLE001 - encerramento nao pode falhar
            pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MotorSerialNode()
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
