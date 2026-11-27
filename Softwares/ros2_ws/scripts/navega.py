#!/usr/bin/env python3
"""Navegacao por mapa: o robo descobre onde esta e vai ate um ponto.

    python3 scripts/navega.py B                    # vai ate o ponto B do mapa bairro
    python3 scripts/navega.py A B D                # A, para 3 s, B, para, D
    python3 scripts/navega.py B --mapa bairro --tempo 240
    python3 scripts/navega.py B --sim              # gemeo (dominio 42, relogio da simulacao)
    python3 scripts/navega.py --mapa vila --sim    # sem ponto: destino por CLIQUE no RViz

O robo continua seguindo a linha; este script so decide o que ele faz em
cada juncao (crossing_policy do seguidor) e quando parar:

  1. liga a faixa atravessada nas duas cameras (crossing_enabled; a
     superior freia antes da juncao, crossing_brake) e as marcas na
     superior, poe em SEGUIDOR e ARMA (o robo anda);
  2. sem saber onde esta, segue reto (direita onde reto pode nao existir)
     ate ler uma marca (quadrados coloridos ao lado da linha) -- a marca
     diz o trecho e o sentido. Ou: "2D Pose Estimate" no RViz em cima do
     trecho, apontando para onde o robo anda -- ja parte localizado. Ate
     se localizar, o robo aparece onde parou no ultimo navega.py
     (~/ros2_ws/mapas/ultima_pose_<mapa>.yaml), nao onde a odometria esta;
  3. planeja o menor caminho ate o ponto e, antes de cada juncao, escolhe
     reto / esquerda / direita;
  4. a cada juncao vista pela inferior (X ou T; quina nao conta) avanca no
     plano; cada marca nova confere a posicao (ou relocaliza e replaneja);
  5. no ponto: para, apita; havendo outro ponto, segue para ele depois de
     --pausa s. Sem ponto na linha de comando, espera um clique no RViz
     ("2D Goal Pose", em cima de um trecho) e vai ate ele; para e espera o
     proximo. Ctrl-C desarma e volta a PARADO.

Grava os eventos em ~/ros2_ws/logs/navega_AAAAMMDD_HHMMSS.txt (com --sim,
mais a verdade de chao em cada evento).

Mapa, marcas e pontos: config/mapa_<nome>.yaml do robot_bringup, ou o
~/ros2_ws/mapas/mapa_<nome>.yaml que o mapeia.py gravou, ou um caminho.
RViz: ros2 launch migo_gemeo monitor.launch.py real:=false rviz:=mapa
"""
import argparse
from collections import deque
import math
import os
import signal
import sys
import time

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
import rclpy
from line_msgs.msg import FollowerStatus, LineDetection
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Float32, String, UInt16
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import MarkerArray

try:
    from robot_bringup.mapeamento import ObservaJuncao
    from robot_bringup.rotas import ConfirmaMarca, Mapa, Navegador
except ImportError:      # rodando do repositorio sem o install
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                    '..', 'src', 'robot_bringup'))
    from robot_bringup.mapeamento import ObservaJuncao
    from robot_bringup.rotas import ConfirmaMarca, Mapa, Navegador

CTRL = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                  history=HistoryPolicy.KEEP_LAST, depth=10)
SEGUE = '/line_follower_node'
BAIXO = '/line_perception_bottom'
FRENTE = '/line_perception_front'
CLIQUE = 'clique'
# depois de passar o centro de uma juncao o robo gira no lugar e a
# inferior varre os outros ramos: faixas vistas antes de andar isto nao
# sao juncao nova
GIRO_M = 0.25
# Encaixe do desenho no trecho: seguindo centrado numa reta, longe das
# juncoes, o robo esta no ponto do trecho em que o navegador o poe. Robo real
# 19/10 21:17 (replay): corrigindo so nas marcas o robo desenhado ficava a
# 62 mm da linha (mediana; p90 202, max 360) e piorava com a corrida; com o
# encaixe, 7 mm (p90 74 -- o que sobra e a curva grosseira do mapa).
ENCAIXE_CONF = 0.6
ENCAIXE_RUMO = math.radians(5.0)   # inclinacao da linha: so em reta
ENCAIXE_LAT = 0.015                # m
# m das pontas do trecho: perto da juncao o navegador ainda pode estar no
# trecho anterior (J2 passou sem ser vista: o encaixe a jogava 0,35 m atras)
ENCAIXE_LONGE = 0.15
ENCAIXE_PASSO = 0.05               # m andados entre encaixes
# O encaixe gira a correcao mapa -> odometria para o rumo do trecho pensado:
# so com o rumo ja concordando (ajuste fino) e a saida do ultimo X conferida.
# Mesa 26/10 (pista labt, J4): feito antes da conferencia, girou 93 graus
# para o ramo errado e a conferencia aprovou o ramo errado.
ENCAIXE_CONSISTE = math.radians(30.0)


def acha_mapa(nome):
    if os.path.exists(nome):
        return nome
    gravado = os.path.expanduser('~/ros2_ws/mapas/mapa_%s.yaml' % nome)
    if os.path.exists(gravado):
        return gravado
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory('robot_bringup'), 'config',
                         'mapa_%s.yaml' % nome)
        if os.path.exists(p):
            return p
    except Exception:  # noqa: BLE001
        pass
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src',
                        'robot_bringup', 'config', 'mapa_%s.yaml' % nome)


def valor(v):
    if isinstance(v, bool):
        return ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=v)
    if isinstance(v, float):
        return ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=v)
    return ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=str(v))


class Navega(Node):
    """Cliente da pilha: odometria, deteccoes, marcas, parametros, armar/desarmar."""

    def __init__(self, sim, nome='navega'):
        overrides = []
        if sim:
            from rclpy.parameter import Parameter as P
            overrides = [P('use_sim_time', P.Type.BOOL, True)]
        super().__init__(nome, parameter_overrides=overrides)
        self.sim = sim
        self.en = self.create_publisher(Bool, '/controle/enable', CTRL)
        self.modo_pub = self.create_publisher(String, '/robot/mode_request', CTRL)
        self.buzz = self.create_publisher(UInt16, '/buzzer', 10)
        self.desenho = self.create_publisher(MarkerArray, '/mapa/desenho', 10)
        self.tf = TransformBroadcaster(self)
        self.modo = '?'
        self.create_subscription(String, '/robot/mode',
                                 lambda m: setattr(self, 'modo', m.data), CTRL)
        self.dist = 0.0
        self.pose = None            # (x, y, rumo) da odometria
        self.giro_parado = deque(maxlen=200)  # (|vx|, wz) da /odom, para conferir o giroscopio
        self._t_odom = None
        self.create_subscription(Odometry, '/odom', self._odom, CTRL)
        self.marcas = []            # (leitura, prof) desde o ultimo ciclo
        self.create_subscription(String, '/line_front/marca', self._marca, 10)
        self.dets = []              # deteccoes da inferior desde o ultimo ciclo
        self.b = None
        self.create_subscription(LineDetection, '/line/detection', self._det, CTRL)
        self.cliques = []           # (x, y) no frame do mapa
        self.create_subscription(PoseStamped, '/goal_pose', self._clique, 10)
        self.poses_dadas = []       # (x, y, rumo) no frame do mapa (2D Pose Estimate)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self._pose_dada, 10)
        self.estado = ''
        self.estados = []           # trocas de estado do seguidor
        self.cmd_vx = 0.0
        self.create_subscription(FollowerStatus, '/follower/status', self._st, CTRL)
        self.servo = 0.0            # graus, eco do servo da cabeca
        self.create_subscription(Float32, '/servo/state',
                                 lambda m: setattr(self, 'servo', m.data), CTRL)
        self.frente = None          # ultima deteccao da superior
        self.frentes = deque(maxlen=100)   # deteccoes novas da superior (mapeia.py)
        self.create_subscription(LineDetection, '/line_front/detection', self._frente, CTRL)
        self._csv = None
        self.gt = None
        if sim:
            self.create_subscription(Odometry, '/sim/ground_truth',
                                     lambda m: setattr(self, 'gt', m), CTRL)
        self._cli = {}
        self._pendentes = []

    def agora(self):
        if self.sim:
            return self.get_clock().now().nanoseconds * 1e-9
        return time.time()

    def _odom(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self._t_odom is not None and 0.0 < t - self._t_odom < 0.5:
            self.dist += abs(m.twist.twist.linear.x) * (t - self._t_odom)
        self._t_odom = t
        q = m.pose.pose.orientation
        rumo = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, rumo)
        self.giro_parado.append((abs(m.twist.twist.linear.x), m.twist.twist.angular.z))

    def _marca(self, m):
        partes = m.data.split()
        if len(partes) == 2:
            self.marcas.append((partes[0], float(partes[1])))

    def _st(self, m):
        self.cmd_vx = m.cmd_vx
        if m.state_name != self.estado:
            self.estado = m.state_name
            self.estados.append(m.state_name)

    def _frente(self, m):
        self.frente = m
        self.frentes.append(m)

    def _det(self, m):
        self.b = m
        self.dets.append(m)

    def no_trilho(self):
        """O seguidor esta em cima da linha (nao girando, buscando ou parado)."""
        # SUPERIOR fica de fora: na partida torta ele ainda nao esta na linha
        return self.estado in ('FOLLOWING', 'DEGRADED')

    def marca_vale(self, leitura: str = ''):
        """Leitura de marca confiavel: seguindo a linha com a cabeca centrada.

        Girando (quina, juncao, busca) a cabeca e a linha se mexem e a
        marca de um trecho aparece do lado errado ou junto com a de outro
        (robo real, 05/10: "-R" lida como "R-" logo depois de uma busca).
        """
        # Nao em SUPERIOR: robo real 09/10 11:42, partida 42 graus torta lendo
        # "-R" -- o lado da marca so vale com o robo andando sobre a linha;
        # localizou no sentido contrario e se perdeu.
        # Marca de DUAS cores tambem com a cabeca virada ate 35 graus (as
        # quinas do desvio deixam a cabeca virada perto das marcas): nos CSVs
        # reais, 37 de 37 passagens lidas com a cabeca centrada e virada deram
        # a mesma leitura; outras 10 so foram lidas viradas e se perdiam
        # (09/10 17:52: a BR do desvio, 8 quadros com a cabeca a 17-30 graus).
        # A troca de lado da 05/10 era de marca de uma cor.
        if self.estado != 'FOLLOWING':
            return False
        lim = 8.0 if (not leitura or '-' in leitura) else 35.0
        return abs(self.servo) <= lim

    def abre_csv(self, caminho):
        import csv
        self._csv_fh = open(caminho, 'w', newline='')
        self._csv = csv.writer(self._csv_fh)
        self._csv.writerow(['t', 'dist', 'x', 'y', 'rumo_deg', 'estado', 'cmd_vx', 'politica',
                            'servo', 'valid', 'conf', 'lat_mm', 'head_deg', 'cruz', 'lados',
                            'cruz_m', 'f_valid', 'f_cruz', 'f_lados', 'f_cruz_m', 'marca',
                            'f_conf', 'f_lat_mm', 'f_head_deg'])

    def grava(self, m, politica, marca=''):
        if self._csv is None or self.pose is None:
            return
        f = self.frente
        x, y, r = self.pose
        self._csv.writerow([
            '%.3f' % self.agora(), '%.3f' % self.dist, '%.3f' % x, '%.3f' % y,
            '%.1f' % math.degrees(r), self.estado, '%.3f' % self.cmd_vx, politica,
            '%.1f' % self.servo, int(m.valid), '%.2f' % m.confidence,
            '%.1f' % (m.lateral_error * 1000), '%.1f' % math.degrees(m.heading_error),
            int(m.crossing), m.crossing_sides, '%.3f' % m.crossing_distance,
            int(f.valid) if f else '', int(f.crossing) if f else '',
            f.crossing_sides if f else '', '%.3f' % f.crossing_distance if f else '', marca,
            # superior: o que ela ve da linha (sem a compensacao do pan)
            '%.2f' % f.confidence if f else '', '%.1f' % (f.lateral_error * 1000) if f else '',
            '%.1f' % math.degrees(f.heading_error) if f else ''])

    def fecha_csv(self):
        if self._csv is not None:
            self._csv_fh.close()
            self._csv = None

    def gira(self):
        """Processa TODAS as mensagens que chegaram, nao so uma.

        spin_once trata um callback por chamada: com odometria a 50 Hz e as
        duas cameras a 25 Hz, o laco ficava para tras e a fila (10) jogava
        fora deteccoes -- o CSV do robo real (05/10) tinha 11 quadros/s da
        inferior em vez de 25.
        """
        rclpy.spin_once(self, timeout_sec=0.02)
        for _ in range(60):
            rclpy.spin_once(self, timeout_sec=0.0)

    def _clique(self, m):
        self.cliques.append((m.pose.position.x, m.pose.position.y))

    def _pose_dada(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        rumo = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.poses_dadas.append((p.x, p.y, rumo))

    # ------------------------------------------------------------------
    def param(self, no, nome, v, esperar=True):
        cli = self._cli.get(no)
        if cli is None:
            cli = self.create_client(SetParameters, no + '/set_parameters')
            self._cli[no] = cli
        if not cli.wait_for_service(timeout_sec=5.0):
            raise SystemExit('%s nao responde (pilha no ar?)' % no)
        req = SetParameters.Request()
        req.parameters = [Parameter(name=nome, value=valor(v))]
        fut = cli.call_async(req)
        if not esperar:
            self._pendentes.append(fut)
            return True
        fim = time.time() + 5.0
        while not fut.done() and time.time() < fim:
            rclpy.spin_once(self, timeout_sec=0.05)
        ok = fut.done() and fut.result().results[0].successful
        if not ok:
            raise SystemExit('nao consegui mudar %s %s' % (no, nome))
        return True

    def seguidor(self):
        fim = time.time() + 8.0
        while time.time() < fim and self.modo_pub.get_subscription_count() < 1:
            rclpy.spin_once(self, timeout_sec=0.05)
        fim = time.time() + 10.0
        while time.time() < fim and self.modo != 'SEGUIDOR':
            self.modo_pub.publish(String(data='SEGUIDOR'))
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.modo != 'SEGUIDOR':
            raise SystemExit('modo ficou em %s; abortando' % self.modo)
        fim = time.time() + 10.0
        self.b = None
        while time.time() < fim and (self.b is None or self.pose is None):
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.b is None or self.pose is None:
            raise SystemExit('sem /line/detection ou /odom; abortando')
        if not self.sim:
            self.confere_giroscopio()

    # Robo real 08/10: parado, a /odom dizia 0,124 rad/s (7 graus/s) de giro;
    # o vies do giroscopio tinha sido medido com o robo mexendo (no boot do
    # ESP32) e o mapa saiu torto. Bom (05/10): ~0,01 rad/s.
    # Calibrado, o giro parado fica em ~0,0002 rad/s. Robo real 08/10: religado
    # e calibrado no boot, 0,006 rad/s passou no limite velho (0,02) e o rumo
    # andou 25 graus por volta (mapa torto, juncao conhecida virando nova).
    GIRO_PARADO_MAX = 0.003

    def confere_giroscopio(self):
        """Antes de armar: com o robo parado, a odometria nao pode estar girando."""
        self.giro_parado.clear()
        fim = time.time() + 1.5
        while time.time() < fim:
            rclpy.spin_once(self, timeout_sec=0.05)
        wz = [w for v, w in self.giro_parado if v < 0.005]
        if len(wz) < 10:
            return                  # robo andando ou sem odometria: nao da para medir
        media = sum(wz) / len(wz)
        print('giroscopio parado: %+.4f rad/s (limite %.3f)' % (media, self.GIRO_PARADO_MAX))
        if abs(media) > self.GIRO_PARADO_MAX:
            raise SystemExit(
                'giroscopio descalibrado: parado, a odometria gira %.3f rad/s (%.1f graus/s).\n'
                'Com o robo PARADO no chao: menu do ESP32 -> TESTES -> IMU -> B1 '
                '(ou religar o ESP32 sem mexer no robo). Depois rode de novo.'
                % (media, math.degrees(media)))

    def enable(self, v):
        fim = time.time() + 5.0
        while v and time.time() < fim and self.en.get_subscription_count() < 3:
            rclpy.spin_once(self, timeout_sec=0.05)
        for _ in range(15):
            self.en.publish(Bool(data=v))
            rclpy.spin_once(self, timeout_sec=0.05)

    def parado(self):
        for _ in range(20):
            self.modo_pub.publish(String(data='PARADO'))
            rclpy.spin_once(self, timeout_sec=0.05)

    def le_param(self, no, nome):
        """Valor atual de um parametro (double), ou None se o no nao responde."""
        cli = self.create_client(GetParameters, no + '/get_parameters')
        if not cli.wait_for_service(timeout_sec=5.0):
            return None
        req = GetParameters.Request()
        req.names = [nome]
        fut = cli.call_async(req)
        fim = time.time() + 5.0
        while not fut.done() and time.time() < fim:
            rclpy.spin_once(self, timeout_sec=0.05)
        self.destroy_client(cli)
        if not fut.done() or not fut.result().values:
            return None
        return float(fut.result().values[0].double_value)

    def limita_velocidade(self, restaura, v_min, v_max):
        """Mapeamento devagar, qualquer que seja o perfil do menu; anota como voltar.

        A faixa de um T visto pelo lado fica poucos quadros na imagem: a
        0,5 m/s a inferior a marcou em 1 de 3 quadros (robo real 23/10,
        RAPIDA) e o mapa saiu com juncoes fantasmas. Mesa com a perda de
        faixa medida no robo (tools/mapeia_mesa.py): SUAVE 4/4 mapas certos,
        MEDIA 3/4, RAPIDA 2/4. O mode_manager so reaplica o perfil quando
        ele muda no menu.
        """
        atual_min = self.le_param(SEGUE, 'v_min')
        atual_max = self.le_param(SEGUE, 'v_max')
        if atual_max is None or atual_min is None or atual_max <= v_max:
            return
        # o seguidor recusa v_min > v_max: desce o v_min antes, sobe o v_max antes
        self.param(SEGUE, 'v_min', min(v_min, atual_min))
        self.param(SEGUE, 'v_max', v_max)
        restaura.append((SEGUE, 'v_max', atual_max))
        restaura.append((SEGUE, 'v_min', atual_min))

    def liga_juncoes(self, restaura, rastreador=False):
        """Faixa atravessada nas duas cameras, freio na juncao, marcas; anota como voltar."""
        if rastreador:
            # giro de juncao so na juncao rastreada (parada no chao, duas cameras)
            self.param(SEGUE, 'crossing_tracker', True)
            restaura.append((SEGUE, 'crossing_tracker', False))
        for no, nome, v, volta in ((BAIXO, 'crossing_enabled', True, False),
                                   (FRENTE, 'crossing_enabled', True, False),
                                   (FRENTE, 'marcas_enabled', True, False),
                                   (SEGUE, 'crossing_brake', 1.0, 0.0),
                                   # giro de juncao so fecha com a linha alinhada e no centro
                                   (SEGUE, 'crossing_align_enabled', True, False),
                                   # a superior dispara o giro quando a inferior nao ve a faixa
                                   (SEGUE, 'crossing_front_enabled', True, False),
                                   # inferior ofuscada: segue pela superior ate ela voltar
                                   (SEGUE, 'preview_follow_enabled', True, False),
                                   # faixa de um lado so: gira so se a linha segue reta (nao e quina)
                                   (SEGUE, 'crossing_straight_check', True, False),
                                   (SEGUE, 'crossing_policy', 'reto', 'reto')):
            self.param(no, nome, v)
            restaura.append((no, nome, volta))


def _sigterm(*_):
    raise KeyboardInterrupt



def _dif(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def reto_no_mapa(mapa, nav):
    """O mapa e reto em volta de onde o navegador poe o robo (numa curva a
    polilinha do mapa e grosseira e o rumo dela nao e o da linha)."""
    trecho, sentido = nav.local
    t = mapa.trechos[trecho]
    prog = nav.progresso()
    s = prog if sentido > 0 else t.comprimento - prog
    a0 = t.ponto(s - ENCAIXE_LONGE)[2]
    a1 = t.ponto(s + ENCAIXE_LONGE)[2]
    return abs(math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))) <= ENCAIXE_RUMO

def pose_no_mapa(mapa, nav):
    """(x, y, rumo) no mapa de onde o navegador acha que o robo esta."""
    trecho, sentido = nav.local
    t = mapa.trechos[trecho]
    prog = max(0.0, min(t.comprimento, nav.progresso()))
    x, y, ang = t.ponto(prog if sentido > 0 else t.comprimento - prog)
    return x, y, ang if sentido > 0 else ang + math.pi


def aplica(cor, pose):
    """Pose de odometria -> pose no mapa, pela correcao (dx, dy, dth)."""
    dx, dy, dth = cor
    c, s = math.cos(dth), math.sin(dth)
    x, y, r = pose
    return (dx + c * x - s * y, dy + s * x + c * y, r + dth)


def main():
    from desenho_mapa import correcao, desenha_mapa, tf_mapa_odom

    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('objetivos', nargs='*',
                    help='ponto(s) do mapa, em ordem (ex. B ou A B D); nenhum = clique no RViz')
    ap.add_argument('--pausa', type=float, default=3.0, help='parada em cada ponto (s)')
    ap.add_argument('--mapa', default='bairro', help='nome (mapa_<nome>.yaml) ou caminho')
    ap.add_argument('--tempo', type=float, default=240.0,
                    help='limite (s); com clique, por destino')
    ap.add_argument('--sim', action='store_true')
    ap.add_argument('--rastreador', action='store_true',
                    help='giro de juncao pela juncao rastreada (crossing_tracker; em teste)')
    ap.add_argument('--dir', default='~/ros2_ws/logs')
    a = ap.parse_args()
    if a.sim and os.environ.get('ROS_DOMAIN_ID', '0') in ('', '0'):
        sys.exit('--sim no dominio ROS 0 (o do robo real): recusado. '
                 'source Softwares/gemeo_digital/migo_gemeo/sim_env.sh')
    caminho = acha_mapa(a.mapa)
    mapa = Mapa.de_arquivo(caminho)
    for ob in a.objetivos:
        if ob not in mapa.objetivos:
            sys.exit('ponto %s nao existe; o mapa %s tem %s'
                     % (ob, mapa.nome, ', '.join(sorted(mapa.objetivos)) or 'nenhum'))
    fila = list(a.objetivos)
    por_clique = not fila
    nav = Navegador(mapa, fila.pop(0) if fila else None)
    conf = ConfirmaMarca()
    obs = ObservaJuncao()

    os.makedirs(os.path.expanduser(a.dir), exist_ok=True)
    log = os.path.join(os.path.expanduser(a.dir), time.strftime('navega_%Y%m%d_%H%M%S')
                       + ('_sim' if a.sim else '') + '.txt')
    fh = open(log, 'w')

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _sigterm)
    node = Navega(a.sim)
    node.abre_csv(log.replace('.txt', '.csv'))
    t0 = None
    cor = (0.0, 0.0, 0.0)          # mapa -> odom, das marcas
    cor_ok = False                 # True depois da 1a marca que localizou
    encaixe_d = -math.inf          # odometria do ultimo encaixe na reta
    n_ev = 0                       # eventos do navegador ja escritos
    ultima = os.path.expanduser('~/ros2_ws/mapas/ultima_pose_%s.yaml' % mapa.nome)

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

    def publica(desenho=True):
        agora = node.get_clock().now().to_msg()
        node.tf.sendTransform(tf_mapa_odom(agora, cor))
        if desenho:
            node.desenho.publish(desenha_mapa(agora, mapa, nav))

    def clique():
        """Destino do ultimo clique (ponto da linha mais perto); False se nenhum valido."""
        ok = False
        for x, y in node.cliques:
            trecho, s, d = mapa.mais_perto(x, y)
            if d > 0.30:
                escreve('clique em (%.2f, %.2f) longe da pista (%.2f m): ignorado' % (x, y, d))
                continue
            s0, s = s, mapa.longe_das_juncoes(trecho, s)
            mapa.objetivos[CLIQUE] = (trecho, s)
            nav.define_objetivo(CLIQUE)
            escreve('destino: trecho %s a %.2f m do inicio (clique em %.2f, %.2f%s)'
                    % (trecho, s, x, y, '' if abs(s - s0) < 0.005 else
                       '; %.2f m ficava em cima de uma juncao' % s0))
            ok = True
        node.cliques.clear()
        return ok

    def mostra_eventos():
        nonlocal n_ev
        for ev in nav.eventos[n_ev:]:
            escreve(ev.texto)
        n_ev = len(nav.eventos)

    def pose_dada():
        """2D Pose Estimate no RViz: o robo aparece ali e, em cima de um
        trecho e no rumo dele, o navegador ja parte localizado."""
        nonlocal cor, cor_ok
        for x, y, rumo in node.poses_dadas:
            if node.pose is None:
                continue
            cor = correcao((x, y, rumo), node.pose)
            cor_ok = True
            onde = mapa.onde(x, y, rumo)
            if onde is None:
                escreve('pose dada em (%.2f, %.2f) fora de um trecho (ou atravessada nele): '
                        'so o desenho; o navegador espera uma marca' % (x, y))
            else:
                nav.posiciona(*onde, node.dist)
                mostra_eventos()
        node.poses_dadas.clear()

    def guarda_ultima():
        # onde o robo parou, no mapa: na proxima partida ele aparece ali ate
        # se localizar (antes aparecia onde a odometria do ESP32 estava,
        # longe do mapa, e a vista do RViz ia junto)
        if a.sim or not cor_ok or node.pose is None:
            return          # o gemeo sempre nasce na largada
        import yaml
        x, y, r = aplica(cor, node.pose)
        with open(ultima, 'w') as f:
            yaml.safe_dump({'x': round(x, 3), 'y': round(y, 3),
                            'rumo_deg': round(math.degrees(r), 1),
                            'quando': time.strftime('%Y-%m-%d %H:%M')}, f)

    def comeca_na_ultima():
        nonlocal cor, cor_ok
        if a.sim or cor_ok or node.pose is None or not os.path.exists(ultima):
            return
        import yaml
        try:
            u = yaml.safe_load(open(ultima))
            rumo = math.radians(u['rumo_deg'])
            cor = correcao((u['x'], u['y'], rumo), node.pose)
        except Exception as e:  # noqa: BLE001
            escreve('%s ilegivel (%r)' % (ultima, e))
            return
        # Parte LOCALIZADO onde parou (fim do navega ou do mapeia): antes so
        # desenhava e esperava uma marca ou o 2D Pose Estimate. Se o robo foi
        # mudado de lugar com a mao, o 2D Pose Estimate corrige; as marcas e o
        # rumo nas juncoes tambem conferem no caminho.
        onde = mapa.onde(u['x'], u['y'], rumo)
        for frente in (0.10, 0.20):
            if onde is not None:
                break
            # parou em cima de uma juncao (fim do mapeamento, 09/10 17:55 na J5):
            # o trecho e o que ele tem a frente, no rumo dele
            o = mapa.onde(u['x'] + frente * math.cos(rumo), u['y'] + frente * math.sin(rumo), rumo)
            if o is not None:
                onde = (o[0], o[1], max(0.0, o[2] - frente))
        if onde is not None:
            cor_ok = True
            nav.posiciona(*onde, node.dist)
            escreve('localizado onde parou em %s (%.2f, %.2f); se o robo foi mudado de '
                    'lugar, 2D Pose Estimate no RViz' % (u.get('quando', '?'), u['x'], u['y']))
            mostra_eventos()
        else:
            escreve('desenhando o robo onde ele parou em %s (%.2f, %.2f), fora de um trecho; '
                    '2D Pose Estimate no RViz' % (u.get('quando', '?'), u['x'], u['y']))

    def descarta_parado():
        # Leituras acumuladas com o robo parado esperando (inclusive sendo
        # posicionado a mao) nao valem: robo real 08/10, 20 leituras "R-"
        # da espera entraram juntas na partida e localizaram o robo no
        # sentido contrario.
        node.dets.clear()
        node.marcas.clear()
        node.frentes.clear()

    def espera_clique():
        escreve('esperando um clique no RViz (2D Goal Pose em cima de um trecho)')
        node.enable(False)
        prox = 0.0
        while True:
            rclpy.spin_once(node, timeout_sec=0.05)
            pose_dada()
            publica(desenho=node.agora() >= prox)
            prox = max(prox, node.agora() + 0.5) if node.agora() >= prox else prox
            if clique():
                return

    politica = None
    restaura = []
    try:
        node.liga_juncoes(restaura, a.rastreador)
        politica = 'reto'
        node.seguidor()
        print('mapa %s (%s). >>> AUTONOMIA LIGADA -- mao no botao do ESP32 <<<'
              % (mapa.nome, caminho))
        t0 = node.agora()
        comeca_na_ultima()
        if por_clique:
            espera_clique()
        else:
            escreve('destino %s' % ' -> '.join(a.objetivos))
        descarta_parado()
        node.enable(True)
        t_alvo = node.agora()
        escreve('partindo' if nav.localizado else 'partindo; procurando uma marca')
        escreve('giro de juncao: %s' % ('RASTREADOR (crossing_tracker)' if a.rastreador
                                          else 'quadros da inferior + superior (padrao)'))
        virando = False
        ignora_ate = -math.inf
        prox_desenho = 0.0
        while node.agora() - t_alvo < a.tempo:
            node.gira()
            pose_dada()
            # rumo no mapa: o navegador confere marcas e saidas de juncao por ele
            nav.rumo = node.pose[2] + cor[2] if cor_ok else None
            # posicao no mapa: confere a saida dos X pelo ponto em que o robo esta
            nav.pos = aplica(cor, node.pose)[:2] if cor_ok else None
            nav.seguindo = node.no_trilho()
            for m in node.dets:
                cruz = m.crossing and node.dist >= ignora_ate
                nav.lados_faixa = m.crossing_sides if cruz else 0
                p = obs.quadro(node.dist, *node.pose, cruz, m.crossing_sides,
                               m.crossing_distance, m.valid, m.confidence, m.heading_error)
                if p is not None and p.tipo not in ('quina', 'espuria'):
                    escreve('juncao vista: %s' % p.tipo)
                    nav.cruzamento(p.dist)
                    ignora_ate = p.dist + GIRO_M
                node.grava(m, politica, ' '.join(lei for lei, _ in node.marcas))
            node.dets.clear()
            for lei, prof in node.marcas:
                if node.marca_vale(lei):
                    conf.quadro(lei, prof, node.dist)
                    nav.marca_perto.vista(node.dist, prof)
            node.marcas.clear()
            r = conf.atualiza(node.dist)
            if r is not None:
                if nav.marca(*r):
                    # a marca fica numa reta: o rumo do trecho e o do robo
                    cor = correcao(pose_no_mapa(mapa, nav), node.pose)
                    cor_ok = True
            for e in node.estados:
                escreve('  seguidor: %s' % e)
                if e == 'CORNERING':
                    virando = True
                elif virando and e in ('FOLLOWING', 'DEGRADED'):
                    virando = False
                    nav.giro_terminou()
            node.estados.clear()
            if por_clique and node.cliques:
                clique()
            estava = nav.localizado
            chegou = nav.atualiza(node.dist)
            mostra_eventos()
            bx = node.b
            if (nav.localizado and node.estado == 'FOLLOWING' and bx is not None
                    and bx.valid and bx.confidence >= ENCAIXE_CONF
                    and abs(bx.heading_error) <= ENCAIXE_RUMO
                    and abs(bx.lateral_error) <= ENCAIXE_LAT
                    and node.dist - encaixe_d >= ENCAIXE_PASSO
                    and ENCAIXE_LONGE <= nav.progresso()
                    <= mapa.trechos[nav.local[0]].comprimento - ENCAIXE_LONGE
                    and reto_no_mapa(mapa, nav)
                    and nav.saida_conferida
                    and (not cor_ok or abs(_dif(aplica(cor, node.pose)[2],
                                                pose_no_mapa(mapa, nav)[2])) <= ENCAIXE_CONSISTE)):
                cor = correcao(pose_no_mapa(mapa, nav), node.pose)
                cor_ok = True
                encaixe_d = node.dist
            if estava and not nav.localizado:
                # Saida de juncao que nao existe no mapa: o robo largou a linha
                # (robo real 08/10: seguiu o reflexo da lampada para fora da
                # pista ate alguem parar). Parado, ele nao sai da pista.
                escreve('perdido no mapa: parando o robo (saiu da linha?)')
                break
            if nav.politica != politica:
                politica = nav.politica
                node.param(SEGUE, 'crossing_policy', politica, esperar=False)
                escreve('proxima juncao: %s' % politica.upper())
            agora = node.agora()
            publica(desenho=agora >= prox_desenho)
            if agora >= prox_desenho:
                prox_desenho = agora + 0.5
            if chegou:
                node.enable(False)
                node.buzz.publish(UInt16(data=400))
                fim = node.agora() + 1.0           # o robo termina de parar
                while node.agora() < fim:
                    rclpy.spin_once(node, timeout_sec=0.05)
                parado, t_parado = node.pose, node.agora()
                if por_clique:
                    espera_clique()
                elif not fila:
                    break
                else:
                    fim = node.agora() + a.pausa
                    while node.agora() < fim:
                        rclpy.spin_once(node, timeout_sec=0.05)
                    nav.define_objetivo(fila.pop(0))
                # Com os motores desligados o robo nao gira: o que o rumo da
                # odometria andou na espera e vies do giroscopio (robo real
                # 08/10: 20 graus em 140 s esperando o clique; o rumo no mapa
                # errado tirou a conferencia da saida na J6)
                giro = math.atan2(math.sin(node.pose[2] - parado[2]),
                                  math.cos(node.pose[2] - parado[2]))
                if cor_ok:
                    cor = correcao(aplica(cor, parado), node.pose)
                escreve('parado %.0f s: o rumo da odometria andou %+.1f graus (descontado)'
                        % (node.agora() - t_parado, math.degrees(giro)))
                descarta_parado()
                node.enable(True)
                t_alvo = node.agora()
        else:
            escreve('tempo esgotado (%.0f s) sem chegar' % a.tempo)
    except KeyboardInterrupt:
        escreve('INTERROMPIDO')
    finally:
        print('>>> DESLIGANDO AUTONOMIA <<<')
        try:
            guarda_ultima()
        except Exception as e:  # noqa: BLE001
            print('!!! ultima pose: %r' % e)
        try:
            node.enable(False)
        except Exception as e:  # noqa: BLE001
            print('!!! FALHOU desligar: %r -- aperte o B1' % e)
        try:
            node.parado()
            if nav.chegou:
                node.buzz.publish(UInt16(data=400))
            for no, nome, v in restaura:
                node.param(no, nome, v)
        except Exception as e:  # noqa: BLE001
            print('!!! %r' % e)
        fh.close()
        node.fecha_csv()
        print('eventos em %s (e .csv)' % log)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
