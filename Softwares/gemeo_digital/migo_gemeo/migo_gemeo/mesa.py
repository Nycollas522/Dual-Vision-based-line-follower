#!/usr/bin/env python3
"""Simulador de mesa: a pilha do robo em malha fechada, sem ROS e sem Gazebo.

Roda o MESMO codigo do robo -- line_geometry (percepcao), line_controller
(supervisor + lei de controle) e head_servo_logic (cabeca) -- com os
parametros do config/line_follower.yaml do robo (+ overlays do gemeo) e o
perfil de velocidade aplicado como o mode_manager_node faz. So a fisica,
as cameras e o relogio sao simulados, e de proposito com os defeitos
medidos do robo real:

  firmware    rampa de wz 6 rad/s2 (MAX_WZ_ACCEL), roda <= 0,70 m/s,
              cinematica com K = 0,165 (HALF_L + HALF_W)
  corpo       gira fator_giro do que o firmware acha (geometria pede
              K ~ 0,184); rodas com atraso de primeira ordem
  odometria   yaw fundido 85% giroscopio / 15% encoder, como o ESP32
  cameras     30 fps (fase independente), latencia ~27 ms, quadros
              perdidos, ruido e desfoque; a MESMA textura do Gazebo
  servo       taxa limitada, folga (~2 graus), /servo/state = eco do
              comando a 5 Hz (TELEMETRY_MS = 200)

Saida: linhas no formato do scripts/corrida.py (+ gt_*), para as mesmas
metricas (metricas.py) valerem para real, Gazebo e mesa.
"""

from __future__ import annotations

from dataclasses import dataclass, field, fields
import csv
import math
import os

import numpy as np
import yaml

from migo_gemeo import pistas
from migo_gemeo.camera_mesa import CameraMesa, Textura, poses_do_modelo

try:
    import robot_bringup  # noqa: F401
except ImportError:  # sem ROS: usa o pacote direto do repositorio
    import sys
    sys.path.insert(0, os.path.normpath(os.path.join(
        os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', 'ros2_ws', 'src',
        'robot_bringup')))
from robot_bringup.head_servo_logic import HeadServoConfig, HeadServoLogic
from robot_bringup.line_controller import (
    ControllerConfig, FollowerController, ObstacleInfo, Observation, State,
)
from robot_bringup.obstacle_geometry import ObstacleConfig, detect_obstacle
from robot_bringup.line_geometry import CameraGeometry, DetectorConfig, LineDetector

AQUI = os.path.dirname(os.path.realpath(__file__))
RAIZ_PKG = os.path.dirname(AQUI)
YAML_ROBO = os.path.normpath(os.path.join(
    RAIZ_PKG, '..', '..', 'ros2_ws', 'src', 'robot_bringup', 'config', 'line_follower.yaml'))
PERFIS = {'SUAVE': 0, 'MEDIA': 1, 'RAPIDA': 2}


@dataclass
class ParamsRobo:
    """Fisica e sensores simulados. Defaults = melhor estimativa do real."""

    k_firmware: float = 0.165
    # IDENTIFICADOS nas corridas reais de 24/09 (tools/identifica_dinamica.py):
    # fator 0,85-0,90, tau 0,10 s, 0,08 s de atraso comando -> odometria.
    fator_giro: float = 0.87       # wz do corpo / wz que o firmware aplica
    tau_roda: float = 0.10         # s, atraso de cada roda (PID + motor)
    atraso_cmd: float = 0.03       # s, serial + laco do firmware
    janela_odom: float = 0.10      # s, SPEED_WIN_TEL (media da telemetria)
    wz_accel: float = 6.0          # rad/s2 (MAX_WZ_ACCEL)
    roda_max: float = 0.70         # m/s (MAX_WHEEL_MPS)
    # Reduzir a velocidade de uma roda e RODA LIVRE: o PWM sai em IN1 com
    # IN2 em LOW (DRV8871 em fast decay) e o feedforward (>=138 PWM, com o
    # sinal do alvo) nao deixa o PID inverter. Medido nos 8 CSVs de 28/09
    # (comando abaixo da odometria): 0,23-0,31 m/s2, mediana 0,29 -- metade
    # da rampa decel 0,60 que o controlador pede. 0 = sem limite.
    # Desde o freio ativo no firmware (28/09) a roda acompanha a rampa:
    # 1,0 aqui deixa a rampa mandar. 0,30 reproduz o robo antigo.
    roda_decel: float = 1.0        # m/s2
    peso_encoder_yaw: float = 0.15
    ruido_gyro: float = 0.01       # rad/s
    escorrega_lateral: float = 0.0  # m/s de ruido lateral do corpo
    # Deriva de giro do chassi (rad por metro andado; - = para a direita).
    # MEDIDO nas retas de 28/09: com as rodas dos dois lados iguais (dif.
    # <= 1%) e o controle pedindo +0,012-0,015 rad/s (esquerda), o corpo
    # girava -0,007 a -0,020 (direita) -> lateral medio -3 mm, sem cruzar o
    # zero. Por corrida: -0,067, -0,097, -0,045 e -0,006 rad/m; mediana.
    deriva_giro: float = -0.05
    # Fracao do vy das rodas que vira movimento. MEDIDO no robo (28/09):
    # no strafe puro o chao anda 96-125% do que as rodas dizem (mede_vy.py),
    # mas nos pivos da quina pelo olho (vy + giro juntos) o ponto de giro
    # real ficou em 0,11-0,14 m para 0,14 pedido (~0,9) -- e com 1,0 a mesa
    # nao reproduzia o pivo errado do robo (girava certo e saia).
    eficiencia_vy: float = 0.9
    watchdog: float = 0.3
    servo_taxa: float = 400.0      # graus/s do servo fisico
    servo_folga: float = 2.0       # graus (zona morta total)
    servo_eco_hz: float = 5.0
    servo_trim: float = 0.0        # graus: cabeca desalinhada
    cam_fps: float = 25.0          # medido nos CSVs reais (~21-27)
    # idade media real ~66 ms (README): 40 ms + processamento + meio quadro
    cam_latencia: float = 0.040
    cam_jitter: float = 0.004
    cam_perda: float = 0.02        # probabilidade de um quadro sumir
    # Probabilidade de a inferior nao ver uma FAIXA de juncao inteira (robo
    # real 08-09/10: a J3 chegando pela t2 nunca foi vista, sombra do robo).
    # Sorteada por faixa, nao por quadro. 0 = ve todas.
    cruz_inf_perde: float = 0.0
    # Manchas de ofuscamento ((x, y, raio) no chao, m): com o ponto que a
    # inferior olha (0,19 m a frente do centro) dentro de uma, ela nao ve a
    # linha (robo real 09/10: reflexo da lampada no laco de fora).
    ofusca_inf: tuple = ()
    cam_largura: int = 320
    cam_ruido: float = 2.0
    cam_desfoque: float = 0.6
    # Curva de tons textura -> camera: (fita, piso, faixa). 'real' imita o
    # que o YAML documenta (piso ~151, faixa ~229, contraste ~75); o
    # Gazebo da (81, 215, 233).
    tom: tuple = ((25, 90), (205, 160), (245, 215))
    gradiente_inf: float = 0.25    # a camera inferior escurece ate isto na borda perto
    sujeira: float = 0.10          # manchas do piso (fracao, baixa frequencia)
    borda_irregular_mm: float = 1.0  # fita colada a mao (ondulacao das bordas)
    # Calibrados para o jitter quadro a quadro em reta bater com o real
    # (lateral 1,1 x 1,2 mm; heading 1,1 x 0,8 graus; ver README).
    tremor_deg: float = 0.4        # vibracao da camera por quadro (roletes)
    proc_s: float = 0.006          # tempo de processamento do detector


# ------------------------------------------------------------------ parametros
def carrega_parametros(camera='modelo', superior='robo', extras=()):
    """Secoes do YAML do robo + overlays do gemeo (o ultimo vence)."""
    par = yaml.safe_load(open(YAML_ROBO))
    arquivos = [os.path.join(RAIZ_PKG, 'config', 'gemeo_inferior_%s.yaml' % camera)]
    if superior == 'corrigida':
        arquivos.append(os.path.join(RAIZ_PKG, 'config', 'gemeo_superior_corrigida.yaml'))
    arquivos += list(extras)
    for arq in arquivos:
        if not os.path.exists(arq):
            continue
        ov = yaml.safe_load(open(arq)) or {}
        for no, sec in ov.items():
            par.setdefault(no, {'ros__parameters': {}})
            par[no]['ros__parameters'].update(sec.get('ros__parameters', {}))
    return {k: v['ros__parameters'] for k, v in par.items()}


def config_detector(p):
    nomes = {f.name for f in fields(DetectorConfig)}
    base = {k: v for k, v in p.items() if k in nomes and k != 'geometry'}
    base['geometry'] = CameraGeometry(
        depth_near_m=p['depth_near_m'], depth_far_m=p['depth_far_m'],
        width_near_m=p['width_near_m'], width_far_m=p['width_far_m'],
        camera_x_offset_m=p.get('camera_x_offset_m', 0.0),
        perspective=bool(p.get('perspective', False)))
    return DetectorConfig(**base)


def config_controlador(p, perfil, perfis_mm, sobrescreve=None):
    cfg = ControllerConfig()
    for k, v in p.items():
        if hasattr(cfg, k):
            atual = getattr(cfg, k)
            setattr(cfg, k, type(atual)(v))
    if perfil is not None:
        i = PERFIS[perfil]
        cfg.v_min = float(perfis_mm['perfil_v_min'][i])
        cfg.v_max = float(perfis_mm['perfil_v_max'][i])
    for k, v in (sobrescreve or {}).items():
        if not hasattr(cfg, k):
            raise KeyError('ControllerConfig nao tem %s' % k)
        setattr(cfg, k, type(getattr(cfg, k))(v))
    return cfg


def config_cabeca(p):
    nomes = {f.name for f in fields(HeadServoConfig)}
    return HeadServoConfig(**{k: float(v) for k, v in p.items() if k in nomes})


# ------------------------------------------------------------------ fisica
class Robo:
    """Corpo + firmware. Pose de verdade e odometria como o ESP32 reporta."""

    def __init__(self, p: ParamsRobo, x, y, yaw, rng):
        self.p = p
        self.rng = rng
        self.x, self.y, self.yaw = x, y, yaw
        self.rodas = np.zeros(4)
        self.wz_aplicado = 0.0
        self.cmd = (0.0, 0.0, 0.0)
        self.t_cmd = -1e9
        self.odom = [0.0, 0.0, 0.0]
        self.odom_v = (0.0, 0.0, 0.0)
        self.v_corpo = (0.0, 0.0, 0.0)
        self._fila_cmd = []
        self._hist_v = []

    def comanda(self, vx, vy, wz, agora):
        self._fila_cmd.append((agora + self.p.atraso_cmd, (vx, vy, wz)))
        self.t_cmd = agora

    def passo(self, dt, agora):
        p = self.p
        while self._fila_cmd and self._fila_cmd[0][0] <= agora:
            self.cmd = self._fila_cmd.pop(0)[1]
        vx, vy, wz = self.cmd
        if agora - self.t_cmd > p.watchdog:
            vx = vy = wz = 0.0
        passo = p.wz_accel * dt
        self.wz_aplicado = max(self.wz_aplicado - passo, min(self.wz_aplicado + passo, wz))
        k = p.k_firmware
        alvo = np.array([vx - vy - k * self.wz_aplicado, vx + vy + k * self.wz_aplicado,
                         vx + vy - k * self.wz_aplicado, vx - vy + k * self.wz_aplicado])
        alvo = np.clip(alvo, -p.roda_max, p.roda_max)
        a = dt / max(p.tau_roda + dt, 1e-6)
        novo = self.rodas + a * (alvo - self.rodas)
        if p.roda_decel > 0:
            # so onde o alvo tem o mesmo sentido (ou e zero): inverter e
            # acionamento, nao roda livre
            livre = (alvo * self.rodas >= 0) & (np.abs(novo) < np.abs(self.rodas))
            minimo = np.maximum(np.abs(self.rodas) - p.roda_decel * dt, 0.0)
            novo = np.where(livre, np.sign(self.rodas) * np.maximum(np.abs(novo), minimo), novo)
        self.rodas = novo
        w = self.rodas
        bvx = w.mean()
        bvy_rodas = (-w[0] + w[1] + w[2] - w[3]) / 4.0
        bvy = bvy_rodas * p.eficiencia_vy
        wz_enc = (-w[0] + w[1] - w[2] + w[3]) / (4.0 * k)
        wz_real = wz_enc * p.fator_giro + p.deriva_giro * bvx
        if p.escorrega_lateral > 0:
            bvy += self.rng.normal(0.0, p.escorrega_lateral)
        # verdade
        ym = self.yaw + 0.5 * wz_real * dt
        c, s = math.cos(ym), math.sin(ym)
        self.x += (c * bvx - s * bvy) * dt
        self.y += (s * bvx + c * bvy) * dt
        self.yaw += wz_real * dt
        self.v_corpo = (bvx, bvy, wz_real)
        # odometria do ESP32: yaw fundido giroscopio/encoder
        gyro = wz_real + self.rng.normal(0.0, p.ruido_gyro)
        wz_od = (1 - p.peso_encoder_yaw) * gyro + p.peso_encoder_yaw * wz_enc
        ym = self.odom[2] + 0.5 * wz_od * dt
        c, s = math.cos(ym), math.sin(ym)
        # os encoders veem o vy das RODAS, nao o que o corpo fez
        self.odom[0] += (c * bvx - s * bvy_rodas) * dt
        self.odom[1] += (s * bvx + c * bvy_rodas) * dt
        self.odom[2] += wz_od * dt
        bvy = bvy_rodas
        # telemetria: media movel de janela_odom (SPEED_WIN_TEL)
        self._hist_v.append((bvx, bvy, wz_od))
        n = max(1, int(round(p.janela_odom / dt)))
        if len(self._hist_v) > n:
            del self._hist_v[:-n]
        h = np.array(self._hist_v)
        self.odom_v = tuple(h.mean(axis=0))


class Servo:
    """Servo do pan: taxa limitada e folga; eco do comando a 5 Hz."""

    def __init__(self, p: ParamsRobo):
        self.p = p
        self.comando = 0.0
        self.eixo = 0.0      # onde o motor esta
        self.saida = 0.0     # onde a cabeca esta (com folga)

    def passo(self, dt):
        p = self.p
        d = self.comando - self.eixo
        passo = p.servo_taxa * dt
        self.eixo += max(-passo, min(passo, d))
        meia = 0.5 * p.servo_folga
        if self.eixo - self.saida > meia:
            self.saida = self.eixo - meia
        elif self.saida - self.eixo > meia:
            self.saida = self.eixo + meia

    @property
    def angulo_real(self):
        return self.saida + self.p.servo_trim


# ------------------------------------------------------------------ simulacao
@dataclass
class Cenario:
    pista: str = 'laboratorio'
    duracao: float = 60.0
    perfil: str = 'RAPIDA'
    camera: str = 'modelo'           # modelo | real
    superior: str = 'robo'           # robo | corrigida
    controlador: dict = field(default_factory=dict)   # sobrescreve ControllerConfig
    cabeca: dict = field(default_factory=dict)        # sobrescreve HeadServoConfig
    detector: dict = field(default_factory=dict)      # sobrescreve DetectorConfig (as duas)
    extras: tuple = ()               # YAMLs de parametros (overlays), depois dos do gemeo
    robo: dict = field(default_factory=dict)          # sobrescreve ParamsRobo
    largada: tuple | None = None     # (x, y, yaw) ou None = da pista
    desvio_largada: tuple = (0.0, 0.0)  # (lateral m, graus)
    obstaculos: bool = False
    luz: float = 1.0
    seed: int = 1
    armar_em: float = 0.5
    perturbacao: object = None       # funcao(sim, t) opcional


class Simulador:
    DT = 0.005

    def __init__(self, c: Cenario, textura_cache=None):
        self.c = c
        self.rng = np.random.default_rng(c.seed)
        self.pista = pistas.carrega(c.pista, obstaculos=c.obstaculos)
        suj = c.robo.get('sujeira', ParamsRobo().sujeira)
        irr = c.robo.get('borda_irregular_mm', ParamsRobo().borda_irregular_mm)
        chave = (c.pista, c.obstaculos, suj, irr)
        if textura_cache is not None and chave in textura_cache:
            self.textura = textura_cache[chave]
        else:
            self.textura = Textura.da_pista(self.pista, 1.0, irr)
            self._suja(self.textura, suj, 0)   # mesmo piso em todas as sementes
            if textura_cache is not None:
                textura_cache[chave] = self.textura
        pr = ParamsRobo()
        for k, v in c.robo.items():
            if not hasattr(pr, k):
                raise KeyError('ParamsRobo nao tem %s' % k)
            setattr(pr, k, v)
        self.pr = pr
        par = carrega_parametros(c.camera, c.superior, c.extras)
        ci = config_detector(par['line_perception_bottom'])
        cs = config_detector(par['line_perception_front'])
        for k, v in c.detector.items():
            setattr(ci, k, v)
            setattr(cs, k, v)
        self.det_inf = LineDetector(ci)
        self.det_sup = LineDetector(cs)
        # Obstaculo: como no line_perception_node -- a geometria do
        # detector de linha da superior, ou obstacle_* se forem > 0.
        pf = par['line_perception_front']
        geo_ob = cs.geometry
        ob_vals = [float(pf.get(k, 0.0)) for k in (
            'obstacle_depth_near_m', 'obstacle_depth_far_m',
            'obstacle_width_near_m', 'obstacle_width_far_m')]
        if all(v > 0.0 for v in ob_vals):
            geo_ob = CameraGeometry(*ob_vals, perspective=geo_ob.perspective)
        self.cfg_ob = ObstacleConfig(
            work_width=int(pf.get('work_width', 160)), roi_top=float(pf.get('roi_top', 0.05)),
            roi_bottom=float(pf.get('roi_bottom', 1.0)), geometry=geo_ob)
        self.obstaculo = None
        self.ctl = FollowerController(config_controlador(
            par['line_follower_node'], c.perfil, par['mode_manager_node'], c.controlador))
        self.usa_obstaculo = bool(self.ctl.config.avoid_enabled)
        hc = config_cabeca(par['head_servo_node'])
        for k, v in c.cabeca.items():
            setattr(hc, k, v)
        self.cabeca = HeadServoLogic(hc)
        dx = -0.0365 if c.camera == 'real' else 0.0
        inf, sup = poses_do_modelo(dx)
        W = pr.cam_largura
        H = W * 3 // 4
        self.cam_inf = CameraMesa(inf, W, H, pr.cam_ruido, pr.cam_desfoque, c.seed)
        self.cam_sup = CameraMesa(sup, W, H, pr.cam_ruido, pr.cam_desfoque, c.seed + 1)
        x, y, yaw = c.largada or self.pista.largada
        lat, graus = c.desvio_largada
        x += -math.sin(yaw) * lat
        y += math.cos(yaw) * lat
        yaw += math.radians(graus)
        self.robo = Robo(pr, x, y, yaw, self.rng)
        self.servo = Servo(pr)
        self.ref = pistas.Referencia(self.pista)
        self.t = 0.0
        self.armado = False
        # entregas pendentes: (instante, 'inf'|'sup', observacao, stamp)
        self.fila = []
        self.obs_inf = None
        self.stamp_inf = None
        self.obs_sup = None
        self.stamp_sup = None
        self.eco_servo = 0.0
        self.cmd = None
        self.linhas = []
        self.colisoes = 0          # passos de 20 ms com o robo dentro de uma caixa
        self._prox = {'ctl': 0.0, 'cab': 0.0, 'inf': self.rng.uniform(0, 0.03),
                      'sup': self.rng.uniform(0, 0.03), 'eco': 0.0}
        self._s_prev = None
        self._novo_inf = False
        self.eventos = []

    @staticmethod
    def _suja(tex, amplitude, seed):
        """Manchas de baixa frequencia no piso (3-15 cm), multiplicativas."""
        if amplitude <= 0:
            return
        import cv2
        rng = np.random.default_rng(1000 + seed)
        H, W = tex.img.shape
        ruido = np.zeros((H, W), np.float32)
        for escala in (0.03, 0.08, 0.15):
            n = max(2, int(W * tex.res / escala))
            m = max(2, int(H * tex.res / escala))
            base = rng.normal(0, 1, (m, n)).astype(np.float32)
            ruido += cv2.resize(base, (W, H), interpolation=cv2.INTER_CUBIC)
        ruido /= 3.0
        tex.img = np.clip(tex.img * (1.0 + amplitude * ruido), 0, 255).astype(np.uint8)

    # --------------------------------------------------------------
    def _captura(self, qual):
        pr = self.pr
        cam = self.cam_inf if qual == 'inf' else self.cam_sup
        pan = self.servo.angulo_real if qual == 'sup' else 0.0
        if self.rng.random() < pr.cam_perda:
            return
        trem = tuple(self.rng.normal(0.0, math.radians(pr.tremor_deg), 3)) \
            if pr.tremor_deg > 0 else (0.0, 0.0, 0.0)
        img = cam.renderiza(self.textura, self.robo.x, self.robo.y, self.robo.yaw, pan,
                            self.pista.obstaculos, self.c.luz, trem)
        img = self._tons(img, qual)
        det = self.det_inf if qual == 'inf' else self.det_sup
        obs = det.process(img)
        chega = self.t + pr.cam_latencia + pr.proc_s + abs(self.rng.normal(0, pr.cam_jitter))
        self.fila.append((chega, qual, obs, self.t))
        if qual == 'sup' and self.usa_obstaculo:
            ob = detect_obstacle(img, self.cfg_ob)
            self.fila.append((chega, 'ob', ob, self.t))

    def _tons(self, img, qual):
        pr = self.pr
        xs, ys = zip(*pr.tom)
        f = np.interp(img.astype(np.float32), xs, ys)
        if qual == 'inf' and pr.gradiente_inf > 0:
            linhas = np.linspace(0.0, 1.0, f.shape[0])[:, None]
            f *= 1.0 - pr.gradiente_inf * linhas
        return np.clip(f, 0, 255).astype(np.uint8)

    def _entrega(self):
        prontos = [f for f in self.fila if f[0] <= self.t]
        self.fila = [f for f in self.fila if f[0] > self.t]
        for _, qual, obs, stamp in sorted(prontos, key=lambda f: f[0]):
            if qual == 'inf':
                self.obs_inf, self.stamp_inf = obs, stamp
                self._novo_inf = True
            elif qual == 'ob':
                self.obstaculo = ObstacleInfo(detected=obs.detected, distance=obs.distance,
                                              left=obs.left, right=obs.right, stamp=stamp)
            else:
                self.obs_sup, self.stamp_sup = obs, stamp
                self.cabeca.on_front(obs, self.t)

    @staticmethod
    def _observacao(o, stamp, agora):
        if o is None:
            return Observation()
        return Observation(
            valid=o.valid, confidence=o.confidence, lateral_error=o.lateral_error,
            heading_error=o.heading_error, curvature=o.curvature,
            heading_valid=o.heading_valid, curvature_valid=o.curvature_valid,
            fit_residual=o.fit_residual, residual_valid=o.residual_valid,
            lookahead_distance=o.lookahead_distance,
            crossing=getattr(o, 'crossing', False),
            crossing_distance=getattr(o, 'crossing_distance', 0.0),
            crossing_sides=getattr(o, 'crossing_sides', 3),
            turn_side=getattr(o, 'turn_side', 0),
            turn_distance=getattr(o, 'turn_distance', 0.0),
            age=max(0.0, agora - stamp))

    def _controle(self):
        if not self.armado and self.t >= self.c.armar_em:
            self.armado = True
            self.ctl.reset()
            self.cabeca.on_autonomy(True)
        obs = self._observacao(self.obs_inf, self.stamp_inf, self.t)
        prev = self._observacao(self.obs_sup, self.stamp_sup, self.t)
        if self.pr.ofusca_inf:
            ox = self.robo.x + 0.19 * math.cos(self.robo.yaw)
            oy = self.robo.y + 0.19 * math.sin(self.robo.yaw)
            if any(math.hypot(ox - x, oy - y) <= r for x, y, r in self.pr.ofusca_inf):
                obs = Observation(age=obs.age)
        if self.pr.cruz_inf_perde > 0.0:
            if obs.crossing:
                if self.t - getattr(self, '_cruz_ult', -9.0) > 0.5:      # faixa nova
                    self._cruz_cega = self.rng.random() < self.pr.cruz_inf_perde
                self._cruz_ult = self.t
                if self._cruz_cega:
                    obs.crossing = False
        bvx, _, _ = self.robo.odom_v
        ob = self.obstaculo
        if ob is not None:
            ob.age = max(0.0, self.t - ob.stamp)
            ob = ObstacleInfo(ob.detected, ob.distance, ob.left, ob.right,
                              ob.stamp + 1.0, ob.age)
        cmd = self.ctl.update(now=self.t + 1.0, enabled=self.armado, obs=obs, preview=prev,
                              odom_speed=bvx, odom_yaw_rate=self.robo.odom_v[2],
                              servo_angle_deg=self.eco_servo, obstacle=ob)
        self.cmd = cmd
        self.robo.comanda(cmd.vx, getattr(cmd, 'vy', 0.0), cmd.wz, self.t)
        self.cabeca.on_request(int(cmd.head_mode), cmd.head_angle, self.t)

    def _grava(self):
        o = self.obs_inf
        f = self.obs_sup
        r = self.robo
        cmd = self.cmd
        e, self._s_prev, rumo = self.ref.erro(r.x, r.y, self._s_prev)
        # inclinacao verdadeira da linha em relacao ao robo (+ = para a
        # direita, a convencao de heading_error)
        psi = -math.atan2(math.sin(rumo - r.yaw), math.cos(rumo - r.yaw))
        kf = self.ctl._kf
        self.linhas.append({
            't': round(self.t, 3), 'det_nova': 1,
            'valid': int(o.valid), 'conf': round(o.confidence, 3),
            'lat_mm': round(o.lateral_error * 1000, 2),
            'head_deg': round(math.degrees(o.heading_error), 2),
            'bandas': o.bands_valid, 'contraste': round(o.contrast, 1),
            'larg_mm': round(o.line_width * 1000, 2),
            'vx': round(cmd.vx, 4) if cmd else 0.0, 'wz': round(cmd.wz, 4) if cmd else 0.0,
            'vy_cmd': round(getattr(cmd, 'vy', 0.0), 4) if cmd else 0.0,
            'odom_vx': round(r.odom_v[0], 4), 'odom_vy': round(r.odom_v[1], 4),
            'odom_wz': round(r.odom_v[2], 4),
            'x_m': round(r.odom[0], 4), 'y_m': round(r.odom[1], 4),
            'yaw_deg': round(math.degrees(r.odom[2]), 2),
            'volts': 12.0, 'perfil': PERFIS.get(self.c.perfil, -1), 'estop': 0,
            'servo': round(self.eco_servo, 2), 'servo_real': round(self.servo.angulo_real, 2),
            'estado': int(cmd.state) if cmd else 0,
            'f_valid': int(f.valid) if f else 0, 'f_conf': round(f.confidence, 3) if f else 0.0,
            'f_lat_mm': round(f.lateral_error * 1000, 2) if f else 0.0,
            'f_head_deg': round(math.degrees(f.heading_error), 2) if f else 0.0,
            'f_curv': round(f.curvature, 3) if f else 0.0,
            'f_curv_ok': int(f.curvature_valid) if f else 0,
            'f_bandas': f.bands_valid if f else 0,
            'turn': int(o.turn_side), 'turn_m': round(o.turn_distance, 3),
            'f_turn': int(f.turn_side) if f else 0,
            'f_turn_m': round(f.turn_distance, 3) if f else 0.0,
            'fl': round(r.rodas[0], 4), 'fr': round(r.rodas[1], 4),
            'rl': round(r.rodas[2], 4), 'rr': round(r.rodas[3], 4),
            'gt_x': round(r.x, 4), 'gt_y': round(r.y, 4),
            'gt_yaw_deg': round(math.degrees(r.yaw), 2),
            'gt_lat_mm': round(e * 1000, 2), 'gt_s': round(self._s_prev, 3),
            'gt_psi_deg': round(math.degrees(psi), 2),
            'look_m': round(o.lookahead_distance, 4),
            'kf_e_mm': round(kf.e * 1000, 2) if kf.ok else '',
            'kf_psi_deg': round(math.degrees(kf.psi), 2) if kf.ok else '',
        })

    def roda(self):
        pr = self.pr
        dt = self.DT
        periodo_cam = 1.0 / pr.cam_fps
        n = int(round(self.c.duracao / dt))
        for _ in range(n):
            self.t += dt
            self.robo.passo(dt, self.t)
            self.servo.passo(dt)
            if self.c.perturbacao is not None:
                self.c.perturbacao(self, self.t)
            for qual in ('inf', 'sup'):
                if self.t >= self._prox[qual]:
                    self._prox[qual] += periodo_cam
                    self._captura(qual)
            self._entrega()
            if self.t >= self._prox['eco']:
                self._prox['eco'] += 1.0 / pr.servo_eco_hz
                self.eco_servo = self.servo.comando
            if self.t >= self._prox['cab']:
                self._prox['cab'] += self.cabeca.period
                ang = self.cabeca.tick(self.t)
                enviado = self.cabeca.filtra_envio(ang)
                if enviado is not None:
                    self.servo.comando = max(-60.0, min(60.0, enviado))
            if self.t >= self._prox['ctl']:
                self._prox['ctl'] += 0.02
                self._controle()
            if self.pista.obstaculos and self.t >= self._prox.get('col', 0.0):
                self._prox['col'] = self.t + 0.02
                rob = _cantos(self.robo.x, self.robo.y, self.robo.yaw, ROBO_LX, ROBO_LY, ROBO_CX)
                for ob in self.pista.obstaculos:
                    if retangulos_colidem(rob, _cantos(ob.x, ob.y, ob.yaw, ob.lx, ob.ly)):
                        self.colisoes += 1
            if self._novo_inf and self.obs_inf is not None:
                self._novo_inf = False
                self._grava()
        return self.linhas


def _cantos(x, y, yaw, lx, ly, cx=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for a, b in ((lx / 2, ly / 2), (lx / 2, -ly / 2), (-lx / 2, -ly / 2), (-lx / 2, ly / 2)):
        a += cx
        out.append((x + c * a - s * b, y + s * a + c * b))
    return out


def retangulos_colidem(r1, r2):
    """Teste de eixos separadores entre dois retangulos (listas de 4 cantos)."""
    for ret in (r1, r2):
        for i in range(4):
            ax, ay = ret[i]
            bx, by = ret[(i + 1) % 4]
            nx, ny = by - ay, ax - bx
            p1 = [nx * px + ny * py for px, py in r1]
            p2 = [nx * px + ny * py for px, py in r2]
            if max(p1) < min(p2) or max(p2) < min(p1):
                return False
    return True


# Contorno do robo no chao: 0,27 m de comprimento (nariz da camera a
# +0,145, traseira a -0,125) por 0,23 m de largura (rodas por fora).
ROBO_LX, ROBO_LY, ROBO_CX = 0.27, 0.23, 0.01


def salva_csv(linhas, caminho):
    os.makedirs(os.path.dirname(os.path.abspath(caminho)), exist_ok=True)
    with open(caminho, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(linhas[0]))
        w.writeheader()
        w.writerows(linhas)


def simula(cenario: Cenario, textura_cache=None):
    sim = Simulador(cenario, textura_cache)
    return sim.roda(), sim
