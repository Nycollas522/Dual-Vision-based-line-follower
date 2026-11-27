#!/usr/bin/env python3
"""Politica de apontamento da cabeca, sem ROS.

Extraida do head_servo_node (27/09/2026) sem mudar comportamento, para
o simulador de mesa rodar EXATAMENTE a mesma logica que o robo. O no
continua sendo o unico publicador de /servo/command: ele so traduz
mensagens em chamadas daqui e publica o que tick() devolver.

Ver a docstring do head_servo_node para o porque de cada regra
(limite de taxa, watchdog, mira adiante, vazamento e retencao do
integrador visual).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

# Mesmos valores de line_msgs/HeadRequest (MODE_*), repetidos aqui para
# este modulo nao depender de mensagem gerada.
MODE_CENTER = 0
MODE_HOLD = 1
MODE_SCAN = 2
MODE_TRACK = 3


@dataclass
class HeadServoConfig:
    """Parametros do head_servo_node (mesmos nomes do YAML)."""

    max_angle_deg: float = 60.0
    max_rate_deg_s: float = 60.0
    center_rate_deg_s: float = 25.0
    scan_amplitude_deg: float = 35.0
    scan_rate_deg_s: float = 40.0
    center_deadband_deg: float = 0.6
    request_timeout: float = 0.5
    rate_hz: float = 20.0
    track_gain_deg_s_per_m: float = 300.0
    track_confidence_min: float = 0.40
    track_timeout: float = 0.40
    track_filter_alpha: float = 0.35
    head_preview_distance_m: float = 0.34
    track_leak_tau: float = 2.0
    track_hold_tau: float = 1.5
    head_preview_max_heading_deg: float = 50.0


class HeadServoLogic:
    """Estado e leis da cabeca. Um tick() por periodo de 1/rate_hz."""

    def __init__(self, config: HeadServoConfig) -> None:
        """Copia a configuracao para atributos ajustaveis ao vivo."""
        self.max_angle = config.max_angle_deg
        self.max_rate = config.max_rate_deg_s
        self.center_rate = config.center_rate_deg_s
        self.scan_amplitude = config.scan_amplitude_deg
        self.scan_rate = config.scan_rate_deg_s
        self.deadband = config.center_deadband_deg
        self.request_timeout = config.request_timeout
        self.track_gain = config.track_gain_deg_s_per_m
        self.track_confidence_min = config.track_confidence_min
        self.track_timeout = config.track_timeout
        self.preview_distance = config.head_preview_distance_m
        self.track_leak_tau = config.track_leak_tau
        self.track_hold_tau = config.track_hold_tau
        self.preview_max_heading = math.radians(
            config.head_preview_max_heading_deg
        )
        self.track_filter_alpha = config.track_filter_alpha
        self._period = 1.0 / max(1.0, config.rate_hz)

        self._mode = MODE_CENTER
        self._requested_angle = 0.0
        self._request_time: float | None = None
        self._target = 0.0
        self._commanded = 0.0
        self._scan_direction = 1.0
        self._enabled = False
        self._modo = ''
        self._last_sent: float | None = None
        self._tracked_angle = 0.0   # so a parte vinda do loop visual
        self._front_lateral_error = 0.0
        self._front_error_filtered = 0.0
        self._front_confidence = 0.0
        self._front_time: float | None = None

    # ------------------------------------------------------------------
    @property
    def period(self) -> float:
        """Periodo do tick, em segundos."""
        return self._period

    @property
    def commanded(self) -> float:
        """Ultimo angulo comandado (graus, + = direita)."""
        return self._commanded

    def on_request(self, mode: int, angle_deg: float, now: float) -> None:
        """Pedido de /head/request."""
        self._mode = mode
        self._requested_angle = float(angle_deg)
        self._request_time = now

    def on_front(self, msg, now: float) -> None:
        """msg: qualquer objeto com os campos de line_msgs/LineDetection."""
        if not msg.valid:
            return
        self._front_lateral_error = self._erro_de_mira(msg)
        self._front_error_filtered += self.track_filter_alpha * (
            self._front_lateral_error - self._front_error_filtered
        )
        self._front_confidence = float(msg.confidence)
        self._front_time = now

    def _erro_de_mira(self, msg) -> float:
        """Onde a linha estara a head_preview_distance_m do robo.

        lateral_error e medido na banda mais proxima; mirar nele deixa a
        cabeca paralela a linha. Aqui a linha e projetada para a frente
        com o heading e a curvatura publicados pelo detector.
        """
        erro = float(msg.lateral_error)
        avanco = self.preview_distance - float(msg.lookahead_distance)
        if self.preview_distance <= 0.0 or avanco <= 0.0:
            return erro
        if msg.heading_valid:
            heading = max(
                -self.preview_max_heading,
                min(self.preview_max_heading, float(msg.heading_error)),
            )
            erro += math.tan(heading) * avanco
        if msg.curvature_valid:
            erro += 0.5 * float(msg.curvature) * avanco * avanco
        return erro

    def operando(self) -> bool:
        """Ha alguem no comando do robo? (autonomia ou modo RC)."""
        return self._enabled or self._modo == 'RC'

    def on_mode(self, modo: str) -> None:
        """Modo publicado pelo mode_manager (/robot/mode)."""
        self._modo = modo

    def on_autonomy(self, enabled: bool) -> None:
        """Borda da autonomia (/autonomy/state ou /controle/enable)."""
        if bool(enabled) == self._enabled:
            return
        self._enabled = bool(enabled)
        if not self._enabled:
            # Autonomia desligada: cabeca ao centro.
            self._mode = MODE_CENTER
            self._requested_angle = 0.0
            self._request_time = None
            self._scan_direction = 1.0
            self._tracked_angle = 0.0

    # ------------------------------------------------------------------
    def _clamp(self, angle: float) -> float:
        return max(-self.max_angle, min(self.max_angle, angle))

    def tick(self, now: float) -> float:
        """Avanca um periodo e devolve o angulo comandado (graus)."""
        mode = self._mode

        stale = (
            self._request_time is None
            or (now - self._request_time) > self.request_timeout
        )
        if stale or not self.operando():
            # Watchdog: quem pedia parou de pedir (ou ninguem esta no
            # comando). A cabeca nao fica travada de lado.
            mode = MODE_CENTER

        if mode == MODE_SCAN:
            rate = self.scan_rate
            self._target += self._scan_direction * rate * self._period
            if self._target >= self.scan_amplitude:
                self._target = self.scan_amplitude
                self._scan_direction = -1.0
            elif self._target <= -self.scan_amplitude:
                self._target = -self.scan_amplitude
                self._scan_direction = 1.0
            limit = self.max_rate
        elif mode == MODE_HOLD:
            self._target = self._clamp(self._requested_angle)
            limit = self.max_rate
        elif mode == MODE_TRACK:
            front_fresh = (
                self._front_time is not None
                and (now - self._front_time) <= self.track_timeout
                and self._front_confidence >= self.track_confidence_min
            )
            # angle_deg em MODE_TRACK carrega a antecipacao geometrica
            # calculada pelo controlador (movimento grosso).
            lookahead = self._clamp(self._requested_angle)
            if front_fresh:
                # Servovisual sobre a antecipacao: taxa proporcional ao
                # erro, integrada so na parte VISUAL (+x = direita = +
                # graus, ganho positivo direto).
                rate = self.track_gain * self._front_error_filtered
                if self.track_leak_tau > 0.0:
                    self._tracked_angle *= max(
                        0.0, 1.0 - self._period / self.track_leak_tau
                    )
                self._tracked_angle = self._clamp(
                    self._tracked_angle + rate * self._period
                )
                self._target = self._clamp(lookahead + self._tracked_angle)
                limit = self.max_rate
            else:
                # Sem deteccao fresca SEGURA o ultimo angulo visual,
                # decaindo com track_hold_tau (ver head_servo_node).
                if self.track_hold_tau > 0.0:
                    self._tracked_angle *= max(
                        0.0, 1.0 - self._period / self.track_hold_tau
                    )
                else:
                    self._tracked_angle = 0.0
                self._target = self._clamp(lookahead + self._tracked_angle)
                limit = self.max_rate
            self._scan_direction = 1.0
        else:
            self._target = 0.0
            limit = self.center_rate
            self._scan_direction = 1.0

        target = self._clamp(self._target)
        step = limit * self._period
        self._commanded = max(
            self._commanded - step, min(self._commanded + step, target)
        )
        return self._commanded

    def filtra_envio(self, angle: float, force: bool = False) -> float | None:
        """Angulo a enviar ao servo, ou None se nao mudou o bastante.

        So envia quando o alvo mudou de verdade (center_deadband_deg),
        para nao saturar a serial com trafego redundante.
        """
        angle = self._clamp(angle)
        if (
            not force
            and self._last_sent is not None
            and abs(angle - self._last_sent) < self.deadband
        ):
            return None
        self._last_sent = angle
        return angle
