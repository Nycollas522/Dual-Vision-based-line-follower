#!/usr/bin/env python3
"""Lei de controle e maquina de estados do seguidor de linha.

Modulo puro: nao importa rclpy nem cv2. Recebe observacoes ja em unidades
fisicas e devolve um comando de velocidade. Isso permite testar a logica
de seguranca (perda de linha, recuperacao, parada) sem robo e sem camera.

CONVENCAO DE SINAIS -- o ponto onde a versao anterior errava.
  A percepcao usa +x = direita, entao lateral_error > 0 = linha a direita.
  ROS usa angular.z > 0 = giro anti-horario = virar a ESQUERDA.
  Logo, para ir atras de uma linha a direita e preciso wz NEGATIVO.
  A inversao acontece uma unica vez, em _steering(), no sinal de menos.

LEI DE CONTROLE
  wz = -(k_y * e_y + k_theta * e_theta + k_d * d(e_y)/dt) - k_ff * kappa * v
  Nao ha termo integral. O erro lateral nao tem offset permanente a
  compensar (um desalinhamento de camera se corrige em camera_x_offset_m),
  e o integral so acumularia durante curvas longas e durante os instantes
  em que a linha some -- exatamente onde ele estraga a resposta. O PID de
  roda no ESP32 ja cuida do erro de regime de velocidade.

LIMITE CINEMATICO
  O chassi e mecanum 4x4. Com vy = 0, a velocidade de cada roda e
  v_roda = vx +/- K * wz, com K = halfL + halfW = 0.165 m (do firmware).
  Duas restricoes saem dai, e as duas sao aplicadas:
    |wz| <= (v_roda_max - vx) / K   -> nao saturar o driver de roda
    |wz| <= arc_ratio * vx / K      -> nenhuma roda inverte de sentido,
                                       que e o que faz o robo piruetar no
                                       lugar em vez de descrever a curva.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import IntEnum
import math

from .rastreador import INF, Rastreador, SUP


class State(IntEnum):
    IDLE = 0
    FOLLOWING = 1
    DEGRADED = 2
    COASTING = 3
    RECOVERING = 4
    SAFE_STOP = 5
    ALIGNING = 6
    CORNERING = 7
    GAP = 8
    AVOIDING = 9
    SUPERIOR = 10


STATE_NAMES = {
    State.IDLE: 'IDLE',
    State.FOLLOWING: 'FOLLOWING',
    State.DEGRADED: 'DEGRADED',
    State.COASTING: 'COASTING',
    State.RECOVERING: 'RECOVERING',
    State.SAFE_STOP: 'SAFE_STOP',
    State.ALIGNING: 'ALIGNING',
    State.CORNERING: 'CORNERING',
    State.GAP: 'GAP',
    State.AVOIDING: 'AVOIDING',
    State.SUPERIOR: 'SUPERIOR',
}


class HeadMode(IntEnum):
    CENTER = 0
    HOLD = 1
    SCAN = 2
    TRACK = 3  # rastreia a linha (camera superior); ver use_servo_bearing


@dataclass
class ControllerConfig:
    # --- velocidade -------------------------------------------------
    v_max: float = 0.22           # m/s em reta com linha confiavel
    v_min: float = 0.07           # m/s no pior caso ainda seguindo
    accel: float = 0.35           # m/s^2, rampa de subida
    decel: float = 0.60           # m/s^2, rampa de descida (pode ser maior)

    # --- direcao ----------------------------------------------------
    k_lateral: float = 9.0        # (rad/s) por metro de erro lateral
    k_heading: float = 1.6        # (rad/s) por radiano de orientacao
    k_damping: float = 0.35       # (rad/s) por (m/s) de variacao do erro
    # AGENDAMENTO DO GANHO DE ORIENTACAO POR VELOCIDADE.
    # A dinamica de duas variaveis (e_ponto = v*theta, theta_ponto = wz)
    # com esta lei de controle da:
    #     e_2pontos + (k_heading + k_damping*v)*e_ponto + v*k_lateral*e = 0
    # logo  wn = sqrt(v*k_lateral)  e
    #       zeta = (k_heading + k_damping*v) / (2*sqrt(v*k_lateral)).
    # Com k_heading FIXO o amortecimento cai quando o robo acelera --
    # justamente na reta, que e onde ele acelera:
    #     v=0.07 -> zeta 1.02 (sem sobressinal)
    #     v=0.15 -> zeta 0.71
    #     v=0.22 -> zeta 0.60 (sobressinal ~9.5%)
    # Agendando k_heading = 2*zeta_alvo*sqrt(v*k_lateral) - k_damping*v
    # o amortecimento fica constante em toda a faixa. Nunca desce
    # abaixo de k_heading, entao o comportamento em baixa velocidade
    # (ja bem ajustado) fica identico.
    heading_gain_scheduling: bool = True
    target_damping: float = 1.0   # 1.0 = critico, sem sobressinal
    # PISO do ganho agendado. O agendamento persegue amortecimento
    # constante, e amortecimento so faz sentido com o robo ANDANDO: a
    # dinamica lateral e e_ponto = v*theta, que morre com v. Parado, o
    # robo nao consegue corrigir offset lateral -- so girar.
    #
    # E ai esta a armadilha: com o erro medido a L metros a frente, o
    # controlador pode anular e_medido = e_centro + L*theta GIRANDO, e
    # estaciona em theta = -k_lat*e_centro/(k_lat*L + k_head). Sem piso,
    # o agendamento leva k_head a ZERO em baixa velocidade e o robo fica
    # torto de proposito, com a mira em cima da linha e o corpo nao.
    # MEDIDO NA PISTA (10/09/2026): "andou quase que angulado" -- 10 graus
    # com 20mm de offset, e ele passou 50% do teste com vx=0.003.
    #
    # 1.0 limita esse angulo a ~5 graus para 20mm de offset:
    #   theta = k_lat*e / (k_lat*L + k_head) = 9*0.02/(1.035+1.0) = 0.088 rad
    # e so age abaixo de v ~ 0.13 m/s, onde o agendamento pediria menos.
    # Em velocidade de cruzeiro o piso nao encosta e zeta continua 1.0.
    heading_gain_min: float = 1.0
    # Fracao da curvatura geometrica aplicada como feedforward.
    #
    # POR QUE 1.0 E O VALOR FISICAMENTE CORRETO: para percorrer um arco
    # de curvatura kappa a velocidade v, a cinematica exige exatamente
    # omega = v*kappa. Com k_ff = 1.0 esse termo e fornecido inteiro pelo
    # feedforward e o feedback so precisa corrigir o residuo.
    #
    # COM k_ff < 1.0 O ROBO FICA PARALELO A LINHA, NAO EM CIMA DELA:
    # em regime permanente numa curva, o feedback precisa gerar a parte
    # que falta, e a unica forma de um controlador sem integral gerar
    # sinal e mantendo erro. Sai a conta:
    #     e_regime = (1 - k_ff) * v * kappa / k_lateral
    # Medido na pista: k_ff=0.15, v=0.15, kappa=1.06 (raio 94cm) da
    # 15mm de offset -- numa fita de 20mm, a linha fica na BORDA do
    # eixo do robo. Numa curva de raio 33cm da 42mm, o dobro da fita.
    #
    # O motivo de termos baixado para 0.15 era ruido na curvatura, nao
    # o conceito. A correcao certa e filtrar a curvatura
    # (curvature_filter_tau) e devolver o ganho ao valor fisico.
    k_feedforward: float = 0.90
    # Constante de tempo do filtro passa-baixa da curvatura usada no
    # feedforward. A curvatura crua salta entre frames (baseline curto);
    # a curvatura REAL da pista muda devagar comparada a 50Hz de
    # controle, entao filtrar custa pouca fase e remove o ruido que
    # tornava o feedforward perigoso.
    curvature_filter_tau: float = 0.15
    # ATRASO DE TRANSPORTE DO FEEDFORWARD DE CURVATURA.
    # A curvatura e ajustada sobre uma janela A FRENTE do robo (a camera
    # inferior ve de 3.5 a 13.5 cm, centro ~8.5 cm), mas o feedforward
    # omega = v*kappa vale para a curvatura SOB o robo. Aplicar a leitura
    # crua faz o robo virar cedo demais e entrar por dentro da curva.
    # MEDIDO NA PISTA (09/09/2026): em t=1.00s a curvatura ja marcava
    # +0.45 e o wz ja virava para a direita, mas o heading da linha ainda
    # era +0.6 graus -- o robo continuava na reta. Ele saiu da linha por
    # dentro (lat foi a -34mm) e so entao o feedback reagiu para a
    # esquerda, o que na pista se ve como "virou para a esquerda numa
    # curva para a direita".
    # A correcao e usar a curvatura medida ha (distancia / velocidade)
    # segundos: e a leitura daquele trecho de pista quando ele ainda
    # estava a frente. A 0.20 m/s isso e 0.43 s; a 0.07 m/s, 1.2 s.
    # 0.0 desliga o atraso e volta ao comportamento anterior.
    curvature_eval_distance_m: float = 0.085
    curvature_delay_max_s: float = 1.5  # s
    derivative_tau: float = 0.08  # s, filtro passa-baixa da derivada
    wz_max: float = 2.5           # rad/s, teto absoluto
    wz_accel: float = 6.0         # rad/s^2, casado com maxWzAccel do firmware

    # --- limite cinematico ------------------------------------------
    wheel_base_k: float = 0.165   # m, halfL + halfW (Config::K do firmware)
    wheel_max_mps: float = 0.70   # m/s, Config::MAX_WHEEL_MPS
    arc_ratio: float = 0.80       # 1.0 = permite roda interna parada

    # --- escala de velocidade ---------------------------------------
    ref_lateral: float = 0.045    # m de erro que ja justifica v_min
    ref_heading: float = 0.55     # rad de orientacao que ja justifica v_min
    ref_curvature: float = 6.0
    # Residuo do ajuste de reta que ja justifica andar em v_min. E o
    # freio de QUEBRA. O valor tem de ser MEDIDO na pista: ponha o robo
    # numa reta e depois numa quebra e compare /line/detection. A ordem
    # esperada, para uma janela de 54mm, e residuo ~ L*tan(D/2)/8:
    #   reta      -> ~0
    #   quebra 30 -> 1.8mm
    #   quebra 45 -> 2.8mm
    # 0.0 desliga o freio de quebra.
    ref_residual: float = 0.0028    # 1/m de curvatura que ja justifica v_min

    # --- confianca e perda ------------------------------------------
    confidence_ok: float = 0.45   # acima disso: FOLLOWING
    confidence_min: float = 0.15  # abaixo disso a deteccao nao e usada
    vision_timeout: float = 0.20  # s sem deteccao valida -> COASTING
    coast_time: float = 0.25      # s de COASTING antes de RECOVERING
    coast_speed_ratio: float = 0.5  # fracao de v_min mantida no coast
    recovery_time: float = 3.0    # s de busca antes da parada segura
    recovery_wz: float = 0.9      # rad/s do giro de busca
    # Distancia usada para projetar a linha ao decidir o LADO da busca.
    # Ver o comentario onde _last_side e atualizado: o erro lateral cru
    # e ruido no instante da perda em curva; quem carrega a informacao
    # e o heading. 0.05m = a ordem da janela de profundidade da camera.
    recovery_projection_m: float = 0.05
    # EVIDENCIA DECISIVA DE LADO (27/09/2026, simulador de mesa). Uma
    # leitura so vira memoria de lado se a linha projetada estiver a pelo
    # menos isto do centro (ou, na superior, se a cabeca estiver virada
    # alem de preview_center_tol_deg). E na recuperacao vence a evidencia
    # decisiva MAIS RECENTE, da inferior ou da superior.
    # MEDIDO na mesa, quina de -88 graus: a superior viu a quina (+28 e +31
    # graus, lado direito), e a ULTIMA leitura dela antes de perder a
    # linha tinha heading invalido e lateral -4,4 mm -- ruido -- e virou
    # "esquerda". Como a memoria da superior tinha prioridade, o robo girou
    # 3 s para a esquerda (a inferior, com +36,6 graus, dizia direita) e
    # parou em SAFE_STOP. E o "mesma quebra, lados opostos" do README.
    # 0.0 volta ao comportamento anterior.
    recovery_side_min_m: float = 0.010
    # BUSCA EM LEQUE. Com lado desconhecido (quina de 100 graus depois de
    # reta longa: a superior so "desbotou", a inferior estava reta) o giro
    # de busca e cara-ou-coroa, e o lado errado acabava em SAFE_STOP (mesa,
    # pista de teste). Com isto o giro e medido pela odometria: passando
    # de recovery_sweep_deg sem achar, inverte UMA vez e varre o outro lado
    # ate recovery_sweep_deg alem do ponto de partida. O limite de tempo
    # passa a ser recovery_sweep_time. 0 desliga (so recovery_time).
    recovery_sweep_deg: float = 0.0
    recovery_sweep_time: float = 12.0
    relock_frames: int = 3        # deteccoes seguidas para voltar a seguir

    # --- alinhamento parado (ALIGNING) ------------------------------
    # MEDIDO NA PISTA (09/09/2026): largado a 25 graus da linha, o robo
    # NAO consegue se alinhar andando para frente. O motivo e geometrico,
    # nao de ganho: o teto de giro sem inverter roda e
    # arc_ratio*v/wheel_base_k, logo a curvatura maxima do caminho e
    # arc_ratio/wheel_base_k = 4.85 1/m -- raio minimo de 20.6 cm,
    # CONSTANTE, independente da velocidade. Desacelerar nao aperta a
    # curva. Para girar 25 graus nesse raio o desvio lateral e
    # R*(1-cos25) = 19 mm, que somado ao offset inicial passa dos +/-19mm
    # que a banda mais proxima enxerga. Na medicao o robo atravessou a
    # linha e saiu a -49.8mm, com a confianca caindo de 0.88 para 0.03.
    #
    # Girar PARADO nao tem desvio lateral nenhum. E a mesma manobra que
    # RECOVERING ja faz com seguranca, so que aqui de forma deliberada e
    # antes de comecar a andar.
    #
    # So dispara na PARTIDA (saindo de IDLE), nunca durante o
    # seguimento: em curva o heading tambem passa de 20 graus, e parar
    # para girar no meio de uma curva seria pior que o problema.
    align_on_start: bool = True
    align_heading_deg: float = 18.0   # acima disso, alinha antes de andar
    align_exit_deg: float = 7.0       # histerese: sai do alinhamento aqui
    # 0.9 e nao 0.6: com 0.6 a velocidade de roda fica em
    # wheel_base_k*wz = 0.099 m/s, abaixo do atrito estatico. MEDIDO NA
    # PISTA: o robo ficou 1.2s parado comandando giro antes de destravar.
    # 0.9 e o mesmo valor de recovery_wz, que sabidamente gira.
    align_wz: float = 0.9             # rad/s, teto do giro parado
    align_timeout: float = 4.0        # s, nunca fica preso alinhando
    # A manobra NAO depende de visao continua. MEDIDO NA PISTA: girando
    # no lugar, 12 graus moveram o erro lateral em 24.8mm -- ou seja, o
    # ponto observado esta a ~125mm do centro de rotacao (a camera fica a
    # frente dele). Com a banda mais proxima cobrindo +/-19mm, o giro so
    # corrige ~8.7 graus antes de a linha sair dela. Por isso o alvo de
    # rotacao e TRAVADO na entrada, a partir do heading medido com boa
    # confianca, e o progresso e estimado integrando o wz comandado.
    # Perder a linha no meio do giro deixou de ser motivo para abortar:
    # o robo esta parado, e a manobra e limitada pelo alvo e pelo timeout.
    align_closed_loop_deg: float = 9.0   # ate aqui, confia na visao
    align_overshoot_guard: float = 1.25  # nunca gira mais que isto x alvo

    # --- deslocamento lateral (mecanum) -------------------------------
    # O chassi anda de lado (firmware: TWIST,vx,vy,wz). O giro corrige a
    # ORIENTACAO; vy corrige o DESLOCAMENTO do centro, que o giro so
    # corrige andando (e_ponto = v*sen(theta)). Estimativa do centro:
    #     e_c = lateral - lookahead * tan(heading)
    # vy = -vy_gain * e_c (linha a direita -> vy negativo = direita),
    # saturado em vy_max e so com leitura boa. 0 desliga (anterior).
    vy_gain: float = 0.0          # (m/s) por metro de erro do centro
    vy_max: float = 0.04          # m/s
    vy_accel: float = 0.5         # m/s^2

    # --- manobra de quina (CORNERING) --------------------------------
    # QUINA FECHADA: o raio minimo sem inverter roda e wheel_base_k /
    # arc_ratio = 16,5 cm, e uma quina de 60-90 graus com fita em raio de
    # poucos cm nao cabe nisso a velocidade nenhuma (frear nao aperta o
    # arco). O robo perdia a linha e caia em COASTING -> RECOVERING, girando
    # as cegas (medido na mesa: SEMPRE nas quinas de -61 e -88 graus).
    # No lugar disso: se a linha some logo depois de uma leitura DECISIVA
    # com heading grande (a quina estava no quadro), o robo
    #   1. AVANCA reto, em v_min, a distancia ate o vertice -- que e a
    #      profundidade da banda mais proxima na ultima leitura boa
    #      (lookahead_distance), menos corner_advance_margin_m;
    #   2. GIRA PARADO para o lado da quina ate a inferior ver a linha com
    #      heading abaixo de corner_exit_deg (corner_relock_frames seguidas);
    #   3. se girar corner_max_rot_deg (odometria) ou estourar
    #      corner_timeout sem achar, cai no RECOVERING de sempre.
    # Girar no vertice e o menor desvio possivel: o centro do robo fica
    # sobre a quina. False = comportamento anterior.
    corner_pivot_enabled: bool = False
    corner_min_heading_deg: float = 20.0   # heading da ultima leitura decisiva
    corner_memory_s: float = 0.6           # quao velha pode ser essa leitura
    corner_advance_margin_m: float = 0.02  # para antes do vertice estimado
    # Atraso comando -> roda parada (motor ~0,10 s + odometria ~0,08 s).
    # O avanco termina antes do alvo pela distancia de frenagem,
    # v*lag + v^2/(2*decel). MEDIDO NA MESA (quina de 70 graus da pista
    # teste, v_min 0,12): sem isso o centro parava 3,3 cm depois do
    # vertice e o pivo terminava com 29 mm de erro. 0.0 = como antes.
    # So no pivo disparado pela curva vista a frente (turn_ahead): no
    # disparado pela inferior o avanco (corner_look - margem) ja foi
    # ajustado COM essa sobra -- compensar la dobrou o erro do centro
    # no laboratorio (3,9 -> 8,5-11 mm).
    corner_stop_lag_s: float = 0.0
    corner_advance_max_m: float = 0.20
    corner_wz: float = 1.0                 # rad/s do giro no lugar
    # Giro em torno de um ponto A FRENTE do centro (m), nao do centro: o
    # mecanum soma vy = -wz * d, e o ponto a d metros fica parado. Com d na
    # janela da camera inferior (e corner_advance_margin_m = d, para parar
    # com o vertice ali) a camera nao sai de cima da quina durante o giro.
    # 0.0 = giro no centro (anterior).
    corner_pivot_point_m: float = 0.0
    # QUINA PELO PONTO DE VISAO (28/09): o pivo acima so dispara DEPOIS da
    # perda. Este dispara ANTES, pela propria inferior: com turn_enabled ela
    # ve o vertice entrar pela borda de longe (ensaio parado, quina seca de
    # 90 graus: turn_distance 0,192 com o vertice a 0,20; 0,164 a 0,17; some
    # abaixo de 0,16). Quando turn_distance <= corner_look_vertex_m o robo
    # para e gira em torno de corner_pivot_point_m. No mesmo ensaio: girando
    # no centro a inferior perde a linha antes de 45 graus; em torno de
    # 0,14 m com o vertice a 0,17 m ela ve a linha nos 90 graus. Sai com
    # heading <= corner_exit_deg depois de girar pelo menos
    # corner_look_min_rot_deg (no inicio ela ainda ve o ramo de entrada
    # reto). Precisa chegar devagar (freio ativo no firmware). False = como
    # antes.
    corner_look_enabled: bool = False
    corner_look_vertex_m: float = 0.175
    corner_look_min_rot_deg: float = 10.0
    # So gira pelo olho chegando devagar (velocidade MEDIDA): a 0,38 m/s o
    # robo anda ~15 cm ate parar e o vertice passa por baixo (mesa, quina
    # de 88 graus) -- ai o seguimento normal e melhor.
    corner_look_max_speed: float = 0.20
    # Rampa de parada no giro pelo olho (m/s2): a rampa decel e 0,6 porque
    # o robo nao freava; com o freio ativo do firmware pode ser mais forte.
    corner_look_decel: float = 2.0
    # So com o robo ALINHADO sobre o ramo de entrada (a manobra supoe o
    # vertice a frente): MEDIDO no robo (28/09 16:37), as quinas certas
    # (a direita) vieram com |lat| 1,8 mm e |heading| 1,3 graus; as falsas
    # (a esquerda, numa pista so de quinas a direita) com 18 mm e 13 graus
    # -- a linha saindo de lado da janela parece quina ao detector, e cada
    # pivo falso tirava mais o robo da linha. E a mesma quina, do mesmo
    # lado, em corner_look_frames quadros seguidos.
    corner_look_max_lat_m: float = 0.008
    corner_look_max_head_deg: float = 8.0
    corner_look_frames: int = 2
    # Onde o vertice deve estar ao comecar a girar (m do centro) e a sobra
    # de parada (atraso + frenagem). Ensaio parado: vertice a 0,17 ve a
    # linha o giro todo e sai alinhado; a 0,19 nao sai nunca e perde a
    # linha no fim do giro. A 1a deteccao chega com ele a ~0,19-0,20, entao
    # avanca turn_distance - alvo - sobra antes de girar.
    corner_look_target_m: float = 0.17
    corner_look_stop_m: float = 0.01
    # Saida so com a linha perto do centro (o ramo de saida passa pelo eixo
    # no fim do giro certo): no robo (28/09 16:37) o pivo saiu com heading
    # -0,1 grau e a linha a -28 mm, depois de so 43 graus. Com o laco
    # fechado no vy a linha fica perto; 12 mm barrou a saida de uma quina
    # rasa por 2,5 mm (28/09 17:30) -> 20.
    corner_look_exit_lat_m: float = 0.020
    # SAIDA pelo ramo de saida, nao por giro minimo: so vale sair depois de
    # a inferior ter visto a linha inclinada PARA O LADO DA QUINA (o ramo de
    # saida; no inicio ela ve o de entrada, reto). E se o giro passar do
    # ponto -- linha inclinada para o lado OPOSTO -- sai na hora e o
    # seguimento corrige. MEDIDO no robo (28/09 17:30): numa quina rasa a
    # linha ja estava alinhada com 13 graus de giro, o giro minimo (30) e a
    # lateral (12 mm) seguraram, o heading passou para -10, -15, -38 graus e
    # o pivo foi a 110 e virou o robo ao contrario.
    corner_look_saida_deg: float = 10.0
    # Giro maximo do pivo pelo olho: as quinas vao ate ~90 graus. No robo o
    # 2o pivo girou 133 (limite geral 130) e a busca seguinte completou a
    # meia-volta -- o robo passou a fazer a pista ao contrario.
    corner_look_max_rot_deg: float = 110.0
    # Laco fechado no vy do giro: soma -k * lateral visto pela inferior
    # (linha a direita -> anda para a direita). MEDIDO no robo (28/09): o
    # ponto de giro real ficou em 0,11-0,14 m (vy ~90% no giro combinado,
    # contra >= 100% no strafe puro), a linha de saida passava 23-34 mm ao
    # lado, a saida nunca vinha e o pivo girava ate o limite. 0 = aberto.
    # Mesa (vy 0,7 a 1,2): ganho 2 / 0,06 aguenta 0,9-1,2; ganho 4 / 0,10
    # aguenta 0,7-1,2 sem perder a linha nem dar meia-volta.
    corner_look_lat_gain: float = 4.0      # (m/s) por m de lateral
    corner_look_lat_vy_max: float = 0.10   # m/s de correcao, no maximo
    # Refratario: depois de um pivo pelo olho, nenhum outro por esta
    # distancia (odometria). MEDIDO no robo (28/09 17:14): o robo sai do
    # pivo um pouco torto (heading -5 a -7 graus) e, 8-14 cm depois, numa
    # reta, o detector acusava "quina a direita" de novo; o pivo falso ia a
    # 110 graus e virava o robo ao contrario (3 de 3 meias-voltas). A menor
    # distancia entre quinas da pista e ~0,5 m.
    corner_look_cooldown_m: float = 0.30
    corner_exit_deg: float = 12.0
    corner_relock_frames: int = 2
    corner_max_rot_deg: float = 130.0
    corner_timeout: float = 3.0

    # --- filtro de Kalman da linha (objetivo 5 da proposta) -------------
    # Estado: deslocamento lateral da linha NO CENTRO do robo e a
    # inclinacao dela (mesmos sinais de lateral_error/heading_error).
    # Previsao a cada ciclo pela odometria (vx, wz medidos; vy pedido);
    # correcao a cada quadro NOVO da inferior, no instante em que o quadro
    # foi tirado (idade do quadro): a estimativa e recuada pela odometria
    # ate la, comparada e corrigida -- o controle recebe o erro de AGORA, e
    # nao o de ~66 ms atras. Na perda de linha nada muda (a logica de
    # perda/busca continua a mesma); sem medida por kalman_reset_s o
    # filtro reinicia na proxima leitura. False = sem filtro (bruto).
    kalman_enabled: bool = False
    kalman_sigma_lat_m: float = 0.0015     # ruido da medida (jitter medido ~1 mm)
    kalman_sigma_head_deg: float = 1.0     # idem (~0,8 grau)
    kalman_q_lat: float = 0.02             # m/sqrt(s): escorregamento, deriva
    kalman_q_head_deg: float = 5.0         # graus/sqrt(s): curvas, quinas (5-20 da o mesmo; mesa 29/09)
    kalman_reset_s: float = 0.3
    # Discordancia maxima filtro x camera no lateral antes de reiniciar na
    # medida: numa mudanca brusca de verdade (quina seca) o filtro passa a
    # confiar na camera em vez de insistir na previsao.
    kalman_reset_lat_m: float = 0.015
    # So para avaliar (bruto x filtrado na MESMA corrida): o filtro roda e
    # guarda a estimativa, mas o controle continua usando a medida bruta.
    kalman_sombra: bool = False

    # --- linha interrompida (GAP) -------------------------------------
    # Vao na fita (tracejado, emenda, fita arrancada): a inferior perde a
    # linha com a ultima leitura boa RETA, e a superior continua vendo a
    # linha A FRENTE. Nao e quina (a superior perderia) nem fim de linha:
    # atravessa reto, em v_min, por ate gap_max_m de odometria, sem girar.
    # Sem isso o robo parava e girava procurando no meio do vao (medido na
    # mesa, vao de 10 cm: SAFE_STOP em 3 de 3 corridas).
    gap_crossing_enabled: bool = False
    gap_max_m: float = 0.20
    gap_max_heading_deg: float = 12.0
    gap_preview_memory_s: float = 0.1
    gap_relock_frames: int = 2
    # Vao reconhecido ja em COASTING, se a superior (cabeca centrada)
    # volta a ver a linha reta a frente -- ver _vao_tardio. Lateral maximo
    # do preview para contar como "a frente".
    gap_late_enabled: bool = False
    gap_late_max_lateral_m: float = 0.03

    # --- cruzamento ----------------------------------------------------
    # O que fazer num cruzamento (a inferior publica crossing, ver
    # line_geometry). 'reto' = atravessa (o rastreio do detector ja segue
    # o ramo em frente; comportamento anterior). 'esquerda'/'direita' =
    # a mesma manobra da quina: avanca ate o CENTRO do cruzamento e gira
    # no lugar ate a inferior pegar o ramo novo alinhado; o giro minimo
    # evita religar no ramo reto logo no comeco do giro. So vira se a
    # faixa vista tem ramo daquele lado (crossing_sides): um X ou um T.
    # Uma QUINA tambem tem ramo de um lado so; quem arma a politica (o
    # navegador) so pede o giro perto de uma juncao do mapa.
    crossing_policy: str = 'reto'
    # Freio pela juncao vista na SUPERIOR (crossing_enabled nela): faixa
    # atravessada a 0,2-0,43 m pede este freio, segurado por brake_hold_m,
    # como o turn_brake da quina. Sem ele o robo chega a 0,46 m/s, para
    # 7 cm depois do centro do T e o giro passa pelo ramo sem ver (mesa,
    # pista vila, 05/10). 0 = desligado.
    crossing_brake: float = 0.0
    crossing_margin_m: float = 0.0
    # Juncoes a 90 graus. Com 45 a inferior religou aos 50 graus girados
    # numa leitura do centro do T (confianca 0,16) e o robo saiu torto (T
    # real, 05/10); exigir confianca nao serve -- passando 4 cm do centro,
    # o ramo certo aparece de lado, com confianca baixa (mesa).
    crossing_min_rot_deg: float = 70.0
    # Chegando ja virado para o lado do giro (a linha sob a inferior inclinada
    # para o lado oposto), o giro minimo desconta essa inclinacao, ate este
    # piso. Robo real 09/10 12:05, J1 vinda do desvio: a curva termina na J1 e
    # o robo chegou 39 graus virado para a direita; bastavam ~51 para a t6,
    # o minimo de 70 o fez passar dela, girar 107 e voltar para o desvio.
    # Chegando reto pelo ramo (o comum), nada muda. So reduz.
    crossing_min_rot_floor_deg: float = 30.0
    # QUINA x JUNCAO. Faixa de UM lado so aparece na quina e no T chegando pela
    # barra; so no T a linha CONTINUA RETA depois da faixa. Com faixa de um
    # lado, o giro de juncao exige a superior vendo a linha reta a frente.
    # Robo real 09/10 (giros com faixa de um lado): 6 juncoes de verdade --
    # superior com confianca 0,87-0,92, inclinacao 0,7-2,4 graus, 5-8 mm; a
    # quina 0,4 m antes da J4 (com a esquerda da J4 ja pedida) -- confianca
    # 0,03 (12:14) e linha a 35 graus (12:05); curvas do desvio -- 17 e 37
    # graus. Faixa dos dois lados (T pela perna, X) nao precisa. False =
    # como antes (mapeia.py/navega.py ligam).
    crossing_straight_check: bool = False
    crossing_straight_max_head_deg: float = 10.0
    crossing_straight_max_lat_m: float = 0.05
    crossing_cooldown_m: float = 0.40
    # Quadros SEGUIDOS da inferior com a faixa do lado pedido para girar.
    # Robo real 08-09/10, 33 giros de juncao em 7 corridas: 31 com 3-12
    # quadros; o giro falso na curva do desvio antes da J1 (09/10 11:53,
    # girou 136 graus fora da juncao e voltou pelo desvio) teve 1. O outro
    # de 1 quadro e a J3 pela t2, que a inferior quase nunca ve -- fica com o
    # giro pela superior (crossing_front_*). 1 = como antes.
    crossing_frames: int = 2
    # GIRO PELA JUNCAO RASTREADA (rastreador.py): as faixas das duas cameras
    # viram pontos fixos no chao; o giro de juncao so sai de uma juncao
    # CONFIRMADA (parada no chao: 3 quadros da inferior, 6 da superior com a
    # cabeca centrada, ou 1 de cada no mesmo ponto e lado), com o lado pedido,
    # quando o centro dela chega a crossing_tracker_start_m do robo -- e o
    # avanco vai ate o ponto do chao dela, nao ate a distancia de um quadro.
    # Substitui crossing_frames e o giro pela superior (crossing_front_*).
    # CSVs reais 05-09/10: 152 de 157 giros de juncao tinham a juncao
    # confirmada no ponto em que o robo girou, 0,14-0,33 m antes; o giro 0,3 m
    # antes da J3 (mapeamento 15:32, faixa que andava junto) nao tinha.
    # False = como antes.
    crossing_tracker: bool = False
    crossing_tracker_start_m: float = 0.20
    # ACERTO no fim do giro de juncao. Robo real 08/10 (mapeamentos
    # 19:02-19:19, 14 giros): o giro saia com |heading| <= corner_exit_deg
    # mas a linha a ate 28 mm de lado, girava mais 3-6 graus depois de sair
    # (1 rad/s de inercia) e 8 dos 14 perderam a linha nos 0,4 m seguintes;
    # a mesa reproduz (29 mm, +10 graus). Ligado: ao ver o ramo novo o robo
    # PARA de girar e acerta parado -- gira o que a inferior mede (alvo
    # travado, como o ALIGNING, em align_wz: abaixo disso a roda nao vence
    # o atrito) e anda de lado (mecanum; strafe medido 96-125%) ate a linha
    # ficar alinhada E no centro; so entao volta a seguir. Sem linha ou
    # estourando crossing_align_timeout, segue como antes. False = como antes.
    crossing_align_enabled: bool = False
    crossing_align_head_deg: float = 5.0
    crossing_align_lat_m: float = 0.006
    crossing_align_frames: int = 3
    crossing_align_timeout: float = 2.5
    # Controle continuo, parado: wz pela inclinacao e vy pelo desvio da
    # linha no CENTRO do robo (lateral - profundidade*tan(heading), a conta
    # do vy do seguimento). Corrigir um de cada vez nao serve: o centro para
    # ~3 cm fora do ramo, e girando no centro a linha so fica no meio da
    # imagem com -17 graus; com heading zero ela vai para a borda (mesa).
    # Pulsos de giro a align_wz passam ~10 graus do pedido (inercia).
    crossing_align_head_gain: float = 3.0  # (rad/s) por rad de heading
    crossing_align_lat_gain: float = 2.0   # (m/s) por m de desvio no centro
    crossing_align_vy_max: float = 0.06    # m/s andando de lado
    # Minimo andando de lado. Robo real 08/10 (J5): a 0,044 m/s a linha foi
    # de -28 a -10 mm; com o proporcional caindo a 0,022 as rodas pararam e
    # o robo ficou 1 s em -10 mm ate o prazo.
    crossing_align_vy_min: float = 0.04
    # Linha saiu da inferior durante o acerto (o giro passou do ponto pela
    # inercia): gira de volta para o lado em que ela foi vista por ultimo,
    # ate isto. Gemeo 09/10 (pista de teste): parou 18 graus depois do
    # comando, a linha saiu e o acerto ficou parado ate o prazo; a busca
    # achou o trecho de onde ele veio e o robo dava meia-volta.
    crossing_align_back_deg: float = 45.0
    # GIRO DE JUNCAO PELA SUPERIOR. A inferior nao ve algumas juncoes (robo
    # real 08-09/10: a J3 chegando pela t2 em todos os 6 mapeamentos, e a
    # J5 no de 09/10); a superior ve a mesma faixa ~0,2 m antes, parada no
    # chao (+-1 cm). Com a politica pedindo giro, a faixa da superior com
    # ramo do lado pedido, vista em crossing_front_frames quadros no mesmo
    # ponto do chao (cabeca centrada, robo sem girar), arma o giro; se a
    # inferior nao disparar ate o centro da faixa estar a
    # crossing_front_start_m do centro do robo, o giro sai pela superior
    # (avanca o que falta ate o centro e gira). False = como antes.
    crossing_front_enabled: bool = False
    crossing_front_frames: int = 4
    crossing_front_tol_m: float = 0.04
    crossing_front_start_m: float = 0.12
    crossing_front_max_giro_deg: float = 15.0
    # A superior poe a faixa ~3 cm mais longe que a inferior (robo real
    # 08-09/10: mediana +0,031 m em 50 faixas vistas pelas duas, quase todas
    # entre +0,03 e +0,04; mesa: +2-2,5 cm). Nao e constante fixa: a cada
    # faixa vista pelas duas a diferenca e guardada e a mediana corrige a
    # posicao da superior. Sem a correcao o giro saia 6 cm depois do centro
    # e o ramo novo nao passava alinhado pela inferior (mesa).
    crossing_front_vies_max_m: float = 0.08   # diferenca maior = outra faixa

    # --- seguir pela SUPERIOR (SUPERIOR) --------------------------------
    # A inferior fica cega em pontos da pista (reflexo da lampada: robo real
    # 09/10, laco de fora com confianca 0,29 -> 0,1 com a linha centrada, e
    # parado no fim da corda com confianca 0), e a superior ve a linha 100%
    # do tempo. Sem linha na inferior (depois do COASTING), na busca, no
    # SAFE_STOP e na partida, se a superior ve a linha a frente (cabeca
    # centrada, alinhada), o robo segue por ela em preview_follow_speed
    # ate a inferior voltar (relock_frames). No maximo preview_follow_max_m
    # por perda (zera quando a inferior volta boa); a superior sumindo por
    # preview_follow_lost_s -> RECOVERING. False = como antes.
    preview_follow_enabled: bool = False
    preview_follow_speed: float = 0.08
    preview_follow_max_m: float = 0.50
    preview_follow_max_lat_m: float = 0.06
    preview_follow_max_head_deg: float = 30.0
    preview_follow_lost_s: float = 0.3
    # Vindo de PARADO (partida, SAFE_STOP) com a superior vendo a linha fora
    # do caminho: MIRA -- gira no lugar ate o ponto da linha que a superior ve
    # ficar a menos de preview_follow_aim_deg da frente (so a posicao dele;
    # a inclinacao e a primeira coisa que a superior perde) -- e VAI: anda
    # para ele (perseguindo enquanto a superior o ve, reto quando ele sai de
    # vista ao chegar perto) ate a inferior ver a linha; com ela cruzando
    # inclinada, o ALIGNING de partida alinha. Robo real 09/10: alinhar pela
    # inclinacao afastou a linha (girando a esquerda, 94 -> 134 mm, e a
    # superior perdeu a inclinacao); com a inclinacao invalida tomada como
    # zero, o robo achou que estava alinhado. Partida 35-42 graus torta com a
    # inferior cega ficou 32 s parada. Nao mirando em preview_follow_align_s
    # ou girando preview_follow_turn_max_deg, SAFE_STOP.
    preview_follow_turn_max_deg: float = 90.0
    preview_follow_align_s: float = 4.0
    preview_follow_aim_deg: float = 15.0
    # Confianca minima da superior para ALINHAR PARADO (so gira/anda de
    # lado, limitado acima). A confianca dela cai com a linha atravessada na
    # imagem: robo real 09/10, linha a -42 graus -> 0,15, estavel por 25 s,
    # abaixo de preview_confidence_min (0,30) -- o robo ficou parado. Para
    # ANDAR pela superior continua valendo preview_confidence_min.
    preview_follow_conf_min: float = 0.10

    # --- desvio de obstaculo (AVOIDING) --------------------------------
    # A superior ve um objeto sobre a linha (obstacle_geometry). Confirmado
    # em avoid_confirm_frames quadros seguidos, com a cabeca perto do
    # centro e a menos de avoid_trigger_m, o robo:
    #   freia -> anda DE LADO (vy, mecanum) ate a lateral dele passar a
    #   borda do objeto com folga -> passa reto -> volta de lado ate a
    #   inferior religar a linha.
    # O rumo e segurado pela odometria (sem girar) e a cabeca aponta para
    # o objeto o tempo todo. 'auto' escolhe o lado que exige menos
    # deslocamento; empate -> avoid_default_side.
    avoid_enabled: bool = False
    avoid_confirm_frames: int = 3
    avoid_trigger_m: float = 0.40
    avoid_head_center_tol_deg: float = 12.0
    avoid_max_preview_heading_deg: float = 25.0
    avoid_side: str = 'auto'
    avoid_default_side: str = 'esquerda'
    avoid_vy: float = 0.10
    avoid_vx: float = 0.12
    robot_half_width_m: float = 0.12
    avoid_margin_m: float = 0.05
    avoid_obstacle_depth_m: float = 0.15
    avoid_rear_m: float = 0.15
    avoid_timeout: float = 25.0
    # Frente do robo (nariz da camera) a partir do centro. > 0 liga a RE
    # depois de frear: se a frente parou a menos de avoid_margin_m da face
    # do objeto, recua ate essa folga antes de andar de lado. MEDIDO NA
    # MESA (pista teste, caixa): com a superior na geometria medida o robo
    # chega a 0,39 m/s, ve a caixa a 0,32 m e para com a frente ENCOSTADA
    # (centro a 0,136 m da face); o deslocamento lateral raspava a caixa.
    avoid_front_m: float = 0.0
    # Freia ja no PRIMEIRO quadro com objeto a menos de avoid_trigger_m (a
    # confirmacao continua exigida para o desvio). Mesa: a 0,38 m/s a caixa
    # aparece a ~0,32 m e os 3 quadros de confirmacao custavam ~4,5 cm; o
    # robo parava com a frente encostada antes de poder dar re.
    avoid_prebrake: bool = False

    # --- camera superior (preview) ----------------------------------
    # A camera superior tem TRES papeis, com riscos muito diferentes, e
    # cada um tem a sua chave. Antes eles viviam todos atras de
    # use_preview, entao desligar a direcao (o papel nocivo) matava
    # junto a recuperacao (o papel mais util e mais seguro) sem avisar.
    #
    #   direcao     -> entra no laco fechado de wz. RUIDO VIRA GIRO.
    #                  MEDIDO na pista: com ele ligado o robo perdia a
    #                  linha 32% do tempo e o vies de curva chegou a
    #                  -16mm; desligado, 0% de perda e vies +0.46mm.
    #                  Fica DESLIGADO ate haver evidencia do contrario.
    #   velocidade  -> so freia antes da curva. Errar custa tempo, nao
    #                  rastreio: nao realimenta a direcao.
    #   recuperacao -> escolhe o LADO para onde girar quando a linha ja
    #                  foi perdida. Nunca define magnitude, so o sinal,
    #                  e so age em RECOVERING. Risco minimo.
    #
    # use_preview continua valendo como chave-mestra: false desliga os
    # tres de uma vez.
    use_preview: bool = True
    preview_steering_enabled: bool = False
    preview_speed_enabled: bool = True
    preview_recovery_enabled: bool = True
    preview_timeout: float = 0.40      # s
    preview_confidence_min: float = 0.40
    # MEMORIA DO PREVIEW. Na quebra a camera superior ve a curva ~1,2 s
    # antes da inferior perder a linha, mas quando a recuperacao comeca
    # ela ja publica valid=False -- nao e mensagem velha, e mensagem sem
    # deteccao, entao preview_timeout nao segura nada. Sem isso o lado do
    # giro cai em _last_side da inferior, que na quebra e cara-ou-coroa:
    # medido na pista, a MESMA primeira quebra girou para lados opostos
    # em duas corridas seguidas. Guardar o ultimo lado utilizavel da
    # superior por alguns segundos usa a informacao que ja existia.
    # 2.0 s a 0.10 m/s = 20 cm percorridos, da ordem do que a superior
    # enxerga a frente (19,8 a 25,3 cm), entao a leitura ainda descreve
    # onde o robo esta agora. Vale SO em RECOVERING e so define o LADO.
    preview_memory_time: float = 2.0   # s
    preview_ff_gain: float = 0.35      # fracao da curvatura do preview
    # Ganho do heading do preview, aplicado direto (rad/s por rad), na
    # mesma forma de k_heading. Existe porque curvatura so faz sentido
    # para uma curva suave: numa quina real (reta -> reta anguladas,
    # sem arco entre elas) o ajuste quadratico de curvatura explode
    # (medido no robo: chegou a +11 1/m numa "curva" que era na verdade
    # uma quina de ~30 graus), mas o heading_error da propria camera
    # superior mede o angulo da quina de forma direta e estavel, porque
    # e so uma inclinacao lida nas bandas, nao uma curvatura ajustada.
    preview_heading_gain: float = 0.40
    # teto do preview (curvatura+heading+bearing somados), fracao de wz_max
    preview_ff_max_ratio: float = 0.30
    preview_center_tol_deg: float = 8.0  # pan maximo para confiar no preview
    preview_speed_gain: float = 1.0    # peso do preview na reducao de velocidade
    # PREVIEW NO REFERENCIAL DO CORPO. O detector projeta a imagem da
    # superior como se a cabeca estivesse centrada. Com a cabeca girada
    # theta (servo, + = direita) em torno do eixo do pan, que fica
    # head_pan_axis_x_m a frente do centro (CAD: 95,7 mm), o ponto visto
    # a (lateral, profundidade) esta no corpo em
    #     lateral' = lateral*cos(theta) + (prof - eixo)*sin(theta)
    # e o heading da linha no corpo e heading + theta. Abaixo de
    # preview_center_tol_deg isso era ignorado: MEDIDO NA MESA (pista
    # teste, saida de uma curva a direita, cabeca em +5,7 graus) a
    # superior dava lateral -9 mm = lado ESQUERDO, e no corpo a linha
    # estava a +21 mm; a quina de 70 graus a direita que veio 1 s depois
    # foi buscada para a esquerda por 9,6 s. So valia com a geometria da
    # superior certa (achado 2 do migo_gemeo).
    preview_pan_compensation: bool = False
    head_pan_axis_x_m: float = 0.0957
    # Papel VELOCIDADE com a cabeca girada: usa o heading do preview no
    # corpo (heading + pan) em vez de descartar o preview. MEDIDO NA MESA
    # (curva R 0,25 da pista teste): a superior via 23 graus com a cabeca
    # em +28, ou seja 51 graus no corpo, e o robo entrou na curva a
    # 0,20 m/s sem frear porque o pan passava de preview_center_tol_deg.
    preview_speed_any_pan: bool = False
    # CURVA A FRENTE (turn_side/turn_distance do detector). A ultima
    # vista, por qualquer camera, vale ate o centro do robo passar
    # turn_memory_m do ponto onde ela comeca (odometria). Enquanto vale:
    # decide o LADO da busca e, se a inferior perder a linha, dispara o
    # pivo de quina com o avanco medido ate ela (precisa de
    # corner_pivot_enabled). turn_brake > 0 pede esse freio (memoria de
    # freio) quando a SUPERIOR ve a curva.
    turn_ahead_enabled: bool = False
    turn_brake: float = 0.0
    turn_memory_m: float = 0.12
    # QUINA FEITA SOLTA O FREIO DO T (01/10/2026). O freio do T vale ate o
    # robo passar turn_memory_m do ponto da curva e a memoria segura mais
    # brake_hold_m: medido na mesa e no robo (corridas de 01/10), o robo
    # saia de TODA quina preso em 0,21 m/s (severidade 0,8) por 0,5-0,8 m
    # de reta, ~39% do tempo da volta abaixo de 0,15 m/s. Com o giro: se o
    # robo ja girou turn_release_deg (odometria) desde que a superior viu
    # a curva, a quina foi feita -- a memoria de freio solta e essa curva
    # nao pede mais freio. Quem segura a velocidade enquanto ele termina
    # de alinhar sao os termos ao vivo (heading e erro da inferior). Nao
    # depende de distancia estimada: as quinas do laboratorio giram 30-89
    # graus e a correcao numa reta, poucos graus. 0 desliga.
    turn_release_deg: float = 0.0
    # MEMORIA DE FREIO. MEDIDO (corrida de 24/09/2026, 5 quebras): a
    # superior avisa a quebra ~17 cm antes e o robo freia ate v_min --
    # mas o freio SOLTAVA faltando 12-16 cm, porque a cabeca gira para
    # rastrear a quebra (passa de preview_center_tol_deg) ou a confianca
    # cai abaixo de preview_confidence_min com a linha a ~73 graus. O
    # robo chegava na quina a 0.11-0.18 m/s e perdeu a linha em 2 das 5.
    # Agora a maior severidade pedida pelo preview fica SEGURA ate o robo
    # andar brake_hold_m (odometria) desde a ultima vez que foi pedida.
    # O teto de tempo cobre odometria ausente. 0.0 desliga.
    # SO O HEADING da superior alimenta a memoria (24/09/2026, corrida
    # MEDIA de 3 min): a CURVATURA da superior e ruido na reta -- mediana
    # 3.3 1/m, p90 5.9, numa reta de verdade -- e passava de 0.8 em 22%
    # dos quadros de reta, renovando a memoria: 86% do tempo em reta o
    # robo estava preso em v_min por ela ("lento na reta, boost depois da
    # curva"). O heading da superior nao passa de 0.8 em reta nenhuma e
    # marca 50-75 graus nas quebras. A curvatura continua freando AO VIVO
    # -- sem ela nenhuma quina era feita devagar no replay. Replay dessa
    # corrida: vx na reta 0.096 -> 0.165, quinas em v_min 14/25 -> 13/25.
    # So pedidos FORTES sao segurados (0.8 = heading da superior ~25
    # graus): segurar tambem os moderados custava 24% do vx medio no
    # replay da mesma corrida, contra 17% assim, com as mesmas quinas.
    brake_hold_m: float = 0.20
    brake_hold_max_s: float = 4.0
    brake_hold_min_severity: float = 0.8
    # FREIO PELA PERDA DA SUPERIOR (27/09/2026, mesa, pista de teste). Numa
    # quina de 70 graus a superior NAO mede heading grande: a linha sai do
    # quadro dela de uma vez, ~20 cm antes do vertice, e ela so passa a
    # publicar valid=False. O freio (que so ouvia o heading) nao agia e o
    # robo chegou na quina a 0,33 m/s. Superior perdendo a linha com a
    # inferior ainda vendo e a cabeca quase centrada = a linha dobra ou
    # acaba a frente: pede freio maximo, segurado por brake_hold_m.
    # So vale se ela estava utilizavel ha menos de preview_loss_window_s
    # (perda LONGA, com a cabeca virada ou reflexo, nao renova o freio).
    preview_loss_brake: bool = False
    preview_loss_window_s: float = 0.5

    # --- bearing pelo servo (camera superior rastreando a linha) ----
    # Ideia diferente do preview acima: em vez de inferir heading a
    # partir do deslocamento na imagem (que fica ruim quando o pan se
    # move), a cabeca RASTREIA a linha ativamente (loop proprio no
    # head_servo_node) e o ANGULO DO SERVO em si vira o sinal -- uma
    # leitura geometrica direta e inequivoca, sem precisar combinar
    # deslocamento de imagem com angulo de pan. So funciona quando a
    # cabeca esta de fato rastreando (head_mode=TRACK), por isso
    # substitui o preview centrado (que exige cabeca parada) durante o
    # seguimento normal quando habilitado.
    # ATENCAO: esta chave controla SO a realimentacao do angulo da
    # cabeca no giro do corpo. Quem manda a cabeca rastrear e
    # head_tracking_enabled, abaixo. Antes as duas coisas estavam na
    # mesma flag, entao desligar a realimentacao congelava a cabeca no
    # centro junto -- e um teste A/B que so queria isolar a
    # realimentacao acabava mudando duas variaveis ao mesmo tempo.
    use_servo_bearing: bool = False
    servo_bearing_gain: float = 1.2   # rad/s por rad de angulo do servo
    # CHAVE-MESTRA do movimento da cabeca. Com False a cabeca fica
    # CENTRADA em TODOS os estados -- inclusive a varredura de
    # RECOVERING e SAFE_STOP, que antes ignoravam esta chave e moviam o
    # servo assim mesmo. Isso surpreendeu na pista (10/09/2026): com a
    # camera superior fora do suporte, desliguei o rastreio e mesmo
    # assim o servo varreu, porque o robo passou 44% do tempo em
    # estados de perda.
    # Independente de a DIRECAO usar ou nao esse angulo (use_servo_bearing).
    head_tracking_enabled: bool = True
    # Distancia media que a camera superior observa. Vem das medidas do
    # projeto: ela enxerga de 20.5cm a 54.5cm, logo o centro do que ela
    # olha esta a ~37.5cm a frente do robo.
    preview_lookahead_m: float = 0.375
    # ANTECIPACAO GEOMETRICA DA CABECA. Sem isso o servo so reage ao
    # erro que JA apareceu na imagem, com controle de taxa -- ou seja,
    # sempre atrasado, e numa curva a linha sai do quadro antes dele
    # alcancar. Com a curvatura ja medida pela camera inferior da para
    # prever onde a linha estara: num arco de curvatura kappa, o ponto
    # a D metros a frente esta deslocado ~D^2*kappa/2, o que corresponde
    # a um bearing de atan(D*kappa/2). Para uma curva de raio 33cm
    # (kappa=3) e D=0.375m isso da 29 graus de antecipacao.
    # 1.0 aponta exatamente onde a geometria preve; abaixo disso sobra
    # trabalho para o loop visual do servo, que corrige o residuo.
    servo_lookahead_gain: float = 0.8

    # --- servo -------------------------------------------------------
    scan_in_recovery: bool = True
    # Continuar varrendo a cabeca depois que RECOVERING desistiu e caiu
    # em SAFE_STOP. O corpo ja esta parado, entao nao ha risco: e so
    # deixar o robo continuar PROCURANDO em vez de esperar cego.
    scan_in_safe_stop: bool = True


@dataclass
class Observation:
    """Snapshot de uma LineDetection ja validada pelo no."""

    valid: bool = False
    confidence: float = 0.0
    lateral_error: float = 0.0
    heading_error: float = 0.0
    curvature: float = 0.0
    heading_valid: bool = False
    curvature_valid: bool = False
    # Residuo RMS do ajuste de reta nas bandas: grande so quando ha uma
    # QUEBRA dentro da janela. Ver o comentario em line_geometry._fit().
    fit_residual: float = 0.0
    residual_valid: bool = False
    # A que distancia a FRENTE do robo o erro lateral foi medido. Vem do
    # detector, entao acompanha a montagem sozinho -- se a camera mudar
    # de lugar, o controlador percebe sem ninguem reeditar parametro.
    lookahead_distance: float = 0.0
    # cruzamento visto pelo detector (crossing_enabled), e a que distancia
    crossing: bool = False
    crossing_distance: float = 0.0
    # lados com ramo: 1 = esquerda, 2 = direita, 3 = os dois
    crossing_sides: int = 3
    # curva/quina alem da ultima banda (detector turn_enabled)
    turn_side: int = 0
    turn_distance: float = 0.0
    age: float = math.inf


@dataclass
class ObstacleInfo:
    """Snapshot de um line_msgs/ObstacleDetection (camera superior)."""

    detected: bool = False
    distance: float = 0.0     # m, contato com o chao
    left: float = 0.0         # m, borda esquerda (+ = direita)
    right: float = 0.0        # m, borda direita
    stamp: float = 0.0        # s, do quadro (conta confirmacoes por quadro)
    age: float = math.inf


@dataclass
class Command:
    vx: float = 0.0
    wz: float = 0.0
    vy: float = 0.0          # m/s, + = esquerda (so com vy_gain > 0)
    state: State = State.IDLE
    severity: float = 0.0
    wz_limit: float = 0.0
    preview_active: bool = False
    preview_ff: float = 0.0
    head_mode: HeadMode = HeadMode.CENTER
    head_angle: float = 0.0


class LineKalman:
    """Kalman estendido da linha: x = [e, psi] no centro do robo.

    e   = deslocamento lateral da linha no centro (m, + = linha a direita)
    psi = inclinacao da linha em relacao ao robo (rad, + = para a direita)

    Modelo (linha reta localmente, robo andando vx, vy e girando wz):
        e'   = e + (vx * tan(psi) + vy) * dt
        psi' = psi + wz * dt              (girar a esquerda "entorta" a
                                           linha para a direita na imagem)
    Medida da inferior a L metros a frente:
        lat  = e + L * tan(psi),   head = psi
    """

    LIMITE = math.radians(60.0)     # tan() do modelo nunca perto de 90 graus

    @classmethod
    def _tan(cls, a: float) -> float:
        return math.tan(max(-cls.LIMITE, min(cls.LIMITE, a)))

    def __init__(self) -> None:
        self.ok = False
        self.e = 0.0
        self.psi = 0.0
        self.p = [[1e-4, 0.0], [0.0, 1e-2]]
        self.hist: list[tuple[float, float, float, float, float]] = []
        self.t_medida = -math.inf
        self.t_quadro = -math.inf
        self.look = 0.14

    def prediz(self, now: float, dt: float, v: float, w: float, vy: float,
               cfg: ControllerConfig) -> None:
        self.hist.append((now, dt, v, w, vy))
        while self.hist and now - self.hist[0][0] > 0.5:
            self.hist.pop(0)
        if not self.ok:
            return
        sec2 = 1.0 / max(math.cos(max(-self.LIMITE, min(self.LIMITE, self.psi))) ** 2, 1e-3)
        self.e += (v * self._tan(self.psi) + vy) * dt
        self.psi += w * dt
        f = v * dt * sec2
        p = self.p
        qe = cfg.kalman_q_lat ** 2 * dt
        qp = math.radians(cfg.kalman_q_head_deg) ** 2 * dt
        p00 = p[0][0] + 2.0 * f * p[0][1] + f * f * p[1][1] + qe
        p01 = p[0][1] + f * p[1][1]
        p11 = p[1][1] + qp
        self.p = [[p00, p01], [p01, p11]]

    def mede(self, now: float, obs: 'Observation', cfg: ControllerConfig) -> None:
        """Corrige com um quadro tirado em now - obs.age."""
        look = obs.lookahead_distance if obs.lookahead_distance > 0 else self.look
        self.look = look
        t_m = now - obs.age
        rl = cfg.kalman_sigma_lat_m ** 2
        rh = math.radians(cfg.kalman_sigma_head_deg) ** 2
        discorda = (self.ok and abs(obs.lateral_error - self.lateral(look))
                    > cfg.kalman_reset_lat_m)
        if not self.ok or now - self.t_medida > cfg.kalman_reset_s or discorda:
            psi = obs.heading_error if obs.heading_valid else 0.0
            self.psi = psi
            self.e = obs.lateral_error - look * self._tan(psi)
            # a medida e de t_m: traz para agora pela odometria desde entao
            for (t, dt, v, w, vy) in self.hist:
                if t - 0.5 * dt > t_m:          # passo depois do quadro
                    self.e += (v * self._tan(self.psi) + vy) * dt
                    self.psi += w * dt
            self.p = [[rl + look * look * rh, 0.0], [0.0, rh]]
            self.ok = True
            self.t_medida = now
            return
        # recua a estimativa de agora ate o instante do quadro
        e_m, psi_m = self.e, self.psi
        for (t, dt, v, w, vy) in reversed(self.hist):
            if t - 0.5 * dt <= t_m:             # passo antes do quadro
                break
            psi_m -= w * dt
            e_m -= (v * self._tan(psi_m) + vy) * dt
        sec2 = 1.0 / max(math.cos(max(-self.LIMITE, min(self.LIMITE, psi_m))) ** 2, 1e-3)
        # linhas de medida: lateral sempre; heading so se o quadro tem
        linhas = [((1.0, look * sec2), obs.lateral_error - (e_m + look * self._tan(psi_m)), rl)]
        if obs.heading_valid:
            linhas.append(((0.0, 1.0), obs.heading_error - psi_m, rh))
        # atualizacoes escalares sequenciais (R diagonal)
        for (h, y, r) in linhas:
            p = self.p
            ph0 = p[0][0] * h[0] + p[0][1] * h[1]
            ph1 = p[0][1] * h[0] + p[1][1] * h[1]
            s = h[0] * ph0 + h[1] * ph1 + r
            k0, k1 = ph0 / s, ph1 / s
            self.e += k0 * y
            self.psi += k1 * y
            self.p = [[p[0][0] - k0 * ph0, p[0][1] - k0 * ph1],
                      [p[0][1] - k0 * ph1, p[1][1] - k1 * ph1]]
        self.t_medida = now

    def lateral(self, look: float) -> float:
        return self.e + look * self._tan(self.psi)


class FollowerController:
    """Supervisor + controlador. Um passo por ciclo, com dt medido."""

    def __init__(self, config: ControllerConfig):
        self.config = config
        # superior - inferior, por quadro da inferior; fora do reset: o
        # navega.py desarma e rearma a cada destino e a medida continua valendo
        self._sup_dif: list[float] = []
        self.reset()

    def reset(self) -> None:
        # Desligado SEGUINDO (o navega.py para no destino assim), o robo
        # ficou em cima da linha: a ultima leitura boa sobrevive ao reset
        # para a partida seguinte nao alinhar parado no meio de uma curva.
        # O reset de quando volta a ligar (estado ja IDLE) nao apaga.
        anterior = getattr(self, 'state', State.IDLE)
        if anterior != State.IDLE:
            self._parou_seguindo = (
                getattr(self, '_ultima_seguindo', None)
                if anterior in (State.FOLLOWING, State.DEGRADED) else None)
            # o robo ainda desliza depois de desligar: a leitura acompanha
            # ate ele parar (_acompanha_parada)
            self._parada_fixa = False
            self._parada_quieto = 0.0
            self._parada_desde = None
        elif not hasattr(self, '_parou_seguindo'):
            self._parou_seguindo = None
            self._parada_fixa = True
        self._ultima_seguindo: tuple[float, float] | None = None
        self.state = State.IDLE
        self._vx = 0.0
        self._wz = 0.0
        self._vy = 0.0
        self._error_prev: float | None = None
        self._derivative = 0.0
        self._curvature_filtered = 0.0
        self._curvature_delayed = 0.0
        self._align_alvo = 0.0       # rad a girar, travado na entrada
        self._align_girado = 0.0     # rad ja girados (medidos)
        # acerto no fim do giro de juncao (crossing_align_*)
        self._acerto_t0 = 0.0
        self._acerto_wz = 0.0
        self._acerto_vy = 0.0
        self._acerto_conta = 0
        self._acerto_lado = 0.0       # lado da linha no ultimo quadro bom (+1 = direita)
        self._acerto_volta = 0.0      # rad girados de volta procurando a linha
        self._acerto_sem_linha = False
        self._odom_yaw_rate: float | None = None
        # (instante, curvatura filtrada) para o atraso de transporte
        self._curvature_hist: list[tuple[float, float]] = []
        self._state_since = 0.0
        self._now = 0.0
        self._last_side = 1.0        # +1 = linha saiu pela direita
        self._last_side_time = -math.inf   # quando a inferior foi decisiva
        # ultimo lado visto pela superior enquanto ela era utilizavel
        self._preview_side: float | None = None
        self._preview_side_time = 0.0
        self._preview_ok_time = -math.inf    # ultima vez que a superior valeu
        # memoria de freio: nivel segurado, e onde/quando foi pedido
        self._freio = 0.0
        self._freio_dist = 0.0
        self._freio_t = 0.0
        self._relock_count = 0
        # quina: ultima leitura decisiva da inferior (heading, profundidade)
        self._corner_heading = 0.0
        self._corner_look = 0.0
        self._corner_time = -math.inf
        # curva a frente: lado e distancia odometrica do ponto onde comeca
        self._curva_lado = 0.0
        self._curva_onde = -math.inf
        self._curva_da_superior = False
        self._curva_giro0 = 0.0      # giro acumulado quando a curva foi vista
        self._curva_feita = False    # turn_release_deg: essa curva ja foi feita
        self._giro = 0.0             # giro acumulado (odometria), rad
        self._corner_pela_curva = False
        self._corner_side = 1.0
        self._corner_olho = False
        self._v_medida = 0.0
        self._olho_lado = 0
        self._olho_quadros = 0
        self._olho_dist = -math.inf
        self._olho_viu_saida = False
        self._kf = LineKalman()
        self._corner_phase = ''
        self._corner_dist0 = 0.0
        self._corner_advance = 0.0
        self._corner_turned = 0.0
        self._corner_min_rot = 0.0
        self._corner_cruz = False
        self._corner_giro_t0 = 0.0
        self._cruz_dist = -math.inf
        self.crossing_events = 0
        self.crossing_front_events = 0   # giros de juncao disparados pela superior
        self._cruz_quadros = 0           # quadros seguidos da inferior com faixa do lado pedido
        self._cruz_quadro_t = -math.inf
        self.rastreador = Rastreador()   # crossing_tracker
        self._rast_inf_t = -math.inf
        self._rast_sup_t = -math.inf
        self._rast_usada = -math.inf     # s (chao) da ultima juncao rastreada usada no giro
        self.crossing_tracker_events = 0
        self.preview_follow_events = 0   # vezes que seguiu pela superior
        self._sup_seg_d0 = 0.0           # odometria ao entrar em SUPERIOR
        self._sup_seg_gasto = 0.0        # m seguidos pela superior desde a ultima linha boa
        self._sup_parado = False         # SUPERIOR vindo de parado: alinha antes de andar
        self._sup_giro = 0.0             # rad girados alinhando
        self._sup_vy = 0.0
        self._sup_de_parado = False      # o episodio comecou parado: aceita a superior fraca
        self._sup_falhou = False         # nao alinhou: fica no SAFE_STOP ate a inferior voltar
        self._sup_visto_t = -math.inf    # ultima vez que a superior viu a linha (conf de alinhar)
        self._sup_cruz: list[float] = []  # odometria do centro da faixa vista pela superior
        self._sup_quadro = -math.inf
        self._sup_ult = -math.inf
        self._sup_giro0 = 0.0
        self._sup_lados = 0
        self.crossing_aligns = 0      # giros de juncao que passaram pelo acerto
        self.corner_events = 0
        self._gap_dist0 = 0.0
        self.gap_events = 0
        self._ob_conta = 0
        self._ob_stamp = -1.0
        self._av = {}
        self.avoid_events = 0
        self._busca_giro = 0.0
        self._busca_invertida = False
        self._busca_lado = 1.0
        self._seen_line = False
        self._scan_phase = 0.0
        self._scan_direction = 1.0
        # metricas
        self.loss_events = 0
        self.last_recovery_time = 0.0
        self._recovery_started = 0.0
        self.error_sum = 0.0
        self.error_count = 0
        self.distance = 0.0

    # ------------------------------------------------------------------
    # Depois de desligar seguindo, a leitura "de quando parou" acompanha a
    # linha enquanto o robo desliza ate parar, e so entao congela. Mesa
    # 26/10 (navegacao, pista labt, RAPIDA): desligado no destino numa
    # diagonal, o robo andou mais uns cm freando, a leitura da partida nao
    # bateu com a do instante de desligar, o alinhamento girou o robo para
    # fora da linha e ele ficou em SAFE_STOP. Congelada depois de parado, a
    # leitura continua separando o robo mudado de lugar a mao na espera.
    PARADA_QUIETO_V = 0.01      # m/s: odometria abaixo disto = parado
    PARADA_QUIETO_S = 0.3       # s parado para congelar
    PARADA_MAX_S = 2.0          # s depois de desligar: congela de todo jeito

    def _acompanha_parada(self, obs: Observation, now: float, dt: float,
                          odom_speed: float | None) -> None:
        if self._parou_seguindo is None or getattr(self, '_parada_fixa', True):
            return
        cfg = self.config
        if self._parada_desde is None:
            self._parada_desde = now
        if (obs.valid and obs.heading_valid and obs.age <= cfg.vision_timeout
                and obs.confidence >= cfg.confidence_ok):
            self._parou_seguindo = (obs.lateral_error, obs.heading_error)
        if odom_speed is not None and abs(odom_speed) < self.PARADA_QUIETO_V:
            self._parada_quieto += dt
        else:
            self._parada_quieto = 0.0
        if (self._parada_quieto >= self.PARADA_QUIETO_S
                or now - self._parada_desde >= self.PARADA_MAX_S):
            self._parada_fixa = True

    def _parado_em_cima_da_linha(self, obs: Observation) -> bool:
        """Parou seguindo e a inferior ve a linha como a via ao parar.

        Parado numa curva a linha passa pelo centro e so esta inclinada
        pela curva: alinhar ali gira o robo para fora dela. Robo real 19/10
        20:05 (navega, destino no meio da curva da t4): parou a -25 graus e
        7,5 mm, partiu a -21,7 graus e 10,5 mm; o alinhamento girou 26 graus
        parado, a lateral foi a 42 mm, a confianca a 0,02, e o robo acabou
        em SAFE_STOP e numa linha errada. Largado a mao torto numa reta (o
        caso do alinhamento) a leitura nao bate com a de quando parou.
        """
        ultima = self._parou_seguindo
        if ultima is None:
            return False
        lat, heading = ultima
        cfg = self.config
        return (abs(obs.lateral_error - lat) <= 0.5 * cfg.preview_follow_max_lat_m
                and abs(obs.heading_error - heading)
                <= 0.5 * math.radians(cfg.align_heading_deg))

    def _enter(self, state: State) -> None:
        if state == self.state:
            return
        if self.state == State.IDLE:
            self._parou_seguindo = None    # vale so para a partida seguinte
        if state == State.RECOVERING:
            self.loss_events += 1
            self._recovery_started = self._now
            self._busca_giro = 0.0
            self._busca_invertida = False
        if self.state == State.RECOVERING and state in (
            State.FOLLOWING, State.DEGRADED
        ):
            self.last_recovery_time = self._now - self._recovery_started
        if self.state == State.SUPERIOR:
            self._sup_seg_gasto += self.distance - self._sup_seg_d0
        if state == State.SUPERIOR:
            self._sup_seg_d0 = self.distance
            self.preview_follow_events += 1
        self.state = state
        self._state_since = self._now

    def _elapsed(self) -> float:
        return self._now - self._state_since

    # ------------------------------------------------------------------
    def _mira_da_cabeca(self, obs: Observation) -> float:
        """Para onde a cabeca deve apontar, segundo a camera INFERIOR.

        O head_servo_node soma isto ao proprio loop visual: este termo
        faz o movimento grosso, a imagem da superior refina. Quando a
        superior perde a linha, este termo e a UNICA referencia que
        sobra -- por isso ele precisa continuar valendo alguma coisa.

        POR QUE MUDOU (10/09/2026): antes vinha so da CURVATURA da
        inferior. A curvatura foi desligada com evidencia cruzada
        (curvature_enabled), entao o termo virou zero fixo e a mira
        colapsou para o centro. MEDIDO na pista, com a inferior parada
        em cima de uma quebra: a inferior lia th=+24deg, 5/5 bandas,
        e a superior lia SEM LINHA em 203 de 203 quadros -- a pista
        tinha virado e saido do campo dela, restando um fragmento de
        ~35px na borda. Com a cabeca centrada nao havia o que ler.

        O heading da inferior nao tem esse problema: e medido, e vivo, e
        aponta justamente para onde a pista vai. Projeta-se a linha ate
        a distancia de preview e tira-se o angulo dali:

            lateral(D) = e + (D - L) * tan(theta)
            mira       = atan(lateral(D) / D)

        onde L e a profundidade que a propria inferior ja enxerga, para
        nao contar duas vezes o trecho que ela ja mediu.

        A curvatura continua somando quando for valida -- se ela voltar
        a ser confiavel, melhora a estimativa em vez de substitui-la.
        """
        cfg = self.config
        distancia = max(cfg.preview_lookahead_m, 1e-3)
        lateral = obs.lateral_error
        if obs.heading_valid:
            # tan() explode perto de 90 graus; a mira nao pode ir junto.
            limite = math.radians(60.0)
            heading = max(-limite, min(limite, obs.heading_error))
            avanco = max(0.0, distancia - obs.lookahead_distance)
            lateral += avanco * math.tan(heading)
        if obs.curvature_valid:
            lateral += 0.5 * obs.curvature * distancia * distancia
        bearing = math.atan(lateral / distancia)
        return math.degrees(bearing) * cfg.servo_lookahead_gain

    def _severity(
        self,
        obs: Observation,
        preview: Observation | None,
        servo_bearing_active: bool = False,
        servo_angle_deg: float = 0.0,
    ) -> float:
        """0 = reta limpa e rapida, 1 = pior caso ainda seguindo.

        Combina o que ja aconteceu (erro, orientacao) com o que esta por
        vir (curvatura da propria camera e do preview) e com a qualidade
        da evidencia. E continuo: nao ha degrau de velocidade em curva.
        """
        cfg = self.config
        terms = [
            abs(obs.lateral_error) / cfg.ref_lateral,
            (abs(obs.heading_error) / cfg.ref_heading) if obs.heading_valid else 0.0,
            (abs(obs.curvature) / cfg.ref_curvature) if obs.curvature_valid else 0.0,
            1.0 - obs.confidence,
        ]
        # QUEBRA DE RETA. O heading sobe em DOIS casos que pedem coisas
        # opostas: quebra chegando (frear esta certo) e robo apenas
        # TORTO numa reta (frear so atrasa a recuperacao). O residuo do
        # ajuste separa os dois -- ele e ~zero no segundo caso.
        if obs.residual_valid and cfg.ref_residual > 0.0:
            terms.append(abs(obs.fit_residual) / cfg.ref_residual)
        terms.append(self._severidade_do_preview(preview))
        if servo_bearing_active:
            # A cabeca esta virada N graus para manter a linha centrada:
            # e um aviso direto de que o corpo esta (ou vai precisar
            # ficar) desalinhado por essa ordem de grandeza.
            terms.append(
                cfg.preview_speed_gain
                * abs(math.radians(servo_angle_deg))
                / cfg.ref_heading
            )
        return min(1.0, max(0.0, max(terms)))

    def _preview_no_corpo(
        self, preview: Observation, servo_angle_deg: float
    ) -> tuple[float, float]:
        """Devolve (lateral, heading) do preview no corpo.

        Ver preview_pan_compensation.
        """
        theta = math.radians(servo_angle_deg)
        frente = preview.lookahead_distance - self.config.head_pan_axis_x_m
        lateral = (
            preview.lateral_error * math.cos(theta) + frente * math.sin(theta)
        )
        heading = theta
        if preview.heading_valid:
            heading += preview.heading_error
        return lateral, heading

    def _severidade_do_preview(self, preview: Observation | None) -> float:
        """So a parte da severidade que vem da camera superior."""
        cfg = self.config
        terms = [0.0]
        if preview is not None and preview.curvature_valid:
            terms.append(
                cfg.preview_speed_gain * abs(preview.curvature) / cfg.ref_curvature
            )
        if preview is not None and preview.heading_valid:
            # Mesmo quando a curvatura do preview e rejeitada (quina, nao
            # curva -- ver comentario em preview_heading_gain), o heading
            # sozinho ja e um aviso valido de que algo exigente esta
            # chegando, e antecipa a reducao de velocidade antes mesmo de
            # a camera inferior comecar a ver a quina.
            terms.append(
                cfg.preview_speed_gain
                * abs(preview.heading_error)
                / cfg.ref_heading
            )
        return min(1.0, max(terms))

    def _pedido_de_freio(self, preview: Observation | None) -> float:
        """O que alimenta a memoria de freio: so o HEADING da superior.

        Ver brake_hold_m em ControllerConfig: a curvatura da superior e
        ruido na reta e prendia o robo em v_min.
        """
        cfg = self.config
        if preview is None or not preview.heading_valid:
            return 0.0
        return min(
            1.0,
            cfg.preview_speed_gain * abs(preview.heading_error) / cfg.ref_heading,
        )

    def _segura_freio(self, pedido: float) -> float:
        """Nivel de freio que o preview pediu ha menos de brake_hold_m.

        Um pedido igual ou maior que o segurado renova a contagem; a
        memoria expira pela distancia andada (odometria) ou pelo teto de
        tempo, o que vier primeiro.
        """
        cfg = self.config
        if cfg.brake_hold_m <= 0.0:
            return 0.0
        expirou = (
            self.distance - self._freio_dist >= cfg.brake_hold_m
            or self._now - self._freio_t >= cfg.brake_hold_max_s
        )
        if expirou:
            self._freio = 0.0
        if pedido >= cfg.brake_hold_min_severity and pedido >= self._freio:
            self._freio = pedido
            self._freio_dist = self.distance
            self._freio_t = self._now
        return self._freio

    def _ganho_de_heading(self, vx: float, lookahead: float = 0.0) -> float:
        """k_heading que mantem o amortecimento constante com a velocidade.

        Ver o comentario de heading_gain_scheduling em ControllerConfig
        para a derivacao.

        DESCONTA o que a montagem ja da de graca: medindo o erro a L
        metros A FRENTE do robo, e_medido = e_centro + L*theta, logo
        k_lateral*L ja age como ganho de orientacao. Sem descontar, o
        agendamento empilha por cima e o robo fica sobreamortecido --
        com L=0.11m e k_lateral=9.0 isso sao 0.99 de ganho escondido,
        mais da metade do k_heading nominal.
        """
        cfg = self.config
        if not cfg.heading_gain_scheduling:
            return cfg.k_heading
        v = max(abs(vx), 1e-3)
        wn = math.sqrt(max(v * cfg.k_lateral, 1e-12))
        ja_tem = cfg.k_lateral * max(0.0, lookahead)
        agendado = (
            2.0 * cfg.target_damping * wn - cfg.k_damping * v - ja_tem
        )
        # Piso em heading_gain_min, nao em zero: ver a derivacao la. Zero
        # deixava o robo estacionar torto em baixa velocidade.
        return max(cfg.heading_gain_min, agendado)

    def _atrasa_curvatura(self, now: float, vx: float) -> float:
        """Curvatura que estava sob o robo agora, nao a que esta a frente.

        Ver curvature_eval_distance_m em ControllerConfig: sem isto o
        feedforward vira antes de o robo chegar na curva.
        """
        cfg = self.config
        self._curvature_hist.append((now, self._curvature_filtered))
        if cfg.curvature_eval_distance_m <= 0.0:
            self._curvature_hist = self._curvature_hist[-1:]
            return self._curvature_filtered
        # Velocidade de referencia com piso: parado, o atraso satura no
        # teto em vez de virar divisao por zero.
        v = max(abs(vx), 1e-3)
        atraso = min(
            cfg.curvature_delay_max_s, cfg.curvature_eval_distance_m / v
        )
        alvo = now - atraso
        while len(self._curvature_hist) > 1 and self._curvature_hist[1][0] <= alvo:
            self._curvature_hist.pop(0)
        # Guarda de memoria: o historico nunca precisa passar do teto.
        if len(self._curvature_hist) > 500:
            del self._curvature_hist[:-500]
        return self._curvature_hist[0][1]

    def _alinhamento_terminou(self, obs: Observation) -> bool:
        """Fim do giro de alinhamento, por qualquer um dos criterios.

        A visao so decide enquanto o erro ainda e pequeno o bastante
        para a banda mais proxima aguentar (align_closed_loop_deg);
        fora disso quem manda e a rotacao ja cumprida, estimada
        integrando o wz comandado, mais o timeout como ultimo recurso.
        """
        cfg = self.config
        if self._elapsed() > cfg.align_timeout:
            return True
        # Progresso COM SINAL, no sentido do alvo: girar para o lado
        # errado (odom com sinal trocado, roda patinando ao contrario)
        # nao pode contar como alinhamento cumprido -- sai pelo timeout.
        alvo = abs(self._align_alvo)
        progresso = math.copysign(1.0, self._align_alvo) * self._align_girado
        # Teto de rotacao ANTES da visao: e justamente com a visao ainda
        # dizendo "torto" (linha errada, reflexo) que o robo giraria alem
        # da conta. Antes este teste ficava depois do retorno da visao e
        # depois de um teste mais fraco, e nunca tinha efeito.
        if progresso >= cfg.align_overshoot_guard * alvo:
            return True
        # A VISAO decide sempre que estiver disponivel. Foi um erro
        # anterior tratar a estimativa de rotacao como criterio
        # primario: com atrito estatico o robo nao girava, a estimativa
        # dizia que sim, e o alinhamento terminava com o robo ainda
        # torto (medido: saiu do ALIGNING ainda a -23.7 graus).
        if obs.valid and obs.heading_valid:
            return abs(obs.heading_error) <= math.radians(cfg.align_exit_deg)
        # Sem visao, resta a rotacao MEDIDA pelos encoders.
        return progresso >= alvo

    # --- manobra de quina ------------------------------------------------
    def _quina_detectada(self) -> bool:
        """A linha sumiu logo depois de a inferior ver uma quina decisiva."""
        cfg = self.config
        return (
            cfg.corner_pivot_enabled
            and self._now - self._corner_time <= cfg.corner_memory_s
            and abs(self._corner_heading) >= math.radians(cfg.corner_min_heading_deg)
        )

    def _vao_tardio(
        self, preview_usable: bool, preview: Observation | None,
        servo_angle_deg: float,
    ) -> bool:
        """Vao reconhecido ja em COASTING: a superior VOLTOU a ver a linha reta.

        MEDIDO NO GAZEBO (pista teste, vao de 10 cm, 2a volta): a confianca
        da superior estava em 0,28-0,30 (minimo 0,30) quando a inferior
        perdeu a linha, entao nao virou GAP; um quadro depois ela via a
        linha reta a frente com 0,77, mas a busca gira no lugar e nunca
        alcanca a linha 10 cm a frente -> SAFE_STOP.
        """
        cfg = self.config
        if not (cfg.gap_crossing_enabled and cfg.gap_late_enabled):
            return False
        if not preview_usable or not preview.heading_valid:
            return False
        return (
            abs(servo_angle_deg) <= cfg.preview_center_tol_deg
            and abs(preview.heading_error) <= math.radians(cfg.gap_max_heading_deg)
            and abs(preview.lateral_error) <= cfg.gap_late_max_lateral_m
            and abs(self._corner_heading) <= math.radians(cfg.gap_max_heading_deg)
            and self._now - self._corner_time <= cfg.corner_memory_s + cfg.coast_time
            and not self._curva_vale()
        )

    def _curva_vale(self) -> bool:
        """Diz se a curva vista a frente ainda nao ficou para tras."""
        return (
            self.config.turn_ahead_enabled
            and self._curva_lado != 0.0
            and self.distance <= self._curva_onde + self.config.turn_memory_m
        )

    def _inicia_quina_na_curva(self) -> None:
        """Pivo pela curva vista a frente: lado e avanco medidos."""
        cfg = self.config
        self._corner_side = self._curva_lado
        self._last_side = self._corner_side
        self._last_side_time = self._now
        self._corner_advance = min(
            cfg.corner_advance_max_m,
            max(0.0, self._curva_onde - self.distance
                - cfg.corner_advance_margin_m),
        )
        self._corner_dist0 = self.distance
        self._corner_phase = 'avanco'
        self._corner_turned = 0.0
        self._corner_min_rot = 0.0
        self._corner_cruz = False
        self._corner_pela_curva = True
        self._corner_olho = False
        self._relock_count = 0
        self.corner_events += 1
        self._enter(State.CORNERING)

    def _olho_confirma(self, obs: Observation) -> bool:
        """Quina pelo olho: vertice na janela, robo alinhado, N quadros."""
        cfg = self.config
        valida = (
            obs.turn_side != 0
            and self.distance - self._olho_dist >= cfg.corner_look_cooldown_m
            and 0.0 < obs.turn_distance <= cfg.corner_look_vertex_m
            and self._v_medida <= cfg.corner_look_max_speed
            and abs(obs.lateral_error) <= cfg.corner_look_max_lat_m
            and (not obs.heading_valid
                 or abs(obs.heading_error) <= math.radians(cfg.corner_look_max_head_deg))
        )
        if valida and obs.turn_side == self._olho_lado:
            self._olho_quadros += 1
        elif valida:
            self._olho_lado = obs.turn_side
            self._olho_quadros = 1
        else:
            self._olho_lado = 0
            self._olho_quadros = 0
        return self._olho_quadros >= cfg.corner_look_frames

    def _inicia_quina_no_olho(self, lado: float, vertice: float = 0.0) -> None:
        """Quina pelo ponto de visao: ainda vendo a linha (ver corner_look)."""
        cfg = self.config
        self._corner_side = lado
        self._last_side = lado
        self._last_side_time = self._now
        # avanca ate o vertice ficar em corner_look_target_m, depois gira
        self._corner_advance = max(
            0.0, vertice - cfg.corner_look_target_m - cfg.corner_look_stop_m)
        self._corner_dist0 = self.distance
        self._corner_phase = 'avanco' if self._corner_advance > 0.0 else 'giro'
        self._corner_giro_t0 = self._now
        self._corner_turned = 0.0
        self._corner_min_rot = math.radians(cfg.corner_look_min_rot_deg)
        self._corner_cruz = False
        self._corner_pela_curva = False
        self._corner_olho = True
        self._olho_lado = 0
        self._olho_quadros = 0
        self._olho_dist = self.distance
        self._olho_viu_saida = False
        self._relock_count = 0
        self.corner_events += 1
        self._enter(State.CORNERING)

    def _vao_detectado(self) -> bool:
        """Linha sumiu na inferior, estava reta, e a superior ve a frente."""
        cfg = self.config
        return (
            cfg.gap_crossing_enabled
            and self._now - self._corner_time <= cfg.corner_memory_s
            and abs(self._corner_heading) <= math.radians(cfg.gap_max_heading_deg)
            and self._now - self._preview_ok_time <= cfg.gap_preview_memory_s
        )

    def _inicia_quina(self) -> None:
        cfg = self.config
        # Lado: o da propria quina (sinal do heading), que e a leitura
        # decisiva mais recente da inferior.
        self._corner_side = 1.0 if self._corner_heading >= 0.0 else -1.0
        self._last_side = self._corner_side
        self._last_side_time = self._now
        self._corner_advance = min(
            cfg.corner_advance_max_m,
            max(0.0, self._corner_look - cfg.corner_advance_margin_m),
        )
        # a distancia ja percorrida desde a leitura conta
        self._corner_dist0 = self.distance - max(
            0.0, (self._now - self._corner_time) * abs(self._vx)
        )
        self._corner_phase = 'avanco'
        self._corner_turned = 0.0
        self._corner_min_rot = 0.0
        self._corner_cruz = False
        self._corner_pela_curva = False
        self._corner_olho = False
        self._relock_count = 0
        self.corner_events += 1
        self._enter(State.CORNERING)

    def _faixa_superior(self, preview: Observation | None, servo_angle_deg: float) -> None:
        """Acompanha a faixa da juncao vista pela superior (crossing_front_*)."""
        cfg = self.config
        if (not cfg.crossing_front_enabled or preview is None
                or self.state not in (State.FOLLOWING, State.DEGRADED, State.COASTING)):
            # (COASTING: perdas de 1-3 quadros nao apagam a faixa -- 09/10 11:53
            # houve uma logo antes do giro falso)
            self._sup_cruz = []
            return
        quadro = self._now - preview.age
        if abs(quadro - self._sup_quadro) < 1e-6:
            return                       # o mesmo quadro de antes
        self._sup_quadro = quadro
        if self._sup_cruz and (
                self.distance > self._sup_alvo(corrigido=False) + 0.10   # ja passou
                or (len(self._sup_cruz) < cfg.crossing_front_frames
                    and self.distance - self._sup_ult > 0.05)):
            # confirmada, ela fica ate o robo passar: a superior deixa de ve-la
            # a ~0,24 m, antes do ponto do giro
            self._sup_cruz = []
        if (not preview.crossing or not preview.crossing_sides
                or preview.age > cfg.preview_timeout
                or abs(servo_angle_deg) > cfg.preview_center_tol_deg):
            return
        s = self.distance + preview.crossing_distance
        if self._sup_cruz and abs(s - self._sup_alvo(corrigido=False)) > cfg.crossing_front_tol_m:
            self._sup_cruz = []          # outra faixa (ou nao parada no chao)
        if not self._sup_cruz:
            self._sup_giro0 = self._giro
            self._sup_lados = 0
        elif abs(self._giro - self._sup_giro0) > math.radians(cfg.crossing_front_max_giro_deg):
            self._sup_cruz = []          # girando, a superior varre a linha
            return
        self._sup_cruz.append(s)
        self._sup_lados |= preview.crossing_sides
        self._sup_ult = self.distance

    def _calibra_superior(self, obs: Observation, fresh: bool) -> None:
        """Faixa vista pela inferior que a superior ja tinha: guarda a diferenca."""
        cfg = self.config
        if (not cfg.crossing_front_enabled or not fresh or not obs.crossing
                or len(self._sup_cruz) < cfg.crossing_front_frames):
            return
        dif = self._sup_alvo(corrigido=False) - (self.distance + obs.crossing_distance)
        if abs(dif) <= cfg.crossing_front_vies_max_m:
            self._sup_dif = (self._sup_dif + [dif])[-60:]

    def _superior_vale(self, preview: Observation | None, preview_usable: bool,
                       servo_angle_deg: float) -> bool:
        """A superior ve a linha a frente, alinhada, e ainda ha distancia para
        seguir por ela (preview_follow_*)."""
        cfg = self.config
        if (not cfg.preview_follow_enabled or not preview_usable or preview is None
                or abs(servo_angle_deg) > cfg.preview_center_tol_deg
                or self._sup_seg_usado() >= cfg.preview_follow_max_m):
            return False
        lat, head = self._preview_no_corpo(preview, servo_angle_deg)
        return (abs(lat) <= cfg.preview_follow_max_lat_m
                and abs(head) <= math.radians(cfg.preview_follow_max_head_deg))

    def _superior_ve(self, preview: Observation | None, preview_usable: bool,
                     servo_angle_deg: float) -> bool:
        """A superior ve a linha (alinhada ou nao), com a cabeca centrada --
        o bastante para alinhar parado (preview_follow_conf_min)."""
        cfg = self.config
        return (cfg.preview_follow_enabled and self._preview_visto(preview)
                and abs(servo_angle_deg) <= cfg.preview_center_tol_deg
                and self._sup_seg_usado() < cfg.preview_follow_max_m)

    def _preview_visto(self, preview: Observation | None) -> bool:
        cfg = self.config
        return (preview is not None and cfg.use_preview and preview.valid
                and preview.age <= cfg.preview_timeout
                and preview.confidence >= cfg.preview_follow_conf_min)

    def _entra_superior(self, parado: bool) -> None:
        self._sup_parado = parado
        self._sup_de_parado = parado
        self._sup_giro = 0.0
        self._sup_vy = 0.0
        self._enter(State.SUPERIOR)

    def _sup_seg_usado(self) -> float:
        extra = self.distance - self._sup_seg_d0 if self.state == State.SUPERIOR else 0.0
        return self._sup_seg_gasto + extra

    def _sup_alvo(self, corrigido: bool = True) -> float:
        """Odometria do centro da faixa da superior (corrigida pelo vies medido
        contra a inferior, quando ja ha medida)."""
        ss = sorted(self._sup_cruz)
        alvo = ss[len(ss) // 2]
        if corrigido and len(self._sup_dif) >= 3:
            dd = sorted(self._sup_dif)
            alvo -= dd[len(dd) // 2]
        return alvo

    def _reta_a_frente(self, preview: Observation | None, preview_usable: bool,
                       servo_angle_deg: float, lados: int) -> bool:
        """Faixa de um lado so: a superior ve a linha seguindo reta (T pela
        barra) e nao uma quina/curva. Faixa dos dois lados: sempre vale."""
        cfg = self.config
        if not cfg.crossing_straight_check or lados == 3:
            return True
        if not preview_usable or preview is None or not preview.heading_valid:
            return False
        lat, head = self._preview_no_corpo(preview, servo_angle_deg)
        return (abs(head) <= math.radians(cfg.crossing_straight_max_head_deg)
                and abs(lat) <= cfg.crossing_straight_max_lat_m)

    def _conta_faixa_inferior(self, obs: Observation) -> None:
        """Quadros NOVOS seguidos da inferior com faixa do lado pedido."""
        cfg = self.config
        quadro = self._now - obs.age
        if not math.isfinite(quadro) or abs(quadro - self._cruz_quadro_t) < 1e-6:
            return
        self._cruz_quadro_t = quadro
        bit = {'esquerda': 1, 'direita': 2}.get(cfg.crossing_policy, 0)
        if bit and obs.crossing and obs.crossing_sides & bit:
            self._cruz_quadros += 1
        else:
            self._cruz_quadros = 0

    def _alimenta_rastreador(self, obs: Observation, preview: Observation | None,
                             servo_angle_deg: float) -> None:
        """Cada quadro NOVO das duas cameras no rastreador (crossing_tracker)."""
        cfg = self.config
        q = self._now - obs.age
        if math.isfinite(q) and abs(q - self._rast_inf_t) > 1e-6:
            self._rast_inf_t = q
            self.rastreador.quadro(INF, self.distance, self._giro,
                                   obs.crossing and obs.age <= cfg.vision_timeout,
                                   obs.crossing_sides, obs.crossing_distance)
            self.rastreador.linha(INF, self.distance, self._giro, obs.valid,
                                  obs.confidence, obs.heading_error if obs.heading_valid else 0.0)
        if preview is None:
            return
        q = self._now - preview.age
        if math.isfinite(q) and abs(q - self._rast_sup_t) > 1e-6:
            self._rast_sup_t = q
            centrada = abs(servo_angle_deg) <= cfg.preview_center_tol_deg
            self.rastreador.quadro(SUP, self.distance, self._giro,
                                   centrada and preview.crossing
                                   and preview.age <= cfg.preview_timeout,
                                   preview.crossing_sides, preview.crossing_distance)
            if preview.valid:
                _, head = self._preview_no_corpo(preview, servo_angle_deg)
                self.rastreador.linha(SUP, self.distance, self._giro, True,
                                      preview.confidence, head)

    def _juncao_rastreada(self):
        """Juncao confirmada, com o lado pedido, chegando ao ponto do giro."""
        cfg = self.config
        if cfg.crossing_policy not in ('esquerda', 'direita'):
            return None
        bit = 1 if cfg.crossing_policy == 'esquerda' else 2
        for j in self.rastreador.a_frente(self.distance, cfg.crossing_tracker_start_m):
            if j.lados & bit and j.s > self._rast_usada + 0.05:
                return j
        return None

    def _giro_pela_superior(self) -> bool:
        cfg = self.config
        return (
            cfg.crossing_front_enabled
            and len(self._sup_cruz) >= cfg.crossing_front_frames
            and cfg.crossing_policy in ('esquerda', 'direita')
            and self._sup_lados & (1 if cfg.crossing_policy == 'esquerda' else 2)
            and self.state in (State.FOLLOWING, State.DEGRADED, State.COASTING)
            and self.distance - self._cruz_dist >= cfg.crossing_cooldown_m
            and self._sup_alvo() - self.distance <= cfg.crossing_front_start_m
        )

    def _inicia_entrada(self, obs: Observation) -> None:
        """Chegando na linha cruzando inclinado (partida pela superior): avanca
        ate a linha cruzar o centro do robo e gira para o lado da inclinacao."""
        h = obs.heading_error
        L = obs.lookahead_distance
        # onde a linha cruza o eixo do robo: lateral(u) = lat + (u - L) tan h = 0
        u = L - obs.lateral_error / math.tan(h) if abs(math.tan(h)) > 0.05 else L
        self._sup_cruz = []
        self._corner_side = 1.0 if h > 0.0 else -1.0
        self._last_side = self._corner_side
        self._last_side_time = self._now
        self._corner_advance = max(0.0, min(0.30, u))
        self._corner_dist0 = self.distance
        self._corner_phase = 'avanco'
        self._corner_turned = 0.0
        self._corner_min_rot = 0.5 * abs(h)
        self._corner_cruz = True          # mesma saida do giro de juncao (acerto)
        self._corner_pela_curva = False
        self._corner_olho = False
        self._cruz_dist = self.distance
        self._relock_count = 0
        self._enter(State.CORNERING)

    def _inicia_cruzamento(self, obs: Observation | None,
                           avanco: float | None = None) -> None:
        """Vira no cruzamento: avanca ate o centro e gira para o lado pedido."""
        cfg = self.config
        self._sup_cruz = []
        self._corner_side = 1.0 if cfg.crossing_policy == 'direita' else -1.0
        self._last_side = self._corner_side
        self._last_side_time = self._now
        if avanco is None:
            avanco = obs.crossing_distance
        self._corner_advance = max(0.0, avanco - cfg.crossing_margin_m)
        self._corner_dist0 = self.distance
        self._corner_phase = 'avanco'
        self._corner_turned = 0.0
        self._corner_min_rot = math.radians(cfg.crossing_min_rot_deg)
        if obs is not None and obs.heading_valid:
            # quanto o robo ja aponta para o lado do giro, em relacao ao ramo
            # por onde chega (linha inclinada para o lado oposto ao giro)
            adianto = max(0.0, -self._corner_side * obs.heading_error)
            self._corner_min_rot = max(math.radians(cfg.crossing_min_rot_floor_deg),
                                       self._corner_min_rot - adianto)
        self._corner_cruz = True
        self._corner_pela_curva = False
        self._corner_olho = False
        self._cruz_dist = self.distance
        self._relock_count = 0
        self.crossing_events += 1
        self._enter(State.CORNERING)

    def _inicia_acerto(self) -> None:
        self._corner_phase = 'acerto'
        self._acerto_t0 = self._now
        self._acerto_wz = 0.0
        self._acerto_vy = 0.0
        self._acerto_conta = 0
        # Passar do ponto e girar demais: a linha sai pelo lado OPOSTO ao do
        # giro (girando para a direita ela vai para a esquerda da imagem).
        # Robo real 09/10 (J3): a linha sumiu ja no 1o quadro do acerto, o
        # lado ficou vazio e o robo esperou parado 2,5 s.
        self._acerto_lado = -self._corner_side
        self._acerto_volta = 0.0
        self._acerto_sem_linha = False
        self.crossing_aligns += 1

    def _acerto_com_linha(self, obs: Observation) -> None:
        """Parado no fim do giro de juncao: so sai com a linha alinhada e no centro."""
        cfg = self.config
        boa = (obs.valid and obs.heading_valid
               and obs.confidence >= cfg.confidence_min)
        # Linha vista (confidence_min) basta para fechar: robo real 08/10, J6
        # alinhada e centrada (-1 grau, 5,8 mm) com confianca 0,28 ficou
        # parada 2,4 s ate o prazo esperando confidence_ok (0,30).
        if (boa
                and abs(obs.heading_error) <= math.radians(cfg.crossing_align_head_deg)
                and abs(obs.lateral_error) <= cfg.crossing_align_lat_m):
            self._acerto_conta += 1
            if self._acerto_conta >= cfg.crossing_align_frames:
                self._enter(State.FOLLOWING if obs.confidence >= cfg.confidence_ok
                            else State.DEGRADED)
                return
        else:
            self._acerto_conta = 0
        if self._now - self._acerto_t0 > cfg.crossing_align_timeout:
            self._enter(State.FOLLOWING if obs.confidence >= cfg.confidence_ok
                        else State.DEGRADED)
            return
        if not boa:
            self._acerto_wz = 0.0
            self._acerto_vy = 0.0
            return
        self._acerto_sem_linha = False
        self._acerto_volta = 0.0
        if obs.lateral_error != 0.0:
            self._acerto_lado = math.copysign(1.0, obs.lateral_error)
        th = max(-math.radians(45.0), min(math.radians(45.0), obs.heading_error))
        e_centro = obs.lateral_error - obs.lookahead_distance * math.tan(th)
        self._acerto_wz = max(-cfg.align_wz, min(cfg.align_wz,
                                                 -cfg.crossing_align_head_gain * th))
        lim = cfg.crossing_align_vy_max
        vy = max(-lim, min(lim, -cfg.crossing_align_lat_gain * e_centro))
        if abs(obs.lateral_error) > cfg.crossing_align_lat_m and abs(vy) < cfg.crossing_align_vy_min:
            # abaixo disso a roda nao anda (atrito parado)
            vy = math.copysign(cfg.crossing_align_vy_min, vy if vy != 0.0 else -e_centro)
        self._acerto_vy = vy

    def _quina_com_linha(self, obs: Observation) -> None:
        cfg = self.config
        if self._corner_phase == 'acerto':
            self._acerto_com_linha(obs)
            return
        if self._corner_phase == 'avanco' and (self._corner_cruz or self._corner_olho):
            return        # no cruzamento / no olho a linha continua visivel
        if self._corner_phase == 'avanco':
            # A linha voltou antes do vertice: nao era quina (ou ja passou).
            if obs.confidence >= cfg.confidence_ok:
                self._enter(State.FOLLOWING)
            return
        if self._corner_olho:
            inclina = (self._corner_side * obs.heading_error
                       if obs.heading_valid else 0.0)
            if inclina >= math.radians(cfg.corner_look_saida_deg):
                self._olho_viu_saida = True
            alinhado = (
                self._olho_viu_saida
                and obs.heading_valid
                and self._corner_turned >= self._corner_min_rot
                and (
                    # passou do ponto: sai e o seguimento corrige
                    inclina <= -math.radians(cfg.corner_exit_deg)
                    or (abs(obs.heading_error) <= math.radians(cfg.corner_exit_deg)
                        and abs(obs.lateral_error) <= cfg.corner_look_exit_lat_m)
                )
            )
        else:
            alinhado = (
                obs.heading_valid
                and abs(obs.heading_error) <= math.radians(cfg.corner_exit_deg)
                and self._corner_turned >= self._corner_min_rot
            )
        if alinhado:
            self._relock_count += 1
            if self._relock_count >= cfg.corner_relock_frames:
                self._relock_count = 0
                if self._corner_cruz and cfg.crossing_align_enabled:
                    self._inicia_acerto()
                    return
                self._enter(
                    State.FOLLOWING
                    if obs.confidence >= cfg.confidence_ok
                    else State.DEGRADED
                )
        else:
            self._relock_count = 0
            self._quina_sem_linha()

    def _quina_sem_linha(self) -> None:
        cfg = self.config
        if self._corner_phase == 'acerto':
            # sem linha: o giro passou do ponto -- volta para o lado em que
            # ela foi vista por ultimo (camera a frente do centro: girar
            # para a direita traz para o meio a linha que saiu pela direita)
            self._acerto_vy = 0.0
            self._acerto_sem_linha = True
            if (self._acerto_lado != 0.0 and self._acerto_volta
                    < math.radians(cfg.crossing_align_back_deg)):
                self._acerto_wz = -self._acerto_lado * cfg.align_wz
            else:
                self._acerto_wz = 0.0
            if self._now - self._acerto_t0 > cfg.crossing_align_timeout:
                self._enter(State.RECOVERING)
            return
        # timeout do GIRO (o avanco e limitado pela distancia): no
        # cruzamento o avanco e longo e comia o tempo do giro.
        desde = (self._now - self._corner_giro_t0 if self._corner_phase == 'giro'
                 else 0.0)
        if (
            desde > cfg.corner_timeout
            or self._elapsed() > cfg.corner_timeout + 5.0
            or self._corner_turned >= math.radians(
                cfg.corner_look_max_rot_deg if self._corner_olho
                else cfg.corner_max_rot_deg)
        ):
            self._enter(State.RECOVERING)

    # --- desvio de obstaculo -------------------------------------------
    def _inicia_desvio(self, ob: ObstacleInfo) -> None:
        cfg = self.config
        folga = cfg.robot_half_width_m + cfg.avoid_margin_m
        # quanto andar de lado para cada lado (y + = esquerda)
        para_esq = folga - ob.left       # a direita do robo passa a borda esq.
        para_dir = folga + ob.right
        if cfg.avoid_side == 'esquerda':
            lado = 1.0
        elif cfg.avoid_side == 'direita':
            lado = -1.0
        elif abs(para_esq - para_dir) < 0.01:
            lado = 1.0 if cfg.avoid_default_side == 'esquerda' else -1.0
        else:
            lado = 1.0 if para_esq < para_dir else -1.0
        self._av = {
            'fase': 'freia', 'lado': lado,
            'desloc': para_esq if lado > 0 else para_dir,
            'passa': ob.distance + cfg.avoid_obstacle_depth_m + cfg.avoid_rear_m,
            'x': 0.0, 'y': 0.0, 'yaw': 0.0,
            'ox': ob.distance + 0.5 * cfg.avoid_obstacle_depth_m,
            'face': ob.distance,
            'oy': -0.5 * (ob.left + ob.right),
        }
        self._ob_conta = 0
        self.avoid_events += 1
        self._enter(State.AVOIDING)

    def _desvio(self, obs: Observation, fresh: bool, dt: float, command: Command) -> None:
        cfg = self.config
        av = self._av
        # pose local desde o inicio do desvio (odometria + vy comandado)
        c, s = math.cos(av['yaw']), math.sin(av['yaw'])
        vx = self._vx
        vy = self._vy
        av['x'] += (c * vx - s * vy) * dt
        av['y'] += (s * vx + c * vy) * dt
        giro = self._odom_yaw_rate if self._odom_yaw_rate is not None else self._wz
        av['yaw'] += giro * dt
        # rumo segurado: corrige so o yaw acumulado
        wz_alvo = max(-0.5, min(0.5, -2.0 * av['yaw']))
        vx_alvo, vy_alvo = 0.0, 0.0
        fase = av['fase']
        folga = av['face'] - av['x'] - cfg.avoid_front_m
        if fase == 'freia':
            if abs(self._vx) < 0.01:
                perto = cfg.avoid_front_m > 0.0 and folga < cfg.avoid_margin_m
                av['fase'] = 'recua' if perto else 'lado'
        elif fase == 'recua':
            vx_alvo = -cfg.avoid_vx
            if folga >= cfg.avoid_margin_m:
                vx_alvo = 0.0
                if abs(self._vx) < 0.01:
                    av['fase'] = 'lado'
        elif fase == 'lado':
            vy_alvo = av['lado'] * cfg.avoid_vy
            if av['lado'] * av['y'] >= av['desloc']:
                av['fase'] = 'passa'
        elif fase == 'passa':
            vx_alvo = cfg.avoid_vx
            if av['x'] >= av['passa']:
                av['fase'] = 'volta'
        elif fase == 'volta':
            vx_alvo = 0.04
            vy_alvo = -av['lado'] * cfg.avoid_vy
            if (
                fresh and obs.confidence >= cfg.confidence_ok
                and av['lado'] * av['y'] <= 0.6 * av['desloc']
            ):
                self._enter(State.FOLLOWING)
            elif av['lado'] * av['y'] < -0.5 * av['desloc']:
                self._enter(State.RECOVERING)
        if self._elapsed() > cfg.avoid_timeout:
            self._enter(State.RECOVERING)
        self._vx = self._ramp(self._vx, vx_alvo, cfg.decel, dt)
        self._vy = self._ramp(self._vy, vy_alvo, cfg.vy_accel, dt)
        self._wz = self._ramp(self._wz, wz_alvo, cfg.wz_accel, dt)
        self._error_prev = None
        self._derivative = 0.0
        # cabeca no objeto (graus, + = direita)
        rumo = math.atan2(av['oy'] - av['y'], av['ox'] - av['x']) - av['yaw']
        command.head_mode = HeadMode.HOLD
        command.head_angle = max(-60.0, min(60.0, -math.degrees(rumo)))
        command.severity = 1.0
        command.wz_limit = 0.5

    def _wz_limit(self, vx: float) -> float:
        """Teto de giro que o chassi aguenta a esta velocidade linear."""
        cfg = self.config
        k = max(cfg.wheel_base_k, 1e-6)
        saturation = max(0.0, (cfg.wheel_max_mps - abs(vx)) / k)
        no_reversal = cfg.arc_ratio * abs(vx) / k
        return min(cfg.wz_max, saturation, no_reversal)

    def _steering(
        self,
        obs: Observation,
        preview: Observation | None,
        vx: float,
        dt: float,
        servo_bearing_active: bool = False,
        servo_angle_deg: float = 0.0,
    ) -> tuple[float, bool, float]:
        cfg = self.config

        error = obs.lateral_error
        if self._error_prev is None:
            derivative_raw = 0.0
        else:
            derivative_raw = (error - self._error_prev) / max(dt, 1e-3)
        self._error_prev = error
        alpha = dt / max(cfg.derivative_tau + dt, 1e-6)
        self._derivative += alpha * (derivative_raw - self._derivative)

        heading = obs.heading_error if obs.heading_valid else 0.0

        # Feedback: sinal de menos converte "linha a direita" (+x) em
        # "girar para a direita" (wz negativo na convencao ROS).
        wz = -(
            cfg.k_lateral * error
            + self._ganho_de_heading(vx, obs.lookahead_distance) * heading
            + cfg.k_damping * self._derivative
        )

        # Feedforward geometrico da propria camera inferior: para seguir
        # um arco de curvatura kappa a velocidade v, omega = v * kappa.
        # Curvatura ATRASADA: a que esta sob o robo agora. A crua, que
        # olha a frente, e para a CABECA antecipar -- nao para o corpo
        # virar cedo.
        #
        # SEM porta em obs.curvature_valid: a validade ja viaja no
        # historico (o filtro decai a zero quando a leitura e invalida, e
        # e esse zero que e atrasado). A porta usava a validade do frame
        # ATUAL, ~0,4 s a frente: na saida de uma curva, a quebra seguinte
        # invalidava o frame e zerava o feedforward da curva que o robo
        # ainda estava fazendo.
        wz += -cfg.k_feedforward * self._curvature_delayed * vx

        # Feedforward de preview: entra saturado e so quando a cabeca esta
        # centrada. Nunca vira a referencia de direcao. Dois termos,
        # curvatura (curva suave) e heading (quina/reta angulada), somados
        # e SO ENTAO saturados juntos -- assim o teto vale para a
        # contribuicao total do preview, nao para cada termo separado.
        preview_raw = 0.0
        preview_active = False
        if preview is not None and preview.curvature_valid:
            preview_raw += -cfg.preview_ff_gain * preview.curvature * vx
            preview_active = True
        if preview is not None and preview.heading_valid:
            preview_raw += -cfg.preview_heading_gain * preview.heading_error
            preview_active = True
        if servo_bearing_active:
            # Leitura direta e geometricamente limpa: o angulo do servo
            # ja E o bearing do corpo em relacao a linha, sem precisar
            # inferir nada da imagem em movimento.
            preview_raw += -cfg.servo_bearing_gain * math.radians(servo_angle_deg)
            preview_active = True

        preview_ff = 0.0
        if preview_active:
            # Mesmo teto para os tres termos somados -- curvatura,
            # heading de imagem e bearing do servo -- garante que a
            # camera/cabeca de cima nunca dominam a referencia primaria,
            # nao importa qual caminho estiver contribuindo.
            ceiling = cfg.preview_ff_max_ratio * cfg.wz_max
            preview_ff = max(-ceiling, min(ceiling, preview_raw))
            wz += preview_ff

        return wz, preview_active, preview_ff

    def _filtra(self, obs: Observation, now: float, dt: float,
                odom_speed: float | None, odom_yaw_rate: float | None) -> Observation:
        """Kalman da linha (kalman_enabled): devolve a observacao com o erro de AGORA."""
        cfg = self.config
        kf = self._kf
        v = odom_speed if odom_speed is not None else self._vx
        w = odom_yaw_rate if odom_yaw_rate is not None else self._wz
        kf.prediz(now, dt, v, w, self._vy, cfg)
        boa = (obs.valid and obs.age <= cfg.vision_timeout
               and obs.confidence >= cfg.confidence_min)
        if boa:
            t_quadro = now - obs.age
            if abs(t_quadro - kf.t_quadro) > 1e-4:     # quadro NOVO
                kf.t_quadro = t_quadro
                kf.mede(now, obs, cfg)
        if not boa or not kf.ok:
            return obs
        look = obs.lookahead_distance if obs.lookahead_distance > 0 else kf.look
        return replace(obs, lateral_error=kf.lateral(look),
                       heading_error=kf.psi, heading_valid=True)

    def _ramp(self, current: float, target: float, rate: float, dt: float) -> float:
        step = rate * dt
        return max(current - step, min(current + step, target))

    # ------------------------------------------------------------------
    def update(
        self,
        now: float,
        enabled: bool,
        obs: Observation,
        preview: Observation | None = None,
        odom_speed: float | None = None,
        servo_angle_deg: float = 0.0,
        odom_yaw_rate: float | None = None,
        obstacle: ObstacleInfo | None = None,
    ) -> Command:
        cfg = self.config
        if self._now == 0.0:
            # Primeiro ciclo apos reset: nao ha dt medido e o relogio ROS
            # e um numero grande, entao ancorar _state_since aqui evita
            # que _elapsed() dispare um timeout imediato.
            dt = 0.02
            self._state_since = now
        else:
            dt = max(1e-3, min(0.2, now - self._now))
        self._now = now

        self._odom_yaw_rate = odom_yaw_rate
        self._giro += (
            odom_yaw_rate if odom_yaw_rate is not None else self._wz
        ) * dt
        if odom_speed is not None:
            self.distance += abs(odom_speed) * dt
            self._v_medida = abs(odom_speed)
        else:
            self._v_medida = abs(self._vx)

        if not enabled:
            self._acompanha_parada(obs, now, dt, odom_speed)
            self.state = State.IDLE
            self._vx = 0.0
            self._wz = 0.0
            self._vy = 0.0
            self._error_prev = None
            self._derivative = 0.0
            return Command(state=State.IDLE, head_mode=HeadMode.CENTER)

        if cfg.kalman_enabled or cfg.kalman_sombra:
            filtrada = self._filtra(obs, now, dt, odom_speed, odom_yaw_rate)
            if cfg.kalman_enabled:
                obs = filtrada

        # Uma deteccao so conta como fresca se e valida, recente e com
        # confianca acima do piso. Idade vem do stamp do frame, entao uma
        # camera travada (publicando o mesmo frame ou nada) envelhece.
        fresh = (
            obs.valid
            and obs.age <= cfg.vision_timeout
            and obs.confidence >= cfg.confidence_min
        )
        if (fresh and self.state in (State.FOLLOWING, State.DEGRADED)
                and obs.heading_valid and obs.confidence >= cfg.confidence_ok):
            self._ultima_seguindo = (obs.lateral_error, obs.heading_error)
        preview_usable = (
            preview is not None
            and cfg.use_preview
            and preview.valid
            and preview.age <= cfg.preview_timeout
            and preview.confidence >= cfg.preview_confidence_min
        )
        # Assim que o preview vale, memoriza o lado. O calculo do lado e o
        # mesmo usado na recuperacao: com a cabeca girada quem manda e o
        # angulo do pan, com ela centrada e o erro lateral do preview.
        if preview_usable:
            self._preview_ok_time = self._now
            if cfg.preview_pan_compensation:
                lat_c, head_c = self._preview_no_corpo(
                    preview, servo_angle_deg)
                projetado = lat_c
                if preview.heading_valid:
                    limite = math.radians(60.0)
                    projetado += cfg.recovery_projection_m * math.tan(
                        max(-limite, min(limite, head_c))
                    )
                if abs(projetado) >= cfg.recovery_side_min_m:
                    self._preview_side = 1.0 if projetado >= 0.0 else -1.0
                    self._preview_side_time = self._now
            elif abs(servo_angle_deg) > cfg.preview_center_tol_deg:
                self._preview_side = 1.0 if servo_angle_deg >= 0.0 else -1.0
                self._preview_side_time = self._now
            else:
                # Mesma projecao usada para _last_side, e pela mesma razao:
                # na aproximacao da quebra o erro lateral da superior ainda
                # e ruido (medido: +5,8mm e -0,5mm) enquanto o heading dela
                # ja marca +49,6deg e +66,9deg. Projetando 50mm isso da
                # +64mm e +117mm -- o lado da quebra, sem ambiguidade.
                projetado = preview.lateral_error
                if preview.heading_valid:
                    projetado += cfg.recovery_projection_m * math.tan(
                        preview.heading_error
                    )
                # So leitura DECISIVA vira memoria: ver recovery_side_min_m.
                if abs(projetado) >= cfg.recovery_side_min_m:
                    self._preview_side = 1.0 if projetado >= 0.0 else -1.0
                    self._preview_side_time = self._now

        # Curva a frente: a leitura mais recente de qualquer camera. A da
        # superior so com a cabeca centrada (profundidade e lado sao do
        # quadro dela).
        if cfg.turn_ahead_enabled:
            fontes = (
                (obs, fresh, False),
                (preview, preview_usable
                 and abs(servo_angle_deg) <= cfg.preview_center_tol_deg, True),
            )
            for fonte, ok, sup in fontes:
                if ok and fonte.turn_side:
                    # Curva NOVA = vista depois de o robo passar o ponto da
                    # anterior (a superior olha 0,2-0,43 m a frente: o que
                    # ela ve antes disso e a mesma curva chegando).
                    if self.distance > self._curva_onde:
                        self._curva_giro0 = self._giro
                        self._curva_feita = False
                    self._curva_lado = 1.0 if fonte.turn_side > 0 else -1.0
                    self._curva_onde = self.distance + fonte.turn_distance
                    self._curva_da_superior = sup

        # O preview so entra no calculo de direcao com a cabeca centrada.
        # Com o pan girado, o deslocamento horizontal na imagem mistura
        # "a linha desviou" com "a camera girou", e nao existe aqui uma
        # calibracao camera-servo para separar os dois. Fora da tolerancia
        # ele deixa de valer como feedforward -- mas continua valendo na
        # recuperacao, onde so o LADO importa e o proprio angulo do servo
        # ja diz para onde a cabeca estava olhando quando achou a linha.
        head_centered = abs(servo_angle_deg) <= cfg.preview_center_tol_deg
        # Papel DIRECAO e papel VELOCIDADE usam caminhos separados. Os
        # dois exigem cabeca centrada (ambiguidade de projecao), mas o
        # de direcao esta desligado por padrao -- ver os comentarios das
        # chaves em ControllerConfig.
        preview_ready = preview_usable and head_centered
        preview_steer = (
            preview if (preview_ready and cfg.preview_steering_enabled)
            else None
        )
        preview_speed = (
            preview if (preview_ready and cfg.preview_speed_enabled)
            else None
        )
        if (
            cfg.preview_speed_any_pan
            and cfg.preview_speed_enabled
            and preview_usable
            and not head_centered
        ):
            # Cabeca girada: o heading vai para o corpo (+ angulo do pan).
            _, heading_corpo = self._preview_no_corpo(preview, servo_angle_deg)
            preview_speed = replace(
                preview, heading_error=heading_corpo, heading_valid=True,
                curvature_valid=False,
            )
        # Bearing do servo: NAO exige cabeca centrada -- e o oposto do
        # preview acima, porque so faz sentido quando a cabeca esta de
        # fato girada rastreando a linha (head_mode=TRACK).
        servo_bearing_active = cfg.use_servo_bearing and preview_usable

        # Filtro da curvatura usada no feedforward. Roda sempre que ha
        # leitura fresca e valida; quando a curvatura fica invalida
        # (heading grande, poucas bandas), o filtro DECAI para zero em
        # vez de segurar o ultimo valor -- segurar uma curvatura velha
        # manteria o robo curvando depois que a curva ja acabou.
        alpha_k = dt / max(cfg.curvature_filter_tau + dt, 1e-6)
        alvo_k = obs.curvature if (fresh and obs.curvature_valid) else 0.0
        self._curvature_filtered += alpha_k * (alvo_k - self._curvature_filtered)
        # A cabeca usa a curvatura CRUA (antecipa); o corpo usa a
        # ATRASADA (a que esta sob ele agora).
        self._curvature_delayed = self._atrasa_curvatura(now, self._vx)

        if fresh:
            self._seen_line = True
            self._sup_falhou = False
            if (obs.confidence >= cfg.confidence_ok
                    and self.state in (State.FOLLOWING, State.DEGRADED)):
                self._sup_seg_gasto = 0.0    # linha boa na inferior: zera o limite
            # MEDIDO NO ROBO (pista do laboratorio, curva real): exatamente
            # na transicao para a perda, a leitura "fresca" (que so exige
            # confidence_min=0.15) as vezes vem com o sinal invertido em
            # relacao as leituras confiaveis anteriores -- a curva aperta,
            # a camera perde a linha por um instante, e o ultimo frame
            # antes de cair pra COASTING/RECOVERING pode ser justamente
            # esse frame ruim. Como last_side decide o LADO do giro de
            # busca em RECOVERING, confiar nele sem filtro fazia o robo
            # buscar para o lado ERRADO logo depois de uma curva bem
            # negociada (dois casos reais: conf 0.52->0.15 e 0.53->0.24,
            # sinal invertendo nos dois exatamente quando a confianca
            # cruzou para abaixo de confidence_ok). Exigir confidence_ok
            # (nao so confidence_min) para atualizar last_side ancora a
            # busca na ultima leitura em que a linha realmente estava
            # bem vista, nao no ultimo pixel ruidoso antes de perder.
            if obs.confidence >= cfg.confidence_ok:
                # NAO usa o erro lateral cru. MEDIDO NA PISTA
                # (10/09/2026): entrando em curva, as bandas morrem por
                # HEADING enquanto o erro lateral ainda esta em +3 a
                # +5mm -- ou seja, ruido. Decidir o lado da busca por
                # esse sinal e cara-ou-coroa, e o robo girava para o
                # lado errado ("perde, vira pro lado perdido, e ai
                # acha"). A linha PROJETADA a frente responde a pergunta
                # certa -- para onde a linha estava indo:
                #     x(D) = lateral + D * tan(heading)
                # Com lateral +3mm e heading +14deg, projetar 50mm ja da
                # +15mm: o lado da curva, sem ambiguidade.
                projetado = obs.lateral_error
                if obs.heading_valid:
                    limite = math.radians(60.0)
                    heading = max(-limite, min(limite, obs.heading_error))
                    projetado += cfg.recovery_projection_m * math.tan(heading)
                if cfg.recovery_side_min_m <= 0.0:
                    self._last_side = 1.0 if projetado >= 0.0 else -1.0
                elif abs(projetado) >= cfg.recovery_side_min_m:
                    # So leitura DECISIVA muda o lado (recovery_side_min_m).
                    self._last_side = 1.0 if projetado >= 0.0 else -1.0
                    self._last_side_time = self._now
                if obs.heading_valid:
                    self._corner_heading = obs.heading_error
                    self._corner_look = obs.lookahead_distance
                    self._corner_time = self._now
            self.error_sum += abs(obs.lateral_error)
            self.error_count += 1

        # --- obstaculo: confirma por quadro e dispara o desvio ---------
        if cfg.avoid_enabled and obstacle is not None:
            novo = obstacle.stamp != self._ob_stamp
            self._ob_stamp = obstacle.stamp
            if novo:
                valido = (
                    obstacle.detected
                    and obstacle.age <= 0.3
                    and abs(servo_angle_deg) <= cfg.avoid_head_center_tol_deg
                )
                self._ob_conta = self._ob_conta + 1 if valido else 0
            # Diante de um objeto de verdade a superior ainda ve a linha
            # RETA chegando ate a base dele; numa quina fechada ela ve o
            # ramo de saida (heading de 75 graus) ou ja o perdeu, e a fita
            # desse ramo pode parecer objeto (medido na mesa, quina de 70
            # graus, camera "real": desviou de nada e se perdeu).
            reta_a_frente = (
                preview_usable
                and (not preview.heading_valid
                     or abs(preview.heading_error)
                     <= math.radians(cfg.avoid_max_preview_heading_deg))
            )
            if (
                self.state in (State.FOLLOWING, State.DEGRADED)
                and reta_a_frente
                and self._ob_conta >= cfg.avoid_confirm_frames
                and obstacle.detected
                and obstacle.distance <= cfg.avoid_trigger_m
            ):
                self._inicia_desvio(obstacle)

        self._faixa_superior(preview, servo_angle_deg)
        self._calibra_superior(obs, fresh)
        self._conta_faixa_inferior(obs)
        if cfg.crossing_tracker:
            self._alimenta_rastreador(obs, preview, servo_angle_deg)
        rastreada = (self._juncao_rastreada()
                     if cfg.crossing_tracker
                     and self.state in (State.FOLLOWING, State.DEGRADED, State.COASTING)
                     and self.distance - self._cruz_dist >= cfg.crossing_cooldown_m
                     else None)
        if self._preview_visto(preview):
            self._sup_visto_t = self._now

        # --- transicoes de estado -----------------------------------
        if self.state == State.AVOIDING:
            pass              # o desvio decide a propria saida (abaixo)
        elif not self._seen_line and not fresh and self._superior_ve(
                preview, preview_usable, servo_angle_deg):
            # partida com a inferior cega (robo real 09/10: parado 45 s no
            # fim da corda com confianca 0 e a superior vendo a linha)
            self._seen_line = True
            self._entra_superior(parado=True)
        elif not self._seen_line:
            self._enter(State.IDLE)
        elif rastreada is not None and self._reta_a_frente(
                preview, preview_usable, servo_angle_deg, rastreada.lados):
            self.crossing_tracker_events += 1
            self._rast_usada = rastreada.s
            self._inicia_cruzamento(obs if fresh else None, rastreada.s - self.distance)
        elif (
            # Juncao ANTES da linha: chegando num T pela perna a linha acaba
            # no mesmo quadro em que a barra aparece (confianca 0,09 no robo
            # real, 05/10) e a perda de linha vencia; o giro nao saia.
            not cfg.crossing_tracker
            and self.state in (State.FOLLOWING, State.DEGRADED, State.COASTING)
            and obs.crossing
            and obs.age <= cfg.vision_timeout
            and cfg.crossing_policy in ('esquerda', 'direita')
            and obs.crossing_sides & (1 if cfg.crossing_policy == 'esquerda' else 2)
            and self.distance - self._cruz_dist >= cfg.crossing_cooldown_m
            and self._cruz_quadros >= cfg.crossing_frames
            and self._reta_a_frente(preview, preview_usable, servo_angle_deg,
                                    obs.crossing_sides)
        ):
            self._inicia_cruzamento(obs)
        elif not cfg.crossing_tracker and self._giro_pela_superior() and self._reta_a_frente(
                preview, preview_usable, servo_angle_deg, self._sup_lados):
            # a inferior nao viu a faixa que a superior viu parada no chao
            self.crossing_front_events += 1
            self._inicia_cruzamento(None, self._sup_alvo() - self.distance)
        elif fresh:
            if self.state == State.ALIGNING:
                if self._alinhamento_terminou(obs):
                    self._enter(
                        State.FOLLOWING
                        if obs.confidence >= cfg.confidence_ok
                        else State.DEGRADED
                    )
            elif self.state == State.CORNERING:
                self._quina_com_linha(obs)
            elif (
                self.state in (State.FOLLOWING, State.DEGRADED)
                and cfg.corner_look_enabled
                and self._olho_confirma(obs)
            ):
                self._inicia_quina_no_olho(1.0 if obs.turn_side > 0 else -1.0,
                                           obs.turn_distance)
            elif self.state == State.GAP:
                self._relock_count += 1
                if self._relock_count >= cfg.gap_relock_frames:
                    self._relock_count = 0
                    self._enter(
                        State.FOLLOWING
                        if obs.confidence >= cfg.confidence_ok
                        else State.DEGRADED
                    )
                elif self.distance - self._gap_dist0 > cfg.gap_max_m:
                    self._enter(State.RECOVERING)
            elif (self.state == State.SUPERIOR and self._sup_de_parado
                  and obs.heading_valid
                  and abs(obs.heading_error) > math.radians(cfg.align_heading_deg)
                  # ja em cima da linha (parou numa curva: ela passa perto do
                  # centro e so esta inclinada pela curva) segue, nao entra
                  # (robo real 09/10 18:42: 9,5 mm e -26 graus na volta de
                  # fora; a entrada girou 84 graus e o robo se perdeu)
                  and not (obs.confidence >= cfg.confidence_ok
                           and abs(obs.lateral_error) <= 0.5 * cfg.preview_follow_max_lat_m)):
                # chegou na linha cruzando inclinado: a inferior a ve ~0,19 m a
                # frente, com o centro ainda fora dela -- avanca ate o centro
                # estar sobre a linha e gira, como no giro de juncao
                self._inicia_entrada(obs)
            elif self.state in (State.RECOVERING, State.SAFE_STOP, State.SUPERIOR):
                self._relock_count += 1
                if self._relock_count >= cfg.relock_frames:
                    self._enter(
                        State.FOLLOWING
                        if obs.confidence >= cfg.confidence_ok
                        else State.DEGRADED
                    )
            elif (
                self.state == State.IDLE
                and cfg.align_on_start
                and obs.heading_valid
                and obs.confidence >= cfg.confidence_ok
                and abs(obs.heading_error) > math.radians(cfg.align_heading_deg)
                and not self._parado_em_cima_da_linha(obs)
            ):
                # Largado torto: alinha parado antes de andar. Ver o
                # comentario de align_on_start em ControllerConfig.
                self._relock_count = 0
                # Trava o alvo AGORA, com a leitura boa que acabou de
                # autorizar a manobra. Depois disso a visao pode se
                # perder no meio do giro sem estragar o alinhamento.
                self._align_alvo = obs.heading_error
                self._align_girado = 0.0
                self._enter(State.ALIGNING)
            else:
                self._relock_count = 0
                self._enter(
                    State.FOLLOWING
                    if obs.confidence >= cfg.confidence_ok
                    else State.DEGRADED
                )
        else:
            self._relock_count = 0
            if self.state == State.ALIGNING:
                # Perder a linha no meio do giro e ESPERADO (a banda mais
                # proxima so aguenta ~9 graus). O robo esta parado, entao
                # nao ha o que abortar: segue ate cumprir o alvo travado
                # ou estourar o timeout.
                if self._alinhamento_terminou(obs):
                    self._enter(State.COASTING)
            elif self.state in (State.FOLLOWING, State.DEGRADED):
                if self._quina_detectada():
                    self._inicia_quina()
                elif cfg.corner_pivot_enabled and self._curva_vale():
                    self._inicia_quina_na_curva()
                elif self._vao_detectado():
                    self._gap_dist0 = self.distance
                    self._relock_count = 0
                    self.gap_events += 1
                    self._enter(State.GAP)
                else:
                    self._enter(State.COASTING)
            elif self.state == State.GAP:
                if self.distance - self._gap_dist0 > cfg.gap_max_m:
                    self._enter(State.RECOVERING)
            elif self.state == State.CORNERING:
                self._quina_sem_linha()
            elif self.state == State.COASTING:
                if self._vao_tardio(preview_usable, preview, servo_angle_deg):
                    self._gap_dist0 = self.distance
                    self._relock_count = 0
                    self.gap_events += 1
                    self._enter(State.GAP)
                elif self._elapsed() > cfg.coast_time:
                    if self._superior_vale(preview, preview_usable, servo_angle_deg):
                        self._entra_superior(parado=False)
                    else:
                        self._enter(State.RECOVERING)
            elif self.state == State.SUPERIOR:
                if (self._sup_parado and (
                        self._elapsed() > cfg.preview_follow_align_s
                        or self._sup_giro > math.radians(cfg.preview_follow_turn_max_deg))):
                    self._sup_falhou = True
                    self._enter(State.SAFE_STOP)     # nao alinhou: para
                elif (self._sup_seg_usado() >= cfg.preview_follow_max_m
                      or (not (self._sup_de_parado and not self._sup_parado)
                          and self._now - (self._sup_visto_t if self._sup_de_parado
                                           else self._preview_ok_time)
                          > cfg.preview_follow_lost_s)):
                    self._enter(State.RECOVERING)
            elif (self.state == State.RECOVERING
                  and self._superior_vale(preview, preview_usable, servo_angle_deg)):
                self._entra_superior(parado=False)
            elif (self.state == State.SAFE_STOP and not self._sup_falhou
                  and self._superior_ve(preview, preview_usable, servo_angle_deg)):
                self._entra_superior(parado=True)
            elif self.state == State.RECOVERING:
                if cfg.recovery_sweep_deg > 0.0:
                    fim = (
                        self._elapsed() > cfg.recovery_sweep_time
                        or (
                            self._busca_invertida
                            and -self._busca_lado * self._busca_giro
                            >= math.radians(cfg.recovery_sweep_deg)
                        )
                    )
                else:
                    fim = self._elapsed() > cfg.recovery_time
                if fim:
                    self._enter(State.SAFE_STOP)

        command = Command(state=self.state)

        # --- acao por estado ----------------------------------------
        if self.state in (State.IDLE, State.SAFE_STOP):
            self._vx = self._ramp(self._vx, 0.0, cfg.decel, dt)
            self._wz = self._ramp(self._wz, 0.0, cfg.wz_accel, dt)
            self._error_prev = None
            self._derivative = 0.0
            if (
                self.state == State.SAFE_STOP
                and cfg.scan_in_safe_stop
                and cfg.head_tracking_enabled
            ):
                # O corpo esta parado (vx e wz vao a zero acima), entao
                # varrer a cabeca aqui e ganho puro de percepcao, sem
                # risco de atuacao. MEDIDO NA PISTA (09/09/2026): num
                # episodio de perda de 9.9s, a cabeca varreu so os 3s de
                # RECOVERING e depois ficou parada no centro por ~7s --
                # o robo se cegava exatamente enquanto esperava a linha
                # voltar. Continuar varrendo aumenta a chance de
                # reencontrar sozinho (ou assim que alguem reposicionar).
                command.head_mode = HeadMode.SCAN
            else:
                command.head_mode = HeadMode.CENTER

        elif self.state == State.ALIGNING:
            # Gira PARADO: sem avanco nao ha desvio lateral nenhum, que e
            # exatamente o que impedia o alinhamento andando para frente.
            # Nao usa _wz_limit aqui de proposito -- aquele teto existe
            # para nao inverter roda EM MOVIMENTO, e com vx=0 ele daria
            # zero. Mesma logica do giro de busca em RECOVERING.
            self._vx = self._ramp(self._vx, 0.0, cfg.decel, dt)
            # O sentido vem do alvo TRAVADO, nao da leitura instantanea:
            # no meio do giro a leitura pode sumir ou ficar ruidosa.
            restante = self._align_alvo - self._align_girado
            alvo = -math.copysign(cfg.align_wz, restante)
            self._wz = self._ramp(self._wz, alvo, cfg.wz_accel, dt)
            # Progresso pelo giro MEDIDO nos encoders. Integrar o
            # comandado era o erro anterior: com atrito estatico o robo
            # ficava parado e a conta seguia correndo.
            medido = (
                self._odom_yaw_rate
                if self._odom_yaw_rate is not None
                else self._wz
            )
            self._align_girado += -medido * dt
            self._error_prev = None
            self._derivative = 0.0
            command.severity = 1.0
            command.wz_limit = cfg.align_wz
            command.head_mode = HeadMode.CENTER

        elif self.state in (State.FOLLOWING, State.DEGRADED):
            severity = self._severity(
                obs, preview_speed, servo_bearing_active, servo_angle_deg
            )
            # O preview pode sumir (cabeca girada, confianca baixa) bem
            # quando a quebra chega; o freio que ele pediu continua.
            pedido = self._pedido_de_freio(preview_speed)
            if (
                cfg.preview_loss_brake
                and cfg.use_preview
                and not preview_usable
                and abs(servo_angle_deg) <= 2.0 * cfg.preview_center_tol_deg
                and 0.0 < self._now - self._preview_ok_time <= cfg.preview_loss_window_s
            ):
                pedido = 1.0
            if (
                cfg.avoid_enabled
                and cfg.avoid_prebrake
                and obstacle is not None
                and obstacle.detected
                and obstacle.age <= 0.3
                and obstacle.distance <= cfg.avoid_trigger_m
                and abs(servo_angle_deg) <= cfg.avoid_head_center_tol_deg
            ):
                pedido = 1.0
            if (
                cfg.turn_release_deg > 0.0
                and not self._curva_feita
                and self._curva_vale()
                and self._curva_da_superior
                and abs(self._giro - self._curva_giro0)
                >= math.radians(cfg.turn_release_deg)
            ):
                self._curva_feita = True
                self._freio = 0.0
            if (
                cfg.turn_brake > 0.0
                and self._curva_vale()
                and self._curva_da_superior
                and not self._curva_feita
            ):
                pedido = max(pedido, cfg.turn_brake)
            if (
                cfg.crossing_brake > 0.0
                and preview_speed is not None
                and preview_speed.crossing
            ):
                pedido = max(pedido, cfg.crossing_brake)
            severity = max(severity, self._segura_freio(pedido))
            if self.state == State.DEGRADED:
                # Evidencia fraca: anda no minimo e ignora o preview
                # baseado em imagem, que nao tem como ser mais confiavel
                # que a camera primaria. O bearing do servo e uma leitura
                # geometrica direta, independente dessa fraqueza -- por
                # isso continua valendo mesmo em DEGRADED.
                severity = 1.0
                preview_steer = None
            target_vx = cfg.v_min + (cfg.v_max - cfg.v_min) * (1.0 - severity)
            rate = cfg.accel if target_vx > self._vx else cfg.decel
            self._vx = self._ramp(self._vx, target_vx, rate, dt)

            wz_raw, preview_active, preview_ff = self._steering(
                obs, preview_steer, self._vx, dt,
                servo_bearing_active, servo_angle_deg,
            )
            limit = self._wz_limit(self._vx)
            wz_target = max(-limit, min(limit, wz_raw))
            self._wz = self._ramp(self._wz, wz_target, cfg.wz_accel, dt)
            self._wz = max(-limit, min(limit, self._wz))

            command.severity = severity
            command.wz_limit = limit
            command.preview_active = preview_active
            command.preview_ff = preview_ff
            command.head_mode = (
                HeadMode.TRACK if cfg.head_tracking_enabled
                else HeadMode.CENTER
            )
            if cfg.head_tracking_enabled:
                command.head_angle = self._mira_da_cabeca(obs)

        elif self.state == State.CORNERING:
            command.severity = 1.0
            command.head_mode = HeadMode.HOLD
            command.head_angle = self._corner_side * 30.0
            if self._corner_phase == 'avanco':
                self._vx = self._ramp(self._vx, cfg.v_min, cfg.decel, dt)
                self._wz = self._ramp(self._wz, 0.0, cfg.wz_accel, dt)
                frenagem = 0.0
                if cfg.corner_stop_lag_s > 0.0 and self._corner_pela_curva:
                    v = abs(self._vx)
                    frenagem = (
                        v * cfg.corner_stop_lag_s
                        + v * v / (2.0 * max(cfg.decel, 1e-3))
                    )
                andado = self.distance - self._corner_dist0
                if andado + frenagem >= self._corner_advance:
                    self._corner_phase = 'giro'
                    self._corner_turned = 0.0
                    self._corner_giro_t0 = self._now
            elif self._corner_phase == 'acerto':
                self._vx = self._ramp(self._vx, 0.0, cfg.decel, dt)
                self._wz = self._ramp(self._wz, self._acerto_wz, cfg.wz_accel, dt)
                if self._acerto_sem_linha:
                    medido = (self._odom_yaw_rate if self._odom_yaw_rate is not None
                              else self._wz)
                    self._acerto_volta += abs(medido) * dt
                command.head_mode = HeadMode.CENTER
            else:
                freio = cfg.corner_look_decel if self._corner_olho else cfg.decel
                self._vx = self._ramp(self._vx, 0.0, freio, dt)
                alvo = -self._corner_side * cfg.corner_wz
                self._wz = self._ramp(self._wz, alvo, cfg.wz_accel, dt)
                medido = (
                    self._odom_yaw_rate
                    if self._odom_yaw_rate is not None
                    else self._wz
                )
                self._corner_turned += -self._corner_side * medido * dt
            self._error_prev = None
            self._derivative = 0.0
            command.wz_limit = cfg.corner_wz

        elif self.state == State.AVOIDING:
            self._desvio(obs, fresh, dt, command)

        elif self.state == State.SUPERIOR:
            medido = (self._odom_yaw_rate if self._odom_yaw_rate is not None
                      else self._wz)
            self._sup_giro += abs(medido) * dt
            # comecou parado: a superior com a linha inclinada tem confianca
            # baixa (0,15 a 42 graus) -- vale o minimo de alinhar
            sup_ok = preview_usable or (self._sup_de_parado and self._preview_visto(preview))
            alvo_wz = 0.0
            self._sup_vy = 0.0
            limit = cfg.align_wz
            if self._sup_parado:
                # Alinha no lugar: primeiro a inclinacao (gira), depois o
                # lado (anda de lado); so entao anda pela superior.
                self._vx = self._ramp(self._vx, 0.0, cfg.decel, dt)
                if self._preview_visto(preview):
                    lat, _ = self._preview_no_corpo(preview, servo_angle_deg)
                    mira = math.atan2(lat, max(preview.lookahead_distance, 0.10))
                    if abs(mira) > math.radians(cfg.preview_follow_aim_deg):
                        alvo_wz = -math.copysign(cfg.align_wz, mira)
                    else:
                        self._sup_parado = False     # ponto a frente: vai ate ele
            else:
                # Persegue o ponto da linha que a superior ve a frente (pure
                # pursuit: curvatura 2*lat/L^2), devagar e com a cabeca centrada.
                self._vx = self._ramp(self._vx, cfg.preview_follow_speed, cfg.decel, dt)
                if sup_ok:
                    # (sem a superior, vindo de parado, segue reto: chegando
                    # perto o ponto sai da vista dela)
                    lat, _ = self._preview_no_corpo(preview, servo_angle_deg)
                    L = max(preview.lookahead_distance, 0.10)
                    alvo_wz = -self._vx * 2.0 * lat / (L * L + lat * lat)
                limit = max(self._wz_limit(self._vx), 0.3)
            alvo_wz = max(-limit, min(limit, alvo_wz))
            self._wz = self._ramp(self._wz, alvo_wz, cfg.wz_accel, dt)
            self._error_prev = None
            self._derivative = 0.0
            command.severity = 1.0
            command.wz_limit = limit
            command.head_mode = HeadMode.CENTER

        elif self.state == State.GAP:
            # Reto, em v_min: o vao e curto e a superior ja viu a linha
            # continuando. Girar aqui so tiraria o robo do alinhamento.
            self._vx = self._ramp(self._vx, cfg.v_min, cfg.decel, dt)
            self._wz = self._ramp(self._wz, 0.0, cfg.wz_accel, dt)
            self._error_prev = None
            self._derivative = 0.0
            command.severity = 1.0
            command.wz_limit = 0.0
            command.head_mode = HeadMode.CENTER

        elif self.state == State.COASTING:
            # Perda de 1 a 3 frames (sombra, reflexo, vibracao). Parar de
            # vez aqui joga o robo para fora da linha por inercia e por
            # tranco mecanico; seguir na velocidade normal e avancar cego.
            # O meio termo: mantem a curva que ja estava sendo feita e
            # desacelera para uma fracao de v_min. Em 0.25 s a 0.035 m/s
            # o robo anda menos de 1 cm.
            target_vx = cfg.v_min * cfg.coast_speed_ratio
            self._vx = self._ramp(self._vx, target_vx, cfg.decel, dt)
            limit = self._wz_limit(self._vx)
            self._wz = max(-limit, min(limit, self._wz))
            command.wz_limit = limit
            command.severity = 1.0
            command.head_mode = HeadMode.CENTER

        elif self.state == State.RECOVERING:
            # Perda confirmada: nao avanca mais. Gira devagar para o lado
            # por onde a linha saiu e usa a camera superior para varrer.
            self._vx = self._ramp(self._vx, 0.0, cfg.decel, dt)
            command.severity = 1.0
            command.wz_limit = cfg.recovery_wz

            if cfg.scan_in_recovery and cfg.head_tracking_enabled:
                command.head_mode = HeadMode.SCAN
            else:
                command.head_mode = HeadMode.CENTER

            # O LADO e decidido ANTES do giro deste tick (antes o giro
            # usava o lado do tick anterior).
            if preview_usable and cfg.preview_recovery_enabled:
                # A camera superior achou a linha. Ela decide o LADO do
                # giro, nunca a magnitude. _preview_side acabou de ser
                # calculado neste update: angulo do pan com a cabeca
                # girada, lateral PROJETADO pelo heading com ela centrada.
                # Antes este ramo usava o lateral CRU, que na quebra e
                # ruido (-0,5 mm com heading +49,6 graus) e mandava girar
                # para o lado errado. Sem lado decisivo ainda (_preview_side
                # None: a superior sempre viu a linha centrada) fica o anterior.
                if self._preview_side is not None:
                    self._last_side = self._preview_side
                # Para de varrer e segura onde encontrou, para o robo girar
                # em direcao a linha em vez de perseguir a cabeca.
                command.head_mode = HeadMode.HOLD
                command.head_angle = servo_angle_deg
            elif (
                cfg.preview_recovery_enabled
                and self._preview_side is not None
                and self._now - self._preview_side_time
                <= cfg.preview_memory_time
                and (
                    cfg.recovery_side_min_m <= 0.0
                    or self._preview_side_time >= self._last_side_time
                )
            ):
                # A superior nao ve nada AGORA, mas viu a curva ha pouco.
                # Vale se for a evidencia decisiva mais recente: se a
                # inferior foi decisiva DEPOIS (ela ve a quina por ultimo,
                # com a linha ja inclinada), a dela e mais atual.
                # So o lado; a magnitude continua sendo recovery_wz.
                self._last_side = self._preview_side
            if (
                self._curva_vale()
                and not preview_usable
                and not self._busca_invertida
            ):
                # A curva vista a frente e a evidencia mais forte de lado
                # que existe: o ruido do lateral numa reta nao a apaga.
                self._last_side = self._curva_lado

            if cfg.recovery_sweep_deg > 0.0:
                # Leque: mede o giro (odometria) e inverte uma vez.
                medido = (
                    self._odom_yaw_rate
                    if self._odom_yaw_rate is not None
                    else self._wz
                )
                self._busca_giro += medido * dt
                if self._busca_invertida and not preview_usable:
                    self._last_side = self._busca_lado
                limite = math.radians(cfg.recovery_sweep_deg)
                sentido = -self._last_side          # sinal do wz pedido
                if (
                    not self._busca_invertida
                    and sentido * self._busca_giro >= limite
                ):
                    self._busca_invertida = True
                    self._busca_lado = -self._last_side
                    self._last_side = self._busca_lado
            target_wz = -self._last_side * cfg.recovery_wz
            self._wz = self._ramp(self._wz, target_wz, cfg.wz_accel, dt)

        # Deslocamento lateral: so seguindo, com leitura boa (vy_gain).
        vy_alvo = 0.0
        if (
            cfg.vy_gain > 0.0
            and self.state == State.FOLLOWING
            and fresh
            and obs.heading_valid
            and obs.confidence >= cfg.confidence_ok
        ):
            limite = math.radians(45.0)
            th = max(-limite, min(limite, obs.heading_error))
            e_centro = obs.lateral_error - obs.lookahead_distance * math.tan(th)
            vy_alvo = max(-cfg.vy_max, min(cfg.vy_max, -cfg.vy_gain * e_centro))
        if (
            self.state == State.CORNERING
            and self._corner_phase == 'giro'
            and cfg.corner_pivot_point_m > 0.0
        ):
            # Acoplado ao giro MEDIDO (odometria com giroscopio), nao ao
            # pedido: o chassi entrega menos giro que o pedido (Gazebo: 41%
            # a -1,0 rad/s; real: -0,22 a -0,67 para -0,90), e com o vy do
            # pedido o ponto de giro ia para 0,33 m e a camera saia da
            # quina. Sem odometria, usa o pedido.
            giro = (self._odom_yaw_rate if self._odom_yaw_rate is not None
                    else self._wz)
            self._vy = -giro * cfg.corner_pivot_point_m
            if (
                self._corner_olho
                and cfg.corner_look_lat_gain > 0.0
                and fresh
                and obs.valid
                and obs.confidence >= cfg.confidence_min
            ):
                corr = -cfg.corner_look_lat_gain * obs.lateral_error
                lim = cfg.corner_look_lat_vy_max
                self._vy += max(-lim, min(lim, corr))
        elif self.state == State.CORNERING and self._corner_phase == 'acerto':
            self._vy = self._ramp(self._vy, self._acerto_vy, cfg.vy_accel, dt)
        elif self.state == State.SUPERIOR:
            self._vy = self._ramp(self._vy, self._sup_vy, cfg.vy_accel, dt)
        elif self.state != State.AVOIDING:
            self._vy = self._ramp(self._vy, vy_alvo, cfg.vy_accel, dt)

        command.vx = self._vx
        command.wz = self._wz
        command.vy = self._vy
        return command

    # ------------------------------------------------------------------
    @property
    def mean_abs_error(self) -> float:
        if self.error_count == 0:
            return 0.0
        return self.error_sum / self.error_count

    @property
    def state_name(self) -> str:
        return STATE_NAMES[self.state]
