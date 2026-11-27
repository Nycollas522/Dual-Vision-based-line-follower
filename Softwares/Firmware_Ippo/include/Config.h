#pragma once

#include <Arduino.h>

namespace Config {

constexpr char NAME[] = "ESP32S3_OMNI_LINE";
constexpr uint8_t N = 4;

enum Wheel : uint8_t {
  FL = 0,
  FR = 1,
  RL = 2,
  RR = 3,
};

constexpr uint8_t IN1[N] = {5, 39, 8, 47};   //5, 39, 8, 47
constexpr uint8_t IN2[N] = {4, 40, 9, 16};   //4, 40, 9, 16
constexpr uint8_t ENCA[N] = {6, 42, 11, 21};  //6, 42, 11, 21
constexpr uint8_t ENCB[N] = {7, 41, 10, 18};   //7, 41, 10, 18
constexpr int8_t MOTOR_SIGN[N] = {1, 1, 1, 1};
constexpr int8_t ENC_SIGN[N] = {1, 1, 1, 1};

constexpr uint8_t BTN1 = 12;
constexpr uint8_t BTN2 = 14;
constexpr uint8_t SERVO = 13;
constexpr uint8_t BATT = 15;
constexpr uint8_t BUZZER = 45;
constexpr uint8_t RGB = 48;

constexpr uint8_t SDA = 1;
constexpr uint8_t SCL = 2;
constexpr uint8_t MPU_ADDR = 0x68;
constexpr uint8_t OLED_ADDR = 0x3C;

constexpr uint32_t I2C_HZ = 400000;
constexpr uint32_t CONTROL_US = 10000;

// Versao do esquema de Settings gravado em NVS. INCREMENTE sempre que o
// SIGNIFICADO de um campo mudar -- sem isso o valor antigo continua em
// NVS e o default novo nunca pega. A v2 marca a troca dos encoders para
// decodificacao x4, que multiplica ticksRev por 4.
// v4 (24/09/2026): MAX VELOCIDADE acima de 1.0 m/s volta ao default --
// o menu deixava ir a 2.0, o que desliga na pratica a saturacao por roda
// do firmware (achado em NVS com 2.00, sem registro de quem mudou).
constexpr uint32_t SETTINGS_VERSION = 4;

// Baud da UART para o CH343. MEDIDO em 10/09/2026: a telemetria antiga
// (209 B a 5 Hz) ocupava 9.1% de 115200. Com ODOM/WHEEL a 50 Hz o uso
// iria a 55%, apertado; a 921600 fica em 7%.
constexpr uint32_t SERIAL_BAUD = 921600;
// Telemetria em DOIS grupos. O controle roda a 100 Hz e o controlador do
// Pi a 50 Hz, mas tudo chegava a 5 Hz -- odometria com ate 200 ms de
// idade. Agora o que o controle usa vai rapido e o resto continua lento.
constexpr uint32_t TELEMETRY_MS = 200;       // ENC, TARGET, PWM, IMU, SERVO, BATT
constexpr uint32_t TELEMETRY_FAST_MS = 20;   // ODOM, WHEEL  (50 Hz)
constexpr uint32_t OLED_MS = 500;
constexpr uint32_t CMD_TIMEOUT_MS = 200;

constexpr uint32_t MOTOR_PWM_HZ = 20000;
constexpr uint8_t MOTOR_PWM_BITS = 8;
constexpr int PWM_MAX = 255;
// FEEDFORWARD DA MALHA DE VELOCIDADE, medido em 22/09/2026.
//
// O antigo era um degrau FIXO de 100 PWM em qualquer velocidade. Medindo
// o motor sob carga (robo girando no proprio eixo, no chao):
//
//     PWM 138 -> roda faz 0.0136 m/s      PWM 158 -> 0.1820 m/s
//     ajuste: v = 0.00857*pwm - 1.1797
//     limiar de atrito 138 PWM   ganho 117 PWM por m/s
//
// Ou seja, os 100 PWM ficavam 38 ABAIXO do ponto em que a roda comeca a
// andar. Quem cobria a diferenca era o integral, e ele leva ~10 s para
// somar os 36 PWM que faltam com o erro tipico -- num seguidor cujo
// comando muda toda hora, ele nunca chega la. Era isso que fazia a
// entrega cair para 27% do pedido em giro lento.
//
// Agora o feedforward acompanha o alvo:  ff = STATIC + KV * |alvo|
//
// ATENCAO: estes numeros foram medidos GIRANDO NO CHAO, que e a carga
// mais pesada (os roletes raspam de lado). Andando em linha reta a carga
// e menor, entao o ff sobra um pouco e o PID corrige para baixo -- que e
// o lado seguro para errar.
constexpr int STATIC_PWM_DEFAULT = 138;
constexpr float KV_PWM_DEFAULT = 117.0f;

// 200 (era 180). Com o ff proporcional, 0.30 m/s ja pede 173 PWM e
// sobrariam 7 para o PID corrigir -- apertado demais. 200 de 255 e 78%
// de duty, com folga para o PID sem forcar o motor.
constexpr int PWM_LIMIT_DEFAULT = 200;

constexpr float WHEEL_D_M = 0.078f;
constexpr float WHEEL_C = PI * WHEEL_D_M;
// x4: o PCNT conta as duas bordas dos DOIS canais (ver EncoderManager).
//
// POR QUE MUDOU (18/09/2026): com x1 e janela de 10 ms a velocidade de
// roda so podia valer 0, 0.074, 0.149... e o robo trabalha entre 0.07 e
// 0.20 m/s. A roda direita, a 0.106 m/s, da 1.43 ticks por janela --
// abaixo de 1 ela le EXATAMENTE ZERO girando perfeitamente. Foi isso, e
// nao falha mecanica, que produziu o "roda parada" nos diagnosticos.
//
// x4 leva a quantizacao para 0.0186 m/s. Combinado com a janela mais
// longa do estimador (ver SPEED_WIN_*), a telemetria chega a ~0.004.
constexpr float TICKS_REV_DEFAULT = 1320.0f;

// Janelas do estimador de velocidade, em periodos de controle (10 ms).
// Curta para o PID (realimentacao rapida), longa para telemetria e
// odometria (leitura limpa). Sao independentes de proposito: o PID
// aguenta ruido, quem le do lado de fora nao.
constexpr uint8_t SPEED_WIN_PID = 3;    //  30 ms
constexpr uint8_t SPEED_WIN_TEL = 10;   // 100 ms
constexpr uint8_t SPEED_HIST = 16;      // tamanho do buffer circular

// Deteccao de roda travada: alvo acima de STALL_TARGET com velocidade
// medida abaixo de STALL_SPEED por mais de STALL_MS. Os limiares so
// fazem sentido com x4 + janela longa: a quantizacao da leitura e
// ~0.002 m/s, entao 0.01 e sinal de verdade e nao arredondamento.
constexpr float STALL_TARGET = 0.030f;
constexpr float STALL_SPEED = 0.010f;
constexpr uint32_t STALL_MS = 300;
// Medido: 17.6cm entre eixo dianteiro e traseiro, 15.4cm entre rodas
// esquerda/direita.
constexpr float HALF_L = 0.088f;
constexpr float HALF_W = 0.077f;
constexpr float K = HALF_L + HALF_W;

constexpr float MAX_WHEEL_MPS = 0.70f;
constexpr float MAX_WZ_ACCEL = 6.0f;
constexpr float KP_DEFAULT = 120.0f;
constexpr float KI_DEFAULT = 100.0f;
constexpr float KD_DEFAULT = 5.0f;
constexpr float I_LIMIT = 1.2f;

// FREIO ATIVO (28/09/2026). O PWM sai em IN1 com IN2 em LOW: no DRV8871
// isso e acionamento/RODA LIVRE (fast decay), e o feedforward (>= 138 PWM
// com o sinal do alvo) nao deixa o PID inverter a roda. Resultado medido
// nos 8 CSVs de 28/09: pedindo menos velocidade, a roda so perde
// velocidade por atrito, 0,23-0,31 m/s2 -- metade da rampa de 0,6 m/s2
// que o seguidor pede. Chegando na quina a 0,25 m/s em vez de v_min, a
// camera inferior perde a linha (simulador: 4,2 -> 1,3-1,8 perdas por
// volta com freio).
// Agora: roda mais rapida que o alvo (mesmo sentido, ou alvo zero) por
// mais que esta margem -> FREIO (IN1 = IN2 = HIGH, curto nos terminais).
// Solta com metade da margem (histerese). O alvo desce na rampa do
// seguidor, entao o freio acompanha a rampa em vez de travar a roda.
// Persistido em NVS e ajustavel no menu (FREIO); 0 = desligado (como era).
constexpr float BRAKE_MARGIN_DEFAULT = 0.03f;   // m/s

constexpr float YAW_ENCODER_WEIGHT = 0.15f;

// EIXO DO YAW NA IMU. A placa do MPU6050 NAO esta deitada: esta em pe,
// com o chip apontando para a frente do robo. MEDIDO em 18/09/2026 com
// o robo parado -- a gravidade aparece em ax = +9.85, nao em az:
//     ax +9.846   ay +0.273   az +2.094
// Ou seja o eixo VERTICAL e o X do chip, e o yaw se mede em gx.
//
// O firmware lia gz, que nesse arranjo e um eixo horizontal e fica em
// ~0.001 rad/s parado. Resultado: dg era sempre ~0 e o yaw integrado
// andava a 15% da taxa real (so o termo de encoder sobrevivia). E o
// calibrate() removia vies de gz enquanto gx carregava -0.132 rad/s
// (-7.6 graus/s) sem correcao nenhuma.
//
// Nao afetou o controle: o ROS le twist.angular.z, que vem so dos
// encoders. Afetou od.yaw, od.x e od.y, que ninguem consumia.
//
// 0 = X, 1 = Y, 2 = Z. Detectado automaticamente pela gravidade no
// boot; estes sao so o ponto de partida.
constexpr uint8_t IMU_YAW_AXIS_DEFAULT = 0;
constexpr int8_t IMU_YAW_SIGN_DEFAULT = 1;

// TRIM DO SERVO DA CABECA, em graus fisicos somados a TODO comando do
// servo (boot, STOP, SERVO,a do Pi e teste do menu). Com ele o "0" do
// protocolo e o centro CALIBRADO, e a cabeca ja nasce alinhada -- antes
// o boot e o STOP iam para o centro mecanico e ficavam tortos ate o Pi
// mandar o primeiro comando.
// MEDIDO (24/09/2026): varrendo o pan e comparando as duas cameras numa
// reta, o alinhamento ficou em -(0 + 7.0) no protocolo antigo, ou seja
// SERVO,-7. Persistido em NVS e ajustavel pelo menu (SERVO TRIM).
constexpr float SERVO_TRIM_DEFAULT = -7.0f;

// PERFIL DE VELOCIDADE do seguidor: 0 SUAVE, 1 MEDIA, 2 RAPIDA. O ESP32
// so guarda e mostra; quem traduz em v_min/v_max e o Pi (mode_manager,
// tabela no line_follower.yaml), lendo o campo vperfil da linha SETTINGS
// -- que sai no boot e a cada SALVAR. Escolhe-se ANTES da corrida.
constexpr uint8_t SPEED_PROFILE_DEFAULT = 0;
// APITO DE PRESENCA: um bipe curto a cada N segundos enquanto o robo PODE
// ANDAR (SEGUIDOR armado ou RC), para quem esta perto saber que ele esta
// ali e nao pisar nele (demonstracao na SEPEX, 10/2026). Persistido em NVS
// e ajustavel no menu (APITO); 0 = desligado (padrao). Nao toca por cima de
// outro som nem com a bateria critica (que tem o bipe duplo dela).
constexpr uint8_t APITO_DEFAULT_S = 0;
constexpr uint8_t APITO_MAX_S = 10;
constexpr uint16_t APITO_MS = 60;         // bipe ligado
constexpr uint8_t SPEED_PROFILE_COUNT = 3;
constexpr uint16_t SERVO_US_MIN = 500;    // pulso em 0 graus fisicos
constexpr uint16_t SERVO_US_MAX = 2400;   // pulso em 180 graus fisicos
constexpr float ACCEL_ALPHA = 0.20f;

constexpr float R1 = 100000.0f;
constexpr float R2 = 33000.0f;
constexpr float DIV_RATIO = (R1 + R2) / R2;
// BATERIA (LiPo 3S), sobre a tensao FILTRADA (BatteryMonitor, ~3 s).
// Aviso em 3.7 V/celula; CRITICA em 3.6 V/celula -- abaixo disso a LiPo
// entra na parte ingreme da curva e a sequencia e subtensao de celula.
// Critica PARA e TRAVA os motores (24/09/2026; antes so piscava), mas so
// se durar CRIT_BATT_HOLD_MS: acelerar derruba a tensao por instantes e
// isso nao pode parar o robo no meio de uma quina. A trava por bateria
// so aceita rearme depois de a tensao voltar acima de CRIT_BATT_CLEAR.
constexpr float LOW_BATT = 11.1f;
constexpr float CRIT_BATT = 10.8f;
constexpr uint32_t CRIT_BATT_HOLD_MS = 5000;
constexpr float CRIT_BATT_CLEAR = 11.1f;
}