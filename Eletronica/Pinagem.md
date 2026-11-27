# Pinagem atual

Fonte da verdade: [`Softwares/Firmware_Ippo/include/Config.h`](../Softwares/Firmware_Ippo/include/Config.h)
(conferido em 27/09/2026). **Se mudar um fio, mude o `Config.h` junto** —
este arquivo só descreve o que o firmware usa.

## Visão geral

```
                 USB (CH343, 921600 baud, /dev/ttyACM0)
 Raspberry Pi 5 <──────────────────────────────────> ESP32-S3 DevKitC-1
   │  CSI 0: câmera superior (OV5647, no servo)          │  4× ponte H ── 4 motores DC com encoder
   │  CSI 1: câmera inferior (OV5647, nariz 20°)         │  servo da cabeça (pan)
   │  Bluetooth: DualShock 4 (modo RC)                   │  I²C: OLED SSD1306 + IMU MPU6050
   │                                                      │  2 botões, LED RGB, buzzer
   └── alimentação: buck a partir da LiPo 3S ────────────┴── divisor de tensão da bateria
```

## ESP32-S3 — motores e encoders

Rodas: **FL** frente-esquerda, **FR** frente-direita, **RL** trás-esquerda,
**RR** trás-direita (vistas de cima, robô apontando para a frente).

| Roda | IN1 (PWM/dir) | IN2 (PWM/dir) | Encoder A | Encoder B |
|---|---|---|---|---|
| FL | GPIO 5 | GPIO 4 | GPIO 6 | GPIO 7 |
| FR | GPIO 39 | GPIO 40 | GPIO 42 | GPIO 41 |
| RL | GPIO 8 | GPIO 9 | GPIO 11 | GPIO 10 |
| RR | GPIO 47 | GPIO 16 | GPIO 21 | GPIO 18 |

- PWM dos motores: **20 kHz, 8 bits** (0–255), limite padrão 200.
  Ponte H DRV8871, com duas entradas por motor (IN1/IN2): o PWM vai em
  uma e a outra fica em nível fixo, conforme o sentido.
- Encoders: entradas com pull-up interno, **decodificação ×4** pelo PCNT
  (conta as duas bordas dos dois canais): **1320 contagens por volta** da
  roda.
- Sentido de motor e de encoder corrigíveis sem mexer em fio:
  `MOTOR_SIGN[]` e `ENC_SIGN[]` no `Config.h` (hoje todos +1).

## ESP32-S3 — resto

| Função | GPIO | Observação |
|---|---|---|
| Botão B1 | 12 | `INPUT_PULLUP`, aperta para GND |
| Botão B2 | 14 | `INPUT_PULLUP`, aperta para GND |
| Servo da cabeça (pan) | 13 | pulso 500–2400 µs (0–180° físicos), 50 Hz; centro corrigido pelo SERVO TRIM |
| Bateria | 15 | ADC via **divisor 100 k / 33 k** (12,6 V → 3,13 V); calibração `CAL BATERIA` no menu |
| Buzzer | 45 | buzzer de tom fixo (ativo) |
| LED RGB | 48 | endereçável WS2812/SK6812 (na DevKitC-1 v1.0 o GPIO 48 é o LED da própria placa — confirmar se é ele ou um externo) |
| I²C SDA | 1 | 400 kHz |
| I²C SCL | 2 | |
| OLED SSD1306 | I²C 0x3C | 128×64 |
| IMU MPU6050 | I²C 0x68 | a placa está em pé: a guinada é o eixo X do chip |

## Raspberry Pi 5

| Conexão | O quê |
|---|---|
| CSI 0 (`camera: 0`) | câmera **superior**, OV5647, no servo pan |
| CSI 1 (`camera: 1`) | câmera **inferior**, OV5647, no nariz inclinado 20° |
| USB | ESP32-S3 (conversor CH343) → `/dev/ttyACM0`, 921600 baud |
| Bluetooth | DualShock 4 (modo RC) |
| Alimentação | 5 V do buck (ver "A confirmar") |

As duas câmeras são 640×480 a 30 Hz. Qual CSI é qual está no
`line_follower.launch.py` (`camera_bottom` → `camera: 1`,
`camera_front` → `camera: 0`).

## Limites elétricos usados pelo firmware

| Grandeza | Valor |
|---|---|
| Bateria | LiPo 3S (12,6 V cheia) |
| Aviso de bateria baixa | < 11,1 V (LED amarelo, bipe a cada 15 s) |
| Bateria crítica | < 10,8 V por 5 s → para e trava os motores |
| Watchdog de comando | sem comando do Pi por 200 ms → motores zerados |

## Placa atual (pela foto da placa perfurada)

| Componente | Modelo |
|---|---|
| Microcontrolador | ESP32-S3-N16R8 (placa de desenvolvimento com USB-C) |
| Pontes H dos motores | **4× DRV8871** (módulo com borne, IN1/IN2 por motor) |
| IMU | MPU6050 (placa GY-521) |
| Conectores | JST para motores/encoders e periféricos |

## A confirmar (completar quando o esquemático da placa V1 subir)

- [ ] Modelo e tensão de saída do(s) buck(s) (5 V para o Pi? separado para o servo?)
- [ ] Modelo dos motores (a contagem de 1320/volta com ×4 bate com JGB37-520, 11 PPR × 30:1 — confirmar)
- [ ] Fusível / chave geral
- [ ] Alimentação do servo (do buck do Pi ou separada)
