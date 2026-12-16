# Firmware_SIGO — ESP32-S3 do seguidor de linha

Controle de baixo nível do robô mecanum 4×4: motores com PID por roda,
encoders, IMU, odometria, servo da cabeça, bateria, OLED, LED RGB, buzzer
e o menu de dois botões. Fala com a Raspberry pela serial (CH343,
921600 baud). Firmware 2.0.0, protocolo 2. Compila com
PlatformIO (`pio run`).

Pilha ROS 2 da Raspberry, que conversa com este firmware:
[`Softwares/ros2_ws/`](../ros2_ws/README.md).

---

## LED RGB — o que cada cor quer dizer

Um estado por vez, na ordem de prioridade abaixo (o de cima ganha).

| LED | Significado |
|---|---|
| 🔴 vermelho **piscando rápido** + bipe duplo a cada 2 s | **Bateria crítica** (< 10,8 V por 5 s): motores parados e travados |
| 🔴 vermelho **fixo** | **Parada de emergência travada** (B1 longo) |
| 🟡 amarelo piscando + bipe a cada 15 s | Bateria baixa (< 11,1 V) |
| 🟣 roxo fixo | Editando um valor no menu |
| 🟣 roxo piscando | Tela de teste aberta |
| 🔵 azul **piscando devagar** | **Sem link com o Pi** (pilha ROS fora do ar ou subindo) |
| 🔵 azul fixo | Pi no ar, modo **PARADO** |
| 🟢 verde **piscando devagar** | Modo **SEGUIDOR**, **desarmado** (não anda) |
| 🟢 verde **fixo** | SEGUIDOR **armado** (pode andar) |
| 🩵 ciano fixo | Modo **RC** (joystick) |
| 🔵 azul piscando rápido | Ligando (antes do primeiro laço) |

## Buzzer — o que cada som quer dizer

O buzzer é **ativo** (tom fixo): os eventos se distinguem pelo **ritmo**.

| Ritmo | Evento |
|---|---|
| 1 curto | ESP32 ligou (teste do buzzer) |
| curto + **longo** | O Pi conectou (pilha ROS no ar) |
| **longo** + curto | O Pi sumiu (pilha caiu ou reiniciou) |
| 1 médio | O Pi confirmou a troca de modo |
| 2 curtos rápidos | Autonomia **armada** |
| 1 médio-longo | Autonomia **desarmada** |
| **1 LONGO (0,7 s)** | **Parada de emergência** |
| 1 curtíssimo | Configurações salvas / reset feito |
| estalo | Botão reconhecido |
| 3 curtos | Ação **recusada** (ex.: calibrar IMU andando, teste de motor travado) |
| curto, curto, longo | Pedido à Raspberry enviado (reiniciar/desligar) |
| 2 curtos a cada 2 s | Bateria crítica (junto com o LED vermelho piscando) |
| 1 curto a cada 15 s | Bateria baixa |
| 1 curto (60 ms) a cada N s | **Apito de presença** (menu APITO, desligado por padrão): o robô pode andar (SEGUIDOR armado ou RC) |
| contínuo enquanto segura o X | Buzina do joystick (pedido do Pi, `BEEP`) |
| pulsos de 0,3 s por ~10 s | O seguidor desistiu de achar a linha (SAFE_STOP): objeto tapando, fora da pista, fim de linha (pedido do Pi, `BEEP`) |

---

## Botões

| | Toque curto (< 0,25 s) | Toque médio (0,25–0,7 s) | Longo (> 0,7 s) |
|---|---|---|---|
| **B1** | avança / `+` na edição | volta | **parada de emergência** — dispara **ainda apertado** |
| **B2** | entra / confirma / `−` na edição | — | sai da edição; fora dela, volta ao início e **salva se algo mudou** |

Sem toque por 10 s o menu volta para a tela STATUS (telas de teste: 30 s,
e o PWM de teste zera ao sair). Edição de valor não expira.

### Parada de emergência (B1 longo)

1. Para os motores, centra a cabeça, bipe longo grave, LED vermelho fixo e
   `STOP` na barra do OLED.
2. **Trava**: ignora todo comando de movimento do Pi (`TWIST`).
3. Avisa o Pi (`MENU,STOP`), que desarma a autonomia e vai para PARADO.
4. A trava só sai com ação explícita de voltar a andar: o Pi rearmar
   (`CONTROL_STATE,1`) ou entrar em SEGUIDOR/RC (`MODE_STATE,1/2`).
5. Sem resposta do Pi, o robô continua parado.

A **bateria crítica** usa a mesma trava, mas só aceita rearme depois de a
tensão voltar acima de 11,1 V.

---

## Menu

```
STATUS (tensão, modo, vx/wz, IP)
└─ B1/B2 → MENU
   ├─ Modo de operacao   Parado / Seguidor de linha / RC   (B2 confirma)
   ├─ Configuracoes      KP KI KD · PWM MIN · PWM LIMITE · TICKS/VOLTA ·
   │                     CAL BATERIA · MAX VELOCIDADE · PESO YAW · ACEL GIRO ·
   │                     EIXO L · EIXO W · DIAM RODA · SERVO TRIM ·
   │                     VELOCIDADE (SUAVE/MEDIA/RAPIDA) · FREIO · APITO · SALVAR
   ├─ Testes             BATERIA · SERVO · 4 MOTORES · ENCODERS · IMU ·
   │                     BUZZER · RESET ENCODERS · RESET ODOM · CONTROLE ROS
   ├─ Host / IP          IP, nome, autonomia, temperatura e carga da CPU do Pi
   ├─ Diagnostico        jitter do controle, CRC recusado, motivo da parada
   └─ Raspberry          Reiniciar pilha ROS · Reiniciar Raspberry ·
                         Desligar Raspberry · Parear controle
                         (B2 escolhe, B2 confirma)
```

**Nenhuma tela bloqueia o ROS**, exceto as duas que testam o que o ROS
comanda, e só enquanto abertas:

| Tela | Efeito sobre o ROS |
|---|---|
| TESTES → 4 MOTORES | O PWM do teste manda nas rodas; o `TWIST` do Pi é ignorado. Bloqueado com a trava ativa |
| TESTES → SERVO | O ângulo do teste manda na cabeça |
| TESTES → IMU (B1) | Calibrar **bloqueia o laço ~1,5 s**; recusado com o robô andando |
| Qualquer outra | Nenhum. O laço de controle, a odometria e o watchdog rodam sempre |

**Configurações** valem na hora e ficam gravadas na memória do ESP32
(NVS) com **SALVAR**.

- **FREIO**: freio ativo. O DRV8871 com uma entrada em nível baixo deixa a
  roda livre, e o robô perdia velocidade só por atrito (0,29 m/s²). Quando
  a roda passa do alvo por mais que a margem (0,03 m/s), as duas entradas
  vão a nível alto e a roda freia.
- **APITO**: bipe curto a cada N segundos enquanto o robô pode andar, para
  quem está perto numa demonstração.
- **Parear controle**: abre por 60 s o pareamento do controle de PS4 no
  Bluetooth do Pi, sem monitor.

---

## Serial — protocolo 2

Pi → ESP32, uma linha por comando, `\n` no fim, **CRC-8** em hex depois de
`*` (`TWIST,0.15,0.00,-0.30*A7`).

| Comando | CRC | Efeito |
|---|---|---|
| `TWIST,vx,vy,wz` | **obrigatório** | Velocidade do corpo (m/s, rad/s). Watchdog: 200 ms |
| `SERVO,graus` | **obrigatório** | Ângulo da cabeça (0 = centro calibrado) |
| `CONTROL_STATE,0/1` | **obrigatório** | Autonomia do Pi (1 solta a trava do B1) |
| `MODE_STATE,0/1/2` | **obrigatório** | Modo confirmado pelo Pi (1/2 soltam a trava do B1) |
| `SET_PID,kp,ki,kd` | **obrigatório** | Ganhos do PID |
| `SAVE_SETTINGS` | **obrigatório** | Grava as configurações |
| `STOP` | opcional | Zera os motores (não trava) |
| `STATUS`, `GET_SETTINGS` | opcional | Consultas |
| `SET_INFO,slot,texto` | opcional | Texto da tela HOST |
| `BEEP,ms` | opcional | Buzzer por `ms`, sem bloquear o controle (buzina do joystick, alarme de SAFE_STOP) |
| `I2C_SCAN` | opcional | Lista quem está no barramento I²C |

Sem CRC válido, os comandos obrigatórios são **descartados** e contados em
DIAG.

ESP32 → Pi: `READY`, `SETTINGS`, `ODOM`/`WHEEL` (50 Hz), `ENC`, `TARGET`,
`PWM`, `IMU`, `STALL`, `SERVO_STATE`, `BATT`, `SLIP`, `DIAG`, `ESTOP` (5 Hz),
e os eventos `MENU,MODE,n`, `MENU,CONTROL_TOGGLE`, `MENU,STOP`,
`MENU,PI,n` (0 pilha, 1 reboot, 2 desligar), `BATT_CRIT,volts`, `OK,SAVED`.

---

## Pinos

| Função | GPIO |
|---|---|
| Botões B1 / B2 | 12 / 14 |
| Servo | 13 |
| Bateria (divisor 100k/33k) | 15 |
| Buzzer | 45 |
| LED RGB (WS2812) | 48 |
| I²C (OLED 0x3C, IMU) | SDA 1 / SCL 2 |
| Motores / encoders | ver [`Pinagem.md`](../../Eletronica/Pinagem.md) |
