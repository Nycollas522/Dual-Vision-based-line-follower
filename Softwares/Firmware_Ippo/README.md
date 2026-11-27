# Firmware_Ippo — ESP32-S3 do seguidor de linha

Controle de baixo nível do robô mecanum 4×4: motores com PID por roda,
encoders, IMU, odometria, servo da cabeça, bateria, OLED, LED RGB, buzzer
e o menu de dois botões. Fala com a Raspberry pela serial (CH343,
921600 baud). Firmware 2.0.0, protocolo 2.

Pilha ROS 2 da Raspberry, que conversa com este firmware:
[`Softwares/ros2_ws/`](../ros2_ws/README.md).

---

## LED RGB — o que cada cor quer dizer

Um estado por vez, na ordem de prioridade abaixo (o de cima ganha).

| LED | Significado | O que fazer |
|---|---|---|
| 🔴 vermelho **piscando rápido** + bipe duplo a cada 2 s | **Bateria crítica** (< 10,8 V por 5 s): motores parados e travados | Trocar ou carregar a bateria |
| 🔴 vermelho **fixo** | **Parada de emergência travada** (B1 longo) | Rearmar ou escolher SEGUIDOR/RC para soltar |
| 🟡 amarelo piscando + bipe a cada 15 s | Bateria baixa (< 11,1 V) | Terminar logo e carregar |
| 🟣 roxo fixo | Editando um valor no menu | — |
| 🟣 roxo piscando | Tela de teste aberta | — |
| 🔵 azul **piscando devagar** | **Sem link com o Pi** (pilha ROS fora do ar ou subindo) | Esperar ~25 s depois de ligar; se não sair, ver a pilha |
| 🔵 azul fixo | Pi no ar, modo **PARADO** | — |
| 🟢 verde **piscando devagar** | Modo **SEGUIDOR**, **desarmado** (não anda) | Armar para andar |
| 🟢 verde **fixo** | SEGUIDOR **armado** (pode andar) | Atenção |
| 🩵 ciano fixo | Modo **RC** (joystick) | Segurar L2 para dirigir |
| 🔵 azul piscando rápido | Ligando (antes do primeiro laço) | — |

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

> **Buzzer mudo?** Em 26/09/2026 era **mau contato** físico: tocou nos
> dois modos (nível alto e PWM) quando o contato fechou e parou quando
> abriu. Teste: menu **TESTES → BUZZER** deixa o pino em nível alto
> contínuo (B1 liga/desliga, até 10 min) para mexer na solda com ele
> tocando; `BEEP,1500` na serial faz o mesmo por 1,5 s. Se não tocar, confira as soldas do buzzer, do GPIO45 e do GND.
> O firmware aciona em nível alto (buzzer ativo), com a força padrão do
> pino (a máxima deixava o bipe alto demais). Antes usava `tone()` no canal LEDC 0, o mesmo do servo.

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

> Até 24/09/2026 as telas BATERIA, ENCODERS e IMU **seguravam os motores**
> e não expiravam — um menu esquecido nelas deixava o ROS sem controle
> das rodas. SERVO e 4 MOTORES congelavam odometria, IMU e watchdog.

**Configurações** valem na hora; ficam gravadas só depois de **SALVAR**
(ou de sair com B2 longo tendo mudado algo). Todo salvamento sai na serial
como `SETTINGS,...`, e o Pi registra no log com a hora.

**FREIO** (freio ativo, desde 28/09/2026): margem em m/s, passo 0,01,
padrão **0,03**; `FREIO DESL` (0) volta ao comportamento anterior. Antes o
PWM saía em IN1 com IN2 em LOW — no DRV8871 isso é acionamento/roda livre —
e o feedforward não deixava o PID inverter a roda: pedindo menos
velocidade, a roda só perdia velocidade por atrito (0,23–0,31 m/s² nos
CSVs de 28/09, metade da rampa de 0,6 m/s² do seguidor). Agora, quando a
roda anda mais rápido que o alvo no **mesmo sentido** (ou com alvo zero)
por mais que a margem, o firmware **freia** (IN1 = IN2 = HIGH) até o
excesso cair abaixo da metade da margem. Como o alvo desce na rampa do
seguidor, o freio acompanha a rampa. Não age no teste 4 MOTORES. Sai na
linha `SETTINGS` como `freio=`.

**APITO** (apito de presença, desde 20/10/2026, para demonstrações com
gente em volta): um bipe curto a cada N segundos enquanto o robô **pode
andar**, ou seja, SEGUIDOR armado ou modo RC, com o Pi conectado e sem
trava de emergência. `APITO DESL` (0, padrão) não apita; B1 troca
DESL → 1 s → … → 10 s → DESL (toque médio volta). O primeiro bipe sai um
intervalo depois de armar (o ARMOU já avisa na hora). Não toca por cima de
outro som, da buzina do Pi nem com a bateria crítica. Vale na hora; para
manter depois de desligar, SALVAR. Sai na linha `SETTINGS` como `apito=`.

**Parear controle** (desde 20/10/2026): abre por 60 s o pareamento do
controle de PS4 no Bluetooth do Pi, sem monitor. Segure **SHARE + PS** até
a luz piscar rápido; o OLED mostra o andamento vindo do Pi (`procurando`,
`pareando`, `conectando`, `CTRL conectado` ou `CTRL nao achou`). Serve para
quando o controle foi pareado com outro aparelho: ele guarda um só e deixa
de voltar para o Pi com o PS. Fora dessa janela o Pi não pareia nada, então
um controle qualquer por perto não assume o robô. Não para o robô e não tem
carência. Quem executa é o `motor_serial_node` (`pareia_controle.py`).

**Raspberry**: quem executa é o `motor_serial_node`, então as três ações
**só funcionam com a pilha ROS no ar** há pelo menos 60 s (antes disso
são ignoradas de propósito). Exigem a regra de sudoers do Pi
(`ros2_ws/scripts/robo-poweroff`). Com a pilha parada, desligue pelo
terminal: `sudo shutdown -h now`.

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
| `BEEP,ms` | opcional | Buzzer ligado por `ms` (10–10000), **sem bloquear** o controle (desde 29/09/2026; antes bloqueava até 1,5 s). Sem resposta na serial. O Pi manda pelo tópico `/buzzer` (buzina do joystick, alarme de SAFE_STOP) |
| `I2C_SCAN` | opcional | Responde `I2C,0x3C,0x68,imu=ok` (ou `imu=ausente`): quem está no barramento. Sai também no boot; o `motor_serial_node` pede ao conectar, então fica no `boot.log` |

Sem CRC válido, os comandos obrigatórios são **descartados** e contados em
DIAG ("crc ruim"). Dá para mandar `STOP`, `STATUS` e `GET_SETTINGS` à mão.

ESP32 → Pi: `READY`, `SETTINGS`, `ODOM`/`WHEEL` (50 Hz), `ENC`, `TARGET`,
`PWM`, `IMU`, `STALL`, `SERVO_STATE`, `BATT`, `SLIP`, `DIAG`, `ESTOP` (5 Hz),
e os eventos `MENU,MODE,n`, `MENU,CONTROL_TOGGLE`, `MENU,STOP`,
`MENU,PI,n` (0 pilha, 1 reboot, 2 desligar), `BATT_CRIT,volts`, `OK,SAVED`.

---

## Gravar

A pilha ROS segura a porta serial:

```bash
sudo systemctl stop robo
./gravar.sh --off
sudo systemctl start robo
```

As configurações ficam na NVS e sobrevivem à gravação. Quando uma versão
muda o significado de um campo, `Config::SETTINGS_VERSION` sobe e o
`Settings::load()` migra o valor.

## Pinos

| Função | GPIO |
|---|---|
| Botões B1 / B2 | 12 / 14 |
| Servo | 13 |
| Bateria (divisor 100k/33k) | 15 |
| Buzzer | 45 |
| LED RGB (WS2812) | 48 |
| I²C (OLED 0x3C, IMU) | SDA 1 / SCL 2 |
| Motores / encoders | ver `include/Config.h` |
