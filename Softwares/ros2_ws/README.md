# Pilha ROS 2 do robô (Raspberry Pi 5, ROS 2 Jazzy)

Visão das duas câmeras, controle, cabeça com servo, ponte serial com o
ESP32, mapeamento e navegação.

## Arquitetura

A câmera **inferior** é a referência primária e a única fonte de direção
no seguimento normal: está a poucos centímetros da linha e enxerga só
~10 cm à frente. A câmera **superior**, no servo, nunca comanda o corpo
diretamente: ela antecipa (freia antes de quinas e junções), lê as marcas
coloridas do mapa e diz para que lado procurar quando a linha se perde.
Cada tópico de comando físico (`/cmd_vel_auto`, `/servo/command`) tem
**um único publicador** no sistema, regra verificada nos testes.

```
cam_bottom ──► line_perception_bottom ──► /line/detection ───────┐
cam_front ───► line_perception_front ───► /line_front/detection ─┤
                                                                   ▼
/odom, /servo/state ─────────────────►  ┌──────────────────────────────┐
/autonomy/state ─────────────────────►  │      line_follower_node      │
                                         │ (único publicador de         │
                                         │  /cmd_vel_auto)              │
                                         └───────┬──────────┬───────────┘
                                  /cmd_vel_auto  │          │ /head/request
                                                 ▼          ▼
                                   ┌──────────────────┐  ┌──────────────────┐
                                   │ motor_serial_node │  │ head_servo_node  │
                                   │ ponte serial e    │  │ (único publicador│
                                   │ árbitro teleop ×  │◄─┤  de /servo/      │
                                   │ autonomia         │  │  command)        │
                                   └────────┬──────────┘  └──────────────────┘
                                            │ serial 921600, CRC-8
                                            ▼
                                       ┌──────────┐
                                       │ ESP32-S3 │  PID por roda, odometria, watchdog 200 ms
                                       └──────────┘
```

`/cmd_vel` (joystick) entra direto no `motor_serial_node`, que escolhe
entre teleoperação e autonomia por `/autonomy/state`. O protocolo serial
está no [README do firmware](../Firmware_Ippo/README.md#serial--protocolo-2).

## Pacotes e módulos

```
src/
├── line_msgs/msg/              LineDetection, FollowerStatus, HeadRequest, ObstacleDetection
└── robot_bringup/
    ├── config/line_follower.yaml    todos os parâmetros, comentados com o que cada um mudou
    ├── config/mapa_*.yaml           mapas de pistas com junções (simulador e laboratório)
    ├── launch/line_follower.launch.py
    └── robot_bringup/
        ├── line_geometry.py         detecção da linha (puro, sem ROS)
        ├── line_controller.py       lei de controle e máquina de estados (puro)
        ├── head_servo_logic.py      política da cabeça (puro)
        ├── obstacle_geometry.py     obstáculo visto pela superior (puro)
        ├── track_map.py             mapa da pista pela trajetória (puro)
        ├── mapeamento.py            exploração de pista com junções (puro)
        ├── rotas.py                 mapa, planejamento e navegação por junções (puro)
        ├── rastreador.py            confirmação de junção no chão (puro)
        ├── marcas.py                leitura das marcas coloridas (puro)
        ├── line_perception_node.py  nó: um processo por câmera
        ├── line_follower_node.py    nó: supervisor, único publicador de /cmd_vel_auto
        ├── head_servo_node.py       nó: único publicador de /servo/command
        ├── mode_manager_node.py     nó: PARADO / SEGUIDOR / RC e perfis de velocidade
        ├── joy_teleop_node.py       nó: controle de PS4 → /cmd_vel
        └── motor_serial_node.py     nó: ponte serial com o ESP32
scripts/
├── corrida.py         corrida instrumentada → CSV (real ou --sim)
├── mapeia.py          o robô percorre todos os ramos e grava o mapa
├── navega.py          vai até pontos do mapa ou clicados no RViz
├── iniciar_robo.sh, robo.service   pilha sobe sozinha no boot (systemd)
└── teste_rodas.py, servo_panorama.py   bancada
tools/                 calibração da câmera, mapa pela odometria, medida do vy no chão
```

A lógica fica em módulos puros, sem ROS, e os nós são só a casca: o
mesmo código roda no robô, no Gazebo e no simulador de mesa.

## Máquina de estados do seguidor

`FOLLOWING` (linha boa) → `DEGRADED` (confiança baixa: segue mais
devagar) → `COASTING` (perdeu há pouco: mantém o último comando) →
`RECOVERING` (gira para o lado em que a linha sumiu, escolhido pela
câmera superior) → `SAFE_STOP` (não achou: para). `CORNERING` trata a
quina vista à frente. Os parâmetros de cada transição estão comentados no
[`line_follower.yaml`](src/robot_bringup/config/line_follower.yaml).

## Build

```bash
mkdir -p ~/ros2_ws && cp -r Softwares/ros2_ws/src Softwares/ros2_ws/scripts ~/ros2_ws/
cd ~/ros2_ws
# no robô: drivers das câmeras CSI do Raspberry Pi
git clone https://github.com/raspberrypi/libcamera.git src/libcamera
git clone https://github.com/christianrauch/camera_ros.git src/camera_ros
source /opt/ros/jazzy/setup.bash
colcon build --packages-select line_msgs robot_bringup --symlink-install
source install/setup.bash
```

## Rodar no robô

```bash
ros2 launch robot_bringup line_follower.launch.py          # 2 câmeras + percepção + controle + servo + serial
#   serial:=false     valida a visão sem mandar nada aos motores
#   preview:=false    sem a câmera superior
#   cameras:=false    sem câmeras (para tocar um rosbag)
#   port:=/dev/ttyACM0
```

No robô montado a pilha sobe sozinha no boot (`robo.service`) em modo
PARADO; o modo e o perfil de velocidade são escolhidos no menu do OLED,
e armar a autonomia é um ato separado.

```bash
python3 scripts/corrida.py 180            # arma, grava 3 min de CSV, desarma
python3 scripts/mapeia.py --nome lab      # mapeia (sempre na velocidade do SUAVE)
python3 scripts/navega.py --mapa lab      # navega: destinos por clique no RViz
```

## Convenções

- `lateral_error > 0` = linha à direita; `heading > 0` = linha
  inclinando para a direita; `wz > 0` = gira à esquerda (REP-103).
- Distâncias medidas do **centro cinemático** (meio dos quatro eixos).
  Medindo com régua da frente da carcaça, somar 126,5 mm.
- Ordem das rodas em todos os vetores: FL, FR, RL, RR.
