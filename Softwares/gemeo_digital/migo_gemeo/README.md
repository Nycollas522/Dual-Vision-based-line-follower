# migo_gemeo — gêmeo digital do robô (Gazebo Harmonic + ROS 2 Jazzy) e simulador de mesa

Dois simuladores, o **mesmo código do robô** (`robot_bringup`:
`line_geometry`, `line_controller`, `head_servo_logic`, `mapeamento`,
`rotas`) e a **mesma pista** (`migo_gemeo/pistas.py`):

| | Gazebo (`launch/gemeo.launch.py`) | Mesa (`tools/mesa.py`, sem ROS) |
|---|---|---|
| Para quê | pilha ROS inteira, tópicos iguais aos do robô, `corrida.py --sim` | iterar rápido no controle, várias sementes em paralelo |
| Câmeras | renderizadas pelo Gazebo | pinhole sobre a mesma textura, igual ao Gazebo em < 2 px |
| Física | `MecanumDrive` + fator de giro na ponte; frenagem do robô com freio ativo | cinemática do firmware + atraso de roda + fator de giro identificados nas corridas reais |
| Velocidade | ~0,5× tempo real sem GPU | 180 s de corrida em ~55 s |

<p align="center"><img src="../../../Mecanica/imagens/robo_cameras.png" alt="Modelo do robô e as faixas das câmeras" width="560"></p>

O modelo (URDF/SDF) é gerado a partir do CAD do Fusion 360
(`modelo/frames_fusion.json`, `meshes/`), com as câmeras na posição e na
inclinação medidas.

## Calibração pelo robô real

O gêmeo só serve para decidir depois de **reproduzir a falha real**. Duas
vezes ele aprovou o que o robô reprovou, porque um valor estava
idealizado. O que foi medido no robô e passado para o simulador:

| | medido no robô | no simulador |
|---|---|---|
| frenagem | 0,29 m/s² em roda livre; ~1,0 m/s² com freio ativo | Gazebo `min_acceleration`, mesa `roda_decel` |
| quinas de fita | secas, sem raio | pista `laboratorio_seca`, `MESA_RAIO_QUINA` |
| andar de lado (vy) no chão | 90% do comando | `eficiencia_vy` 0,9 |
| fator de giro, atraso das rodas | `tools/identifica_dinamica.py` sobre CSV real | ponte do Gazebo e mesa |

Com isso a previsão passou a bater com o real: na mudança "quina feita
solta o freio", o tempo de volta caiu 19% na mesa, 16% no Gazebo e 14% no
robô. Números em [`resultados/`](../../../resultados/README.md).

## Rodar

### Mesa (só Python)

Precisa de `numpy`, `opencv-python` e `pyyaml`; acha o `robot_bringup` do
repositório sozinho.

```bash
cd Softwares/gemeo_digital/migo_gemeo
python3 tools/mesa.py --duracao 180 --csv /tmp/m.csv          # uma corrida
python3 tools/analisa_corrida.py /tmp/m.csv                   # métricas
python3 tools/quinas.py /tmp/m.csv --pista laboratorio        # quina a quina
python3 tools/avalia.py --var "vy_gain=0.5"                   # base × variante, 2 pistas × 3 sementes
python3 tools/mapeia_navega_mesa.py --pista labt              # mapeia e navega a pista do laboratório
```

### Gazebo

```bash
source /opt/ros/jazzy/setup.bash
cd Softwares/ros2_ws
colcon build --packages-select line_msgs robot_bringup migo_gemeo --symlink-install
source install/setup.bash
source ../gemeo_digital/migo_gemeo/sim_env.sh    # domínio ROS 42, isolado do robô real

ros2 launch migo_gemeo gemeo.launch.py pilha:=true            # pista do laboratório
#   gui:=false               sem janela (sem GPU: LIBGL_ALWAYS_SOFTWARE=1)
#   pista:=labt              pista do laboratório com as junções (mapeamento)
#   pista:=vila | bairro     pistas com X e T
#   pista:=teste_obst        pista de teste com obstáculo
#   params_extra:=<yaml>     overlay de parâmetros (config/gemeo_*.yaml)
python3 scripts/corrida.py 60 --sim --dir /tmp/corridas       # mesmo CSV do robô + posição real (gt_*)

# mapear e navegar por clique no RViz (2D Goal Pose em cima de um trecho)
ros2 launch migo_gemeo monitor.launch.py real:=false rviz:=mapa
python3 scripts/mapeia.py --sim --nome labt
python3 scripts/navega.py --mapa labt --sim
```

> **Por que o domínio 42:** o robô real usa o domínio ROS 0. Na mesma
> rede, um gêmeo no domínio 0 vira um sistema só com o robô, e o
> comando do simulador chegaria aos motores de verdade. O
> `gemeo.launch.py` e o `corrida.py --sim` recusam o domínio 0.

## Ferramentas

| | |
|---|---|
| `tools/mesa.py` | corrida de mesa (uma ou várias sementes), métricas e CSV no formato da `corrida.py` |
| `tools/avalia.py` | banco de ensaio: mesma bateria para base × variantes, em paralelo |
| `tools/analisa_corrida.py` | métricas de qualquer CSV (real, Gazebo, mesa) |
| `tools/quinas.py` | por quina: velocidade de entrada, erro máximo, se precisou recuperar |
| `tools/identifica_dinamica.py` | ajusta fator de giro, atraso de roda e de transporte num CSV real |
| `tools/calibra_geometria.py` | geometria do detector para as câmeras do gêmeo, com o erro medido |
| `tools/compara_camera.py` | quadro do Gazebo × quadro da mesa na mesma pose |
| `tools/gera_pista.py`, `tools/planta_mapa.py` | textura e mundo das pistas; planta com cotas para montar uma pista no chão |
| `tools/gera_modelo.py` | URDF + SDF a partir do CAD |
| `tools/mapeia_mesa.py`, `navega_mesa.py`, `mapeia_navega_mesa.py` | mapeamento e navegação sem ROS |
| `tools/replay_mapeamento.py`, `replay_navega.py` | reprocessa um log real de mapeamento/navegação com a lógica atual |
| `launch/monitor.launch.py` | RViz do robô real (ou do gêmeo com `real:=false`): modelo, cabeça, rastro, mapa |

## Frames

`base_link` = centro cinemático (meio dos quatro eixos), na altura dos
eixos; x para a frente, y para a esquerda, z para cima. Medidas em
[`Mecanica/`](../../../Mecanica/README.md).
