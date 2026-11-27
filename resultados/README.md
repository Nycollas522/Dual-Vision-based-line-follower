# Resultados

Corridas instrumentadas do robô real na pista do laboratório (9,7 m,
7 quinas), cadernos de cada dia de teste e as figuras do README
principal.

## Como as corridas foram feitas

- Perfil RÁPIDA, 3 min por corrida, largada parada no mesmo ponto.
- **Uma mudança por corrida.** Antes de cada corrida fica escrito qual
  número a mudança deve mover; ela só fica se mover esse número sem
  piorar os outros (paradas de segurança, perdas da linha, erro lateral).
- O CSV é gravado pelo [`scripts/corrida.py`](../Softwares/ros2_ws/scripts/corrida.py):
  uma linha por quadro da câmera inferior (~21–28 Hz) com a percepção das
  duas câmeras, o comando, a odometria do firmware, a velocidade de cada
  roda, o estado do seguidor e a bateria.
- As métricas saem sempre da mesma ferramenta,
  [`analisa_corrida.py`](../Softwares/gemeo_digital/migo_gemeo/tools/analisa_corrida.py),
  que também mede as corridas do simulador.

```bash
cd Softwares/gemeo_digital/migo_gemeo
python3 tools/analisa_corrida.py ../../../resultados/corridas/corrida_20261005_133343.csv
python3 ../../../resultados/gera_figuras.py     # refaz resultados/figuras/
```

## Evolução do seguidor

| corrida | o que mudou | voltas (s) | dist. 3 min | \|lat\| p90 | paradas |
|---|---|---|---|---|---|
| `20260924_133532` | referência | 55,4 / 56,3 / 56,8 | 30,3 m | 17,5 mm | 0 |
| `20260928_133911` | geometria das câmeras remedida | 49,4 / 47,3 / 41,9 | 36,5 m | 17,5 mm | 0 |
| `20260928_160733` | **freio ativo** no firmware | 44,1 / 45,3 / 43,8 / 45,3 | 38,2 m | 9,2 mm | 0 |
| `20260928_180913` | + **T**: freio pela quina vista na superior | 45,3 / 52,3 / 51,2 | 32,6 m | 15,2 mm | 0 |
| `20261001_095247` | referência do dia (freio + T) | 48,9 / 49,9 / 52,5 | 33,6 m | 14,2 mm | 0 |
| `20261001_095848` | + **V**: `v_max` 0,44 → 0,56 m/s | 43,2 / 47,6 / 45,0 | 37,6 m | 14,2 mm | 0 |
| `20261001_100506` | + **K**: filtro de Kalman na linha | 45,5 / 45,3 / 45,0 | 38,3 m | 9,5 mm | 0 |
| `20261001_102730` | V + K pelo arquivo de parâmetros (repetição) | 43,2 / 44,6 / 44,0 / 44,1 | 38,5 m | 9,2 mm | 0 |
| `20261005_131756` | referência do dia (freio + T + V + K) | 49,2 / 47,5 / 45,1 | 35,7 m | 11,2 mm | 0 |
| `20261005_133343` | + **S**: quina feita solta o freio do T | 43,8 / 40,7 / 39,6 / 38,8 | 44,0 m | 10,7 mm | 0 |
| `20261005_133928` | S (repetição) | 42,9 / 45,1 / 45,2 / 42,6 | 38,5 m | 10,2 mm | 0 |

A **T** não deixou o robô mais rápido: ela existe para que as perdas da
linha só aconteçam na velocidade mínima (perdas a 0,12 m/s, contra
0,25 m/s sem ela). Foi ela que permitiu subir o `v_max` (V) sem o robô
sair da pista.

Detalhe de cada corrida, inclusive as reprovadas, e o motivo de cada
decisão:

- [`CADERNO_20260928.md`](CADERNO_20260928.md): geometria das câmeras,
  pivô de quina (reprovado), freio ativo, quina pelo ponto de visão
  (arquivada), freio pela quina vista (T).
- [`CADERNO_20261001.md`](CADERNO_20261001.md): V e K.
- [`CADERNO_20261005.md`](CADERNO_20261005.md): S.

## Frenagem

O robô original não freava: a ponte H (DRV8871) ficava em roda livre
quando o PID reduzia o PWM, e a roda perdia velocidade só por atrito,
a 0,29 m/s². O firmware passou a frear ativamente quando a roda está
acima do alvo por mais que uma margem. Na figura, o mesmo tipo de
frenagem antes da quina nas corridas `133911` (sem freio) e `160733`
(com freio):

![Frenagem](figuras/frenagem.png)

## Limite das quebras

[`corridas/corrida_20260910_193825.csv`](corridas/) e `…203230.csv`:
toda quebra acima de **57,8°** travou nas duas corridas (n = 6) e
nenhuma abaixo travou. O valor bate com o desvio lateral que a quebra
exige, `R·(1/cos(Δ/2) − 1)` com R = 16,5 cm, somado ao erro de
rastreio.

## Gêmeo digital calibrado pelo real

O simulador só passou a ser usado para decidir depois de **reproduzir as
falhas do robô**. Duas vezes ele aprovou o que o robô reprovou, porque um
valor estava idealizado: a frenagem e as quinas de fita, que são secas,
não arredondadas. Depois da calibração:

| | robô sem freio (0,3 m/s²) | robô com freio (1,0 m/s²) |
|---|---|---|
| Gazebo, 1ªs perdas da linha por volta | 5,1 | 2,1 |
| simulador de mesa, idem | 4,2 | 1,3–1,8 |

O CSV dessas duas corridas no Gazebo está em [`gazebo/`](gazebo/). A
previsão da S antes de ir para o robô: −19% no tempo de volta na mesa,
−16% no Gazebo; o robô fez −14%.

## Mapeamento e navegação

[`mapeamento_20261009/`](mapeamento_20261009/): pista do laboratório com
6 junções em T e 9 trechos. O robô percorre todos os ramos, grava o
mapa e depois navega até pontos clicados no RViz, localizado pelas marcas
coloridas ao lado da linha.

- Mapeamento completo em ~200 s (`mapeia_20261009_175217`), mapa em
  `mapa_mapa091004.yaml`.
- Navegação: 7 destinos seguidos, todas as junções certas, marcas
  conferindo com 2–18 cm (`navega_20261009_180512`).
- As duas tentativas anteriores do mesmo dia também estão na pasta, com o
  que deu errado em cada uma.
- No simulador, na mesma pista: 16/16 mapas e 64/64 destinos (mesa) e
  4/4 destinos (Gazebo).

![Mapa](figuras/mapa_robo.png)

## Deslizamento lateral do mecanum

[`mede_vy/`](mede_vy/): quanto do comando de andar de lado vira
movimento no chão, medido pela câmera inferior a 0,05 e 0,10 m/s. É
daqui que sai o `eficiencia_vy` 0,9 do simulador.

## Formato do CSV

| coluna | o que é |
|---|---|
| `t` | s desde o início |
| `valid`, `conf`, `lat_mm`, `head_deg` | câmera inferior: linha válida, confiança, erro lateral (> 0 = linha à direita), inclinação |
| `f_*` | o mesmo para a câmera superior, mais curvatura e quina à frente (`f_turn`) |
| `vx`, `vy`, `wz` | comando do seguidor (m/s, m/s, rad/s; `wz` > 0 gira à esquerda) |
| `odom_vx`, `odom_vy`, `odom_wz`, `x_m`, `y_m`, `yaw_deg` | odometria do firmware (encoders + IMU) |
| `fl`, `fr`, `rl`, `rr` | velocidade medida de cada roda (m/s) |
| `estado` | estado do seguidor (seguindo, degradado, recuperando…) |
| `servo` | ângulo da cabeça (graus) |
| `volts`, `perfil`, `estop` | bateria, perfil de velocidade, parada de emergência |
| `lat_pipe_ms`, `lat_ctrl_ms`, `fps`, `loop_ms` | latências e taxa de quadros |

**Ao derivar taxas, reamostre a 20 ms primeiro.** As corridas de 10/09
gravam a ~123 Hz e o controle roda a 50 Hz; derivar linha a linha infla a
aceleração.
