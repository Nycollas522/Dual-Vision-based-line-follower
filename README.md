# Robô seguidor de linha omnidirecional com visão dupla (ROS 2)

Iniciação científica — **CEFET/RJ, Laboratório de Controle e Automação
(LACEA)**
Aluno: **Nycollas S. S. Nascimento** · Orientador: **Prof. André Luis
Costa Canella**

<p align="center"><img src="imagens/robo_pista.jpg" alt="O robô seguindo a linha no laboratório" width="560"></p>

Robô com **chassi mecanum 4×4** e **duas câmeras**: a inferior mede a
linha a cada quadro; a superior, num servo pan, olha à frente para frear
antes das quinas e decidir para que lado procurar quando a linha some. A
**Raspberry Pi 5** roda visão e controle em **ROS 2 Jazzy**; um
**ESP32-S3** com firmware próprio fecha o laço de cada roda a 100 Hz e para
os motores sozinho se a comunicação cair. Em cima disso, o robô **monta o
mapa da pista** e navega até um ponto do mapa. Tudo foi testado num
**gêmeo digital** que roda o mesmo código do robô.

**Hipótese de pesquisa:** a cooperação entre câmera inferior, câmera
superior (percepção antecipada), odometria e filtragem preditiva produz
navegação mais robusta do que o sensoriamento local reativo.

---

## Resultados

### 1. Seguir a linha (robô real)

Pista do laboratório (9,7 m, 7 quinas), corridas de 3 min. Cada mudança
entrou sozinha, numa corrida própria, e só ficou se moveu o número que
devia sem piorar os outros.

| | 24/09/2026 | 05/10/2026 |
|---|---|---|
| tempo de volta | 55–57 s | **39–45 s** (melhor 38,8 s) |
| erro lateral, percentil 90 | 17,5 mm | **9–11 mm** |
| paradas de segurança | 0 | **0** |
| perdas da câmera inferior | chegando a ~0,25 m/s | só na velocidade mínima |

<p align="center"><img src="resultados/figuras/evolucao.png" alt="Tempo de volta e erro lateral em cada etapa" width="900"></p>

Os ganhos vieram de: geometria das câmeras remedida pelo CAD; **freio
ativo no firmware** (a ponte H deixava a roda livre, e o robô só perdia
velocidade por atrito, a 0,29 m/s²); **freio pela quina vista** na câmera
superior, que permitiu subir a velocidade de reta; **filtro de Kalman** na
linha (reversões de giro de 7,4 para 2,3 por minuto); e **soltar o freio
depois da quina** (voltas 14% mais curtas; o gêmeo tinha previsto 16%).
Pivô de quina e alinhamento pela câmera de cima foram medidos e não
entraram: dependiam de valores finos e falhavam em parte das corridas.

### 2. Mapear e navegar (robô real)

Numa pista com seis junções em T, o robô percorre todos os ramos sozinho,
monta o mapa (junções, trechos e marcas coloridas) e depois vai até um
ponto clicado. Em 09/10/2026: mapa completo em ~200 s e 7 destinos
seguidos, todas as junções certas. No simulador: 16/16 mapas, 64/64
destinos.

| Chegando numa junção em T (marcas azul e verde) | Antes de uma quina (marca vermelha) | Notebook mostrando a trajetória ao vivo |
|---|---|---|
| <img src="imagens/robo_juncao.jpg" alt="Robô chegando numa junção" width="230"> | <img src="imagens/robo_quina.jpg" alt="Robô antes de uma quina" width="230"> | <img src="imagens/laboratorio.jpg" alt="Robô na pista com o notebook" width="330"> |

<p align="center">
<img src="resultados/figuras/mapa_robo.png" alt="Mapa montado pelo robô" width="430">
<img src="resultados/figuras/trajetoria.png" alt="Trajetória pela odometria" width="410">
</p>

Dados, cadernos de laboratório e como refazer cada número:
[`resultados/`](resultados/).

---

## O robô

<p align="center"><img src="Mecanica/imagens/robo_3_4.png" alt="O robô, renderizado a partir do CAD" width="520"></p>

<p align="center"><img src="Mecanica/imagens/robo_estrutura.png" alt="Estrutura do robô" width="860"></p>

| | |
|---|---|
| Chassi | mecanum 4×4, entre-eixos 176 mm, bitola 154 mm, rodas de 78 mm; carroceria e suportes impressos em 3D |
| Computador | Raspberry Pi 5, ROS 2 Jazzy (Ubuntu 24.04) |
| Baixo nível | ESP32-S3: PID por roda a 100 Hz com freio ativo, encoders ×4, IMU MPU6050, OLED com menu, LED RGB, buzzer |
| Motores | 4 motores DC com encoder, pontes H DRV8871 |
| Câmeras | 2× OV5647, 640×480 a 30 Hz: inferior a 20° da vertical; superior num servo pan ±60°, 40° para baixo |
| Energia | LiPo 3S, parada automática com bateria crítica |

| Faixa que cada câmera mede | Cabeça girada | Placa: ESP32-S3, 4 pontes H, IMU |
|---|---|---|
| <img src="Mecanica/imagens/robo_cima.png" alt="Faixas das câmeras vistas de cima" width="200"> | <img src="Mecanica/imagens/robo_cabeca_girada.png" alt="Cabeça girada" width="300"> | <img src="Eletronica/Placa_Inicial/PCB_Superior.jpeg" alt="Placa perfurada" width="260"> |

A **câmera inferior** (verde) mede a linha 14–20 cm à frente do centro:
erro lateral em milímetros, orientação, curvatura e uma confiança, por
bandas da imagem com limiar adaptativo. A **câmera superior** (rosa) vê
20–43 cm à frente e não dirige o robô: medido duas vezes, realimentá-la no
giro faz perder a linha. Ela **avisa**: freia antes de quinas e junções,
lê as marcas do mapa e escolhe o lado da busca.

---

## Organização

| Pasta | |
|---|---|
| [`Mecanica/`](Mecanica/) | CAD do robô como foi impresso (Fusion 360), medidas e as imagens acima (`renderiza.py`) |
| [`Eletronica/`](Eletronica/) | pinagem, placa, esquemático |
| [`Softwares/Firmware_Ippo/`](Softwares/Firmware_Ippo/) | firmware do ESP32-S3 (PlatformIO): PID, odometria, menu, protocolo com CRC, proteções |
| [`Softwares/ros2_ws/`](Softwares/ros2_ws/) | pilha ROS 2: percepção, controle, cabeça, mapeamento, navegação |
| [`Softwares/gemeo_digital/`](Softwares/gemeo_digital/migo_gemeo/) | gêmeo digital (Gazebo) e simulador de mesa, calibrados pelo real |
| [`resultados/`](resultados/) | corridas (CSV), cadernos, figuras |
| [`imagens/`](imagens/) | fotos do robô na pista do laboratório |

## Rodando sem o robô

```bash
cd Softwares/gemeo_digital/migo_gemeo
python3 tools/mesa.py --duracao 180 --csv /tmp/corrida.csv   # uma corrida, só Python
python3 tools/analisa_corrida.py /tmp/corrida.csv
```

Gazebo e robô: [`Softwares/ros2_ws/`](Softwares/ros2_ws/).

> ⚠️ **Este robô anda de verdade.** Antes de armar a autonomia, garanta
> espaço livre e saiba pará-lo: botão B1 longo (parada travada) ou desligar
> a pilha; sem comando, o ESP32 zera os motores em 200 ms.

[Licença MIT](LICENSE).
