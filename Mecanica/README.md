# Mecânica

| Pasta | O que é |
|---|---|
| [`Base_Mecanum/`](Base_Mecanum/) | CAD do robô (Fusion 360, `chassi migo base.f3d`) e exportações |
| [`Chassi_V1/`](Chassi_V1/) | Carroceria impressa: requisitos e histórico |
| [`imagens/`](imagens/) | Renderizações das peças STL montadas (`python3 Mecanica/renderiza.py`) |

| | |
|---|---|
| <img src="imagens/robo_cameras.png" alt="Robô e as faixas das câmeras" width="420"> | <img src="imagens/robo_lado.png" alt="Vista lateral" width="420"> |

## Medidas do robô

Referência: **centro cinemático** = ponto no meio dos quatro eixos das
rodas (é dele que o software mede todas as distâncias). Eixos: x para a
frente, y para a esquerda, z para cima.

| Grandeza | CAD (Fusion v113) | Firmware (`Config.h`) | Observação |
|---|---|---|---|
| Entre-eixos | 177 mm | 176 mm (`HALF_L` 88) | bate |
| Bitola (centro a centro das rodas) | 188 mm (frente) / 192 mm (trás) | 154 mm (`HALF_W` 77) | o firmware usa a distância entre as **faces internas** das rodas de trás; ver abaixo |
| Diâmetro da roda mecanum | 79,5 mm (largura 38 mm) | 78 mm | |
| Frente da carcaça (cinta frontal, junto ao chão) | **126,5 mm** à frente do centro | — | **referência das medidas com régua** |
| Eixo dianteiro | 88 mm à frente do centro | — | |
| Altura do centro cinemático | 39,75 mm do chão | — | = raio da roda |
| Eixo do servo (pan) | x +95,7 mm, z +64,5 mm | — | giro ±60° |
| Câmera superior | no pan: x +39,8 mm, z +24,7 mm, **40° para baixo** | — | Adaptador_servo |
| Câmera inferior | x +134,5 mm, z +37,5 mm, **20° da vertical para a frente** | — | Nariz_inclinado |

**Medindo com régua?** Meça a partir da **frente da carcaça** e some
**126,5 mm** para ter a distância do centro cinemático. Somar 88 (o eixo)
foi o erro das profundidades de câmera em 22 e 26/09.

**`HALF_W` do firmware.** A cinemática do firmware usa
`HALF_L + HALF_W = 0,165 m`; pela geometria das rodas seria ~0,184 m. O
efeito medido nas corridas é o robô girar 10–15% menos que o pedido
(fator 0,85–0,90). O controle foi ajustado com esse valor, então **não
mudar o firmware sem refazer o ajuste**.

## Exportar do Fusion para cá

Ao exportar uma versão nova, colocar em `Base_Mecanum/` (ou numa pasta
nova por versão, ex. `Base_Mecanum/v120/`):

- [ ] o `.f3d` (arquivo editável)
- [ ] **STEP** (`.step`) do conjunto — abre em qualquer CAD
- [ ] **STL por corpo** (em metros ou milímetros, anotar qual) — é o que o
      gêmeo digital usa para desenhar o robô
- [ ] desenho/PDF com as cotas principais (opcional)
- [ ] uma imagem de visão geral (`.png`)
- [ ] anotar no `README.md` da pasta: versão do Fusion, data e o que
      mudou (ex.: "nariz inclinado 20°")

Se a posição/ângulo de alguma câmera ou do servo mudar, o gêmeo precisa
ser atualizado (`Softwares/gemeo_digital/migo_gemeo/modelo/frames_fusion.json`
e `tools/gera_modelo.py`) e o YAML do robô recalibrado (guia de operação,
seção 17).
