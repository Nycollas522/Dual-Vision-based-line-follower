# Requisitos da carroceria (chassi V1)

Requisitos usados para projetar a estrutura protetora (chassi +
carroceria) impressa em setembro/2026. O resultado é o CAD
[`../Base_Mecanum/chassi sigo base.f3d`](../Base_Mecanum/) (versão 113,
estado impresso). As medidas foram medidas com régua ou tiradas do
firmware.

## Requisitos funcionais

1. **O robô não pode ficar exposto**: estrutura fechada cobrindo chassi,
   eletrônica e fiação, com teto.
2. **Peças em partes** que caibam na mesa da impressora, com encaixe
   entre elas (não precisa ser peça única).
3. **Laterais entre as rodas com painéis removíveis por ímã**, para
   acesso à bateria e ao interior; a peça tem os rebaixos para os ímãs,
   colados depois.
4. **Teto** com uma **mini tampa com ímã** sobre a placa do ESP32-S3,
   alinhada aos botões B1 e B2, para apertá-los sem abrir o teto.
5. Espaço interno para a bateria, retirada pelos painéis laterais sem
   desmontar o teto.
6. Abertura no teto para a câmera superior e o servo, com o giro pan
   livre (hoje ±60°).
7. Vão livre embaixo, na posição da câmera inferior, sem obstruir o
   campo de visão.

## Medidas de referência

### Cinemática (firmware, `Config.h`)

| Grandeza | Valor |
|---|---|
| Entre-eixos | 176 mm (2 × 88 mm) |
| Bitola usada pela cinemática | 154 mm (2 × 77 mm) — ver nota em [`../README.md`](../README.md) |
| Diâmetro da roda mecanum | 78 mm |

### Câmeras e cabeça (estado atual, 27/09/2026)

| Item | Valor |
|---|---|
| Câmera inferior | fixa no **Nariz_inclinado**, **20° para a frente** da vertical |
| Câmera superior | no **Adaptador_servo**, inclinada **40° para baixo**, gira em pan |
| Giro da cabeça | ±60° (limite do software; mecânica comporta) |
| Sensores | OV5647 (câmera CSI da Raspberry Pi) |

### Eletrônica

| Componente | Especificação |
|---|---|
| Computador | Raspberry Pi 5 (85 × 56 mm) |
| Baixo nível | ESP32-S3 DevKitC-1 (botões B1 = GPIO 12, B2 = GPIO 14) |
| Na placa | OLED SSD1306, LED RGB, buzzer |
| Bateria | LiPo 3S (11,1 V nominal, 12,6 V cheia) |

## Fabricação

Impressão 3D FDM, peças em partes com encaixe; ímãs colados nos rebaixos.
