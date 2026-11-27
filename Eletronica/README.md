# Eletrônica

| Pasta / arquivo | O que é |
|---|---|
| [`Pinagem.md`](Pinagem.md) | **Pinagem atual** do ESP32-S3 e ligações da Raspberry Pi 5 (tirada do firmware) |
| [`Placa_Inicial/`](Placa_Inicial/) | Primeira placa (perfurada), fotos de cima e de baixo |
| [`Placa_V1/`](Placa_V1/) | Placa V1: esquemático (`.sch`) e layout — a adicionar |

## Arquitetura

- **Raspberry Pi 5** — visão (duas câmeras CSI) e controle em ROS 2 Jazzy.
- **ESP32-S3 DevKitC-1** — baixo nível: PID de cada roda a 100 Hz,
  encoders, odometria com IMU, servo da cabeça, bateria, menu no OLED,
  LED e buzzer. Corta os motores sozinho se a comunicação com o Pi cair
  (200 ms) ou se a bateria ficar crítica.
- **Comunicação**: USB/serial (CH343) a 921600 baud, protocolo de texto
  com CRC — descrito no [README do firmware](../Softwares/Firmware_Ippo/README.md).
- **Alimentação**: LiPo 3S, com buck para os 5 V.

Mudou um fio? Atualize `Softwares/Firmware_Ippo/include/Config.h` e o
`Pinagem.md` juntos.
