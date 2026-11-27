# Mapeamento e navegação no robô real — 09/10/2026

Pista do laboratório: 6 T, 9 trechos (laço principal, desvio retangular
J1–J2, corda J6–J3, volta de fora J4–J5). Marcas: -G (t4), -R (t6),
BR (desvio, t7), RG (corda, t8), -B (volta de fora, t9).

| Arquivo | O quê |
|---|---|
| `mapa_mapa091004.yaml` | mapa em uso (mapeamento 17:52 + a BR do desvio) |
| `mapeia_20261009_175217.*` | mapeamento completo que gerou o mapa |
| `navega_20261009_180512.*` | navegação por clique: 7 destinos, todas as junções certas |
| `mapeia_20261009_153232.*` | J5 que passava sem ser vista; giro 0,3 m antes da J3 |
| `mapeia_20261009_165341.*` | J5 de novo; T do fim da volta de fora atravessado; RR da mesa |

Replay: `python3 Softwares/gemeo_digital/migo_gemeo/tools/replay_mapeamento.py mapeia_*.csv`.
