# Obstaculo sobre a pista visto pela camera superior (27/09/2026).
# Ver robot_bringup/obstacle_geometry.py. Convencao do LineDetection:
# x > 0 = direita, distancias a partir do centro cinematico do robo, com
# a cabeca centrada (o seguidor so usa com o pan perto de zero).

std_msgs/Header header

bool detected
float32 distance      # m, onde o objeto toca o chao (profundidade)
float32 left          # m, borda esquerda do objeto nesse ponto
float32 right         # m, borda direita
int32 rows            # altura do bloco na imagem (diagnostico)
