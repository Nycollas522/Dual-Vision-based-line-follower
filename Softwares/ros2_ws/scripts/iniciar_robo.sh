#!/usr/bin/env bash
# Sobe a pilha do robo. Chamado pelo systemd no boot, ou a mao.
#
# Nao recebe modo: o robo sobe em PARADO e quem escolhe o que fazer e o
# MENU DO ESP32 (Modo de operacao). Com o Pi ligando sozinho, o ESP32 e
# a unica interface que existe sem um PC por perto.
set -uo pipefail

WS=/home/bolt/ros2_ws
# Nome FIXO do CH343 do ESP32: com /dev/ttyACM0, uma queda do USB (27/09:
# subtensao no Pi) fazia o ESP32 voltar como ttyACM1 e a serial morria.
PORTA=${PORTA:-/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C38194369-if00}

# 'set -u' quebra no setup.bash do ROS, que referencia COLCON_TRACE sem
# definir. Desliga so em volta dos sources.
set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u

# A serial do ESP32 demora a aparecer no boot: o CH343 precisa enumerar
# no USB. Sem esperar, o motor_serial_node sobe, nao acha a porta, e o
# robo fica sem atuacao ate alguem reiniciar o servico na mao.
for _ in $(seq 30); do
  [ -e "$PORTA" ] && break
  sleep 1
done
if [ ! -e "$PORTA" ]; then
  echo "AVISO: $PORTA nao apareceu em 30 s; subindo sem serial."
fi

# O DDS escolhe as interfaces de rede quando cada no nasce. Se a pilha sobe
# antes do Wi-Fi ter IP, os nos so se anunciam no proprio Pi e o notebook
# nao os ve ate reiniciar o servico (01/10/2026: pilha 10:35:41, IP do
# wlan0 10:37:15 -> RViz sem imagem, so a corrida.py aparecia). Espera um
# IPv4 fora do loopback; sem rede em 120 s, sobe assim mesmo (o robo anda
# sem notebook).
for _ in $(seq 120); do
  hostname -I 2>/dev/null | grep -qE '[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+' && break
  sleep 1
done
echo "Rede: $(hostname -I 2>/dev/null)"

exec ros2 launch robot_bringup line_follower.launch.py \
  serial:=true port:="$PORTA"
