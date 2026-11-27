# Ambiente do GEMEO: dar `source` antes de qualquer coisa do simulador
# (launch, corrida.py --sim, ros2 topic ...).
#
# O robo real roda no dominio ROS 0 (padrao). Na mesma rede, um gemeo no
# dominio 0 vira UM sistema com o robo: a corrida.py --sim arma o robo de
# verdade e o line_follower_node do Gazebo publica /cmd_vel_auto que o
# motor_serial_node obedece. Dominio proprio = os dois nunca se enxergam.
#
#   source Softwares/gemeo_digital/migo_gemeo/sim_env.sh
#
# Para voltar a enxergar o robo no mesmo terminal: export ROS_DOMAIN_ID=0
export ROS_DOMAIN_ID="${GEMEO_DOMAIN_ID:-42}"
echo "gemeo: ROS_DOMAIN_ID=$ROS_DOMAIN_ID (robo real fica no 0, isolado)"
