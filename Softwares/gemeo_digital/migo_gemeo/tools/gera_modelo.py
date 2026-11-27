#!/usr/bin/env python3
"""Gera urdf/migo.urdf e models/migo*/model.sdf a partir de modelo/frames_fusion.json.

Fonte unica da geometria: o JSON exportado do Fusion (chassi migo base v106 = estado
impresso, ate o Adaptador_servo). Rodar de novo sempre que mudar um numero aqui ou o JSON:

    python3 tools/gera_modelo.py            # usa os padroes abaixo
    python3 tools/gera_modelo.py --hfov 60  # outra lente

Convencao ROS: x frente, y esquerda, z cima. base_link = centro cinematico
(meio entre os eixos e entre as rodas), na altura dos eixos das rodas.
"""
import argparse
import json
import math
import os

PKG = 'migo_gemeo'
AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)

# ---------------------------------------------------------------- parametros
P = dict(
    wheel_radius=0.03975,     # modelo: roda O79,5 (firmware usa 0,078)
    wheel_width=0.038,
    pan_limit_deg=60.0,       # plano: +-60 (a peca impressa aguenta +-90)
    hfov_deg=53.5,            # OV5647 (Pi Camera v1.3). Ajustar na etapa 4.
    width=640, height=480, fps=30.0,
    # massas estimadas (pesar o robo e corrigir)
    m_base=1.30, m_wheel=0.07, m_pan=0.05,
    # Cinematica que o MecanumDrive usa para converter cmd_vel em giro de roda.
    # Usa os MESMOS numeros do firmware (HALF_W 0,077 / HALF_L 0,088), para a roda
    # girar como no robo real. A fisica move o robo pela geometria verdadeira do
    # modelo (bitola centro-a-centro 0,188 frente / 0,192 tras, entre-eixos 0,177),
    # entao o erro de giro do firmware (~10% a menos de wz) aparece no gemeo igual ao real.
    wheel_separation=0.154,
    wheelbase=0.176,
)

CORES = {
    'chassi': (0.25, 0.25, 0.27, 1.0),
    'carcaca': (0.92, 0.92, 0.90, 1.0),
    'servo': (0.15, 0.20, 0.55, 1.0),
    'camera': (0.10, 0.45, 0.15, 1.0),
    'roda': (0.08, 0.08, 0.08, 1.0),
}

# Recuo da camera inferior na variante "real" (m): o modelo ve 0,134 -> 0,201 m e o
# YAML do robo diz 0,098 -> 0,163 m. Ver tools/calibra_geometria.py.
DX_CAMREAL = -0.0365

# atrito anisotropico dos roletes (direcao de aderencia, no frame base_link)
FDIR = {'fl': '1 -1 0', 'fr': '1 1 0', 'rl': '1 1 0', 'rr': '1 -1 0'}


def f(v):
    return ' '.join('%.6g' % x for x in v)


def fusion_to_ros(p, fr):
    xc, yc, zc = fr['centro_cinematico_fusion_mm']
    return ((p[0] - xc) / 1000.0, -(p[2] - zc) / 1000.0, (p[1] - yc) / 1000.0)


def box_inertia(m, x, y, z):
    return (m * (y * y + z * z) / 12.0, m * (x * x + z * z) / 12.0, m * (x * x + y * y) / 12.0)


def geometria(fr):
    L = {k: tuple(v) for k, v in fr['links'].items()}
    pan = L['pan_link']
    # camera superior: frente do barrilete + eixo optico (vira pitch)
    cs = fusion_to_ros(fr['cam_sup_frente_barrilete_fusion_mm'], fr)
    ax = fr['cam_sup_eixo_optico_fusion']
    ax_ros = (ax[0], -ax[2], ax[1])
    pitch_s = math.atan2(-ax_ros[2], math.hypot(ax_ros[0], ax_ros[1]))
    cam_front = ((cs[0] - pan[0], cs[1] - pan[1], cs[2] - pan[2]), (0.0, pitch_s, 0.0))
    ci = fusion_to_ros(fr['cam_inf_frente_barrilete_fusion_mm'], fr)
    ax = fr['cam_inf_eixo_optico_fusion']
    ax_ros = (ax[0], -ax[2], ax[1])
    pitch_i = math.atan2(-ax_ros[2], math.hypot(ax_ros[0], ax_ros[1]))
    cam_bottom = (ci, (0.0, pitch_i, 0.0))
    chao = (fr['chao_fusion_y_mm'] - fr['centro_cinematico_fusion_mm'][1]) / 1000.0
    return L, cam_front, cam_bottom, chao


def malhas(fr, link):
    return [m for m in fr['malhas'] if m['link'] == link]


# ---------------------------------------------------------------- URDF
def urdf(fr):
    L, cam_front, cam_bottom, chao = geometria(fr)
    o = ['<?xml version="1.0"?>',
         '<!-- GERADO por tools/gera_modelo.py a partir de modelo/frames_fusion.json. Nao editar a mao. -->',
         '<robot name="migo">']
    for nome, c in CORES.items():
        o.append('  <material name="%s"><color rgba="%s"/></material>' % (nome, f(c)))

    def link(nome, massa, caixa, extra=''):
        ixx, iyy, izz = box_inertia(massa, *caixa)
        o.append('  <link name="%s">' % nome)
        for m in malhas(fr, nome):
            o.append('    <visual><geometry><mesh filename="package://%s/meshes/%s"/></geometry>'
                     '<material name="%s"/></visual>' % (PKG, m['arquivo'], m['material']))
        o.append(extra)
        o.append('    <inertial><mass value="%g"/><inertia ixx="%.3e" ixy="0" ixz="0" iyy="%.3e" iyz="0" izz="%.3e"/></inertial>'
                 % (massa, ixx, iyy, izz))
        o.append('  </link>')

    o.append('  <link name="base_footprint"/>')
    o.append('  <joint name="base_footprint_joint" type="fixed"><parent link="base_footprint"/>'
             '<child link="base_link"/><origin xyz="0 0 %.5f"/></joint>' % (-chao))
    link('base_link', P['m_base'], (0.24, 0.145, 0.10),
         '    <collision><origin xyz="0.005 0 0.023"/><geometry><box size="0.24 0.145 0.095"/></geometry></collision>')
    for w in ('fl', 'fr', 'rl', 'rr'):
        n = 'wheel_%s_link' % w
        link(n, P['m_wheel'], (0.08, P['wheel_width'], 0.08),
             '    <collision><origin rpy="1.5708 0 0"/><geometry><cylinder radius="%g" length="%g"/></geometry></collision>'
             % (P['wheel_radius'], P['wheel_width']))
        o.append('  <joint name="wheel_%s_joint" type="continuous"><parent link="base_link"/><child link="%s"/>'
                 '<origin xyz="%s"/><axis xyz="0 1 0"/></joint>' % (w, n, f(L[n])))
    link('pan_link', P['m_pan'], (0.05, 0.045, 0.06))
    lim = math.radians(P['pan_limit_deg'])
    o.append('  <!-- pan: angulo positivo = cabeca para a DIREITA (mesma convencao do /servo/command) -->')
    o.append('  <joint name="pan_joint" type="revolute"><parent link="base_link"/><child link="pan_link"/>'
             '<origin xyz="%s"/><axis xyz="0 0 -1"/><limit lower="%.4f" upper="%.4f" effort="0.2" velocity="8"/></joint>'
             % (f(L['pan_link']), -lim, lim))
    for nome, pai, (xyz, rpy) in (('cam_front', 'pan_link', cam_front), ('cam_bottom', 'base_link', cam_bottom)):
        o.append('  <link name="%s_link"/>' % nome)
        o.append('  <joint name="%s_joint" type="fixed"><parent link="%s"/><child link="%s_link"/>'
                 '<origin xyz="%s" rpy="%s"/></joint>' % (nome, pai, nome, f(xyz), f(rpy)))
        o.append('  <link name="%s_optical_frame"/>' % nome)
        o.append('  <joint name="%s_optical_joint" type="fixed"><parent link="%s_link"/><child link="%s_optical_frame"/>'
                 '<origin rpy="-1.5708 0 -1.5708"/></joint>' % (nome, nome, nome))
    o.append('</robot>')
    return '\n'.join(o) + '\n'


# ---------------------------------------------------------------- SDF
def sdf(fr, cinematico=False, dx_inferior=0.0):
    L, cam_front, cam_bottom, chao = geometria(fr)
    if dx_inferior:
        (xyz, rpy) = cam_bottom
        cam_bottom = ((xyz[0] + dx_inferior, xyz[1], xyz[2]), rpy)
    uri = 'model://%s/meshes/' % PKG
    o = ['<?xml version="1.0"?>',
         '<!-- GERADO por tools/gera_modelo.py. Modo: %s -->' % ('cinematico' if cinematico else 'fisico (mecanum por atrito)'),
         '<sdf version="1.10" xmlns:gz="http://gazebosim.org/schema">', '<model name="migo">']

    # Na variante camreal a camera inferior fica DENTRO da carcaca do nariz
    # (o CAD nao confere com a montagem real, que ve o chao). Os visuais do
    # proprio robo ganham a flag 0x2 e a camera inferior so enxerga 0x1.
    flags = '<visibility_flags>2</visibility_flags>' if dx_inferior else ''

    def visuais(link):
        for i, m in enumerate(malhas(fr, link)):
            c = CORES[m['material']]
            o.append('    <visual name="v%d"><geometry><mesh><uri>%s%s</uri></mesh></geometry>'
                     '<material><ambient>%s</ambient><diffuse>%s</diffuse></material>%s</visual>'
                     % (i, uri, m['arquivo'], f(c), f(c), flags))

    def inercia(m, caixa):
        ixx, iyy, izz = box_inertia(m, *caixa)
        o.append('    <inertial><mass>%g</mass><inertia><ixx>%.3e</ixx><iyy>%.3e</iyy><izz>%.3e</izz>'
                 '<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>' % (m, ixx, iyy, izz))

    def camera(nome, xyz, rpy, mascara=''):
        o.append('    <sensor name="%s" type="camera"><pose>%s %s</pose>' % (nome, f(xyz), f(rpy)))
        o.append('      <always_on>1</always_on><update_rate>%g</update_rate><visualize>0</visualize>' % P['fps'])
        o.append('      <topic>/%s/image_raw</topic><gz_frame_id>%s_optical_frame</gz_frame_id>' % (nome, nome))
        o.append('      <camera><camera_info_topic>/%s/camera_info</camera_info_topic>' % nome)
        o.append('        <horizontal_fov>%.5f</horizontal_fov>%s' % (math.radians(P['hfov_deg']), mascara))
        o.append('        <image><width>%d</width><height>%d</height><format>R8G8B8</format></image>' % (P['width'], P['height']))
        o.append('        <clip><near>0.01</near><far>20</far></clip>')
        o.append('        <noise><type>gaussian</type><mean>0</mean><stddev>0.004</stddev></noise>')
        o.append('      </camera></sensor>')

    # base
    o.append('  <link name="base_link">')
    inercia(P['m_base'], (0.24, 0.145, 0.10))
    o.append('    <collision name="caixa"><pose>0.005 0 0.023 0 0 0</pose><geometry><box><size>0.24 0.145 0.095</size></box></geometry></collision>')
    visuais('base_link')
    camera('cam_bottom', *cam_bottom,
           mascara='<visibility_mask>1</visibility_mask>' if dx_inferior else '')
    o.append('  </link>')
    # rodas
    for w in ('fl', 'fr', 'rl', 'rr'):
        n = 'wheel_%s_link' % w
        o.append('  <link name="%s"><pose>%s 0 0 0</pose>' % (n, f(L[n])))
        inercia(P['m_wheel'], (0.08, P['wheel_width'], 0.08))
        mu, mu2 = ('0', '0') if cinematico else ('1.0', '0.0')
        o.append('    <collision name="c"><geometry><sphere><radius>%g</radius></sphere></geometry>' % P['wheel_radius'])
        o.append('      <surface><friction><ode><mu>%s</mu><mu2>%s</mu2><fdir1 gz:expressed_in="base_link">%s</fdir1></ode></friction></surface></collision>'
                 % (mu, mu2, FDIR[w]))
        visuais(n)
        o.append('  </link>')
        o.append('  <joint name="wheel_%s_joint" type="revolute"><parent>base_link</parent><child>%s</child>'
                 '<axis><xyz>0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>' % (w, n))
    # cabeca
    lim = math.radians(P['pan_limit_deg'])
    o.append('  <link name="pan_link"><pose>%s 0 0 0</pose>' % f(L['pan_link']))
    inercia(P['m_pan'], (0.05, 0.045, 0.06))
    visuais('pan_link')
    camera('cam_front', *cam_front)
    o.append('  </link>')
    o.append('  <joint name="pan_joint" type="revolute"><parent>base_link</parent><child>pan_link</child>'
             '<axis><xyz>0 0 -1</xyz><limit><lower>%.4f</lower><upper>%.4f</upper><effort>0.2</effort><velocity>8</velocity></limit>'
             '<dynamics><damping>0.002</damping></dynamics></axis></joint>' % (-lim, lim))
    # plugins
    if cinematico:
        o.append('  <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">'
                 '<topic>/model/migo/cmd_vel</topic></plugin>')
        o.append('  <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">'
                 '<odom_frame>odom</odom_frame><robot_base_frame>base_link</robot_base_frame><dimensions>2</dimensions>'
                 '<odom_topic>/model/migo/odometry</odom_topic><odom_publish_frequency>50</odom_publish_frequency></plugin>')
    else:
        o.append('  <plugin filename="gz-sim-mecanum-drive-system" name="gz::sim::systems::MecanumDrive">')
        o.append('    <front_left_joint>wheel_fl_joint</front_left_joint><front_right_joint>wheel_fr_joint</front_right_joint>')
        o.append('    <back_left_joint>wheel_rl_joint</back_left_joint><back_right_joint>wheel_rr_joint</back_right_joint>')
        o.append('    <wheel_separation>%g</wheel_separation><wheelbase>%g</wheelbase><wheel_radius>%g</wheel_radius>'
                 % (P['wheel_separation'], P['wheelbase'], P['wheel_radius']))
        # Frenagem. Ate 28/09 o robo freava em RODA LIVRE (0,29 m/s2); desde
        # o freio ativo no firmware (28/09, corrida 16:07: roda 0% do tempo
        # acima do comando) quem limita e a rampa do controlador (decel
        # 0,6). -1.0 deixa a rampa mandar. (Obs.: o limitador do plugin
        # tambem segura acelerar para tras/direita; na pratica so ve vx.)
        o.append('    <min_acceleration>-1.0</min_acceleration><max_acceleration>3</max_acceleration>')
        o.append('    <topic>/model/migo/cmd_vel</topic><odom_topic>/model/migo/odometry</odom_topic>'
                 '<tf_topic>/model/migo/tf</tf_topic><frame_id>odom</frame_id><child_frame_id>base_link</child_frame_id>'
                 '<odom_publisher_frequency>50</odom_publisher_frequency>')
        o.append('  </plugin>')
    # VERDADE DE CHAO. No modo fisico /model/migo/odometry vem do MecanumDrive,
    # que integra o giro COMANDADO das rodas (igual ao encoder do real) e por
    # isso nao ve escorregamento nem o erro de giro do firmware. Esta e a pose
    # do corpo no mundo, para metrica e conferencia -- nunca vai para a pilha.
    o.append('  <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">'
             '<odom_frame>mundo</odom_frame><robot_base_frame>base_link</robot_base_frame><dimensions>2</dimensions>'
             '<odom_topic>/model/migo/ground_truth</odom_topic><tf_topic>/model/migo/ground_truth_tf</tf_topic>'
             '<odom_publish_frequency>50</odom_publish_frequency></plugin>')
    o.append('  <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">')
    o.append('    <joint_name>pan_joint</joint_name><topic>/model/migo/pan_cmd</topic>')
    o.append('    <use_velocity_commands>true</use_velocity_commands><p_gain>12</p_gain><i_gain>0</i_gain><d_gain>0</d_gain>')
    o.append('    <cmd_max>8</cmd_max><cmd_min>-8</cmd_min>')
    o.append('  </plugin>')
    o.append('  <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">'
             '<topic>/model/migo/joint_state</topic></plugin>')
    o.append('</model>')
    o.append('</sdf>')
    return '\n'.join(o) + '\n'


def model_config(nome):
    return ('<?xml version="1.0"?>\n<model><name>%s</name><version>1.0</version><sdf version="1.10">model.sdf</sdf>'
            '<description>MIGO - gemeo digital (gerado)</description></model>\n' % nome)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--hfov', type=float, help='campo horizontal das cameras (graus)')
    ap.add_argument('--pan-limit', type=float)
    a = ap.parse_args()
    if a.hfov:
        P['hfov_deg'] = a.hfov
    if a.pan_limit:
        P['pan_limit_deg'] = a.pan_limit
    fr = json.load(open(os.path.join(RAIZ, 'modelo', 'frames_fusion.json'), encoding='utf-8'))
    open(os.path.join(RAIZ, 'urdf', 'migo.urdf'), 'w').write(urdf(fr))
    # migo_camreal*: camera inferior recuada DX_CAMREAL para ver 0,098 -> 0,163 m,
    # como o line_follower.yaml do robo diz (ver README, "camera real").
    for pasta, cin, dx in (('migo', False, 0.0), ('migo_cinematico', True, 0.0),
                           ('migo_camreal', False, DX_CAMREAL),
                           ('migo_camreal_cinematico', True, DX_CAMREAL)):
        d = os.path.join(RAIZ, 'models', pasta)
        os.makedirs(d, exist_ok=True)
        open(os.path.join(d, 'model.sdf'), 'w').write(sdf(fr, cin, dx))
        open(os.path.join(d, 'model.config'), 'w').write(model_config(pasta))
    L, cf, cb, chao = geometria(fr)
    print('pan_link  xyz', f(L['pan_link']))
    print('cam_front xyz (no pan_link)', f(cf[0]), ' pitch %.2f graus' % math.degrees(cf[1][1]))
    print('cam_bottom xyz (no base_link)', f(cb[0]), ' pitch %.2f graus' % math.degrees(cb[1][1]))
    print('chao em z = %.5f (base_link)' % chao)
    print('ok: urdf/migo.urdf, models/migo/model.sdf, models/migo_cinematico/model.sdf')


if __name__ == '__main__':
    main()
