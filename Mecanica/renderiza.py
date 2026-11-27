#!/usr/bin/env python3
"""Imagens do robo a partir do CAD (as mesmas pecas STL do gemeo digital).

    python3 Mecanica/renderiza.py        # grava Mecanica/imagens/*.png

Posicoes das pecas: urdf/migo.urdf do migo_gemeo (gerado do Fusion 360).
Faixas no chao: regiao que cada camera mede, pelas profundidades e larguras
medidas com regua no robo (config/line_follower.yaml).
"""
import math
import os
import xml.etree.ElementTree as ET

import vtk
import yaml

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
GEMEO = os.path.join(RAIZ, 'Softwares', 'gemeo_digital', 'migo_gemeo')
YAML = os.path.join(RAIZ, 'Softwares', 'ros2_ws', 'src', 'robot_bringup', 'config',
                    'line_follower.yaml')
SAIDA = os.path.join(AQUI, 'imagens')

CORES = {'chassi': (0.30, 0.31, 0.34), 'carcaca': (0.93, 0.93, 0.91),
         'servo': (0.16, 0.30, 0.70), 'camera': (0.10, 0.55, 0.25),
         'roda': (0.12, 0.12, 0.13)}
VERDE = (0.0, 0.66, 0.42)
MAGENTA = (0.85, 0.25, 0.60)


def _pecas(pan_rad=0.0):
    """(arquivo STL, cor, matriz 4x4 no mundo) de cada peca visual."""
    raiz = ET.parse(os.path.join(GEMEO, 'urdf', 'migo.urdf')).getroot()
    juntas = {}
    for j in raiz.findall('joint'):
        o = j.find('origin')
        xyz = [float(v) for v in o.get('xyz', '0 0 0').split()] if o is not None else [0, 0, 0]
        juntas[j.find('child').get('link')] = (j.find('parent').get('link'), xyz, j)

    def mundo(link):
        t = vtk.vtkTransform()
        t.PostMultiply()
        cadeia = []
        while link in juntas:
            cadeia.append(link)
            link = juntas[link][0]
        for nome in reversed(cadeia):
            _, xyz, j = juntas[nome]
            if j.get('type') == 'revolute':
                ax = [float(v) for v in j.find('axis').get('xyz').split()]
                t.PreMultiply()
                t.Translate(*xyz)
                t.RotateWXYZ(math.degrees(pan_rad), *ax)
                t.PostMultiply()
            else:
                t.PreMultiply()
                t.Translate(*xyz)
                t.PostMultiply()
        return t

    out = []
    for link in raiz.findall('link'):
        for vis in link.findall('visual'):
            arq = vis.find('geometry/mesh').get('filename').split('/')[-1]
            cor = CORES[vis.find('material').get('name')]
            out.append((os.path.join(GEMEO, 'meshes', arq), cor, mundo(link.get('name'))))
    return out


def _faixa(perto, longe, larg_perto, larg_longe, cor, opac):
    pts = vtk.vtkPoints()
    for x, y in ((perto, larg_perto / 2), (longe, larg_longe / 2),
                 (longe, -larg_longe / 2), (perto, -larg_perto / 2)):
        pts.InsertNextPoint(x, y, 0.0008)
    poly = vtk.vtkPolygon()
    poly.GetPointIds().SetNumberOfIds(4)
    for i in range(4):
        poly.GetPointIds().SetId(i, i)
    cel = vtk.vtkCellArray()
    cel.InsertNextCell(poly)
    pd = vtk.vtkPolyData()
    pd.SetPoints(pts)
    pd.SetPolys(cel)
    m = vtk.vtkPolyDataMapper()
    m.SetInputData(pd)
    a = vtk.vtkActor()
    a.SetMapper(m)
    a.GetProperty().SetColor(*cor)
    a.GetProperty().SetOpacity(opac)
    a.GetProperty().LightingOff()
    return a


def _chao():
    p = vtk.vtkPlaneSource()
    p.SetOrigin(-0.35, -0.40, 0)
    p.SetPoint1(0.75, -0.40, 0)
    p.SetPoint2(-0.35, 0.40, 0)
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(p.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(m)
    a.GetProperty().SetColor(0.97, 0.97, 0.96)
    a.GetProperty().SetAmbient(0.9)
    a.GetProperty().SetDiffuse(0.1)
    return a


def _linha():
    """Faixa da pista: linha clara entre duas fitas escuras de 19 mm."""
    atores = []
    for y in (-0.0215, 0.0215):
        c = vtk.vtkCubeSource()
        c.SetBounds(-0.30, 0.72, y - 0.0095, y + 0.0095, 0, 0.0005)
        m = vtk.vtkPolyDataMapper()
        m.SetInputConnection(c.GetOutputPort())
        a = vtk.vtkActor()
        a.SetMapper(m)
        a.GetProperty().SetColor(0.15, 0.15, 0.16)
        atores.append(a)
    return atores


def renderiza(nome, azimute, elevacao, dist=0.75, alvo_x=0.0, pan_graus=0.0, faixas=True,
              tamanho=(1600, 1000), chao=True):
    """azimute: graus a partir da frente do robo (+x), sentido anti-horario visto de cima."""
    cfg = yaml.safe_load(open(YAML, encoding='utf-8'))
    inf = cfg['line_perception_bottom']['ros__parameters']
    sup = cfg['line_perception_front']['ros__parameters']

    r = vtk.vtkRenderer()
    r.SetBackground(1, 1, 1)
    r.SetUseFXAA(True)
    w = vtk.vtkRenderWindow()
    w.SetOffScreenRendering(1)
    w.SetMultiSamples(8)
    w.AddRenderer(r)
    w.SetSize(*tamanho)

    for arq, cor, t in _pecas(math.radians(pan_graus)):
        leitor = vtk.vtkSTLReader()
        leitor.SetFileName(arq)
        normais = vtk.vtkPolyDataNormals()
        normais.SetInputConnection(leitor.GetOutputPort())
        normais.SetFeatureAngle(35)
        m = vtk.vtkPolyDataMapper()
        m.SetInputConnection(normais.GetOutputPort())
        a = vtk.vtkActor()
        a.SetMapper(m)
        a.SetUserTransform(t)
        p = a.GetProperty()
        p.SetColor(*cor)
        p.SetAmbient(0.25)
        p.SetDiffuse(0.75)
        p.SetSpecular(0.15)
        p.SetSpecularPower(20)
        r.AddActor(a)

    if chao:
        r.AddActor(_chao())
        for a in _linha():
            r.AddActor(a)
    if faixas:
        r.AddActor(_faixa(inf['depth_near_m'], inf['depth_far_m'], inf['width_near_m'],
                          inf['width_far_m'], VERDE, 0.55))
        r.AddActor(_faixa(sup['depth_near_m'], sup['depth_far_m'], sup['width_near_m'],
                          sup['width_far_m'], MAGENTA, 0.35))

    luz = vtk.vtkLightKit()
    luz.SetKeyLightIntensity(0.85)
    luz.AddLightsToRenderer(r)

    cam = r.GetActiveCamera()
    alvo = (alvo_x, 0.0, 0.045)
    az, el = math.radians(azimute), math.radians(elevacao)
    cam.SetFocalPoint(*alvo)
    cam.SetPosition(alvo[0] + dist * math.cos(el) * math.cos(az),
                    alvo[1] + dist * math.cos(el) * math.sin(az),
                    alvo[2] + dist * math.sin(el))
    cam.SetViewUp(0, 0, 1) if elevacao < 85 else cam.SetViewUp(1, 0, 0)
    cam.SetViewAngle(30)
    r.ResetCameraClippingRange()
    w.Render()

    f = vtk.vtkWindowToImageFilter()
    f.SetInput(w)
    f.Update()
    png = vtk.vtkPNGWriter()
    png.SetFileName(os.path.join(SAIDA, nome))
    png.SetInputConnection(f.GetOutputPort())
    png.Write()
    return r, w


def _tela(r, w, ponto):
    """Pixel (x, y de cima para baixo) de um ponto do mundo na imagem renderizada."""
    c = vtk.vtkCoordinate()
    c.SetCoordinateSystemToWorld()
    c.SetValue(*ponto)
    x, y = c.GetComputedDoubleDisplayValue(r)
    return x, w.GetSize()[1] - y


def estrutura():
    """Vista lateral com as partes apontadas e as medidas (CAD, Mecanica/README.md)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    tam = (1600, 900)
    r, w = renderiza('_lado_tmp.png', azimute=90, elevacao=4, dist=0.62, faixas=False,
                     chao=False, tamanho=tam)
    arq = os.path.join(SAIDA, '_lado_tmp.png')
    img = plt.imread(arq)
    os.remove(arq)
    zc = 0.03975
    pontos = {
        'sup': (0.1355, 0.0, 0.0645 + 0.0247 + zc),
        'servo': (0.0957, 0.0, 0.0645 + zc - 0.005),
        'inf': (0.1345, 0.0, 0.0375 + zc),
        'carcaca': (-0.04, 0.0, 0.062 + zc),
        'roda': (-0.0885, 0.0, zc),
        'eixo_f': (0.0885, 0.0, -0.012),
        'eixo_t': (-0.0885, 0.0, -0.012),
    }
    px = {k: _tela(r, w, v) for k, v in pontos.items()}

    topo, base = 90, 720
    fig = plt.figure(figsize=(tam[0] / 150, (base - topo) / 150), dpi=150)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.imshow(img)
    ax.set_xlim(0, tam[0])
    ax.set_ylim(base, topo)
    ax.set_axis_off()
    tinta = '#191919'

    def nota(ch, texto, dx, dy):
        x, y = px[ch]
        ax.annotate(texto, (x, y), xytext=(x + dx, y + dy), fontsize=10, color=tinta,
                    ha='left' if dx >= 0 else 'right', va='center',
                    arrowprops=dict(arrowstyle='-', color='#666666', lw=1),
                    bbox=dict(boxstyle='round,pad=0.3', fc='white', ec='#cccccc'))
        ax.plot(x, y, 'o', color=tinta, ms=4)

    nota('sup', 'câmera superior\nOV5647, 40° para baixo', -170, -70)
    nota('servo', 'servo pan ±60°', -250, 20)
    nota('inf', 'câmera inferior\nOV5647, 20° da vertical', -120, 150)
    nota('carcaca', 'carroceria impressa em 3D\ndentro: Raspberry Pi 5, ESP32-S3,\n'
                    '4 pontes H, IMU, bateria LiPo 3S', 240, -130)
    nota('roda', 'roda mecanum Ø 78 mm\nmotor DC com encoder', 260, 110)
    (x1, y1), (x2, y2) = px['eixo_f'], px['eixo_t']
    ax.annotate('', (x1, y1), (x2, y2), arrowprops=dict(arrowstyle='<->', color=tinta, lw=1))
    ax.text((x1 + x2) / 2, y1 + 22, 'entre-eixos 176 mm · bitola 154 mm', ha='center',
            va='top', fontsize=10, color=tinta)
    ax.text(30, base - 40, '← frente', fontsize=10, color='#666666', va='center')
    fig.savefig(os.path.join(SAIDA, 'robo_estrutura.png'), dpi=150, facecolor='white')
    plt.close(fig)


if __name__ == '__main__':
    os.makedirs(SAIDA, exist_ok=True)
    renderiza('robo_3_4.png', azimute=40, elevacao=22, dist=0.60, faixas=False)
    renderiza('robo_cameras.png', azimute=125, elevacao=38, dist=1.05, alvo_x=0.16)
    renderiza('robo_cabeca_girada.png', azimute=30, elevacao=20, dist=0.55, pan_graus=-35,
              faixas=False)
    renderiza('robo_lado.png', azimute=90, elevacao=4, dist=0.55, faixas=False, chao=False,
              tamanho=(1600, 760))
    renderiza('robo_cima.png', azimute=0, elevacao=89.9, dist=1.25, alvo_x=0.13,
              tamanho=(1000, 1400))
    estrutura()
    print('imagens em', SAIDA)
