import os
from glob import glob
from setuptools import setup

pkg = 'migo_gemeo'


def arvore(pasta):
    out = []
    for raiz, _, arqs in os.walk(pasta):
        if arqs:
            out.append((os.path.join('share', pkg, raiz), [os.path.join(raiz, a) for a in arqs]))
    return out


setup(
    name=pkg,
    version='0.1.0',
    packages=[pkg],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml', 'README.md']),
    ] + arvore('launch') + arvore('config') + arvore('urdf') + arvore('meshes')
      + arvore('models') + arvore('worlds') + arvore('modelo') + arvore('tools'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nicole Santos',
    description='Gemeo digital do MIGO',
    license='MIT',
    entry_points={'console_scripts': [
        'sim_bridge_node = migo_gemeo.sim_bridge_node:main',
        'espelho_juntas_node = migo_gemeo.espelho_juntas_node:main',
    ]},
)
