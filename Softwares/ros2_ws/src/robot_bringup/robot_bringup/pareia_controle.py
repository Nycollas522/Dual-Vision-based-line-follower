"""Pareamento do controle (DualShock 4 / DualSense) pelo Bluetooth do Pi.

Pedido pelo menu RASPBERRY do ESP32 ("Parear controle"): sem monitor e sem
SSH. O controle de PS4 guarda UM aparelho so -- pareado depois com outro (PC,
celular, console), ele nao volta sozinho para o Pi, e era preciso ligar um
monitor para parear de novo.

So pareia durante a janela pedida (60 s) e so um "Wireless Controller" em
modo de pareamento (SHARE + PS, luz piscando rapido): numa demonstracao, um
controle qualquer em volta nao assume o robo sozinho.

A logica (MaquinaPareamento) e pura: recebe as linhas do bluetoothctl e
devolve os comandos a mandar. pareia() so liga ela a um processo
bluetoothctl.
"""

from __future__ import annotations

import queue
import re
import subprocess
import threading
import time

NOME_CONTROLE = 'Wireless Controller'   # DS4: "Wireless Controller"; DS5: "DualSense ..."

_ANSI = re.compile(r'\x1b\[[0-9;]*[A-Za-z]|[\x01\x02]')
_MAC = r'([0-9A-F]{2}(?::[0-9A-F]{2}){5})'
_NOVO = re.compile(r'\[NEW\] Device ' + _MAC + r' (.+)$')
_RSSI = re.compile(r'\[CHG\] Device ' + _MAC + r' RSSI')
_CHG = re.compile(r'\[CHG\] Device ' + _MAC + r' (Paired|Connected): yes')
_DEVICE = re.compile(r'^Device ' + _MAC + r' (.+)$')


def limpa(linha: str) -> str:
    return _ANSI.sub('', linha).strip()


class MaquinaPareamento:
    """Estados: procura -> pareando -> conectando -> ok.

    `conhecidos`: controles ja pareados no Pi (bluetoothctl devices). Se um
    deles aparece na busca, esta em modo de pareamento: o controle perdeu a
    chave do Pi (pareou com outro aparelho), entao a do Pi e removida e o
    pareamento e refeito do zero.
    """

    REPETE_S = 3.0

    def __init__(self, conhecidos: dict[str, str] | None = None):
        self.conhecidos = dict(conhecidos or {})
        self.nomes = dict(self.conhecidos)
        self.removidos: set[str] = set()
        self.estado = 'procura'
        self.mac: str | None = None
        self._ultimo_cmd = -1e9

    def _controle(self, mac: str) -> bool:
        return NOME_CONTROLE in self.nomes.get(mac, '')

    def linha(self, texto: str, agora: float) -> list[str]:
        t = limpa(texto)
        if not t:
            return []
        m = _NOVO.search(t)
        if m:
            self.nomes[m.group(1)] = m.group(2)
        if self.estado == 'procura':
            mac = None
            if m and self._controle(m.group(1)):
                mac = m.group(1)
            else:
                r = _RSSI.search(t)
                if r and self._controle(r.group(1)):
                    mac = r.group(1)
            if mac is None or agora - self._ultimo_cmd < self.REPETE_S:
                return []
            self._ultimo_cmd = agora
            if mac in self.conhecidos and mac not in self.removidos:
                self.removidos.add(mac)
                return ['remove %s' % mac]      # volta como [NEW] na busca
            self.estado, self.mac = 'pareando', mac
            return ['pair %s' % mac]
        if self.estado == 'pareando':
            c = _CHG.search(t)
            if 'Pairing successful' in t or (c and c.group(1) == self.mac
                                            and c.group(2) == 'Paired'):
                self.estado = 'conectando'
                self._ultimo_cmd = agora
                return ['trust %s' % self.mac, 'connect %s' % self.mac]
            if 'Failed to pair' in t:
                self.estado = 'procura'          # tenta de novo no proximo sinal
            return []
        if self.estado == 'conectando':
            c = _CHG.search(t)
            if 'Connection successful' in t or (c and c.group(1) == self.mac
                                                and c.group(2) == 'Connected'):
                self.estado = 'ok'
            return []
        return []

    def tique(self, agora: float) -> list[str]:
        """Sem linha nova: conectando, repete o connect de tempos em tempos."""
        if self.estado == 'conectando' and agora - self._ultimo_cmd >= 5.0:
            self._ultimo_cmd = agora
            return ['connect %s' % self.mac]
        return []


def controles_pareados(executavel: str = 'bluetoothctl') -> dict[str, str]:
    try:
        r = subprocess.run([executavel, 'devices', 'Paired'], capture_output=True,
                           text=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired):
        return {}
    out = {}
    for linha in r.stdout.splitlines():
        m = _DEVICE.search(limpa(linha))
        if m and NOME_CONTROLE in m.group(2):
            out[m.group(1)] = m.group(2)
    return out


def pareia(aviso, duracao: float = 60.0, executavel: str = 'bluetoothctl') -> bool:
    """Procura e pareia um controle por `duracao` s. aviso(texto) recebe o
    andamento (curto, cabe no OLED). Devolve True se conectou."""
    maq = MaquinaPareamento(controles_pareados(executavel))
    try:
        proc = subprocess.Popen([executavel], stdin=subprocess.PIPE,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                text=True, bufsize=1)
    except OSError as erro:
        aviso('CTRL erro: %s' % erro.__class__.__name__)
        return False
    linhas: queue.Queue = queue.Queue()

    def le():
        for linha in proc.stdout:
            linhas.put(linha)

    threading.Thread(target=le, daemon=True).start()

    def manda(cmd):
        proc.stdin.write(cmd + '\n')
        proc.stdin.flush()

    for cmd in ('power on', 'agent NoInputNoOutput', 'default-agent',
                'pairable on', 'scan on'):
        manda(cmd)
    t0 = time.monotonic()
    fim = t0 + duracao
    ultimo_aviso = None
    try:
        while time.monotonic() < fim and maq.estado != 'ok':
            agora = time.monotonic()
            try:
                cmds = maq.linha(linhas.get(timeout=0.5), agora)
            except queue.Empty:
                cmds = []
            cmds += maq.tique(agora)
            for cmd in cmds:
                manda(cmd)
            texto = {'procura': 'CTRL SHARE+PS %ds' % max(0, fim - agora),
                     'pareando': 'CTRL pareando...',
                     'conectando': 'CTRL conectando...'}.get(maq.estado)
            if texto and texto != ultimo_aviso and (maq.estado != 'procura'
                                                   or int(fim - agora) % 5 == 0):
                aviso(texto)
                ultimo_aviso = texto
    finally:
        for cmd in ('scan off', 'pairable off', 'quit'):
            try:
                manda(cmd)
            except (OSError, ValueError):
                break
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
    if maq.estado == 'ok':
        aviso('CTRL conectado')
        return True
    aviso('CTRL nao achou' if maq.estado == 'procura' else 'CTRL falhou')
    return False


if __name__ == '__main__':
    import sys
    pareia(lambda texto: print(texto, flush=True),
           float(sys.argv[1]) if len(sys.argv) > 1 else 60.0)
