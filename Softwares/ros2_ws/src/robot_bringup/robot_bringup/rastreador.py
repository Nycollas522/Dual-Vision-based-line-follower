"""Rastreador de juncoes no chao (puro, sem ROS).

Cada faixa atravessada vista por uma das cameras vira uma observacao com
POSICAO NO CHAO: s = odometria (distancia andada) + distancia da faixa a
frente do robo. Observacoes no mesmo ponto do chao se juntam num candidato,
que acumula evidencia ao longo do caminho:

  - juncao de verdade: fica parada no chao (s nao muda enquanto o robo anda);
    a superior a ve primeiro (0,25-0,43 m), a inferior depois (0,19-0,15 m),
    no mesmo s;
  - sombra/reflexo: fica a mesma distancia do robo, entao s anda junto com a
    odometria (inclinacao ~1 de s contra a odometria) -- nunca confirma;
  - um quadro solto (marca, ruido): nao junta evidencia suficiente.

Substitui, para quem consome, o "evento por quadro": quem vira (seguidor) ou
anota (mapeador) usa so a juncao CONFIRMADA, com o ponto do chao dela.

Nada depende de valor fino: as tolerancias sao folgas de centimetros sobre
medidas do robo real (09/10: faixa de juncao parada no chao a +-1,4 cm
durante o avanco; sombras andando 9-20 cm).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math

INF, SUP = 'inf', 'sup'
ESQ, DIR = 1, 2


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class Juncao:
    """Juncao confirmada (ou candidato), parada no chao."""

    s: float                       # odometria do centro da faixa
    lados: int                     # bits ESQ/DIR
    n_inf: int
    n_sup: int
    confirmada_em: float           # odometria do robo quando confirmou
    rumo: float                    # rumo do robo na 1a observacao
    votos: list = field(default_factory=lambda: [0, 0])   # [nao, sim] a linha continua reta

    @property
    def tipo(self) -> str:
        """'dois' (X ou T pela perna), 'T_barra', 'quina' ou '?' (sem votos)."""
        if self.lados == ESQ | DIR:
            return 'dois'
        nao, sim = self.votos
        if sim > nao:
            return 'T_barra'
        return 'quina' if nao > sim else '?'


@dataclass
class _Candidato:
    obs: list = field(default_factory=list)   # (dist, s, cam, lados, rumo)
    confirmado: Juncao | None = None
    movel: bool = False
    votos: list = field(default_factory=lambda: [0, 0])
    chegada: list = field(default_factory=list)   # direcao da linha logo antes da faixa

    @property
    def s(self) -> float:
        ss = sorted(o[1] for o in self.obs)
        return ss[len(ss) // 2]

    @property
    def ultimo(self) -> float:
        return self.obs[-1][0]

    def inclinacao(self, cam: str | None = None) -> tuple[float, float]:
        """(inclinacao de s contra a odometria, caminho andado) -- minimos
        quadrados; `cam`: so os quadros daquela camera."""
        obs = [o for o in self.obs if cam is None or o[2] == cam]
        if not obs:
            return 0.0, 0.0
        ds = [o[0] for o in obs]
        ss = [o[1] for o in obs]
        span = max(ds) - min(ds)
        if span < 1e-6:
            return 0.0, 0.0
        md, ms = sum(ds) / len(ds), sum(ss) / len(ss)
        vd = sum((d - md) ** 2 for d in ds)
        return sum((d - md) * (s - ms) for d, s in zip(ds, ss)) / vd, span

    def rumo_chegada(self) -> float:
        """Direcao da linha por onde o robo chega: a que a inferior mediu logo
        antes da faixa; sem ela, o rumo do robo na ultima observacao."""
        if self.chegada:
            return math.atan2(sum(math.sin(a) for a in self.chegada),
                              sum(math.cos(a) for a in self.chegada))
        return self.obs[-1][4]


class Rastreador:
    """Junta as faixas das duas cameras em juncoes paradas no chao.

    quadro() a cada deteccao NOVA de cada camera, com a odometria do robo.
    Devolve a Juncao no quadro em que ela e confirmada (uma vez).
    """

    # Mesma faixa: s a menos disto da ultima observacao do candidato
    JUNTA = {INF: 0.03, SUP: 0.05}
    # A superior poe a faixa ~3 cm mais longe que a inferior (robo real 09/10,
    # 50 pares); corrigido aqui para as duas cairem no mesmo s
    VIES_SUP = 0.03
    LACUNA = 0.25            # m andados sem ver o candidato: ele acaba
    # Parada no chao: s andando bem menos que o robo. Sombra: ~1 (robo real
    # 09/10: 0,93-1,0). A superior, nos quadros mais longe (0,4 m), poe a
    # faixa ate ~4 cm mais perto e converge: ate ~0,5 com pouco caminho.
    INCLINA_MAX = 0.75
    # Confirmacao
    MIN_CAMINHO = 0.02       # m andados vendo a faixa (para medir se ela anda)
    MIN_INF = 3              # quadros da inferior, sozinha
    # Superior sozinha: como o ObservaFrente (robo real 08/10). Com 4 quadros e
    # 2 cm, a curva do desvio de 09/10 12:35 virou T.
    MIN_SUP = 6
    MIN_CAMINHO_SUP = 0.06
    # As duas cameras no mesmo ponto do chao: basta um quadro de cada (robo
    # real 09/10 16:53: a J5 em 1 quadro de cada, as duas a 6,823 m)
    JUNTA_DUAS = 0.02
    # Girando (curva, busca) a superior varre a linha e "ve" faixa parada
    MAX_GIRO_SUP = math.radians(15)

    def __init__(self, vies_sup: float | None = None):
        self.vies_sup = self.VIES_SUP if vies_sup is None else vies_sup
        self.candidatos: list[_Candidato] = []
        self.juncoes: list[Juncao] = []
        self.descartados = 0               # candidatos que andavam junto (sombra)
        self._ant = None
        self._girando_ate = -math.inf

    def quadro(self, cam: str, dist: float, rumo: float, crossing: bool,
               lados: int, distancia: float) -> Juncao | None:
        self._limpa(dist)
        if not (crossing and lados):
            return None
        # Girando no lugar (quina, busca, giro de juncao) a faixa varre a imagem
        # sem o robo andar: o quadro nao diz onde ela esta no chao (09/10
        # 12:35: 3 quadros da inferior com o robo girando parado na quina do
        # desvio, rumo 1 -> -35 graus, viraram T)
        if cam == INF:                     # a inferior e o relogio (todo quadro)
            ant = self._ant
            self._ant = (dist, rumo)
            if (ant is not None and dist - ant[0] < 0.004
                    and abs(_wrap(rumo - ant[1])) > math.radians(1.5)):
                self._girando_ate = dist + 0.01
        if dist < self._girando_ate:
            return None
        s = dist + distancia - (self.vies_sup if cam == SUP else 0.0)
        c = self._associa(cam, s, rumo)
        if c is None:
            c = _Candidato()
            self.candidatos.append(c)
        c.obs.append((dist, s, cam, lados, rumo))
        return self._avalia(c, dist)

    def _associa(self, cam, s, rumo):
        melhor, dmin = None, self.JUNTA[cam]
        for c in self.candidatos:
            # com a ultima observacao (uma sombra encadeia num candidato so e
            # e a inclinacao que a denuncia) e com a mediana (juncao parada)
            d = min(abs(c.obs[-1][1] - s), abs(c.s - s))
            if d <= dmin:
                melhor, dmin = c, d
        return melhor

    def _limpa(self, dist):
        vivos = []
        for c in self.candidatos:
            if dist - c.ultimo > self.LACUNA:
                if c.movel:
                    self.descartados += 1
                continue
            vivos.append(c)
        self.candidatos = vivos

    def _avalia(self, c: _Candidato, dist: float) -> Juncao | None:
        incl, caminho = c.inclinacao()
        c.movel = caminho >= self.MIN_CAMINHO and incl > self.INCLINA_MAX
        if c.movel or c.confirmado is not None:
            return None
        n_inf = sum(1 for o in c.obs if o[2] == INF)
        n_sup = len(c.obs) - n_inf
        if n_sup:
            rumos = [o[4] for o in c.obs if o[2] == SUP]
            if max(abs(_wrap(r - rumos[0])) for r in rumos) > self.MAX_GIRO_SUP:
                # superior girando: so vale o que a inferior viu
                n_sup = 0
        if caminho < self.MIN_CAMINHO:
            return None
        duas = False
        lados = self._lados(c)
        # cada camera sozinha tem de mostrar a SUA faixa parada (uma sombra da
        # inferior passando pelo ponto de uma faixa da superior nao vale)
        i_inf, c_inf = c.inclinacao(INF)
        i_sup, c_sup = c.inclinacao(SUP)
        so_inf = (n_inf >= self.MIN_INF and c_inf >= self.MIN_CAMINHO
                  and i_inf <= self.INCLINA_MAX)
        so_sup = (n_sup >= self.MIN_SUP and c_sup >= self.MIN_CAMINHO_SUP
                  and i_sup <= self.INCLINA_MAX)
        if n_inf and n_sup:
            si = sorted(o[1] for o in c.obs if o[2] == INF)
            ss = sorted(o[1] for o in c.obs if o[2] == SUP)
            # as duas cameras no mesmo ponto E vendo o mesmo lado (com 1 quadro
            # de cada, lado de uma + lado da outra virava "dois lados" numa
            # curva: 08/10 19:19, 09/10 12:35)
            comum = 0
            for o in c.obs:
                if o[2] == INF:
                    comum |= o[3]
            sup_l = 0
            for o in c.obs:
                if o[2] == SUP:
                    sup_l |= o[3]
            comum &= sup_l
            duas = abs(si[len(si) // 2] - ss[len(ss) // 2]) <= self.JUNTA_DUAS and comum != 0
            if duas and n_inf < self.MIN_INF and not so_sup:
                lados = comum
        if not (duas or so_inf or so_sup):
            return None
        c.confirmado = Juncao(c.s, lados, n_inf, n_sup, dist, c.obs[0][4], c.votos)
        self.juncoes.append(c.confirmado)
        return c.confirmado

    # A LINHA CONTINUA RETA depois da faixa? E o que separa o T pela barra
    # (continua) da quina (acaba ou vira) -- a faixa de um lado so e igual.
    # Inferior: com o centro da faixa 0,07-0,12 m a frente ela ve alem dela
    # (como o mapeador). Superior: com a faixa a ate 0,25 m ela ve 0,2-0,4 m
    # alem. So vota com o robo ainda no rumo em que chegou (girando no centro
    # do T a linha "some" de qualquer jeito).
    JANELA_VOTO = {INF: (0.07, 0.12), SUP: (-0.05, 0.25)}
    # chegando: a inferior ve a linha entre o robo e a faixa -- e a direcao
    # do ramo de chegada (numa curva que entra na juncao, o rumo de 0,4 m
    # antes nao e)
    JANELA_CHEGADA = (0.13, 0.25)
    VOTO_CONF = {INF: 0.6, SUP: 0.3}
    VOTO_INCLINA = {INF: math.radians(20), SUP: math.radians(12)}
    VOTO_GIRO = math.radians(15)

    def linha(self, cam: str, dist: float, rumo: float, valida: bool,
              confianca: float, inclinacao: float) -> None:
        """Cada quadro NOVO: a linha que a camera ve (inclinacao no CORPO do
        robo; +inclinacao = linha para a direita)."""
        lo, hi = self.JANELA_VOTO[cam]
        for c in self.candidatos:
            if c.movel:
                continue
            falta = c.s - dist
            if (cam == INF and valida and confianca >= self.VOTO_CONF[INF]
                    and self.JANELA_CHEGADA[0] <= falta <= self.JANELA_CHEGADA[1]):
                c.chegada.append(_wrap(rumo - inclinacao))
            if not (lo <= falta <= hi):
                continue
            rumo0 = c.rumo_chegada()
            if abs(_wrap(rumo - rumo0)) > self.VOTO_GIRO:
                # o seguidor ja virou ANTES do centro da faixa: a linha vira ali
                # (quina/curva); no giro de juncao ele so gira no centro
                if falta > 0.05:
                    c.votos[0] += 1
                continue
            reta = (valida and confianca >= self.VOTO_CONF[cam]
                    and abs(_wrap(rumo - inclinacao - rumo0)) <= self.VOTO_INCLINA[cam])
            c.votos[1 if reta else 0] += 1

    @staticmethod
    def _lados(c: _Candidato) -> int:
        lados = 0
        n = len(c.obs)
        # um lado visto num quadro so (com 3 ou mais no grupo) e ruido: 08/10
        # 19:19, 1 quadro da superior do lado oposto aos 3 da inferior virou
        # "dois lados" numa curva da volta de fora
        minimo = max(1 if n <= 2 else 2, round(0.3 * n))
        for b in (ESQ, DIR):
            if sum(1 for o in c.obs if o[3] & b) >= minimo:
                lados |= b
        return lados

    def a_frente(self, dist: float, ate: float = 0.5) -> list[Juncao]:
        """Juncoes confirmadas ainda a frente do robo (ate `ate` m)."""
        return [j for j in self.juncoes if -0.02 <= j.s - dist <= ate]
