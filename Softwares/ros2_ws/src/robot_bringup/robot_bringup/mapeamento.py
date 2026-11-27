"""Mapeamento de uma pista com juncoes (X e T) pelo proprio robo (puro).

O robo continua sendo um seguidor de linha. Este modulo so decide, em cada
juncao, para onde ele vai (crossing_policy do seguidor) e anota o que viu,
ate ter percorrido todos os ramos de todas as juncoes. O mapa sai no mesmo
formato do rotas.Mapa (config/mapa_<nome>.yaml): depois e so navegar.

Nada depende de valor fino medido:
  - a JUNCAO e um evento discreto da camera inferior: de que lado(s) a
    faixa atravessada sai (crossing_sides) e se a linha continua em frente
    uns centimetros depois (a deteccao de linha volta ou nao);
  - qual juncao e qual vem da odometria, com folga de 0,4 m (as juncoes de
    uma pista ficam a mais de 1 m umas das outras);
  - as MARCAS (quadrados coloridos) sao anotadas no trecho em que aparecem:
    sao elas que dizem ao robo onde ele esta quando ele for navegar.

Tipos de juncao (vista de quem chega):
  X         faixa dos dois lados, linha continua   -> esquerda, reto, direita
  T perna   faixa dos dois lados, linha acaba      -> esquerda, direita
  T barra   faixa de um lado, linha continua       -> reto e aquele lado
  quina     faixa de um lado, linha acaba          -> nao e juncao (ignorada)
"""

from __future__ import annotations

from dataclasses import dataclass, field
import heapq
import math

from .rastreador import INF, Rastreador, SUP
from .rotas import DIREITA, ESQUERDA, MarcaPerto, RETO

ESQ, DIR = 1, 2          # bits de crossing_sides
TOCO = 0.15              # m: pedaco reto de cada trecho junto da juncao, no rumo do ramo


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def acao_para(rumo_chegada: float, ramo: float) -> str:
    """Acao do seguidor para sair por `ramo` chegando com `rumo_chegada`."""
    giro = _wrap(ramo - rumo_chegada)
    if abs(giro) < math.radians(45):
        return RETO
    return ESQUERDA if giro > 0 else DIREITA


# ----------------------------------------------------------------------
@dataclass
class Passagem:
    """Uma juncao vista pela inferior, ja classificada."""

    tipo: str                # 'X', 'T_perna', 'T_barra', 'quina', 'espuria'
    lados: int               # bits ESQ/DIR
    frente: bool             # a linha continua em frente
    x: float                 # centro da juncao (odometria)
    y: float
    rumo: float              # rumo de quem chegou (odometria)
    dist: float              # odometria (distancia andada) no centro

    def ramos(self) -> list[float]:
        """Rumos (odometria) das saidas, sem contar o ramo de chegada."""
        out = []
        if self.lados & ESQ:
            out.append(_wrap(self.rumo + math.pi / 2))
        if self.frente:
            out.append(_wrap(self.rumo))
        if self.lados & DIR:
            out.append(_wrap(self.rumo - math.pi / 2))
        return out


class ObservaJuncao:
    """Junta os quadros da inferior de UMA passagem por uma faixa atravessada.

    quadro() a cada deteccao da inferior. A faixa fica inteira na imagem
    so enquanto o centro dela esta a ~0,19-0,15 m a frente: os lados vem
    dai. Se a linha continua so da para saber depois que a faixa desce na
    imagem (centro a JANELA_FRENTE do robo): X e T pela barra voltam a ter
    linha com confianca alta, T pela perna e quina nao.
    """

    JANELA_FRENTE = (0.12, 0.07)     # m a frente do centro: onde se vota "continua"
    CONF_LINHA = 0.6
    MAX_INCLINA = math.radians(20)
    FIM = 0.05                       # m antes do centro: fecha a passagem
    # A juncao esta parada no chao: dist + crossing_distance e o mesmo em
    # todos os quadros. Faixa que anda junto com o robo (reflexo, sombra) e
    # espuria: robo real, 05/10, "faixa" a 0,16 m por 0,30 m de caminho.
    ESPALHA = 0.06
    FAIXA_MAX = 0.12                 # m andados com a faixa a vista: uma juncao dura ~0,05
    # Quadros com a faixa: um T de verdade aparece em 6 ou mais (o robo freia
    # antes); uma faixa num quadro so (robo real, 05/10) virou T com um ramo
    # que nao existe e o robo ficou dando voltas atras dele.
    MIN_QUADROS = 3

    def __init__(self):
        self._ativa = False
        self._mudo = False
        self._d0 = 0.0
        self._lados = {ESQ: 0, DIR: 0}
        self._quadros = 0
        self._centros = []           # (x, y, dist) do centro da faixa em cada quadro
        self._rumo = 0.0
        self._votos = [0, 0]         # [nao, sim]

    @property
    def ativa(self) -> bool:
        return self._ativa

    def lados_ate_agora(self) -> int:
        """Lados vistos em pelo menos 2 quadros (ou 1, se so houve 1)."""
        minimo = 2 if self._quadros >= 2 else 1
        return ((ESQ if self._lados[ESQ] >= minimo else 0)
                | (DIR if self._lados[DIR] >= minimo else 0))

    def centro_dist(self) -> float:
        ds = sorted(c[2] for c in self._centros)
        return ds[len(ds) // 2]

    def quadro(self, dist, x, y, rumo, crossing, lados, crossing_distance,
               valida, confianca, inclinacao) -> Passagem | None:
        if crossing and lados:
            if self._mudo:
                return None
            cx = x + crossing_distance * math.cos(rumo)
            cy = y + crossing_distance * math.sin(rumo)
            if not self._ativa:
                self._comeca(rumo)
                self._d0 = dist
            self._soma(cx, cy, dist + crossing_distance, lados, dist)
            if dist - self._d0 > self.FAIXA_MAX:
                # Faixa que acompanha o robo por muito tempo (reflexo numa
                # curva): fecha como espuria e ignora ate ela sumir -- antes
                # ela era cortada em duas e a segunda metade virava T (robo
                # real, 05/10, 18 cm de "faixa" numa curva do desvio).
                self._mudo = True
                return self._fecha()
            return None
        self._mudo = False
        if not self._ativa:
            return None
        falta = self.centro_dist() - dist
        if self.JANELA_FRENTE[1] <= falta <= self.JANELA_FRENTE[0]:
            # A linha tem de seguir na direcao em que o robo CHEGOU, nao na
            # dele agora: numa curva o seguidor ja virou junto e a linha
            # "continua em frente" do ponto de vista dele (robo real, 05/10:
            # curva a direita virou T, 12 graus girados + 18 de inclinacao).
            # +inclinacao = linha para a direita = rumo menor.
            desvio = _wrap(rumo - inclinacao - self._rumo)
            linha = (valida and confianca >= self.CONF_LINHA
                     and abs(desvio) <= self.MAX_INCLINA)
            self._votos[1 if linha else 0] += 1
        if falta < self.FIM:
            return self._fecha()
        return None

    def _comeca(self, rumo):
        self._ativa = True
        self._lados = {ESQ: 0, DIR: 0}
        self._quadros = 0
        self._centros = []
        self._dists = []
        self._rumo = rumo
        self._votos = [0, 0]

    def _soma(self, cx, cy, dc, lados, dist):
        self._quadros += 1
        self._dists.append(dist)
        for b in (ESQ, DIR):
            if lados & b:
                self._lados[b] += 1
        self._centros.append((cx, cy, dc))

    def _fecha(self) -> Passagem:
        self._ativa = False
        lados = self.lados_ate_agora()
        frente = self._votos[1] > self._votos[0]
        n = len(self._centros)
        x = sorted(c[0] for c in self._centros)[n // 2]
        y = sorted(c[1] for c in self._centros)[n // 2]
        dcs = [c[2] for c in self._centros]
        espalha = max(dcs) - min(dcs)
        andou = max(self._dists) - min(self._dists)
        # Parada no chao, a faixa se aproxima o que o robo anda (o centro dela,
        # dist + distancia da faixa, fica no lugar). Uma que anda junto
        # (reflexo) fica a mesma distancia do robo: robo real, 05/10, 17,6 cm
        # em 5 quadros com o robo andando 5 cm -- passava no limite fixo.
        if (espalha > self.ESPALHA or self._quadros < self.MIN_QUADROS
                or (andou >= 0.02 and espalha > 0.5 * andou + 0.01)):
            tipo = 'espuria'
        elif lados == ESQ | DIR:
            tipo = 'X' if frente else 'T_perna'
        else:
            tipo = 'T_barra' if frente else 'quina'
        return Passagem(tipo, lados, frente, x, y, self._rumo, self.centro_dist())


@dataclass
class Previsao:
    """Juncao que a superior viu chegando, parada num ponto do chao."""

    s: float                  # odometria (distancia andada) em que o robo chega ao centro
    x: float                  # centro (odometria)
    y: float
    rumo: float               # rumo de quem chega
    lados: int
    votos: list = field(default_factory=lambda: [0, 0])   # [nao, sim] "linha continua"
    usada: bool = False


class ObservaFrente:
    """Faixa atravessada vista pela superior (0,40-0,24 m a frente).

    Reserva da inferior: no robo real (08/10) uma sombra do proprio robo, a
    0,16 m e do lado direito, apareceu na inferior em todas as passagens
    num sentido do comodo e cobriu o T que estava ali (duas vezes); a
    superior viu o mesmo T em 20 quadros, sempre no mesmo ponto do chao
    (+-1 cm). Mesmo teste da inferior: a faixa tem de ficar parada no chao
    (dist + distancia da faixa constante) enquanto o robo anda.
    """

    MIN_QUADROS = 6
    MIN_ANDOU = 0.06          # m andados com a faixa a vista (um T: 0,11-0,19)
    JUNTA = 0.06              # m: quadro mais longe que isto do grupo comeca outro
    LACUNA = 0.05             # m andados sem faixa: o grupo acabou
    # Chegando reto: girando (curva, busca) a superior varre a linha e ve
    # "faixa" parada no chao (robo real 08/10: curva do desvio virou T,
    # 40 graus girados em 0,15 m).
    MAX_GIRO = math.radians(15)

    def __init__(self):
        self._grupo = []      # (s, x, y, lados, dist, giro desde o 1o quadro)
        self._rumo = 0.0
        self._prev = None     # Previsao do grupo atual, quando ele ja vale

    def quadro(self, dist, x, y, rumo, crossing, lados, crossing_distance) -> Previsao | None:
        """Devolve a Previsao quando o grupo passa a valer (uma vez); depois
        ela continua sendo atualizada enquanto a faixa estiver a vista."""
        if self._grupo and dist - self._grupo[-1][4] > self.LACUNA:
            self._fecha()
        if not (crossing and lados):
            return None
        s = dist + crossing_distance
        if self._grupo and abs(s - self._grupo[-1][0]) > self.JUNTA:
            self._fecha()
        if not self._grupo:
            self._rumo = rumo
        self._grupo.append((s, x + crossing_distance * math.cos(rumo),
                            y + crossing_distance * math.sin(rumo), lados, dist,
                            abs(_wrap(rumo - self._rumo))))
        return self._atualiza()

    def _fecha(self):
        self._grupo = []
        self._prev = None

    def _atualiza(self) -> Previsao | None:
        g = self._grupo
        ss = [q[0] for q in g]
        andou = g[-1][4] - g[0][4]
        if (len(g) < self.MIN_QUADROS or andou < self.MIN_ANDOU
                or max(ss) - min(ss) > 0.5 * andou + 0.02):
            return None
        if max(q[5] for q in g) > self.MAX_GIRO:
            if self._prev is not None:
                self._prev.usada = True        # descarta a que ja tinha saido
            return None
        n = len(g)
        lados = 0
        for b in (ESQ, DIR):
            if sum(1 for q in g if q[3] & b) >= 2:
                lados |= b
        s, x, y = (sorted(ss)[n // 2], sorted(q[1] for q in g)[n // 2],
                   sorted(q[2] for q in g)[n // 2])
        if self._prev is None:
            self._prev = Previsao(s, x, y, self._rumo, lados)
            return self._prev
        self._prev.s, self._prev.x, self._prev.y, self._prev.lados = s, x, y, lados
        return None


# ----------------------------------------------------------------------
@dataclass
class Ramo:
    rumo: float                       # odometria, saindo da juncao
    trecho: int | None = None         # indice em Explorador.trechos
    ponta: int = 0                    # 0 = inicio do trecho, 1 = fim
    sim: int = 1                      # passagens que viram este ramo
    nao: int = 0                      # passagens que deviam ver e nao viram
    descartado: bool = False          # visto por engano (nao > sim, sem trecho)


@dataclass
class No:
    nome: str
    x: float
    y: float
    tipo: str
    ramos: list = field(default_factory=list)
    visitas: int = 1

    def ramo_em(self, rumo: float, tol=math.radians(45)) -> int | None:
        for i, r in enumerate(self.ramos):
            if not r.descartado and abs(_wrap(r.rumo - rumo)) < tol:
                return i
        return None

    def junta(self, rumo: float) -> int:
        i = self.ramo_em(rumo)
        if i is None:
            self.ramos.append(Ramo(rumo))
            i = len(self.ramos) - 1
        return i

    def abertos(self) -> list[int]:
        return [i for i, r in enumerate(self.ramos) if r.trecho is None and not r.descartado]

    def confere_ramos(self, chegada: float, vistos: list[float]):
        """Cada passagem ve esquerda, frente e direita: confirma ou nega os ramos ali.

        Um X classificado por engano (a linha "voltou" num T pela perna)
        deixaria um ramo aberto para sempre e o mapeamento nunca acabaria.
        """
        for r in self.ramos:
            if r.trecho is not None or abs(_wrap(r.rumo - chegada)) < math.radians(45):
                continue
            if any(abs(_wrap(r.rumo - v)) < math.radians(45) for v in vistos):
                r.sim += 1
            else:
                r.nao += 1
            r.descartado = r.nao > r.sim


@dataclass
class TrechoVisto:
    de: tuple                         # (no, ramo)
    para: tuple
    pts: list                         # [(x, y)] odometria, de -> para
    marcas: list                      # [(leitura no sentido de->para, s)]
    odom: float = 0.0                 # m andados de centro a centro (odometria)

    @property
    def comprimento(self) -> float:
        return sum(math.hypot(b[0] - a[0], b[1] - a[1])
                   for a, b in zip(self.pts, self.pts[1:]))


@dataclass
class Evento:
    tipo: str
    texto: str


class Explorador:
    """Monta o grafo da pista enquanto o robo anda e escolhe as saidas.

    Entradas (a cada ciclo, na ordem):
      odometria(x, y, rumo, dist)       -- odometria crua; dist = distancia andada
      deteccao(...)                     -- cada quadro da inferior
      marca(leitura, dist_da_marca)     -- marca confirmada (rotas.ConfirmaMarca)
    Saidas:
      politica  -- 'reto' | 'esquerda' | 'direita' para o seguidor agora
      completo  -- todos os ramos de todas as juncoes percorridos

    A odometria deriva (no giro, ~2% do angulo): cada marca revista e cada
    juncao reconhecida ANCORA a pose de novo. Qual juncao e qual: pelo
    trecho (saiu por um ramo ja percorrido -> o fim dele e conhecido) ou,
    num trecho novo, a juncao conhecida perto que tem um ramo ABERTO
    apontando para quem chega; senao e juncao nova.
    """

    MESMO_NO = 0.60      # m: raio em que se procura a juncao conhecida
    TOL_RAMO = math.radians(40)
    ARMA = 0.55          # m: perto disto da proxima juncao conhecida, arma a acao
    SEGURA = 0.30        # m depois do centro: a acao ainda vale (o giro e no lugar)
    SAIDA = 0.25         # m depois do centro: faixas vistas antes disto sao do giro
    SAIDA_MIN = 0.03     # m depois do centro, ja de volta na linha: o rumo diz o ramo
    PASSO_PTS = 0.03     # m entre pontos gravados do trecho
    MARCA_MAX = 1.0      # m: marca revista mais longe que isto nao corrige a pose
    MARCA_RUMO = math.radians(60)   # rumo do robo x sentido da marca (deriva entre visitas ~50)
    # Juncao vista pela superior: o giro so e pedido com ela a menos disto
    # (a inferior ve a faixa a 0,19 m; folga para o parametro chegar).
    # Antes, uma sombra na inferior com o giro ja pedido faria o seguidor
    # virar no lugar errado.
    SEGURA_FRENTE = 0.26
    # Juncao conhecida a menos disto e a mesma, mesmo chegando por um ramo
    # ja percorrido (houve uma juncao que passou sem ser vista no caminho).
    # Robo real 08/10, odometria boa: J1 e "J5" a 0,04 m, J3 e "J6" a 0,09.
    MESMO_LUGAR = 0.25
    # Marca de OUTRO trecho logo depois de sair de uma juncao reconhecida:
    # leitura errada, nao relocaliza. Robo real 09/10 15:25: 1,1 m depois da
    # J1 (reconhecida com 0,03 m), dentro do desvio, a GR lida "G-" casou com
    # a -G da t4 e a pose pulou 3,34 m; dali o mapa virou outro. As
    # relocalizacoes certas de pose perdida vieram 2,3 e 6,5 m depois da
    # ultima juncao.
    MARCA_TOPO = 1.5
    MARCA_SALTO = 0.5    # m: concordando com a pose (salto menor), a marca vale
    # Juncao em cima de um trecho ja gravado (passou nela sem ver na 1a
    # vez), com os dois lados do trecho como ramos ainda abertos dela: o
    # trecho e dividido nela. Robo real 09/10 15:32: a J5 passou sem ser
    # vista vindo da J4, a t4 ficou J4 -> J6 (1,97 m) e a J5, achada depois
    # pela volta de fora, ficou no meio dela com dois ramos abertos para
    # sempre; 15:29: a J1 passou sem ser vista e a t6 e o desvio viraram um
    # trecho so (J6 -> J2, 3,94 m).
    DIVIDE_DIST = 0.20   # m do desenho do trecho
    DIVIDE_PONTA = 0.30  # m das juncoes das pontas

    def __init__(self):
        self.nos: list[No] = []
        self.trechos: list[TrechoVisto] = []
        self.eventos: list[Evento] = []
        self.obs = ObservaJuncao()
        self.obs_frente = ObservaFrente()
        # Juncoes paradas no chao pelas duas cameras (rastreador.py): substitui o
        # ObservaFrente. Robo real 09/10 16:53: a J5 apareceu em 1 quadro de
        # cada camera no mesmo ponto do chao e passou sem ser vista; no fim da
        # volta de fora a superior viu o T 0,3 m antes, mas a decisao so saiu
        # com a faixa na inferior -- tarde, o robo atravessou a barra.
        self.rastreador = Rastreador()
        self._previsoes: list[Previsao] = []
        self.marca_perto = MarcaPerto()   # quem chama: marca_perto.vista(dist, prof)
        self.bruta = (0.0, 0.0, 0.0)
        self.x = self.y = self.rumo = 0.0      # pose no MAPA (odometria ancorada)
        self.dist = 0.0
        self._cor = (0.0, 0.0, 0.0)           # mapa = R(c2) * bruta + (c0, c1)
        self._acao = None                     # (acao, ate a odometria)
        self._saida = None                    # (no, dist do centro): falta ver o ramo de saida
        self._de = None                       # (no, ramo) do trecho em curso; None = parcial
        self._destino = None                  # no no fim do trecho em curso, se conhecido
        self._pts = []
        self._marcas = []                     # (leitura, dist da marca) no trecho em curso
        self._dist_de = 0.0
        self._ignora_ate = -math.inf
        self._centro_saida = 0.0
        self._marcas_vistas = {}              # leitura -> (x, y, rumo) no mapa
        self._reconhecida = None              # ultima juncao reconhecida (no ja conhecido)
        # leituras de duas cores vistas em dois lugares longe um do outro (robo
        # real 09/10: GR no desvio e na corda): nao localizam e nao vao ao mapa
        self.ambiguas = set()
        self._de_conhecido = False            # o trecho em curso saiu de uma juncao reconhecida
        self.completo = False

    # ------------------------------------------------------------------ pose
    def _aplica(self, x, y, th):
        c0, c1, c2 = self._cor
        c, s = math.cos(c2), math.sin(c2)
        return c0 + c * x - s * y, c1 + s * x + c * y, _wrap(th + c2)

    def _ancora(self, x, y, rumo):
        """A pose crua de AGORA passa a valer (x, y, rumo) no mapa.

        O trecho em curso foi gravado com a pose velha: a correcao e
        distribuida nele, de zero na juncao de onde saiu ate inteira aqui.
        Sem isso o caminho dava um salto para tras e o trecho saia mais
        comprido (robo real, 05/10: +0,6 m com uma correcao de 0,33 m) --
        e o navegador espera a juncao pelo comprimento.
        """
        dx, dy = x - self.x, y - self.y
        n = len(self._pts)
        if n >= 2:
            ac = [0.0]
            for a, b in zip(self._pts, self._pts[1:]):
                ac.append(ac[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
            tot = ac[-1] or 1.0
            self._pts = [(px + dx * f / tot, py + dy * f / tot)
                         for (px, py), f in zip(self._pts, ac)]
        bx, by, bth = self.bruta
        c2 = _wrap(rumo - bth)
        c, s = math.cos(c2), math.sin(c2)
        self._cor = (x - (c * bx - s * by), y - (s * bx + c * by), c2)
        self.x, self.y, self.rumo = self._aplica(bx, by, bth)

    def _log(self, tipo, texto):
        self.eventos.append(Evento(tipo, texto))

    # ------------------------------------------------------------------ entradas
    def comeca(self, x, y, rumo):
        """O mapa comeca onde o robo esta: (0, 0), rumo 0. A odometria do
        robo real vem acumulada desde que o Pi ligou (o mapa saia a metros
        da origem, fora da vista do RViz)."""
        self.bruta = (x, y, rumo)
        self._ancora(0.0, 0.0, 0.0)
        self._pts = []

    def odometria(self, x, y, rumo, dist, seguindo=True):
        """seguindo: o seguidor esta em cima da linha (FOLLOWING); so entao o
        rumo do robo diz por qual ramo ele saiu da juncao."""
        self.bruta = (x, y, rumo)
        self.x, self.y, self.rumo = self._aplica(x, y, rumo)
        self.dist = dist
        if not self._pts or math.hypot(self.x - self._pts[-1][0],
                                       self.y - self._pts[-1][1]) >= self.PASSO_PTS:
            self._pts.append((self.x, self.y))
        if self._saida is not None:
            no, dc = self._saida
            # O rumo vale assim que o robo volta para a linha depois do centro
            # (logo depois do giro): 25 cm depois ele ja podia estar na curva
            # seguinte e o ramo saia errado (desvio do robo real, 05/10).
            if dist - dc >= self.SAIDA_MIN and seguindo:
                self._saida = None
                self._acao = None
                self._sai_por(no)

    def marca(self, leitura: str, dist_marca: float):
        """Marca confirmada; dist_marca = odometria quando ela estava ao lado."""
        atras = max(0.0, self.dist - dist_marca)
        mx = self.x - atras * math.cos(self.rumo)
        my = self.y - atras * math.sin(self.rumo)
        conhecida = self._marcas_vistas.get(leitura)
        inversa = self._marcas_vistas.get(leitura[::-1])
        if conhecida is None and inversa is not None and leitura != leitura[::-1]:
            ix, iy, ith = inversa
            conhecida = (ix, iy, _wrap(ith + math.pi))
        if conhecida is None:
            self._marcas.append((leitura, dist_marca))
            self._marcas_vistas[leitura] = (mx, my, self.rumo)
            self._log('marca', 'marca %s nova em (%.2f, %.2f)' % (leitura, mx, my))
            return
        kx, ky, kth = conhecida
        erro = math.hypot(mx - kx, my - ky)
        if leitura in self.ambiguas:
            self._log('marca', 'marca %s existe em mais de um lugar: nao localiza' % leitura)
            return
        if '-' not in leitura and erro > self.MARCA_MAX and self._pose_confiavel():
            # duas cores (leitura inteira, nao um quadrado so) longe de onde foi
            # vista, com a pose ancorada ha pouco: e outra marca igual
            self.ambiguas.update((leitura, leitura[::-1]))
            self._log('marca', 'marca %s vista a %.2f m da outra igual: as duas deixam de valer'
                      % (leitura, erro))
            return
        trecho = self._trecho_da_marca(leitura)
        if trecho is not None and abs(_wrap(self.rumo - kth)) > self.MARCA_RUMO:
            # A mesma marca vista de OUTRA linha paralela sai com o lado
            # trocado ("R-" no lugar de "-R") mas com o robo no mesmo sentido
            # de antes; lida ao contrario de verdade, o robo estaria virado
            # ~180 graus (robo real, 05/10: vermelha vista de dentro do desvio).
            self._log('marca', 'marca %s com o robo a %.0f graus do sentido dela: ignorada'
                      % (leitura, math.degrees(abs(_wrap(self.rumo - kth)))))
            return
        if trecho is not None and erro > self.MARCA_SALTO and self._marca_contradiz(trecho[0]):
            self._log('marca', 'marca %s e do trecho %d, mas o robo saiu de %s ha %.2f m'
                      ' por outro ramo: ignorada (pose iria %.2f m)'
                      % (leitura, trecho[0] + 1, self._de[0].nome,
                         self.dist - self._dist_de, erro))
            return
        if trecho is not None:
            # Marca de um trecho ja percorrido: diz o trecho E o sentido, sem
            # depender da pose (robo real, 05/10: depois de girar na busca a
            # pose estava 1,3 m errada, a marca foi descartada e cada T
            # virou juncao nova).
            k, sentido, s_marca = trecho
            t = self.trechos[k]
            ini, fim = (t.de, t.para) if sentido > 0 else (t.para, t.de)
            # s_marca e o andado (odometria) desde a ponta de: a conta e no
            # comprimento ANDADO, o mesmo da conferencia da chegada (robo
            # real, 08/10: pelo desenho, 1,58 m de 2,09, o T certo ficou 0,57 m
            # "cedo" e os T seguintes foram ignorados por 8 m)
            L = t.odom if t.odom > 0.0 else t.comprimento
            s_aqui = s_marca if sentido > 0 else L - s_marca
            self._de = (self.nos[ini[0]], ini[1])
            self._destino = self.nos[fim[0]]
            self._dist_de = dist_marca - s_aqui
            self._saida = None
            self._marcas = [(leitura, dist_marca)]
            self._ancora(kx + atras * math.cos(kth), ky + atras * math.sin(kth), kth)
            self._log('marca', 'marca %s: trecho %d, indo para %s (pose corrigida %.2f m)'
                      % (leitura, k + 1, self._destino.nome, erro))
            return
        if erro > self.MARCA_MAX:
            # leitura errada (marca de outro trecho, robo girando) ou pose
            # ja perdida: corrigir por ela faria mais mal que bem
            self._log('marca', 'marca %s a %.2f m de onde foi vista antes: ignorada' % (leitura, erro))
            return
        self._marcas.append((leitura, dist_marca))
        self._ancora(kx + atras * math.cos(kth), ky + atras * math.sin(kth), kth)
        self._log('marca', 'marca %s revista: pose corrigida %.2f m' % (leitura, erro))

    def _pose_confiavel(self) -> bool:
        """Saiu ha pouco de uma juncao reconhecida (pose ancorada)."""
        return (self._de is not None and self._de_conhecido
                and self.dist - self._dist_de <= 2.0 * self.MARCA_TOPO)

    def _marca_contradiz(self, k: int) -> bool:
        if self._de is None or not self._de_conhecido:
            return False
        if self.dist - self._dist_de > self.MARCA_TOPO:
            return False
        de_no, de_ramo = self._de
        ponta = (self.nos.index(de_no), de_ramo)
        t = self.trechos[k]
        return ponta not in (t.de, t.para)

    def _trecho_da_marca(self, leitura):
        """(trecho, sentido, s) se a leitura e de uma marca de trecho conhecido."""
        for k, t in enumerate(self.trechos):
            for lei, s in t.marcas:
                if lei == leitura:
                    return k, +1, s
                if lei[::-1] == leitura and lei != leitura:
                    return k, -1, s
        return None

    def superior(self, crossing, lados, crossing_distance):
        """Cada quadro NOVO da superior (faixa atravessada)."""
        if self.dist < self._ignora_ate:
            crossing = False
        j = self.rastreador.quadro(SUP, self.dist, self.rumo, crossing, lados, crossing_distance)
        if j is not None:
            self._nova_previsao(j)

    def _nova_previsao(self, j):
        """Juncao confirmada pelo rastreador, ainda a frente: vira Previsao (a
        inferior confirma ou, se nao vir, ela mesma vira a passagem)."""
        falta = j.s - self.dist
        if falta <= ObservaJuncao.FIM:
            return
        pv = Previsao(j.s, self.x + falta * math.cos(self.rumo),
                      self.y + falta * math.sin(self.rumo), self.rumo, j.lados)
        self._previsoes.append(pv)
        if (j.lados == ESQ | DIR and self._acao_vale() is None
                and not self.marca_perto.perto(self.dist)):
            n = self._proximo_no(raio=falta + self.MESMO_NO)
            if n is None:
                # T ou X novo com os dois lados: decide ja (o ramo existe)
                self._acao = (DIREITA, j.s + self.SEGURA)

    def deteccao(self, crossing, lados, crossing_distance, valida, confianca, inclinacao):
        if self.dist < self._ignora_ate:
            # girando no centro da juncao: a inferior varre os outros ramos
            crossing = False
        j = self.rastreador.quadro(INF, self.dist, self.rumo, crossing, lados, crossing_distance)
        if j is not None:
            self._nova_previsao(j)
        for pv in self._previsoes:
            falta = pv.s - self.dist
            if ObservaJuncao.JANELA_FRENTE[1] <= falta <= ObservaJuncao.JANELA_FRENTE[0]:
                desvio = _wrap(self.rumo - inclinacao - pv.rumo)
                linha = (valida and confianca >= ObservaJuncao.CONF_LINHA
                         and abs(desvio) <= ObservaJuncao.MAX_INCLINA)
                pv.votos[1 if linha else 0] += 1
        antes = self.obs.ativa
        p = self.obs.quadro(self.dist, self.x, self.y, self.rumo, crossing, lados,
                            crossing_distance, valida, confianca, inclinacao)
        if self.obs.ativa and not antes and self._acao_vale() is None:
            self._decide_na_faixa(crossing_distance)
        if p is not None:
            if p.tipo != 'espuria':
                for pv in self._previsoes:
                    if abs(pv.s - p.dist) <= 0.10:
                        pv.usada = True
            self._passou(p)
        self._resolve_previsoes()

    def _resolve_previsoes(self):
        """Juncao que a superior viu e a inferior nao (ou viu como sombra)."""
        for pv in self._previsoes:
            if pv.usada:
                continue
            falta = pv.s - self.dist
            if falta >= ObservaJuncao.FIM:
                continue
            if (falta > -0.10 and self.obs.ativa
                    and abs(self.obs.centro_dist() - pv.s) <= ObservaJuncao.ESPALHA):
                continue               # a inferior ainda esta nela: espera ela fechar
            pv.usada = True
            frente = pv.votos[1] > pv.votos[0]
            if pv.lados == ESQ | DIR:
                tipo = 'X' if frente else 'T_perna'
            else:
                tipo = 'T_barra' if frente else 'quina'
            self._log('frente', 'juncao vista so pela camera de cima (%s) a %.2f m'
                      % (tipo, pv.s))
            self._passou(Passagem(tipo, pv.lados, frente, pv.x, pv.y, pv.rumo, pv.s))
        self._previsoes = [pv for pv in self._previsoes if not pv.usada]

    # ------------------------------------------------------------------ decisao
    def _acao_vale(self) -> str | None:
        """A acao decidida para a juncao em curso, se ainda nao passou dela."""
        if self._acao is not None and self.dist > self._acao[1]:
            self._acao = None
        return None if self._acao is None else self._acao[0]

    @property
    def politica(self) -> str:
        if self.marca_perto.perto(self.dist):
            return RETO
        acao = self._acao_vale()
        if acao is None and self._saida is None:
            n = self._proximo_no()
            if n is not None:
                acao = self._plano_em(n, self.rumo)
        if acao is None:
            return RETO
        if acao != RETO and any(self.SEGURA_FRENTE < pv.s - self.dist < self.ARMA
                                for pv in self._previsoes):
            # a superior ve a juncao ainda longe: so pede o giro quando a
            # inferior estiver chegando nela (a faixa que a inferior ve
            # antes disto e de outra coisa)
            return RETO
        return acao

    def _proximo_no(self, raio=None) -> No | None:
        """Juncao conhecida logo a frente: a do fim do trecho, ou uma perto no rumo."""
        raio = self.ARMA if raio is None else raio
        if self._destino is not None:
            n = self._destino
            return n if math.hypot(n.x - self.x, n.y - self.y) < raio else None
        for n in self.nos:
            dx, dy = n.x - self.x, n.y - self.y
            d = math.hypot(dx, dy)
            if (0.05 < d < raio
                    and abs(_wrap(math.atan2(dy, dx) - self.rumo)) < math.radians(30)
                    and self._ramo_aberto_para(n, self.rumo) is not None):
                return n
        return None

    def _ramo_aberto_para(self, n: No, rumo_chegada: float) -> int | None:
        i = n.ramo_em(_wrap(rumo_chegada + math.pi), self.TOL_RAMO)
        if i is not None and n.ramos[i].trecho is None:
            return i
        return None

    def _decide_na_faixa(self, crossing_distance):
        """1o quadro com faixa: decide ja (o seguidor vira no quadro seguinte)."""
        if self.marca_perto.perto(self.dist):
            return             # a faixa e a marca: nada a decidir
        lados = self.obs.lados_ate_agora()
        n = self._proximo_no(raio=crossing_distance + self.MESMO_NO)
        if n is not None and not self._chega_em(n, self.dist + crossing_distance):
            n = None               # faixa antes do fim do trecho: quina ou sombra, nao e `n`
        if n is not None:
            acao = self._plano_em(n, self.rumo)
        elif lados == ESQ | DIR:
            acao = DIREITA         # juncao nova com os dois lados: ramo que com certeza existe
        else:
            # Um lado: T pela barra ou quina -- o seguidor resolve, e reto e o
            # que ele ja faz sem acao. Guardar o reto aqui segurava 0,3 m
            # depois da faixa: robo real 09/10 15:29 e 15:32, a quina 0,45 m
            # antes da J2 (fim do desvio) travou o reto, a faixa da J2 chegou
            # com ele valendo e o robo atravessou a barra do T e saiu da pista.
            acao = None
        if acao is not None:
            self._acao = (acao, self.dist + crossing_distance + self.SEGURA)

    def _chega_em(self, n: No, s_faixa: float) -> bool:
        """A faixa em s_faixa (odometria) pode ser `n`? No fim de um trecho
        conhecido, so perto do comprimento andado dele (mesma folga de _passou)."""
        if n is not self._destino or self._de is None:
            return True
        de_no, de_ramo = self._de
        t = self.trechos[de_no.ramos[de_ramo].trecho]
        L = t.odom if t.odom > 0.0 else t.comprimento
        return s_faixa - self._dist_de >= L - max(0.25, 0.05 * L)

    def _plano_em(self, n: No, rumo_chegada: float) -> str | None:
        """Acao em `n` chegando com `rumo_chegada`: ramo aberto ou caminho ate um."""
        chegada = _wrap(rumo_chegada + math.pi)
        abertos = [i for i in n.abertos()
                   if abs(_wrap(n.ramos[i].rumo - chegada)) > math.radians(45)]
        if abertos:
            # prefere direita, depois reto, depois esquerda (ordem fixa)
            ordem = {DIREITA: 0, RETO: 1, ESQUERDA: 2}
            i = min(abertos, key=lambda k: ordem[acao_para(rumo_chegada, n.ramos[k].rumo)])
            return acao_para(rumo_chegada, n.ramos[i].rumo)
        i = self._caminho_ate_aberto(n, chegada)
        if i is None:
            return None
        return acao_para(rumo_chegada, n.ramos[i].rumo)

    def _outra_ponta(self, r: Ramo) -> int:
        t = self.trechos[r.trecho]
        return t.para[0] if r.ponta == 0 else t.de[0]

    def _caminho_ate_aberto(self, origem: No, chegada: float) -> int | None:
        """Ramo de `origem` que leva (menor caminho) a uma juncao com ramo aberto."""
        fila = []
        cont = 0
        for i, r in enumerate(origem.ramos):
            if r.trecho is None or abs(_wrap(r.rumo - chegada)) < math.radians(45):
                continue           # sem meia-volta: o seguidor nao volta pelo mesmo ramo
            heapq.heappush(fila, (self.trechos[r.trecho].comprimento, cont,
                                  self._outra_ponta(r), i))
            cont += 1
        visto = set()
        while fila:
            custo, _, k, primeiro = heapq.heappop(fila)
            if k in visto:
                continue
            visto.add(k)
            if self.nos[k].abertos():
                return primeiro
            for r in self.nos[k].ramos:
                if r.trecho is not None and self._outra_ponta(r) not in visto:
                    heapq.heappush(fila, (custo + self.trechos[r.trecho].comprimento, cont,
                                          self._outra_ponta(r), primeiro))
                    cont += 1
        return None

    # ------------------------------------------------------------------ juncao
    def _identifica(self, p: Passagem) -> No | None:
        if self._destino is not None:
            return self._destino
        melhor, dmin = None, self.MESMO_NO
        for n in self.nos:
            d = math.hypot(n.x - p.x, n.y - p.y)
            if d < dmin and self._ramo_aberto_para(n, p.rumo) is not None:
                melhor, dmin = n, d
        if melhor is not None:
            return melhor
        chegada = _wrap(p.rumo + math.pi)
        for n in self.nos:
            d = math.hypot(n.x - p.x, n.y - p.y)
            if d < self.MESMO_LUGAR and n.ramo_em(chegada, self.TOL_RAMO) is not None:
                return n
        return None

    def _passou(self, p: Passagem):
        if p.tipo == 'espuria':
            self._log('quina', 'faixa que andava junto com o robo (reflexo?) ignorada')
            if self._acao is not None and self._acao[0] == RETO:
                self._acao = None
            return
        if p.tipo == 'quina':
            self._log('quina', 'quina (%s) ignorada' % ('esquerda' if p.lados & ESQ else 'direita'))
            if self._acao is not None and self._acao[0] == RETO:
                self._acao = None
            return
        n = self._identifica(p)
        if n is not None and n is self._destino and self._de is not None:
            # trecho ja conhecido: a juncao do fim tem de aparecer depois de
            # andar o comprimento dele (a pose pode estar ruim; a distancia
            # andada no trecho nao depende do rumo)
            # Pelo comprimento ANDADO na 1a vez: nas voltas reais de 05 e 08/10
            # as chegadas certas ficaram a +-0,15 m dele; a fita verde 0,49 m
            # antes da J5 passava na folga velha (0,5 m) e roubava a juncao.
            de_no, de_ramo = self._de
            t = self.trechos[de_no.ramos[de_ramo].trecho]
            L = t.odom if t.odom > 0.0 else t.comprimento
            andado = p.dist - self._dist_de
            folga = max(0.25, 0.05 * L)
            if andado > L + folga:
                # ja passou do fim sem ver a juncao: insistir nela faria
                # ignorar todas as seguintes; segue sem trecho conhecido
                self._log('x', 'passou de %s sem ver (%.2f m andados num trecho de %.2f m)'
                          % (n.nome, andado, L))
                self._de = None
                self._destino = None
                self._pts = []
                self._marcas = []
                n = self._identifica(p)
            elif andado < L - folga:
                self._log('x', '%s vista com %.2f m andados num trecho de %.2f m ate %s: ignorada'
                          % (p.tipo, andado, L, n.nome))
                return
        chegada = _wrap(p.rumo + math.pi)
        giro = 0.0
        nova = n is None
        self._reconhecida = None if nova else n
        if n is None:
            n = No('J%d' % (len(self.nos) + 1), p.x, p.y, 'T')
            self.nos.append(n)
            i_chegada = n.junta(chegada)
            self._log('no', '%s nova (%s) em (%.2f, %.2f)' % (n.nome, p.tipo, p.x, p.y))
        else:
            n.visitas += 1
            i_chegada = n.ramo_em(chegada, self.TOL_RAMO)
            if i_chegada is None:
                i_chegada = n.junta(chegada)
            else:
                giro = _wrap(n.ramos[i_chegada].rumo - chegada)
            erro = math.hypot(n.x - p.x, n.y - p.y)
            # ancora: o centro visto vira o centro conhecido, o rumo de
            # chegada vira o do ramo conhecido
            self._ancora(self.x + n.x - p.x, self.y + n.y - p.y, self.rumo + giro)
            self._log('no', '%s reconhecida (%s): pose corrigida %.2f m, %+.0f graus'
                      % (n.nome, p.tipo, erro, math.degrees(giro)))
        vistos = [_wrap(rumo + giro) for rumo in p.ramos()]
        if n.visitas > 1:
            n.confere_ramos(_wrap(chegada + giro), vistos)
        for rumo in vistos:
            i = n.ramo_em(rumo)
            if i is None:
                n.junta(rumo)
        n.tipo = 'X' if sum(not r.descartado for r in n.ramos) >= 4 else 'T'
        if len(n.abertos()) >= 2:
            self._divide_trecho(n, i_chegada)
        if n.ramos[i_chegada].trecho is not None and self._de is not None:
            self._fecha_na_perdida(n, i_chegada)
        self._fecha_trecho(n, i_chegada, p.dist)
        self._saida = (n, p.dist)
        self._centro_saida = p.dist
        self._ignora_ate = p.dist + self.SAIDA
        acao = self._acao[0] if self._acao else RETO
        self._log('x', '%s (%s): %s' % (n.nome, p.tipo, acao))

    def _fecha_trecho(self, n: No, i_chegada: int, dist_chegada: float = 0.0):
        if self._de is not None and n.ramos[i_chegada].trecho is None:
            de_no, de_ramo = self._de
            if de_no.ramos[de_ramo].trecho is None:
                marcas = [(lei, max(0.0, dm - self._dist_de)) for lei, dm in self._marcas]
                self._novo_trecho(de_no, de_ramo, n, i_chegada, self._pts[1:], marcas,
                                  max(0.0, dist_chegada - self._dist_de))
        self._de = None
        self._destino = None
        self._pts = []
        self._marcas = []
        self._confere_completo()

    def _novo_trecho(self, de_no, de_ramo, n, i_chegada, meio, marcas, odom, extra=''):
        k = len(self.trechos)
        pts = [(de_no.x, de_no.y)] + meio + [(n.x, n.y)]
        self.trechos.append(TrechoVisto((self.nos.index(de_no), de_ramo),
                                        (self.nos.index(n), i_chegada), pts, marcas, odom))
        de_no.ramos[de_ramo].trecho, de_no.ramos[de_ramo].ponta = k, 0
        n.ramos[i_chegada].trecho, n.ramos[i_chegada].ponta = k, 1
        self._log('trecho', 'trecho %d: %s -> %s (%.2f m, %d marca(s))%s'
                  % (k + 1, de_no.nome, n.nome, self.trechos[k].comprimento, len(marcas), extra))

    def _divide_trecho(self, n: No, i_chegada: int):
        """Juncao nova em cima de um trecho gravado: divide o trecho nela."""
        melhor = None
        for k, t in enumerate(self.trechos):
            ac = 0.0
            for j, (a, b) in enumerate(zip(t.pts, t.pts[1:])):
                vx, vy = b[0] - a[0], b[1] - a[1]
                L2 = vx * vx + vy * vy
                if L2 < 1e-9:
                    continue
                u = max(0.0, min(1.0, ((n.x - a[0]) * vx + (n.y - a[1]) * vy) / L2))
                px, py = a[0] + u * vx, a[1] + u * vy
                d = math.hypot(n.x - px, n.y - py)
                if (t.de[0] != self.nos.index(n) and t.para[0] != self.nos.index(n)
                        and (melhor is None or d < melhor[0])):
                    melhor = (d, k, j, ac + u * math.sqrt(L2))
                ac += math.sqrt(L2)
        if melhor is None or melhor[0] > self.DIVIDE_DIST:
            return
        d, k, j, s = melhor
        t = self.trechos[k]
        L = t.comprimento
        if s < self.DIVIDE_PONTA or s > L - self.DIVIDE_PONTA:
            return
        # os dois lados do trecho (direcao do desenho 0,15 m antes e depois:
        # ele pode virar na juncao) tem de ser ramos abertos dela
        (xa, ya), (xb, yb) = _ponto_em(t.pts, s - TOCO), _ponto_em(t.pts, s + TOCO)
        i_de = n.ramo_em(math.atan2(ya - n.y, xa - n.x), self.TOL_RAMO)
        i_para = n.ramo_em(math.atan2(yb - n.y, xb - n.x), self.TOL_RAMO)
        if (i_de is None or i_para is None or i_de == i_para
                or i_chegada in (i_de, i_para)
                or n.ramos[i_de].trecho is not None or n.ramos[i_para].trecho is not None):
            return
        f = s / L
        total = t.odom if t.odom > 0.0 else L
        s_odom = f * total
        k_n = self.nos.index(n)
        para = t.para
        a_nome, b_nome = self.nos[t.de[0]].nome, self.nos[para[0]].nome
        pts2 = [(n.x, n.y)] + t.pts[j + 1:]
        marcas2 = [(lei, sm - s_odom) for lei, sm in t.marcas if sm > s_odom]
        t.pts = t.pts[:j + 1] + [(n.x, n.y)]
        t.marcas = [(lei, sm) for lei, sm in t.marcas if sm <= s_odom]
        t.para = (k_n, i_de)
        t.odom = s_odom if t.odom > 0.0 else 0.0
        n.ramos[i_de].trecho, n.ramos[i_de].ponta = k, 1
        k2 = len(self.trechos)
        self.trechos.append(TrechoVisto((k_n, i_para), para, pts2, marcas2,
                                        total - s_odom if t.odom > 0.0 else 0.0))
        n.ramos[i_para].trecho, n.ramos[i_para].ponta = k2, 0
        self.nos[para[0]].ramos[para[1]].trecho = k2
        self._log('trecho', '%s fica no meio do trecho %d (%s -> %s, a %.2f m de %s): '
                  'dividido em %s -> %s e %s -> %s'
                  % (n.nome, k + 1, a_nome, b_nome, s, a_nome,
                     a_nome, n.nome, n.nome, b_nome))

    def _fecha_na_perdida(self, n: No, i_chegada: int):
        """Chegou a `n` por um trecho ja conhecido sem ter passado pela outra
        ponta dele: passou por ela sem ver (robo real 08/10: T vista so de
        um lado, no fim do desvio). O trecho em curso acaba nela."""
        de_no, de_ramo = self._de
        if de_no.ramos[de_ramo].trecho is not None or len(self._pts) < 4:
            return
        m = self.nos[self._outra_ponta(n.ramos[i_chegada])]
        ac = [0.0]
        for a, b in zip(self._pts, self._pts[1:]):
            ac.append(ac[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        # longe da saida: o desvio pode voltar para a propria juncao de onde saiu
        longe = [k for k in range(3, len(self._pts)) if ac[k] > 0.30]
        if not longe:
            return
        j = min(longe, key=lambda k: math.hypot(self._pts[k][0] - m.x, self._pts[k][1] - m.y))
        if math.hypot(self._pts[j][0] - m.x, self._pts[j][1] - m.y) > 0.35:
            return
        (ax, ay), (bx, by) = self._pts[j - 3], self._pts[j]
        chegada = _wrap(math.atan2(by - ay, bx - ax) + math.pi)
        i_m = m.ramo_em(chegada, self.TOL_RAMO)
        if i_m is None:
            i_m = m.junta(chegada)
        if m.ramos[i_m].trecho is not None or (m is de_no and i_m == de_ramo):
            return
        m.visitas += 1
        meio = self._pts[1:j]
        L = ac[j]
        marcas = [(lei, dm - self._dist_de) for lei, dm in self._marcas
                  if dm - self._dist_de <= L]
        self._novo_trecho(de_no, de_ramo, m, i_m, meio, marcas, L,
                          ' -- %s passou sem ser vista' % m.nome)

    def _confere_completo(self):
        completo = bool(self.trechos) and all(not m.abertos() for m in self.nos)
        if completo and not self.completo:
            self._log('fim', 'todos os ramos percorridos: %d juncoes, %d trechos'
                      % (len(self.nos), len(self.trechos)))
        self.completo = completo

    def _sai_por(self, n: No):
        i = n.ramo_em(self.rumo, self.TOL_RAMO)
        if i is None:
            i = n.junta(self.rumo)
            self._log('no', '%s: ramo novo pela saida' % n.nome)
        r = n.ramos[i]
        self._de = (n, i)
        self._de_conhecido = n is self._reconhecida
        self._destino = self.nos[self._outra_ponta(r)] if r.trecho is not None else None
        self._dist_de = self._centro_saida
        self._pts = [(n.x, n.y), (self.x, self.y)]
        self._marcas = []
        self._confere_completo()

    # ------------------------------------------------------------------
    def resumo(self) -> str:
        linhas = []
        for n in self.nos:
            ramos = ', '.join('%+.0f%s' % (math.degrees(r.rumo), '' if r.trecho is not None else '?')
                              for r in n.ramos)
            linhas.append('%s %s (%.2f, %.2f) ramos [%s]' % (n.nome, n.tipo, n.x, n.y, ramos))
        for k, t in enumerate(self.trechos):
            linhas.append('trecho %d: %s -> %s %.2f m marcas %s' % (
                k + 1, self.nos[t.de[0]].nome, self.nos[t.para[0]].nome, t.comprimento,
                [m[0] for m in t.marcas]))
        return '\n'.join(linhas)

    # ------------------------------------------------------------------
    # AUTOCORRECAO DO DESENHO. O rumo de cada ramo foi medido pelo rumo do
    # robo ao passar na juncao; chegando virado (curva antes dela, giro do
    # ancoramento) a juncao inteira sai torta (robo real 09/10 17:15: J1
    # girada 14 graus, t1 e t6 tortos junto dela). Cada saida passa a ser a
    # direcao do proprio trecho gravado a SAIDA_DIST da juncao e, como as
    # juncoes sao em angulo reto, as saidas de cada juncao se alinham num
    # esquadro comum quando ficam a ate ESQUADRO_MAX dele.
    SAIDA_DIST = (0.20, 0.40)
    ESQUADRO_MAX = math.radians(25)

    def _saidas_corrigidas(self) -> dict:
        medidas = {}                      # (no, ramo) -> rumo
        for k, t in enumerate(self.trechos):
            L = t.comprimento
            for ponta, (no_i, ramo_i) in ((0, t.de), (1, t.para)):
                n = self.nos[no_i]
                pts = t.pts if ponta == 0 else list(reversed(t.pts))
                angs = []
                for dd in self.SAIDA_DIST:
                    if dd < 0.6 * L:
                        q = _ponto_em(pts, dd)
                        if math.hypot(q[0] - n.x, q[1] - n.y) > 0.1:
                            angs.append(math.atan2(q[1] - n.y, q[0] - n.x))
                med = n.ramos[ramo_i].rumo
                if angs:
                    a = _media_angular(angs, 2 * math.pi)
                    if abs(_wrap(a - med)) < math.radians(40):
                        med = a
                medidas[(no_i, ramo_i)] = med
        saidas = dict(medidas)
        for i, n in enumerate(self.nos):
            meus = [(key, r) for key, r in medidas.items() if key[0] == i]
            if len(meus) < 2:
                continue
            q = _media_angular([r for _, r in meus], math.pi / 2)   # esquadro
            for key, r in meus:
                k90 = round(_wrap(r - q) / (math.pi / 2))
                alvo = _wrap(q + k90 * math.pi / 2)
                if abs(_wrap(r - alvo)) <= self.ESQUADRO_MAX:
                    saidas[key] = alvo
        return saidas

    POSICAO_MAX = 0.10   # m: a juncao anda no maximo isto ate as retas dos trechos
    EIXO_MAX = math.radians(15)

    def no_mapa(self, x: float, y: float, rumo: float) -> tuple:
        """Pose do explorador no frame do mapa exportado (depois de para_mapa)."""
        g = getattr(self, 'giro_mapa', 0.0)
        c, s = math.cos(g), math.sin(g)
        return c * x - s * y, s * x + c * y, _wrap(rumo + g)

    def _nos_corrigidos(self, saidas: dict) -> dict:
        """Centro de cada juncao: o ponto mais perto das retas dos seus trechos
        (direcao corrigida, passando pelo caminho gravado a 0,15-0,45 m dela).
        17:15: a J1 ficou 4 cm ao lado da t1 e o desenho fazia um dente."""
        pos = {i: (n.x, n.y) for i, n in enumerate(self.nos)}
        retas = {i: [] for i in range(len(self.nos))}
        for t in self.trechos:
            for ponta, (no_i, ramo_i) in ((0, t.de), (1, t.para)):
                n = self.nos[no_i]
                pts = t.pts if ponta == 0 else list(reversed(t.pts))
                perto = []
                ac = 0.0
                for q0, q1 in zip(pts, pts[1:]):
                    ac += math.hypot(q1[0] - q0[0], q1[1] - q0[1])
                    if 0.15 <= ac <= 0.45:
                        perto.append(q1)
                if len(perto) >= 3 and t.comprimento > 0.6:
                    px = sum(q[0] for q in perto) / len(perto)
                    py = sum(q[1] for q in perto) / len(perto)
                    retas[no_i].append((px, py, saidas[(no_i, ramo_i)]))
        for i, rs in retas.items():
            if len(rs) < 2:
                continue
            # minimos quadrados: sum (I - u u^T) x = sum (I - u u^T) p
            a11 = a12 = a22 = b1 = b2 = 0.0
            for px, py, r in rs:
                ux, uy = math.cos(r), math.sin(r)
                m11, m12, m22 = 1 - ux * ux, -ux * uy, 1 - uy * uy
                a11 += m11; a12 += m12; a22 += m22
                b1 += m11 * px + m12 * py
                b2 += m12 * px + m22 * py
            det = a11 * a22 - a12 * a12
            if det < 0.1:                 # retas quase paralelas: nao decide
                continue
            x = (a22 * b1 - a12 * b2) / det
            y = (a11 * b2 - a12 * b1) / det
            n = self.nos[i]
            if math.hypot(x - n.x, y - n.y) <= self.POSICAO_MAX:
                pos[i] = (x, y)
        return pos

    def para_mapa(self, nome: str, tolerancia: float = 0.04) -> dict:
        """O grafo no formato de config/mapa_<nome>.yaml (rotas.Mapa)."""
        saidas = self._saidas_corrigidas()
        pos = self._nos_corrigidos(saidas)
        # Gira o mapa inteiro para o esquadro das juncoes ficar nos eixos (o
        # mapa nasce no rumo da largada: 09/10 16:53 saiu torto na tela).
        # Juncao a ate EIXO_MAX do eixo vai para ele.
        g = -_media_angular(list(saidas.values()), math.pi / 2) if saidas else 0.0
        self.giro_mapa = g
        cg, sg = math.cos(g), math.sin(g)

        def gira(q):
            return (cg * q[0] - sg * q[1], sg * q[0] + cg * q[1])
        pos = {i: gira(q) for i, q in pos.items()}
        for key, r in list(saidas.items()):
            r = _wrap(r + g)
            eixo = round(r / (math.pi / 2)) * (math.pi / 2)
            saidas[key] = _wrap(eixo) if abs(_wrap(r - eixo)) <= self.EIXO_MAX else r
        cruz = {n.nome: [round(float(pos[i][0]), 3), round(float(pos[i][1]), 3)]
                for i, n in enumerate(self.nos)}
        trechos, marcas, vistas, comprimentos = {}, {}, set(), {}
        for k, t in enumerate(self.trechos):
            a, b = self.nos[t.de[0]], self.nos[t.para[0]]
            (ax, ay), (bx, by) = pos[t.de[0]], pos[t.para[0]]
            # Perto da juncao a trajetoria e a da manobra (avanco, giro):
            # o trecho sai de cada juncao pela direcao MEDIDA do ramo (o
            # navegador tira dai o angulo de cada saida) e o meio e o
            # caminho gravado.
            ra, rb = saidas[(t.de[0], t.de[1])], saidas[(t.para[0], t.para[1])]
            pa = (ax + TOCO * math.cos(ra), ay + TOCO * math.sin(ra))
            pb = (bx + TOCO * math.cos(rb), by + TOCO * math.sin(rb))
            meio = [gira(q) for q in t.pts[1:-1]
                    if math.hypot(q[0] - a.x, q[1] - a.y) > 1.5 * TOCO
                    and math.hypot(q[0] - b.x, q[1] - b.y) > 1.5 * TOCO]
            pts = ([(ax, ay)] + simplifica([pa] + meio + [pb], tolerancia) + [(bx, by)])
            nome_t = 't%d' % (k + 1)
            trechos[nome_t] = [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in pts]
            if t.odom > 0.0:
                comprimentos[nome_t] = round(float(t.odom), 2)
            for leitura, s in t.marcas:
                inversa = leitura[::-1]
                if (leitura in vistas or inversa in vistas or len(leitura) != 2 or leitura == '--'
                        or leitura in self.ambiguas):
                    continue
                vistas.update((leitura, inversa))
                marcas[nome_t] = {'s': round(float(min(s, t.comprimento)), 2), 'leitura': leitura}
                break
        return {'nome': nome,
                'descricao': 'mapeado pelo robo: %d juncoes, %d trechos' % (len(cruz), len(trechos)),
                'cruzamentos': cruz, 'trechos': trechos,
                'marca_lado_m': 0.06, 'marca_afastamento_m': 0.10,
                'marcas': marcas, 'objetivos': {},
                # comprimento ANDADO de cada trecho: o desenho corta as curvas
                # e o navegador espera a juncao pela distancia andada
                'comprimentos': comprimentos}


def _media_angular(angulos: list, periodo: float) -> float:
    k = 2.0 * math.pi / periodo
    return math.atan2(sum(math.sin(k * a) for a in angulos),
                      sum(math.cos(k * a) for a in angulos)) / k


def _ponto_em(pts: list, s: float) -> tuple:
    """Ponto a `s` m do inicio da poligonal (limitado as pontas)."""
    s = max(0.0, s)
    for a, b in zip(pts, pts[1:]):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        if s <= L and L > 1e-9:
            return a[0] + (b[0] - a[0]) * s / L, a[1] + (b[1] - a[1]) * s / L
        s -= L
    return pts[-1]


def simplifica(pts: list, tol: float) -> list:
    """Douglas-Peucker: tira os pontos a menos de `tol` da reta dos vizinhos."""
    if len(pts) < 3:
        return list(pts)
    (ax, ay), (bx, by) = pts[0], pts[-1]
    vx, vy = bx - ax, by - ay
    L = math.hypot(vx, vy)
    pior, ipior = -1.0, 0
    for i in range(1, len(pts) - 1):
        px, py = pts[i]
        if L < 1e-9:
            d = math.hypot(px - ax, py - ay)
        else:
            d = abs(vx * (py - ay) - vy * (px - ax)) / L
        if d > pior:
            pior, ipior = d, i
    if pior <= tol:
        return [pts[0], pts[-1]]
    return simplifica(pts[:ipior + 1], tol)[:-1] + simplifica(pts[ipior:], tol)
