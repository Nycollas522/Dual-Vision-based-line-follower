"""Mapa de pista com cruzamentos, planejador de rota e navegador (puro).

A pista e um GRAFO: cruzamentos em X ligados por trechos de linha. O robo
continua sendo um seguidor de linha -- "ir de A ate B" e escolher, em cada
cruzamento, seguir reto, virar a esquerda ou a direita (crossing_policy do
seguidor). Este modulo nao fala com o ROS; o scripts/navega.py liga ele
nos topicos.

Localizacao (sem valor medido fino, so eventos discretos + odometria):
  - MARCA: dois quadrados coloridos possiveis ao lado da linha, lidos pela
    camera superior como (cor a esquerda, cor a direita). Cada trecho tem
    uma; a leitura diz o trecho e o SENTIDO (ao contrario ela se inverte);
  - CRUZAMENTO: a camera inferior ve a faixa atravessada (crossing);
  - entre os dois, a distancia andada pela odometria (erro ~0,5%).

Mapa: config/mapa_bairro.yaml (formato descrito la).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import heapq
import math

RETO, ESQUERDA, DIREITA = 'reto', 'esquerda', 'direita'


def _ang(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def inverte_leitura(leitura: str) -> str:
    """'-R' (nada a esquerda, vermelho a direita) visto ao contrario: 'R-'."""
    return leitura[::-1]


@dataclass
class Trecho:
    nome: str
    pts: list
    de: str                 # cruzamento do primeiro ponto
    para: str               # cruzamento do ultimo ponto
    s_acum: list = field(default_factory=list)

    @property
    def comprimento(self) -> float:
        return self.s_acum[-1]

    def ramo(self, sentido: int) -> float:
        """Angulo do ramo no cruzamento de SAIDA (aponta para fora dele)."""
        if sentido > 0:
            return _ang(self.pts[0], self.pts[1])
        return _ang(self.pts[-1], self.pts[-2])

    def ponto(self, s: float):
        s = max(0.0, min(self.comprimento, s))
        for i in range(len(self.pts) - 1):
            if s <= self.s_acum[i + 1] or i == len(self.pts) - 2:
                a, b = self.pts[i], self.pts[i + 1]
                seg = self.s_acum[i + 1] - self.s_acum[i]
                u = 0.0 if seg <= 0 else (s - self.s_acum[i]) / seg
                return (a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]),
                        _ang(a, b))
        return (*self.pts[-1], 0.0)


@dataclass(frozen=True)
class Passo:
    """Uma decisao num cruzamento: chegando por (trecho, sentido)."""

    cruzamento: str
    acao: str
    trecho: str
    sentido: int


class Mapa:
    def __init__(self, dados: dict):
        self.nome = dados.get('nome', 'mapa')
        self.cruzamentos = {k: tuple(v) for k, v in dados['cruzamentos'].items()}
        self.trechos = {}
        comprimentos = dados.get('comprimentos') or {}
        for nome, pts in dados['trechos'].items():
            pts = [tuple(p) for p in pts]
            de = self._cruzamento_em(pts[0], nome)
            para = self._cruzamento_em(pts[-1], nome)
            s = [0.0]
            for a, b in zip(pts, pts[1:]):
                s.append(s[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
            if nome in comprimentos and s[-1] > 0:
                # mapa feito pelo robo: vale o comprimento andado (o desenho
                # corta as curvas); s ao longo do trecho fica em metros andados
                f = float(comprimentos[nome]) / s[-1]
                s = [v * f for v in s]
            self.trechos[nome] = Trecho(nome, pts, de, para, s)
        self.marca_lado = float(dados.get('marca_lado_m', 0.06))
        self.marca_afastamento = float(dados.get('marca_afastamento_m', 0.10))
        self.marcas = {}           # leitura -> (trecho, sentido, s); sentido 0 = simetrica
        self.marcas_por_trecho = {}
        for trecho, m in dados.get('marcas', {}).items():
            leitura = str(m['leitura'])
            if len(leitura) != 2 or leitura == '--':
                raise ValueError(f'marca de {trecho}: leitura "{leitura}" invalida')
            s = float(m['s'])
            self.marcas_por_trecho[trecho] = (leitura, s)
            if leitura == inverte_leitura(leitura):
                # "RR": a mesma leitura nos dois sentidos -- diz o trecho, e o
                # sentido sai do rumo do robo (sentido 0 aqui)
                pares = ((leitura, 0),)
            else:
                pares = ((leitura, +1), (inverte_leitura(leitura), -1))
            for lei, sentido in pares:
                if lei in self.marcas:
                    raise ValueError(f'leitura "{lei}" repetida no mapa')
                self.marcas[lei] = (trecho, sentido, s)
        self.objetivos = {k: (v['trecho'], float(v['s']))
                          for k, v in dados.get('objetivos', {}).items()}
        self.largada = tuple(dados.get('largada', (0.0, 0.0, 0.0)))

    @classmethod
    def de_arquivo(cls, caminho: str) -> 'Mapa':
        import yaml
        with open(caminho) as fh:
            return cls(yaml.safe_load(fh))

    def _cruzamento_em(self, p, trecho):
        for nome, c in self.cruzamentos.items():
            if math.hypot(p[0] - c[0], p[1] - c[1]) < 1e-3:
                return nome
        raise ValueError(f'trecho {trecho}: ponta {p} nao e um cruzamento')

    # ------------------------------------------------------------------
    def fim(self, trecho: str, sentido: int) -> str:
        t = self.trechos[trecho]
        return t.para if sentido > 0 else t.de

    def mais_perto(self, x: float, y: float):
        """(trecho, s, distancia) do ponto da linha mais perto de (x, y); s em
        metros do inicio do trecho, na mesma escala de s_acum (o andado)."""
        melhor = (None, 0.0, math.inf)
        for nome, t in self.trechos.items():
            for i in range(len(t.pts) - 1):
                (ax, ay), (bx, by) = t.pts[i], t.pts[i + 1]
                vx, vy = bx - ax, by - ay
                L2 = vx * vx + vy * vy
                u = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / L2))
                d = math.hypot(x - ax - u * vx, y - ay - u * vy)
                if d < melhor[2]:
                    s = t.s_acum[i] + u * (t.s_acum[i + 1] - t.s_acum[i])
                    melhor = (nome, s, d)
        return melhor

    def onde(self, x: float, y: float, rumo: float, dist_max: float = 0.30,
             rumo_max: float = math.radians(60.0)):
        """(trecho, sentido, s) de uma pose do mapa (2D Pose Estimate no RViz),
        ou None se ela nao esta em cima de um trecho, no rumo dele."""
        trecho, s, d = self.mais_perto(x, y)
        if trecho is None or d > dist_max:
            return None
        ang = self.trechos[trecho].ponto(s)[2]
        for sentido, a in ((+1, ang), (-1, ang + math.pi)):
            if abs(_wrap(rumo - a)) <= rumo_max:
                return trecho, sentido, s
        return None

    def longe_das_juncoes(self, trecho: str, s: float, m: float = 0.30) -> float:
        """s puxado para `m` m (ou o meio do trecho) longe das pontas: parado
        em cima de uma juncao, a inferior nao a ve na saida (robo real 08/10:
        clique a 0,04 m da J5, ela passou sem ser vista e o giro pedido nela
        caiu na J6)."""
        L = self.trechos[trecho].comprimento
        m = min(m, L / 2)
        return min(max(s, m), L - m)

    def progresso(self, trecho: str, sentido: int, s: float) -> float:
        """s (do inicio do trecho) -> distancia desde o cruzamento de saida."""
        t = self.trechos[trecho]
        return s if sentido > 0 else t.comprimento - s

    def saidas(self, trecho: str, sentido: int):
        """[(acao, trecho', sentido')] ao chegar no fim de (trecho, sentido)."""
        t = self.trechos[trecho]
        j = self.fim(trecho, sentido)
        rumo = _wrap(t.ramo(-sentido) + math.pi)   # direcao de quem chega
        out = []
        for nome, u in self.trechos.items():
            for sen in (+1, -1):
                if (u.de if sen > 0 else u.para) != j:
                    continue
                if nome == trecho and sen == -sentido:
                    continue                          # meia-volta
                giro = _wrap(u.ramo(sen) - rumo)
                if abs(giro) < math.radians(45):
                    acao = RETO
                elif abs(giro) > math.radians(135):
                    continue
                else:
                    acao = ESQUERDA if giro > 0 else DIREITA
                out.append((acao, nome, sen))
        return out

    def reto_depois(self, trecho: str, sentido: int):
        for acao, nome, sen in self.saidas(trecho, sentido):
            if acao == RETO:
                return nome, sen
        return None

    def planeja(self, trecho: str, sentido: int, prog: float, objetivo: str):
        """Menor caminho ate o objetivo, andando so para a frente.

        Devolve (passos, distancia): passos = [Passo, ...], uma decisao por
        cruzamento ate o trecho do objetivo. None se nao ha caminho.
        """
        alvo_trecho, alvo_s = self.objetivos[objetivo]
        L0 = self.trechos[trecho].comprimento
        if trecho == alvo_trecho:
            p_alvo = self.progresso(trecho, sentido, alvo_s)
            if p_alvo >= prog:
                return [], p_alvo - prog
        fila = [(L0 - prog, 0, trecho, sentido, ())]
        visto = set()
        cont = 1
        while fila:
            custo, _, tr, sen, passos = heapq.heappop(fila)
            if tr == '__fim__':
                return list(passos), custo
            if (tr, sen) in visto:
                continue
            visto.add((tr, sen))
            for acao, nt, ns in self.saidas(tr, sen):
                novo = passos + (Passo(self.fim(tr, sen), acao, nt, ns),)
                if nt == alvo_trecho:
                    total = custo + self.progresso(nt, ns, alvo_s)
                    heapq.heappush(fila, (total, cont, '__fim__', 0, novo))
                    cont += 1
                if (nt, ns) not in visto:
                    heapq.heappush(fila, (custo + self.trechos[nt].comprimento,
                                          cont, nt, ns, novo))
                    cont += 1
        return None


# ----------------------------------------------------------------------
@dataclass
class Evento:
    tipo: str
    texto: str


class Navegador:
    """Onde estou (trecho, sentido, progresso) e o que fazer no proximo X.

    Entradas: marca lida (ja confirmada), cruzamento visto (odometria do
    centro dele) e a odometria a cada ciclo. Saidas: politica do proximo
    cruzamento (reto/esquerda/direita) e 'chegou'.
    """

    TOL_CRUZ = 0.6     # m: o X tem de aparecer perto de onde o mapa diz
    TOL_MARCA = 0.8    # m: marca esperada perto de onde o mapa diz
    SEM_X = 0.35       # m: passou do X sem ver -> foi reto (o seguidor so vira vendo)
    # A decisao de um X vale ate o centro do robo passar SEGURA_M dele. O
    # navegador ve o X no 1o quadro com a faixa atravessada; o seguidor so
    # vira num quadro com confianca boa, as vezes uns quadros depois -- se
    # a politica ja tivesse mudado para a do proximo X, ele seguia reto
    # (Gazebo, 02/10). No giro a odometria nao anda: segura o giro todo.
    SEGURA_M = 0.35
    # "reto" nao precisa ser segurado: com o centro do robo no centro do X a
    # inferior (~0,19 m a frente) ja passou da faixa. Segurado, ele roubava
    # o giro do X seguinte (robo real 09/10: J6 e J5 a 0,48 m; a faixa da J5
    # passou pela inferior com "reto" ainda segurado e o robo foi pela J4).
    SEGURA_RETO_M = 0.05
    # X visto a menos disto do anterior e o mesmo X (antes 0,5 -- maior que
    # o trecho J5-J6 de 0,48 m, e a J5 vista pela inferior era descartada)
    MESMO_X_M = 0.30
    JANELA = 0.50      # m antes do centro da juncao: so ai o giro e pedido
    # Com o rumo do robo no mapa (self.rumo, de quem chama), uma marca so
    # vale com o robo no sentido do trecho dela: fita verde no chao e marcas
    # de outros trechos vistas ao lado da linha relocalizavam o robo longe
    # (robo real, 08/10: "RG" na reta do meio virava o desvio). O mesmo
    # limite do mapeador.
    MARCA_RUMO = math.radians(60)
    # SAIDA PELA POSICAO (26/10/2026). Com a posicao do robo no mapa
    # (self.pos, de quem chama), a saida de um X e conferida pelo ponto em
    # que o robo esta depois de andar SAIDA_M seguindo a linha, contra o
    # ponto de cada ramo do X a mesma distancia (a 90 graus eles ficam a
    # ~0,4 m um do outro). O rumo instantaneo enganava: mesa, pista labt,
    # giro errado na J4 -- o robo voltou para o ramo de onde veio fazendo
    # curva, e no instante da conferencia o rumo estava a 46 graus do ramo
    # pensado (aceito). Troca o ramo se outro estiver SAIDA_MARGEM mais
    # perto e a menos de SAIDA_PERTO.
    SAIDA_MARGEM = 0.10
    SAIDA_PERTO = 0.25
    # ANDANDO AO CONTRARIO (26/10/2026): seguindo a linha com o rumo a mais
    # de CONTRA do trecho por CONTRA_M, o robo esta no mesmo trecho no
    # sentido oposto (mesa, pista labt: partida num destino em curva,
    # SAFE_STOP, a busca devolveu o robo virado 160 graus; o navegador
    # seguiu contando o trecho para a frente e virou na juncao errada).
    CONTRA = math.radians(150)
    CONTRA_M = 0.10
    # O rumo tem de estar contra o trecho em toda esta janela em volta do
    # progresso: numa volta em U (desvio J1-J2 da labt) um progresso alguns
    # cm errado poe a tangente do mapa 180 graus fora com o robo certo
    # (mesa, mapa montado: inverteu a toa e o robo se perdeu na J2).
    CONTRA_JANELA = 0.40
    # SAIDA_M depois do centro de um X o rumo diz por qual ramo o robo saiu:
    # vale se o ramo pensado estiver a mais de SAIDA_ERRADA e outro a menos
    # de SAIDA_CERTA (robo real, 08/10: perdeu o ramo da direita no giro, a
    # busca o trouxe de volta pelo mesmo trecho e o navegador achou que foi
    # reto). O rumo de cada ramo e o do trecho a SAIDA_M do centro (curva logo
    # depois do X).
    SAIDA_M = 0.30
    SAIDA_ERRADA = math.radians(60)
    SAIDA_CERTA = math.radians(40)

    def __init__(self, mapa: Mapa, objetivo: str | None = None):
        self.mapa = mapa
        self.objetivo = objetivo
        self.local = None          # (trecho, sentido)
        self._ref = (0.0, 0.0)     # (odometria, progresso) na ultima ancora
        self.passos: list[Passo] = []
        self.chegou = False
        self.eventos: list[Evento] = []
        self._ult_x = -math.inf
        self.dist = 0.0
        self._segura = (None, -math.inf)   # (acao, ate a odometria)
        # lados da faixa atravessada no quadro atual da inferior (0 = nenhuma);
        # quem chama atualiza a cada quadro
        self.lados_faixa = 0
        # rumo do robo no mapa (rad); None = sem referencia ainda
        self.rumo = None
        # posicao do robo no mapa (x, y); None = sem referencia (so o rumo confere)
        self.pos = None
        # o seguidor esta em cima da linha (FOLLOWING/DEGRADED): so entao o
        # rumo e a posicao dizem por onde ele vai. Quem chama atualiza.
        self.seguindo = True
        self._contra_desde = None  # odometria em que o rumo ficou contra o trecho
        self._confere = None       # (cruzamento, odometria do centro) a conferir pelo rumo
        self._alinhado = None      # (trecho, sentido) cujo fim o robo percorreu no rumo dele
        self.marca_perto = MarcaPerto()   # quem chama: marca_perto.vista(dist, prof)

    # ------------------------------------------------------------------
    @property
    def localizado(self) -> bool:
        return self.local is not None

    @property
    def saida_conferida(self) -> bool:
        """A saida do ultimo X ja foi conferida (ou nao ha o que conferir).

        Quem faz o encaixe do desenho no trecho (navega.py) espera isto: o
        encaixe gira a correcao mapa -> odometria para o rumo do trecho
        PENSADO; feito antes da conferencia, ele fazia a conferencia aprovar
        o ramo errado (mesa, pista labt, J4: 93 graus de correcao errada).
        """
        return self._confere is None

    def progresso(self, dist: float | None = None) -> float:
        d = self.dist if dist is None else dist
        return self._ref[1] + (d - self._ref[0])

    @property
    def politica(self) -> str:
        acao, ate = self._segura
        if acao is not None and self.dist < ate:
            return acao
        if self.marca_perto.perto(self.dist):
            return RETO
        if not self.localizado:
            # Sem saber onde esta: num X ou num T pela perna "reto" pode nao
            # existir; a direita sempre existe quando a faixa sai dos dois
            # lados. Faixa de um lado so (T pela barra ou quina): reto.
            return DIREITA if self.lados_faixa == 3 else RETO
        if self.chegou or not self.passos:
            return RETO
        # O giro so e pedido perto da juncao: uma QUINA do mesmo lado antes
        # dela tambem tem faixa de um lado so, e o seguidor viraria nela.
        L = self.mapa.trechos[self.local[0]].comprimento
        if self.passos[0].acao != RETO and L - self.progresso() > self.JANELA:
            return RETO
        return self.passos[0].acao

    def _log(self, tipo, texto):
        self.eventos.append(Evento(tipo, texto))

    def _rumo_trecho(self, trecho: str, sentido: int, prog: float) -> float:
        """Rumo de quem anda em (trecho, sentido) a `prog` m do cruzamento de saida."""
        t = self.mapa.trechos[trecho]
        if sentido > 0:
            return t.ponto(prog)[2]
        return _wrap(t.ponto(t.comprimento - prog)[2] + math.pi)

    def _replaneja(self):
        if self.objetivo is None or not self.localizado:
            self.passos = []
            return
        r = self.mapa.planeja(*self.local, self.progresso(), self.objetivo)
        if r is None:
            self.passos = []
            self._log('rota', 'sem caminho ate %s' % self.objetivo)
            return
        self.passos, dist = r
        plano = ', '.join('%s %s' % (p.cruzamento, p.acao) for p in self.passos) or 'em frente'
        self._log('rota', 'rota ate %s: %s (%.1f m)' % (self.objetivo, plano, dist))

    def define_objetivo(self, objetivo: str):
        if objetivo not in self.mapa.objetivos:
            raise KeyError(objetivo)
        self.objetivo = objetivo
        self.chegou = False
        self._replaneja()

    def posiciona(self, trecho: str, sentido: int, s: float, dist: float):
        """Posicao dada de fora (2D Pose Estimate no RViz): o robo esta em s
        (do inicio do trecho), andando no sentido, com `dist` de odometria."""
        self.dist = max(self.dist, dist)
        prog = self.mapa.progresso(trecho, sentido, s)
        antes = self.local
        self.local = (trecho, sentido)
        self._ref = (dist, prog)
        self._confere = None
        self._segura = (None, -math.inf)
        self._log('local', '%s pelo RViz: trecho %s sentido %s, %.2f m do cruzamento %s'
                  % ('localizado' if antes is None else 'RELOCALIZADO', trecho,
                     '+' if sentido > 0 else '-',
                     self.mapa.trechos[trecho].comprimento - prog,
                     self.mapa.fim(trecho, sentido)))
        self._replaneja()

    # ------------------------------------------------------------------
    def marca(self, leitura: str, dist: float) -> bool:
        """Marca confirmada; dist = odometria quando a marca estava ao lado
        (o chamador desconta a distancia a frente em que ela foi vista).
        Devolve True se ela localizou ou conferiu (vale para refazer a
        correcao mapa -> odometria)."""
        self.dist = max(self.dist, dist)
        if leitura not in self.mapa.marcas:
            self._log('marca', 'leitura %s nao esta no mapa (ignorada)' % leitura)
            return False
        trecho, sentido, s = self.mapa.marcas[leitura]
        if sentido == 0:
            # simetrica ("RR", robo real 08/10 na reta do meio): o sentido e o
            # do trecho mais perto do rumo; sem rumo (antes da 1a marca) nao da
            if self.rumo is None:
                self._log('marca', 'marca %s (igual nos dois sentidos) antes de saber o rumo: ignorada'
                          % leitura)
                return False
            sentido = min((+1, -1), key=lambda sn: abs(_wrap(
                self.rumo - self._rumo_trecho(trecho, sn, self.mapa.progresso(trecho, sn, s)))))
        prog = self.mapa.progresso(trecho, sentido, s)
        if self.rumo is not None:
            desvio = abs(_wrap(self.rumo - self._rumo_trecho(trecho, sentido, prog)))
            if desvio > self.MARCA_RUMO:
                self._log('marca', 'marca %s com o robo a %.0f graus do trecho %s%s: ignorada'
                          % (leitura, math.degrees(desvio), trecho, '+' if sentido > 0 else '-'))
                return False
        if self.localizado and self.local == (trecho, sentido):
            erro = self.progresso(dist) - prog
            if abs(erro) <= self.TOL_MARCA:
                self._ref = (dist, prog)
                self._log('marca', 'marca %s confere (%s%s, erro %+.2f m)'
                          % (leitura, trecho, '+' if sentido > 0 else '-', erro))
                return True
        antes = self.local
        self.local = (trecho, sentido)
        self._ref = (dist, prog)
        self._confere = None
        self._log('local', '%s marca %s: trecho %s sentido %s, %.2f m do cruzamento %s'
                  % ('localizado pela' if antes is None else 'RELOCALIZADO pela',
                     leitura, trecho, '+' if sentido > 0 else '-',
                     self.mapa.trechos[trecho].comprimento - prog,
                     self.mapa.fim(trecho, sentido)))
        self._replaneja()
        return True

    def cruzamento(self, dist_centro: float):
        """A inferior viu um X; dist_centro = odometria do centro dele."""
        if dist_centro - self._ult_x < self.MESMO_X_M:
            return
        self._ult_x = dist_centro
        if not self.localizado:
            self._log('x', 'cruzamento (ainda sem saber onde estou)')
            return
        L = self.mapa.trechos[self.local[0]].comprimento
        erro = self.progresso(dist_centro) - L
        if abs(erro) > self.TOL_CRUZ:
            self._log('x', 'cruzamento fora do lugar (%+.2f m do esperado): ignorado' % erro)
            return
        self._passa_cruzamento(dist_centro, self.politica, erro)

    def _passa_cruzamento(self, dist_centro, acao, erro):
        j = self.mapa.fim(*self.local)
        if self.passos and self.passos[0].acao == acao:
            p = self.passos.pop(0)
            novo = (p.trecho, p.sentido)
        else:
            novo = None
            for a, nt, ns in self.mapa.saidas(*self.local):
                if a == acao:
                    novo = (nt, ns)
        if novo is None:
            self.local = None
            self._log('x', 'em %s: saida "%s" nao existe; perdido' % (j, acao))
            return
        self._segura = (acao, dist_centro + (self.SEGURA_RETO_M if acao == RETO
                                             else self.SEGURA_M))
        self._log('x', '%s: %s -> trecho %s%s (odometria %+.2f m)'
                  % (j, acao, novo[0], '+' if novo[1] > 0 else '-', erro))
        self.local = novo
        self._ref = (dist_centro, 0.0)
        self._confere = (j, dist_centro)
        self._replaneja()

    def _acao_pelo_rumo(self):
        """Saida do cruzamento a frente cujo rumo e o do robo (ate
        SAIDA_CERTA); None sem rumo ou sem saida assim."""
        if self.rumo is None:
            return None
        if self._alinhado != self.local:
            # Robo real 08/10, J1 vinda do desvio, duas vezes: perdeu a curva
            # do fim do trecho e seguiu o reflexo da lampada para o norte, no
            # rumo do ramo da direita. Quem vira na juncao chega nela no rumo
            # do fim do trecho; sem isso, o rumo nao diz nada.
            self._log('x', '%s passou sem ser vista e o robo nunca andou no rumo do fim do '
                      'trecho %s%s (saiu da linha antes?)'
                      % (self.mapa.fim(*self.local), self.local[0],
                         '+' if self.local[1] > 0 else '-'))
            return None
        melhor, dmin = None, self.SAIDA_CERTA
        for a, nt, ns in self.mapa.saidas(*self.local):
            d = abs(_wrap(self.rumo - self._rumo_trecho(nt, ns, self.SAIDA_M)))
            if d < dmin:
                melhor, dmin = a, d
        if melhor is not None:
            self._log('x', '%s passou sem ser vista, chegando pela perna do T: pelo rumo, %s'
                      % (self.mapa.fim(*self.local), melhor))
        return melhor

    def _saida_pelo_rumo(self):
        j, _ = self._confere
        self._confere = None
        if not self.localizado:
            return
        if abs(_wrap(self.rumo - self._rumo_trecho(*self.local, self.SAIDA_M))) <= self.SAIDA_ERRADA:
            return
        melhor, dmin = None, self.SAIDA_CERTA
        for nome, u in self.mapa.trechos.items():
            for sen in (+1, -1):
                if (u.de if sen > 0 else u.para) != j:
                    continue
                d = abs(_wrap(self.rumo - self._rumo_trecho(nome, sen, self.SAIDA_M)))
                if d < dmin:
                    melhor, dmin = (nome, sen), d
        if melhor is None:
            return
        self._log('x', 'em %s: pelo rumo saiu para o trecho %s%s, nao %s%s'
                  % (j, melhor[0], '+' if melhor[1] > 0 else '-',
                     self.local[0], '+' if self.local[1] > 0 else '-'))
        self.local = melhor
        self._segura = (None, -math.inf)
        self._replaneja()

    def _saidas_de(self, j: str):
        """(trecho, sentido) de todos os ramos do X j, saindo dele."""
        out = []
        for nome, u in self.mapa.trechos.items():
            if u.de == j:
                out.append((nome, +1))
            if u.para == j:
                out.append((nome, -1))
        return out

    def _ponto_saida(self, trecho: str, sentido: int, andou: float):
        t = self.mapa.trechos[trecho]
        s = min(max(andou, 0.0), t.comprimento)
        x, y, _ = t.ponto(s if sentido > 0 else t.comprimento - s)
        return x, y

    def _saida_pela_posicao(self):
        j, dc = self._confere
        self._confere = None
        if not self.localizado:
            return
        andou = self.dist - dc
        px, py = self.pos
        dists = {}
        for ramo in self._saidas_de(j):
            qx, qy = self._ponto_saida(*ramo, andou)
            dists[ramo] = math.hypot(px - qx, py - qy)
        if not dists:
            return
        melhor = min(dists, key=dists.get)
        atual = dists.get(self.local, math.inf)
        if melhor == self.local and atual <= self.SAIDA_PERTO:
            return
        if dists[melhor] > self.SAIDA_PERTO or dists[melhor] > atual - self.SAIDA_MARGEM:
            # A posicao nao decide (a correcao mapa -> odometria tem erro de
            # ~0,2 m longe das marcas): fica a conferencia pelo rumo, que e
            # clara quando o giro devolveu o robo ao ramo de chegada (mesa
            # 26/10, mapa montado, J2: t2+ a 0,20 m, t7+ pedido a 0,29 m,
            # robo para o sul com o ramo pedido para leste).
            if self.rumo is not None:
                self._confere = (j, dc)
                self._saida_pelo_rumo()
            return
        self._log('x', 'em %s: pela posicao saiu para o trecho %s%s (%.2f m), nao %s%s (%.2f m)'
                  % (j, melhor[0], '+' if melhor[1] > 0 else '-', dists[melhor],
                     self.local[0], '+' if self.local[1] > 0 else '-', atual))
        self.local = melhor
        self._segura = (None, -math.inf)
        self._replaneja()

    def _confere_sentido(self, dist: float):
        if (self.rumo is None or not self.seguindo or self._confere is not None):
            self._contra_desde = None
            return
        t = self.mapa.trechos[self.local[0]]
        prog = max(0.0, min(t.comprimento, self.progresso()))
        n = 8
        for k in range(-n, n + 1):
            p = max(0.0, min(t.comprimento, prog + k * self.CONTRA_JANELA / n))
            if abs(_wrap(self.rumo - self._rumo_trecho(*self.local, p))) <= self.CONTRA:
                self._contra_desde = None
                return
        if self._contra_desde is None:
            self._contra_desde = (dist, prog)
            return
        d0, p0 = self._contra_desde
        if dist - d0 < self.CONTRA_M:
            return
        # desde d0 o robo andou para tras: no sentido velho ele esta em p0 - andado
        prog = max(0.0, min(t.comprimento, p0 - (dist - d0)))
        trecho, sentido = self.local
        self.local = (trecho, -sentido)
        self._ref = (dist, t.comprimento - prog)
        self._segura = (None, -math.inf)
        self._contra_desde = None
        self._log('local', 'andando ao contrario no trecho %s: sentido %s, %.2f m do cruzamento %s'
                  % (trecho, '+' if -sentido > 0 else '-', prog, self.mapa.fim(trecho, -sentido)))
        self._replaneja()

    def giro_terminou(self):
        """O seguidor voltou para a linha depois de virar: a decisao da juncao
        nao vale mais (senao uma curva logo depois, do mesmo lado, vira
        outra manobra de juncao -- desvio do robo real, 05/10)."""
        self._segura = (None, -math.inf)

    def atualiza(self, dist: float) -> bool:
        """A cada ciclo. Devolve True quando chega no objetivo."""
        self.dist = dist
        if not self.localizado or self.chegou:
            return self.chegou
        L = self.mapa.trechos[self.local[0]].comprimento
        if (self.rumo is not None and L - self.JANELA <= self.progresso() <= L
                and abs(_wrap(self.rumo - self._rumo_trecho(*self.local, L))) <= self.SAIDA_CERTA):
            self._alinhado = self.local
        if self.progresso() > L + self.SEM_X:
            # passou do X sem a inferior ver: o seguidor so vira vendo,
            # entao ele foi RETO -- a nao ser que chegou pela perna de um T
            # (sem reto): ai ele virou, e o rumo diz para que lado
            acao = RETO
            if all(a != RETO for a, _, _ in self.mapa.saidas(*self.local)):
                acao = self._acao_pelo_rumo() or RETO
            self._passa_cruzamento(dist - (self.progresso() - L), acao,
                                   self.progresso() - L)
            if not self.localizado:
                return False
        if (self._confere is not None and self.seguindo
                and dist >= self._confere[1] + self.SAIDA_M):
            if self.pos is not None:
                self._saida_pela_posicao()
            elif self.rumo is not None:
                self._saida_pelo_rumo()
        if not self.localizado:
            return False
        self._confere_sentido(dist)
        if self.objetivo and not self.passos:
            alvo_trecho, alvo_s = self.mapa.objetivos[self.objetivo]
            if self.local[0] == alvo_trecho:
                p_alvo = self.mapa.progresso(*self.local, alvo_s)
                if self.progresso() >= p_alvo:
                    self.chegou = True
                    self._log('fim', 'cheguei em %s' % self.objetivo)
        return self.chegou


class MarcaPerto:
    """Marca que a superior viu a frente, ate ela passar pela inferior.

    A inferior ve o quadrado colorido como faixa de um lado (ou dos dois,
    "GR"): com um giro pedido ali, o seguidor gira em cima da marca (robo
    real 08/10, mapeamento: -G a 0,41 m da J3 com a direita da J3 ja pedida;
    o robo girou 106 graus fora da linha). Enquanto a marca passa pela
    inferior, a politica fica "reto".
    """

    ANTES = 0.35      # m: da marca a frente ate a inferior (que ve a ~0,2 m) passar dela
    DEPOIS = 0.05

    def __init__(self):
        self._s = []    # odometria em que cada marca fica ao lado do centro do robo

    def vista(self, dist: float, prof: float):
        self._s.append(dist + prof)

    def perto(self, dist: float) -> bool:
        self._s = [s for s in self._s if s - dist >= -self.DEPOIS]
        return any(s - dist <= self.ANTES for s in self._s)


class ConfirmaMarca:
    """Junta as leituras de quadro de UMA passagem por uma marca.

    A passagem termina quando o robo anda `fim_m` sem ver marca. Decide:
    uma leitura dos dois lados ("RB") vista em >= 2 quadros ganha (de
    perto, um dos quadrados sai do quadro antes e sobra so "R-", que e a
    leitura de outra marca); senao, a leitura de um lado mais vista, com
    >= `min_quadros`. Devolve (leitura, odometria em que a marca estava ao
    lado do centro do robo) ou None.
    """

    # Uma marca fica no campo da superior por no maximo ~0,25 m andados.
    # Robo real 08-09/10 (mapeamentos): marcas de verdade lidas por 0,01-0,26
    # m; "RR" (escuro embaixo da mesa que a corda atravessa) por 0,37-1,47 m,
    # 15 de 15 -- e cenario, nao marca.
    MAX_PASSAGEM = 0.35

    def __init__(self, fim_m: float = 0.15, min_quadros: int = 3):
        self.fim_m = fim_m
        self.min_quadros = min_quadros
        self._vistas = []          # (leitura, odometria da marca)
        self._ult = -math.inf
        self._ini = math.inf       # odometria do 1o quadro da passagem

    def quadro(self, leitura: str, prof_m: float, dist: float):
        if not self._vistas:
            self._ini = dist
        self._vistas.append((leitura, dist + prof_m))
        self._ult = dist

    def atualiza(self, dist: float):
        if not self._vistas or dist - self._ult < self.fim_m:
            return None
        vistas, self._vistas = self._vistas, []
        if self._ult - self._ini > self.MAX_PASSAGEM:
            return None            # cenario colorido/escuro, nao um quadrado
        conta = {}
        for lei, _ in vistas:
            conta[lei] = conta.get(lei, 0) + 1
        duplas = {k: n for k, n in conta.items() if '-' not in k and n >= 2}
        if duplas:
            lei = max(duplas, key=duplas.get)
        else:
            lei = max(conta, key=conta.get)
            if conta[lei] < self.min_quadros:
                return None
        pos = sorted(d for k, d in vistas if k == lei)
        return lei, pos[len(pos) // 2]
