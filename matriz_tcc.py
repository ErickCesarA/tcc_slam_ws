"""Matriz definitiva: IDs canônicos, não dependem da ordem de execução."""
import hashlib
METODOS=('graph','rbpf','ekf')
MODOS=('fronteiras','rota_fixa')
NOMES={'graph':'GraphSLAM','rbpf':'RBPF-SLAM','ekf':'EKF-SLAM','fronteiras':'Fronteiras','rota_fixa':'Rota fixa'}
def grupos(offset=0):
    return {(m,p,w):list(range(offset+1+36*p+12*q+3*(w-1),offset+4+36*p+12*q+3*(w-1))) for p in range(2) for q,m in enumerate(METODOS) for w in range(1,5)}
EXPECTED={i:(m,MODOS[p],w,j+1) for offset in (0,100) for (m,p,w),ids in grupos(offset).items() for j,i in enumerate(ids)}
REPETICOES_PADRAO = 3
CONDICOES_POR_PERFIL = len(METODOS) * len(MODOS) * 4

def validar_repeticoes(repeticoes):
    if type(repeticoes) is not int or repeticoes < 1:
        raise ValueError("Numero de repeticoes deve ser um inteiro positivo.")
    return repeticoes

def offset_adverso(repeticoes):
    # Primeiro multiplo de 100 que comporta todos os IDs nominais.
    n = CONDICOES_POR_PERFIL * validar_repeticoes(repeticoes)
    return ((n + 99) // 100) * 100

def matriz_oficial(repeticoes=REPETICOES_PADRAO):
    """Matriz parametrica: ID, fatores, repeticao, perfil e par nominal.
    EXPECTED e grupos() continuam reservados aos scripts historicos.
    """
    validar_repeticoes(repeticoes)
    offset = offset_adverso(repeticoes)
    for adverso in (False, True):
        for p, modo in enumerate(MODOS):
            for q, metodo in enumerate(METODOS):
                for mapa in range(1, 5):
                    inicio = 1 + (p * len(METODOS) * 4 + q * 4 + mapa - 1) * repeticoes
                    for rep in range(1, repeticoes + 1):
                        nominal = inicio + rep - 1
                        yield (nominal + (offset if adverso else 0),
                               metodo, modo, mapa, rep, adverso, nominal)

def seed_condicao(modo, w, rep, base=1000):
    # Independente de metodo/perfil, do ID e da quantidade total de repeticoes.
    return int.from_bytes(hashlib.sha256(f'{base}|{w}|{modo}|{rep}'.encode()).digest()[:4],'big')

def seed(i,base=1000):
    m,modo,w,rep=EXPECTED[i]
    return seed_condicao(modo,w,rep,base)
def plano(tipo):
    if tipo=='incertezas':
        return [('incertezas',f'{m}_{MODOS[p]}_m{w}',[('Nominal',ids),('Adverso',[i+100 for i in ids])]) for (m,p,w),ids in grupos().items()]
    g=grupos(100 if tipo=='adverso' else 0); jobs=[]
    for (m,p,w),ids in g.items(): jobs.append(('repeticoes',f'{m}_{MODOS[p]}_m{w}',[(f'Exp {i:03}',[i]) for i in ids]))
    for p in range(2):
        for w in range(1,5): jobs.append(('metodos',f'{MODOS[p]}_m{w}',[(NOMES[m],g[m,p,w]) for m in METODOS]))
    for m in METODOS:
        for w in range(1,5): jobs.append(('movimentacoes',f'{m}_m{w}',[(NOMES[MODOS[p]],g[m,p,w]) for p in range(2)]))
    return jobs
