"""Matriz definitiva: IDs canônicos, não dependem da ordem de execução."""
import hashlib
METODOS=('graph','rbpf','ekf')
MODOS=('fronteiras','rota_fixa')
NOMES={'graph':'GraphSLAM','rbpf':'RBPF-SLAM','ekf':'EKF-SLAM','fronteiras':'Fronteiras','rota_fixa':'Rota fixa'}
def grupos(offset=0):
    return {(m,p,w):list(range(offset+1+36*p+12*q+3*(w-1),offset+4+36*p+12*q+3*(w-1))) for p in range(2) for q,m in enumerate(METODOS) for w in range(1,5)}
EXPECTED={i:(m,MODOS[p],w,j+1) for offset in (0,100) for (m,p,w),ids in grupos(offset).items() for j,i in enumerate(ids)}
def seed(i,base=1000):
    m,modo,w,rep=EXPECTED[i]
    return int.from_bytes(hashlib.sha256(f'{base}|{w}|{modo}|{rep}'.encode()).digest()[:4],'big')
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
