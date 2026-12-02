#!/usr/bin/env python3
"""TCC: comparações descritivas 101–163, somente leitura dos resultados individuais.
Não executa ROS, não reanalisa MCAP, não altera experimentos e não atribui causa raiz.
"""
import argparse
import csv
import hashlib
import itertools
import json
import math
import re
import statistics as st
import sys
from datetime import datetime
from html import escape
from pathlib import Path

METODOS = ('graph','rbpf','ekf')
MODOS = ('fronteiras','rota_fixa')
NOMES = {'graph':'GraphSLAM','rbpf':'RBPF-SLAM','ekf':'EKF-SLAM','fronteiras':'Fronteiras','rota_fixa':'Rota fixa'}
METRICAS = {'slam_ATE_m_RMSE': ('ATE posicao — RMSE', 'm'), 'slam_ATE_angular_graus_RMSE': ('ATE angular — RMSE', '°'), 'slam_RPE_1s_translacao_m_RMSE': ('RPE translacao (1 s)', 'm'), 'slam_RPE_5s_translacao_m_RMSE': ('RPE translação (5 s)', 'm'), 'slam_RPE_10s_translacao_m_RMSE': ('RPE translação (10 s)', 'm'), 'mapa_variacao_area_conhecida_m2': ('Expansao da area conhecida', 'm²'), 'mapa_taxa_media_m2_s': ('Taxa média de mapeamento', 'm²/s'), 'exploracao_eficiencia_m2_por_m': ('Expansão por distância', 'm²/m'), 'exploracao_objetivos_enviados': ('Metas enviadas', ''), 'exploracao_objetivos_alcancados': ('Metas alcançadas', ''), 'exploracao_objetivos_falhos': ('Metas falhas', ''), 'exploracao_objetivos_sem_resultado': ('Metas sem resultado', ''), 'experimento_duracao_configurada_s': ('Duração solicitada', 's'), 'experimento_duracao_analisada_s': ('Intervalo analisado', 's'), 'rota_tempo_execucao_s': ('Tempo para terminar a rota', 's'), 'rota_distancia_real_m': ('Distancia realmente percorrida', 'm'), 'rota_velocidade_media_m_s': ('Velocidade media', 'm/s'), 'rota_waypoints_planejados': ('Waypoints da rota', ''), 'rota_waypoints_alcancados': ('Waypoints atingidos', ''), 'geometria_iou_conhecido': ('IoU de obstáculos (região conhecida)', ''), 'geometria_iou_global': ('IoU global de obstáculos', ''), 'geometria_precisao_obstaculos': ('Precisão dos obstáculos', ''), 'geometria_recall_obstaculos_conhecidos': ('Recall dos obstáculos conhecidos', ''), 'geometria_recall_obstaculos_global': ('Recall global dos obstáculos', ''), 'geometria_cobertura_conhecida_pct': ('Cobertura da área do SDF', '%'), 'geometria_erro_bordas_medio_m': ('Erro médio de bordas', 'm'), 'geometria_erro_bordas_p95_m': ('Erro P95 de bordas', 'm'), 'geometria_erro_centroide_medio_m': ('Desvio aproximado de centroides', 'm'), 'geometria_area_falsos_ocupados_m2': ('Área falsamente ocupada', 'm²'), 'geometria_area_obstaculos_desconhecidos_m2': ('Área de obstáculos desconhecidos', 'm²'), 'geometria_area_ocupada_fora_piso_m2': ('Ocupação fora do piso nominal', 'm²')}
METRICAS.update({
    'odom_ATE_m_RMSE':('ATE odométrico — RMSE','m'),
    'odom_ATE_angular_graus_RMSE':('ATE angular odométrico — RMSE','°'),
    'slam_ATE_m_maximo':('Erro máximo de posição','m'),
    'slam_ATE_m_P95':('Erro de posição P95','m'),
    'mapa_area_final_m2':('Área conhecida final','m²'),
    'mapa_area_inicial_m2':('Área conhecida inicial','m²'),
    'geometria_cobertura_livre_real_pct':('Cobertura do espaço livre real','%'),
    'geometria_f1_conhecido':('F1 de obstáculos conhecidos',''),
    'geometria_area_obstaculos_livres_por_erro_m2':('Obstáculos classificados como livres','m²'),
    'odom_distancia_referencia_m':('Distância física percorrida','m'),
    'exploracao_taxa_sucesso_percentual':('Taxa de sucesso de objetivos (definição original)','%'),
    'exploracao_taxa_alcance_sobre_enviadas_percentual':('Alcance sobre objetivos enviados','%'),
    'exploracao_objetivos_cancelados':('Objetivos cancelados',''),
    'fronteiras_sem_objetivo_pct':('Janela sem objetivo (100 = sim)','%'),
    'rota_taxa_waypoints_alcancados_percentual':('Conclusão lógica por waypoints','%'),
    'rota_waypoints_visitados_gt':('Waypoints fisicamente visitados',''),
    'rota_waypoints_visita_indeterminada_gt':('Visitas físicas indeterminadas',''),
    'rota_chegadas_confirmadas_gt':('Chegadas Nav2 confirmadas pelo GT',''),
    'rota_chegadas_sem_gt':('Chegadas sem confirmação GT disponível',''),
    'rota_percentual_visitados_gt':('Visitas físicas confirmadas (limite inferior)','%'),
    'rota_erro_chegada_gt_m_RMSE':('Erro físico nas chegadas Nav2 — RMSE','m'),
    'rota_erro_chegada_gt_m_maximo':('Maior erro físico nas chegadas Nav2','m'),
    'rota_sucesso_nav2_pct':('Taxa de conclusão lógica (100 = sucesso)','%'),
    'rota_sucesso_fisico_pct':('Taxa de visita física integral (100 = sucesso)','%'),
    'rota_falso_sucesso_pct':('Sucesso lógico sem visita física integral (entre rotas concluídas e verificáveis)','%'),
    'rota_tempo_ate_falha_s':('Tempo até falha da rota','s'),
    'rota_distancia_ate_falha_m':('Distância até falha da rota','m'),
    'sensor_lidar_dropout_pct':('Dropout observado nos feixes elegíveis','%'),
    'sensor_lidar_ruido_dp_m':('DP do resíduo LiDAR','m'),
    'sensor_imu_aceleracao_dp_m_s2':('DP do resíduo de aceleração','m/s²'),
    'sensor_imu_giroscopio_dp_rad_s':('DP do resíduo giroscópio','rad/s'),
    'sensor_odom_slips_intervalo':('Eventos de deslizamento sobrepostos à janela',''),
})
for dt in (1,5,10):
    METRICAS[f'slam_RPE_{dt}s_rotacao_graus_RMSE']=(f'RPE angular ({dt} s)','°')

COMMON = {k for k in METRICAS if k.startswith(('slam_','odom_','mapa_','geometria_','sensor_'))} | {'exploracao_eficiencia_m2_por_m','experimento_duracao_analisada_s'}
ROTA_KEYS = {k for k in METRICAS if k.startswith('rota_')}
FRONT_KEYS = {k for k in METRICAS if k.startswith(('exploracao_','fronteiras_'))} | {'experimento_duracao_configurada_s'}
FRONT_KEYS.discard('exploracao_eficiencia_m2_por_m')
CONCLUIDAS = {'rota_tempo_execucao_s','rota_distancia_real_m','rota_velocidade_media_m_s'}
FALHAS = {'rota_tempo_ate_falha_s','rota_distancia_ate_falha_m'}
PLOT = {'slam_ATE_m_RMSE','slam_ATE_angular_graus_RMSE','odom_ATE_m_RMSE','slam_RPE_1s_translacao_m_RMSE','geometria_iou_global','geometria_iou_conhecido','geometria_cobertura_conhecida_pct','mapa_variacao_area_conhecida_m2','mapa_taxa_media_m2_s','rota_tempo_execucao_s','rota_tempo_ate_falha_s','rota_taxa_waypoints_alcancados_percentual','rota_percentual_visitados_gt','rota_sucesso_nav2_pct','rota_sucesso_fisico_pct','rota_erro_chegada_gt_m_RMSE','fronteiras_sem_objetivo_pct'}


def grupos():
    return {(m,p,w):list(range(i,i+3)) for p in range(2) for q,m in enumerate(METODOS) for w in range(1,5) if (i:=101+36*p+12*q+3*(w-1))<=163}

def plano():
    g=grupos(); jobs=[]
    for (m,p,w),ids in g.items(): jobs.append(('repeticoes',f'{m}_{MODOS[p]}_m{w}',[(f'Exp {i:03}',[i]) for i in ids]))
    for p in range(2):
        for w in range(1,5): jobs.append(('metodos',f'{MODOS[p]}_m{w}',[(NOMES[m],g[m,p,w]) for m in METODOS if (m,p,w) in g]))
    for m in METODOS:
        for w in range(1,5):
            if (m,1,w) in g: jobs.append(('movimentacoes',f'{m}_m{w}',[(NOMES[MODOS[p]],g[m,p,w]) for p in range(2)]))
    return jobs

EXPECTED={i:(m,MODOS[p],w,j+1) for (m,p,w),ids in grupos().items() for j,i in enumerate(ids)}

def num(x):
    try:
        v=float(x); return v if math.isfinite(v) else None
    except (TypeError,ValueError): return None

def boolean(x):
    v=str(x).lower().strip()
    return True if v in ('true','1','sim','yes') else False if v in ('false','0','nao','não','no') else None

def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def read_json(p): return json.loads(p.read_text(encoding='utf-8-sig'))
def row_csv(p):
    with p.open(encoding='utf-8-sig',newline='') as f: rows=list(csv.DictReader(f))
    if len(rows)!=1: raise ValueError(f'{p}: esperado 1 registro; obtidos {len(rows)}')
    return rows[0]

def path_for(base,i):
    pat=re.compile(r'^(?:exp_0*'+str(i)+r'_mtd_(?:graph|rbpf|ekf)_time_(?:auto|[0-9]+(?:p[0-9]+)?)_map_[1-4]|experimento_0*'+str(i)+r')$')
    found=sorted(p for p in base.iterdir() if p.is_dir() and pat.fullmatch(p.name)) if base.is_dir() else []
    if len(found)>1: raise ValueError('ID ambíguo: '+', '.join(map(str,found)))
    return found[0] if found else None

def get(d,*keys):
    for k in keys:
        if not isinstance(d,dict): return None
        d=d.get(k)
    return d

def write_csv(path,rows,fields):
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        wr=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore'); wr.writeheader(); wr.writerows(rows)

def txt(x): return '—' if x is None else f'{x:.5g}' if isinstance(x,float) else str(x)
def table(rows,fields):
    return '<table><thead><tr>'+''.join('<th>'+escape(f)+'</th>' for f in fields)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+escape(txt(r.get(f)))+'</td>' for f in fields)+'</tr>' for r in rows)+'</tbody></table>'

def html(path,title,body):
    path.write_text('<!doctype html><html lang="pt-BR"><meta charset="utf-8"><title>'+escape(title)+'</title><style>body{font:15px system-ui;max-width:1350px;margin:35px auto;padding:0 20px;color:#243343}table{border-collapse:collapse;width:100%;font-size:13px}td,th{border-bottom:1px solid #ddd;padding:7px;text-align:left}th{background:#e8eff5;position:sticky;top:0}img{max-width:100%}a{color:#175a91}.warn{background:#fff0d7;padding:14px}section{overflow:auto}code{word-break:break-all}</style><h1>'+escape(title)+'</h1>'+body+'</html>',encoding='utf-8')


def carregar(ws,i,expected=None,nominal=None):
    m,modo,w,rep=expected or EXPECTED[i]
    ref=i-100 if nominal is None else nominal
    out=dict(id=i,nominal=ref,metodo=m,mapa=w,movimentacao=modo,repeticao=rep,manifest={},metricas={},sensor={},erros=[],avisos=[],status='ausente',resultado='indeterminado',fisico=None,logico=None)
    errors=out['erros']; warnings=out['avisos']
    try:
        b=path_for(ws/'bags',i); r=path_for(ws/'results',i)
        if b is None and r is None:
            errors.append('Nenhum diretório para o ID'); return out
        out['status']='invalido_ou_inconclusivo'
        if b is None or r is None: raise ValueError('Falta diretório bag ou results')
        if b.name!=r.name: raise ValueError('Nomes de pastas bag/results incompatíveis')
        a=out['manifest']=read_json(b/'manifest.json')
        z=out['metricas']=row_csv(r/'metricas.csv')
        v=out['sensor']=read_json(r/'validacao_sensorial.json')
        out['resultado']=a.get('resultado_operacional','indeterminado')
        if (str(a.get('experimento')),a.get('slam_method'),str(a.get('map_id')),a.get('modo_experimento'),str(a.get('experimento_nominal')))!=(str(i),m,str(w),modo,str(ref)):
            errors.append('Identidade do manifesto incompatível com plano')
        if (z.get('experimento_metodo_slam'),z.get('experimento_modo_movimentacao'),z.get('experimento_perfil_sensores'))!=(m,modo,'adverso'):
            errors.append('Identidade ou perfil das métricas incompatível')
        if a.get('perfil_sensores')!='adverso' or a.get('incertezas') is not True: errors.append('Perfil adverso não confirmado')
        if a.get('estado_execucao')!='analisado': errors.append('Processamento não finalizado')
        if boolean(z.get('experimento_intervalo_completo')) is not True: errors.append('Intervalo de aquisição não íntegro')
        t0,t1,dt=(num(a.get('inicio_simulado_s')),num(a.get('fim_previsto_simulado_s')),num(z.get('experimento_duracao_analisada_s')))
        if None in (t0,t1,dt) or dt<=0 or t1<=t0 or abs(dt-(t1-t0))>0.15: errors.append('Intervalo oficial e duração analisada incompatíveis')
        if t1 is not None and (num(a.get('fim_observado_simulado_s')) is None or num(a['fim_observado_simulado_s'])<t1-.15): errors.append('Fim observado anterior ao fim oficial')
        if a.get('validacao_sensorial_preliminar')!='ok' or v.get('status')!='ok' or not v.get('verificacoes') or any(x is not True for x in v.get('verificacoes',{}).values()): errors.append('Validação sensorial não aprovada')
        if str(v.get('experimento'))!=str(i) or not a.get('perfil_sensorial_sha256') or v.get('perfil_sha256')!=a.get('perfil_sensorial_sha256') or a.get('seed_incertezas') is None or v.get('seed')!=a.get('seed_incertezas'): errors.append('Identidade, perfil ou semente da validação sensorial divergente')
        iv=v.get('intervalo_oficial_s')
        if not isinstance(iv,list) or len(iv)!=2 or None in (t0,t1) or any(num(x) is None or abs(float(x)-y)>1e-6 for x,y in zip(iv,[t0,t1])): errors.append('Validação sensorial referente a outro intervalo')
        journal=b/'eventos_monitor.json'
        if not journal.is_file() or not a.get('eventos_monitor_sha256') or sha(journal)!=a.get('eventos_monitor_sha256'):
            errors.append('Registro independente de eventos ausente ou hash divergente')
        else:
            ev=read_json(journal).get('eventos',[])
            if not isinstance(ev,list) or len(ev)!=a.get('eventos_monitor_quantidade'): errors.append('Quantidade de eventos divergente')
            else:
                if modo=='rota_fixa':
                    term='ROUTE_COMPLETED' if a.get('rota_concluida') is True else 'ROUTE_FAILED'
                    finals=[e for e in ev if e.get('event')==term]
                    if not finals or t1 is None or num(finals[-1].get('timestamp')) is None or abs(float(finals[-1]['timestamp'])-t1)>1e-6: errors.append('Evento terminal da rota não confirmado pelo monitor')
        if not list(b.glob('dados/**/metadata.yaml')): warnings.append('metadata.yaml não localizado; comparação usa resultados processados')
        if out['resultado']!=z.get('experimento_resultado_operacional'): errors.append('Resultado operacional contraditório')
        if modo=='fronteiras':
            if out['resultado'] not in ('janela_concluida','sem_objetivo'): errors.append('Estado de fronteiras não reconhecido')
            if num(a.get('duracao_configurada_s')) is None or abs(float(a['duracao_configurada_s'])-180)>.01 or dt is None or abs(dt-180)>.15: errors.append('Janela diferente de 180 s')
            if out['resultado']=='sem_objetivo' and num(z.get('exploracao_objetivos_enviados'))!=0: errors.append('Janela sem objetivo contraditória')
            z['fronteiras_sem_objetivo_pct']=100 if out['resultado']=='sem_objetivo' else 0
        else:
            logico=boolean(z.get('rota_concluida')); total=num(z.get('rota_waypoints_planejados')); reached=num(z.get('rota_waypoints_alcancados'))
            if logico is None or a.get('rota_concluida') is not logico: errors.append('Conclusão lógica contraditória ou ausente')
            if total is None or reached is None or total<=0 or not total.is_integer() or not reached.is_integer() or not 0<=reached<=total or logico!=(total==reached): errors.append('Contagem de waypoints incompatível com conclusão')
            if out['resultado']!=('rota_concluida_nav2' if logico else 'falha_funcional'): errors.append('Estado terminal da rota incompatível')
            if not a.get('rota_sha256'): errors.append('Hash da rota ausente')
            out['logico']=logico
            fis=boolean(z.get('rota_concluida_fisicamente')); vi=num(z.get('rota_waypoints_visitados_gt')); inc=num(z.get('rota_waypoints_visita_indeterminada_gt'))
            if num(z.get('rota_tolerancia_fisica_m'))!=.2 or None in (total,vi,inc) or not (0<=vi<=total and 0<=inc<=total-vi):
                warnings.append('Diagnóstico físico indisponível ou tolerância diferente de 0,20 m'); fis=None
                for k in list(z):
                    if k.startswith(('rota_waypoints_visitados_gt','rota_waypoints_visita_indeterminada_gt','rota_chegadas_','rota_percentual_visitados_gt','rota_erro_chegada_gt_')): z[k]=None
            else:
                implied=True if vi==total else None if vi+inc==total else False
                if fis is not implied: warnings.append('Conclusão física inconsistente; não usada na taxa'); fis=None
            out['fisico']=fis
            z['rota_sucesso_nav2_pct']=100 if logico else 0 if logico is False else None
            z['rota_sucesso_fisico_pct']=100 if fis else 0 if fis is False else None
            z['rota_falso_sucesso_pct']=100 if logico is True and fis is False else 0 if logico is True and fis is True else None
        # Sensores: valores de janela de validação; deslizamento contado pela interseção temporal.
        z['sensor_lidar_dropout_pct']=None if (p:=num(get(v,'scan','dropout_observado'))) is None else 100*p
        z['sensor_lidar_ruido_dp_m']=get(v,'scan','residuo_distancia_m','dp')
        z['sensor_imu_aceleracao_dp_m_s2']=get(v,'imu/data','ruido_residual_aceleracao','dp')
        z['sensor_imu_giroscopio_dp_rad_s']=get(v,'imu/data','ruido_residual_giroscopio','dp')
        evs=get(v,'odom','eventos_slip')
        if isinstance(evs,list) and None not in (t0,t1):
            z['sensor_odom_slips_intervalo']=sum(float(e['start_s'])<t1 and float(e['end_s'])>t0 for e in evs)
        if z.get('geometria_status')!='ok': warnings.append('Métricas geométricas não validadas; excluídas por métrica')
        elif z.get('geometria_sha256_sdf')!=((a.get('hashes_configuracao_instalada_sha256') or a.get('hashes_configuracao_sha256') or {}).get('mundo_sdf')):
            warnings.append('SDF da geometria não confirmado pelo manifesto; métricas geométricas excluídas'); z['geometria_status']='hash_nao_confirmado'
        if not z.get('experimento_alinhamento'): warnings.append('Alinhamento não registrado')
        if num(z.get('slam_ATE_m_RMSE')) is None: warnings.append('ATE SLAM indisponível; não invalida resultado operacional')
        consumers=get(a,'consumidores_sensores_antes_gravacao','/imu/data')
        if consumers==[]: warnings.append('IMU sem consumidores antes da gravação')
        if consumers is None: warnings.append('Consumo da IMU não documentado')
        warnings.extend('Sensor: '+str(x) for x in v.get('avisos',[]))
        if not errors: out['status']='valido'
    except Exception as exc:
        errors.append(f'{type(exc).__name__}: {exc}'); out['status']='invalido_ou_inconclusivo'
    return out


def conf_hash(a,k):
    return (a.get('hashes_configuracao_instalada_sha256') or {}).get(k) or (a.get('hashes_configuracao_sha256') or {}).get(k)

def audit_group(ids,data,category):
    valid=[data[i] for i in ids if data[i]['status']=='valido']; conflicts=[]; notes=[]
    if len(valid)!=len(ids): notes.append('IDs não válidos/ausentes: '+str([i for i in ids if data[i]['status']!='valido']))
    def check(label,subset,func):
        if not subset: return
        vals=[func(d) for d in subset]
        known={json.dumps(x,sort_keys=True,ensure_ascii=False) for x in vals if x is not None and x!=''}
        if len(known)>1: conflicts.append(label+' divergente')
        if any(x is None or x=='' for x in vals): notes.append(label+' não confirmado em todos')
    for k in ('mundo_sdf','modelo_xacro','nav2_yaml'):
        check(k,valid,lambda d:conf_hash(d['manifest'],k))
    check('Perfil sensorial',valid,lambda d:d['manifest'].get('perfil_sensorial_sha256'))
    check('Código das incertezas',valid,lambda d:d['manifest'].get('hashes_codigo_incertezas_sha256'))
    check('Alinhamento',valid,lambda d:d['metricas'].get('experimento_alinhamento'))
    check('Resolução geométrica',valid,lambda d:num(d['metricas'].get('geometria_resolucao_avaliacao_m')))
    routes=[d for d in valid if d['movimentacao']=='rota_fixa']; fronts=[d for d in valid if d['movimentacao']=='fronteiras']
    check('Rota',routes,lambda d:d['manifest'].get('rota_sha256'))
    check('Tolerância física',routes,lambda d:num(d['metricas'].get('rota_tolerancia_fisica_m')))
    check('Duração fronteiras',fronts,lambda d:num(d['manifest'].get('duracao_configurada_s')))
    check('Código explorador',fronts,lambda d:conf_hash(d['manifest'],'frontier_explorer_py'))
    for m in METODOS:
        for k in {'graph':('graph_ini',),'rbpf':('rbpf_ini','rbpf_yaml'),'ekf':('ekf_ini',)}[m]:
            check(k,[d for d in valid if d['metodo']==m],lambda d:conf_hash(d['manifest'],k))
    for key,rows in itertools.groupby(sorted(valid,key=lambda d:(d['mapa'],d['movimentacao'],d['repeticao'])),key=lambda d:(d['mapa'],d['movimentacao'],d['repeticao'])):
        check('Semente entre métodos '+str(key),list(rows),lambda d:d['manifest'].get('seed_incertezas'))
    for key,rows in itertools.groupby(sorted(valid,key=lambda d:(d['mapa'],d['movimentacao'],d['metodo'])),key=lambda d:(d['mapa'],d['movimentacao'],d['metodo'])):
        seeds=[d['manifest'].get('seed_incertezas') for d in rows]
        if len(set(seeds))!=len(seeds): conflicts.append('Sementes repetidas entre repetições '+str(key))
    for d in valid:
        notes.extend(f"Exp {d['id']}: {w}" for w in d['avisos'])
    if routes: notes.append('Falhas com aquisição válida são mantidas. Métricas de intervalo observado podem ter durações diferentes; resultados só de rotas concluídas pelo Nav2 são condicionais (viés de sobrevivência). Visitas físicas não exigem orientação; indeterminadas não viram sucesso ou falha.')
    if category=='movimentacoes': notes.append('Modalidades têm critérios de término distintos; comparação descritiva das métricas comuns, sem atribuição causal.')
    notes.append('Amostra pequena; estatística descritiva. Ausência não é zero. A auditoria usa artefatos processados e não certifica mensagens MCAP nem causa da falha.')
    status='incompleto' if len(valid)!=len(ids) else 'heterogeneo' if conflicts else 'descritivo_com_ressalvas'
    return dict(status=status,ids=ids,validos=[d['id'] for d in valid],conflitos=conflicts,avisos=notes)


def valor(d,k,scope):
    if d['status']!='valido': return None
    if scope=='rotas_concluidas_nav2' and d['logico'] is not True: return None
    if scope=='rotas_interrompidas' and d['logico'] is not False: return None
    if k.startswith('geometria_') and d['metricas'].get('geometria_status')!='ok': return None
    return num(d['metricas'].get(k))


def estatistica(label,ids,k,scope,values):
    v=values; mean=st.mean(v) if v else None; sd=st.stdev(v) if len(v)>1 else None; med=st.median(v) if v else None
    title,unit=METRICAS[k]
    return dict(grupo=label,ids=' '.join(map(str,ids)),metrica=k,descricao=title,unidade=unit,escopo=scope,n=len(v),n_planejado=len(ids),media=mean,dp=sd,mediana=med,minimo=min(v) if v else None,maximo=max(v) if v else None,cv_pct=100*sd/abs(mean) if sd is not None and mean else None,mad=st.median(abs(x-med) for x in v) if v else None)


def operacional(label,ids,data):
    valid=[data[i] for i in ids if data[i]['status']=='valido']; routes=[d for d in valid if d['movimentacao']=='rota_fixa']; fronts=[d for d in valid if d['movimentacao']=='fronteiras']
    lc=sum(d['logico'] is True for d in routes); pc=sum(d['fisico'] is True for d in routes); pf=sum(d['fisico'] is False for d in routes); unknown=len(routes)-pc-pf; fs=sum(d['logico'] is True and d['fisico'] is False for d in routes); l_unknown=sum(d['logico'] is True and d['fisico'] is None for d in routes)
    def pct(a,b): return 100*a/b if b else None
    return dict(grupo=label,ids=' '.join(map(str,ids)),n_planejados=len(ids),n_validos=len(valid),n_ausentes=sum(data[i]['status']=='ausente' for i in ids),n_invalidos=sum(data[i]['status']=='invalido_ou_inconclusivo' for i in ids),n_rotas_validas=len(routes),n_rotas_concluidas_nav2=lc,n_rotas_falhas=len(routes)-lc,taxa_conclusao_nav2_pct=pct(lc,len(routes)),n_rotas_fisicas_concluidas=pc,n_rotas_fisicas_nao_concluidas=pf,n_rotas_fisicas_indeterminadas=unknown,taxa_conclusao_fisica_pct=pct(pc,pc+pf),n_falsos_sucessos=fs,n_sucessos_nav2_fisico_indeterminado=l_unknown,taxa_falso_sucesso_pct=pct(fs,lc-l_unknown),n_janelas_fronteiras=len(fronts),n_janelas_sem_objetivo=sum(d['resultado']=='sem_objetivo' for d in fronts))


def metric_plan(ids,data,cat):
    modos={EXPECTED[i][1] for i in ids}
    keys=set(COMMON)
    if modos=={'fronteiras'}: keys|=FRONT_KEYS
    if modos=={'rota_fixa'}: keys|=ROTA_KEYS
    for k in METRICAS:
        if k not in keys: continue
        if k in CONCLUIDAS: yield k,'rotas_concluidas_nav2'
        elif k in FALHAS: yield k,'rotas_interrompidas'
        else:
            yield k,'intervalo_observado'
            if modos=={'rota_fixa'} and k in COMMON and not k.startswith('sensor_'):
                yield k,'rotas_concluidas_nav2'
                yield k,'rotas_interrompidas'


def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__); ap.add_argument('--workspace',type=Path,default=Path.home()/'tcc_slam_ws'); ap.add_argument('--simular',action='store_true'); ap.add_argument('--sem-graficos',action='store_true'); args=ap.parse_args(argv)
    jobs=plano(); assert len(jobs)==38 and sorted(EXPECTED)==list(range(101,164))
    if args.simular:
        for cat,name,gs in jobs: print(cat,name,gs)
        print('38 comparações: 21 repetições, 8 métodos, 9 movimentações; 63 IDs.')
        return 0
    ws=args.workspace.expanduser().resolve(); data={i:carregar(ws,i) for i in EXPECTED}
    if not args.sem_graficos:
        try:
            import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
        except ImportError:
            print('Matplotlib indisponível; use --sem-graficos ou instale no seu ambiente Python.',file=sys.stderr); return 2
    dest=ws/'results'/'comparacoes_101_163'/datetime.now().strftime('%Y%m%d_%H%M%S_%f'); dest.mkdir(parents=True)
    audits=[]
    for i,d in data.items():
        a=d['manifest']; z=d['metricas']; v=d['sensor']
        audits.append(dict(id=i,nominal=d['nominal'],metodo=d['metodo'],mapa=d['mapa'],movimentacao=d['movimentacao'],repeticao=d['repeticao'],status=d['status'],resultado_operacional=d['resultado'],motivo=a.get('motivo_encerramento'),causa_raiz=a.get('causa_raiz'),rota_concluida_nav2=d['logico'],rota_concluida_fisicamente=d['fisico'],duracao_s=z.get('experimento_duracao_analisada_s'),waypoints_previstos=z.get('rota_waypoints_planejados'),waypoints_alcancados=z.get('rota_waypoints_alcancados'),waypoints_visitados_gt=z.get('rota_waypoints_visitados_gt'),validacao_sensorial=v.get('status'),seed=a.get('seed_incertezas'),perfil_sha256=a.get('perfil_sensorial_sha256'),perfil_versao=get(a,'perfil_sensorial_parametros','versao'),nav2_sha256=conf_hash(a,'nav2_yaml'),sdf_sha256=conf_hash(a,'mundo_sdf'),modelo_sha256=conf_hash(a,'modelo_xacro'),rota_sha256=a.get('rota_sha256'),imu_consumidores=json.dumps(get(a,'consumidores_sensores_antes_gravacao','/imu/data'),ensure_ascii=False),erros='; '.join(d['erros']),avisos='; '.join(d['avisos'])))
    write_csv(dest/'auditoria.csv',audits,list(audits[0]))
    # Auditoria complementar dos pares nominais, sem produzir comparações causais.
    pairs=[]
    for i,d in data.items():
        diff=[]; unknown=[]; a=d['manifest']; n={}
        try:
            p=path_for(ws/'bags',i-100)
            if p is None: raise FileNotFoundError('manifesto nominal ausente')
            n=read_json(p/'manifest.json')
            if (n.get('slam_method'),str(n.get('map_id')),n.get('modo_experimento'))!=(d['metodo'],str(d['mapa']),d['movimentacao']): diff.append('identidade nominal')
            if n.get('perfil_sensores') not in (None,'nominal'): diff.append('perfil nominal')
            keys=['nav2_yaml','mundo_sdf','modelo_xacro']+(['frontier_explorer_py'] if d['movimentacao']=='fronteiras' else [])
            for k in keys:
                x,y=conf_hash(n,k),conf_hash(a,k)
                if not x or not y: unknown.append(k)
                elif x!=y: diff.append(k)
            k='rota_sha256' if d['movimentacao']=='rota_fixa' else 'duracao_configurada_s'
            if n.get(k) is None or a.get(k) is None: unknown.append(k)
            elif n[k]!=a[k]: diff.append(k)
        except Exception as e: unknown.append(str(e))
        pairs.append(dict(id_adverso=i,id_nominal=i-100,status='heterogeneo' if diff else 'nao_confirmado' if unknown or d['status']!='valido' else 'hashes_registrados_compativeis',divergencias='; '.join(diff),nao_confirmados='; '.join(unknown)))
    write_csv(dest/'auditoria_pares_nominais.csv',pairs,list(pairs[0]))
    fields=['grupo','ids','metrica','descricao','unidade','escopo','n','n_planejado','media','dp','mediana','minimo','maximo','cv_pct','mad']
    indfields=['grupo','id','metrica','escopo','valor','unidade']
    deltafields=['metrica','escopo','unidade','grupo_a','grupo_b','n_a','n_b','media_a','media_b','diferenca_b_menos_a','variacao_pct']
    opfields=list(operacional('x',[],data))
    allstats=[]; allops=[]; idx=[]
    for cat,name,gs in jobs:
        folder=dest/cat/name; folder.mkdir(parents=True)
        ids=[i for _,group in gs for i in group]; audit=audit_group(ids,data,cat); status=audit['status']
        statrows=[]; individuals=[]; deltas=[]; images=[]
        aggregate=gs+([('Todas as repetições',ids)] if cat=='repeticoes' else [])
        ops=[operacional(label,group,data) for label,group in aggregate]
        for k,scope in metric_plan(ids,data,cat):
            points=[]; unit=METRICAS[k][1]
            for label,group in gs:
                vals=[]
                for i in group:
                    x=valor(data[i],k,scope)
                    if x is not None:
                        vals.append(x); individuals.append(dict(grupo=label,id=i,metrica=k,escopo=scope,valor=x,unidade=unit))
                points.append(vals)
            if not any(points): continue
            statrows.extend(estatistica(label,group,k,scope,v) for (label,group),v in zip(gs,points))
            if cat=='repeticoes': statrows.append(estatistica('Todas as repetições',ids,k,scope,[x for v in points for x in v]))
            else:
                for a,b in itertools.combinations(range(len(gs)),2):
                    if points[a] and points[b]:
                        x,y=st.mean(points[a]),st.mean(points[b]); deltas.append(dict(metrica=k,escopo=scope,unidade=unit,grupo_a=gs[a][0],grupo_b=gs[b][0],n_a=len(points[a]),n_b=len(points[b]),media_a=x,media_b=y,diferenca_b_menos_a=y-x,variacao_pct=100*(y-x)/abs(x) if x else None))
            if not args.sem_graficos and k in PLOT and (scope=='intervalo_observado' or k in CONCLUIDAS|FALHAS):
                fig,ax=plt.subplots(figsize=(7.6,4.6))
                for j,v in enumerate(points):
                    if v:
                        ax.scatter([j+(h-(len(v)-1)/2)*.07 for h in range(len(v))],v,zorder=3)
                        ax.plot([j-.18,j+.18],[st.mean(v)]*2,color='black')
                        if len(v)>1: ax.errorbar(j,st.mean(v),yerr=st.stdev(v),fmt='none',capsize=5,color='black')
                ax.set_xticks(range(len(gs)),[f'{g[0]}\nn={len(v)}/{len(g[1])}' for g,v in zip(gs,points)])
                ax.set_ylabel(unit or 'Valor'); ax.set_title(METRICAS[k][0]+'\n'+scope.replace('_',' '),fontsize=11); ax.grid(axis='y',alpha=.25); fig.tight_layout(); fn=k+'__'+scope+'.png'; fig.savefig(folder/fn,dpi=125); plt.close(fig); images.append(fn)
        write_csv(folder/'estatisticas.csv',statrows,fields); write_csv(folder/'valores_individuais.csv',individuals,indfields); write_csv(folder/'diferencas.csv',deltas,deltafields); write_csv(folder/'operacionalidade.csv',ops,opfields)
        (folder/'auditoria.json').write_text(json.dumps(audit,ensure_ascii=False,indent=2),encoding='utf-8')
        html(folder/'relatorio.html',cat+' — '+name,'<p><a href="../../index.html">Voltar ao índice</a> · <a href="estatisticas.csv">CSV estatísticas</a> · <a href="operacionalidade.csv">CSV operacionalidade</a></p><div class="warn"><b>'+escape(status)+'</b><p>'+escape('; '.join(audit['conflitos']+audit['avisos']))+'</p></div><h2>Operacionalidade</h2><section>'+table(ops,opfields)+'</section><h2>Estatísticas por escopo</h2><section>'+table(statrows,fields)+'</section>'+''.join('<p><img src="'+escape(f)+'"></p>' for f in images))
        allstats.extend(dict(categoria=cat,comparacao=name,status=status,**r) for r in statrows); allops.extend(dict(categoria=cat,comparacao=name,status=status,**r) for r in ops)
        idx.append(dict(categoria=cat,comparacao=name,status=status,ids=' '.join(map(str,ids)),n_validos=len(audit['validos']),conflitos='; '.join(audit['conflitos'])))
        print(cat,name,status,flush=True)
    write_csv(dest/'resumo_comparacoes.csv',idx,list(idx[0])); write_csv(dest/'estatisticas_consolidadas.csv',allstats,['categoria','comparacao','status']+fields); write_csv(dest/'operacionalidade_consolidada.csv',allops,['categoria','comparacao','status']+opfields)
    counts={s:sum(d['status']==s for d in data.values()) for s in ('valido','ausente','invalido_ou_inconclusivo')}
    (dest/'resumo_execucao.json').write_text(json.dumps(dict(comparacoes=38,**counts,rotas_falhas_validas=sum(d['status']=='valido' and d['logico'] is False for d in data.values())),indent=2),encoding='utf-8')
    html(dest/'index.html','Comparações adversas — experimentos 101–163','<p>38 comparações planejadas. '+escape(str(counts))+'</p><div class="warn">Falhas funcionais com dados válidos permanecem na análise; tempos de conclusão e de falha são separados. Comparações descritivas; nenhuma atribuição automática de causalidade. O teste físico usa visitas de posição, não orientação nem segurança da missão.</div><p><a href="auditoria.csv">Auditoria individual</a> · <a href="auditoria_pares_nominais.csv">Compatibilidade histórica nominal</a> · <a href="estatisticas_consolidadas.csv">Estatísticas</a> · <a href="operacionalidade_consolidada.csv">Operacionalidade</a></p>'+''.join('<p><a href="'+r['categoria']+'/'+r['comparacao']+'/relatorio.html">'+escape(r['categoria']+' — '+r['comparacao'])+'</a> | '+escape(r['status'])+' | '+str(r['n_validos'])+' IDs válidos | '+escape(r['conflitos'])+'</p>' for r in idx))
    print('Resumo:',counts,'\nRelatórios:',dest/'index.html'); return 0

if __name__=='__main__': sys.exit(main())
