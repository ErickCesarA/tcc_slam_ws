"""Pré-validação sem modificar rosbag, manifesto ou eventos."""
import json,hashlib,math,re
from pathlib import Path
from matriz_tcc import EXPECTED, seed
PAT=re.compile(r'^(?:exp_(\d+)_mtd_(?:graph|rbpf|ekf)_time_(?:auto|[0-9]+(?:p[0-9]+)?)_map_[1-4]|experimento_(\d+))$')
def path_for(base,i):
    found=sorted(p for p in base.iterdir() if p.is_dir() and (m:=PAT.fullmatch(p.name)) and int(m.group(1) or m.group(2))==i) if base.is_dir() else []
    if len(found)>1: raise ValueError('ID ambíguo: '+', '.join(map(str,found)))
    return found[0] if found else None
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def read_json(p): return json.loads(p.read_text(encoding='utf-8-sig'))
def num(x):
    try:
        v=float(x); return v if math.isfinite(v) else None
    except (TypeError,ValueError): return None
class DadosInsuficientes(ValueError): pass
class Revisar(ValueError): pass
def exigir(cond,msg):
    if not cond: raise DadosInsuficientes(msg)
# Correspondências verificadas no arquivo manifestos_diagnostico.tar.gz.
# Somente estes pares de identidade e metadados originais são reconhecidos.
# Não modificar o manifesto em disco nem a semente efetivamente utilizada.
ALIASES_VERIFICADOS = {
    25: (225, 'exp_225_mtd_ekf_time_180_map_1', None, 'exp_025_mtd_ekf_time_180_map_1'),
    26: (226, 'exp_226_mtd_ekf_time_180_map_1', None, 'exp_026_mtd_ekf_time_180_map_1'),
    27: (227, 'exp_227_mtd_ekf_time_180_map_1', None, 'exp_027_mtd_ekf_time_180_map_1'),
    28: (228, 'exp_228_mtd_ekf_time_180_map_2', None, 'exp_028_mtd_ekf_time_180_map_2'),
    29: (229, 'exp_229_mtd_ekf_time_180_map_2', None, 'exp_029_mtd_ekf_time_180_map_2'),
    30: (230, 'exp_230_mtd_ekf_time_180_map_2', None, 'exp_030_mtd_ekf_time_180_map_2'),
    31: (231, 'exp_231_mtd_ekf_time_180_map_3', None, 'exp_031_mtd_ekf_time_180_map_3'),
    32: (232, 'exp_232_mtd_ekf_time_180_map_3', None, 'exp_032_mtd_ekf_time_180_map_3'),
    33: (233, 'exp_233_mtd_ekf_time_180_map_3', None, 'exp_033_mtd_ekf_time_180_map_3'),
    34: (234, 'exp_234_mtd_ekf_time_180_map_4', None, 'exp_034_mtd_ekf_time_180_map_4'),
    35: (235, 'exp_235_mtd_ekf_time_180_map_4', None, 'exp_035_mtd_ekf_time_180_map_4'),
    36: (236, 'exp_236_mtd_ekf_time_180_map_4', None, 'exp_036_mtd_ekf_time_180_map_4'),
    61: (261, 'exp_261_mtd_ekf_time_auto_map_1', None, 'exp_061_mtd_ekf_time_auto_map_1'),
    62: (262, 'exp_262_mtd_ekf_time_auto_map_1', None, 'exp_062_mtd_ekf_time_auto_map_1'),
    63: (263, 'exp_263_mtd_ekf_time_auto_map_1', None, 'exp_063_mtd_ekf_time_auto_map_1'),
    64: (264, 'exp_264_mtd_ekf_time_auto_map_2', None, 'exp_064_mtd_ekf_time_auto_map_2'),
    65: (265, 'exp_265_mtd_ekf_time_auto_map_2', None, 'exp_065_mtd_ekf_time_auto_map_2'),
    66: (266, 'exp_266_mtd_ekf_time_auto_map_2', None, 'exp_066_mtd_ekf_time_auto_map_2'),
    67: (267, 'exp_267_mtd_ekf_time_auto_map_3', None, 'exp_067_mtd_ekf_time_auto_map_3'),
    68: (268, 'exp_268_mtd_ekf_time_auto_map_3', None, 'exp_068_mtd_ekf_time_auto_map_3'),
    69: (269, 'exp_269_mtd_ekf_time_auto_map_3', None, 'exp_069_mtd_ekf_time_auto_map_3'),
    70: (270, 'exp_270_mtd_ekf_time_auto_map_4', None, 'exp_070_mtd_ekf_time_auto_map_4'),
    71: (271, 'exp_271_mtd_ekf_time_auto_map_4', None, 'exp_071_mtd_ekf_time_auto_map_4'),
    72: (272, 'exp_272_mtd_ekf_time_auto_map_4', None, 'exp_072_mtd_ekf_time_auto_map_4'),
    123: (123, 'exp_123_mtd_rbpf_time_180_map_4', 25, 'exp_123_mtd_rbpf_time_180_map_4'),
    125: (325, 'exp_325_mtd_ekf_time_180_map_1', 25, 'exp_125_mtd_ekf_time_180_map_1'),
    126: (326, 'exp_326_mtd_ekf_time_180_map_1', 25, 'exp_126_mtd_ekf_time_180_map_1'),
    127: (327, 'exp_327_mtd_ekf_time_180_map_1', 25, 'exp_127_mtd_ekf_time_180_map_1'),
    128: (328, 'exp_328_mtd_ekf_time_180_map_2', 25, 'exp_128_mtd_ekf_time_180_map_2'),
    129: (329, 'exp_329_mtd_ekf_time_180_map_2', 25, 'exp_129_mtd_ekf_time_180_map_2'),
    130: (330, 'exp_330_mtd_ekf_time_180_map_2', 25, 'exp_130_mtd_ekf_time_180_map_2'),
    131: (331, 'exp_331_mtd_ekf_time_180_map_3', 25, 'exp_131_mtd_ekf_time_180_map_3'),
    132: (332, 'exp_332_mtd_ekf_time_180_map_3', 25, 'exp_132_mtd_ekf_time_180_map_3'),
    133: (333, 'exp_333_mtd_ekf_time_180_map_3', 25, 'exp_133_mtd_ekf_time_180_map_3'),
    134: (334, 'exp_334_mtd_ekf_time_180_map_4', 25, 'exp_134_mtd_ekf_time_180_map_4'),
    135: (335, 'exp_335_mtd_ekf_time_180_map_4', 25, 'exp_135_mtd_ekf_time_180_map_4'),
    136: (336, 'exp_336_mtd_ekf_time_180_map_4', 25, 'exp_136_mtd_ekf_time_180_map_4'),
    161: (337, 'exp_337_mtd_ekf_time_auto_map_1', 61, 'exp_161_mtd_ekf_time_auto_map_1'),
    162: (362, 'exp_362_mtd_ekf_time_auto_map_1', 25, 'exp_162_mtd_ekf_time_auto_map_1'),
    163: (363, 'exp_363_mtd_ekf_time_auto_map_1', 25, 'exp_163_mtd_ekf_time_auto_map_1'),
    164: (364, 'exp_364_mtd_ekf_time_auto_map_2', 25, 'exp_164_mtd_ekf_time_auto_map_2'),
    165: (365, 'exp_365_mtd_ekf_time_auto_map_2', 25, 'exp_165_mtd_ekf_time_auto_map_2'),
    166: (366, 'exp_366_mtd_ekf_time_auto_map_2', 25, 'exp_166_mtd_ekf_time_auto_map_2'),
    167: (367, 'exp_367_mtd_ekf_time_auto_map_3', 25, 'exp_167_mtd_ekf_time_auto_map_3'),
    168: (368, 'exp_368_mtd_ekf_time_auto_map_3', 25, 'exp_168_mtd_ekf_time_auto_map_3'),
    169: (369, 'exp_369_mtd_ekf_time_auto_map_3', 25, 'exp_169_mtd_ekf_time_auto_map_3'),
    170: (370, 'exp_370_mtd_ekf_time_auto_map_4', 25, 'exp_170_mtd_ekf_time_auto_map_4'),
    171: (371, 'exp_371_mtd_ekf_time_auto_map_4', 25, 'exp_171_mtd_ekf_time_auto_map_4'),
    172: (372, 'exp_372_mtd_ekf_time_auto_map_4', 25, 'exp_172_mtd_ekf_time_auto_map_4'),
 }

def identidade_auditada(i,b,a):
    m,modo,w,rep=EXPECTED[i]; adv=i>100
    if (a.get('slam_method'),num(a.get('map_id')),a.get('modo_experimento'))!=(m,w,modo):
        raise Revisar('Método, mapa ou movimentação do manifesto diverge da matriz')
    orig=num(a.get('experimento')); nom=a.get('experimento_nominal')
    alias=(orig!=i or (adv and nom is not None and num(nom)!=i-100))
    avisos=[]
    if alias:
        esperado=ALIASES_VERIFICADOS.get(i)
        observado=(orig,a.get('nome_pasta'),nom,b.name)
        if esperado is None or observado!=esperado:
            raise Revisar(f'Identidade não reconhecida: {observado!r}; esperado {esperado!r}')
        if orig!=i:
            avisos.append(f'ID de aquisição {int(orig)} associado ao ID definitivo {i} por correspondência verificada; manifesto original preservado')
        if adv and nom is not None and num(nom)!=i-100:
            avisos.append(f'Referência nominal registrada {nom}; referência da matriz {i-100}; contraste por grupo, não pareamento confirmado')
    if adv and a.get('seed_incertezas')!=seed(i):
        avisos.append(f'Semente efetiva {a.get("seed_incertezas")} difere da planejada {seed(i)}; preservar valor efetivo')
    return avisos

def preflight(ws,i):
    m,modo,w,rep=EXPECTED[i]; adv=i>100
    try: b=path_for(ws/'bags',i)
    except ValueError as e: raise Revisar(str(e)) from e
    if b is None:
        nested=[str(p) for p in (ws/'bags').glob('*/*') if p.is_dir() and (match:=PAT.fullmatch(p.name)) and int(match.group(1) or match.group(2))==i]
        if nested: raise Revisar('Pasta aninhada: '+', '.join(nested))
        raise DadosInsuficientes('Pasta bags ausente')
    try: a=read_json(b/'manifest.json')
    except (OSError,ValueError) as e: raise DadosInsuficientes('Manifest ausente ou ilegível: '+str(e)) from e
    identidade_auditada(i,b,a)
    if adv:
        if a.get('perfil_sensores')!='adverso' or a.get('incertezas') is not True: raise Revisar('Perfil adverso não confirmado')
    elif a.get('perfil_sensores') not in (None,'nominal') or a.get('incertezas') not in (None,False): raise Revisar('Perfil nominal incompatível')
    exigir(a.get('estado_execucao') in ('gravacao_concluida','analisado'),'Manifest não registra aquisição concluída: '+str(a.get('estado_execucao')))
    legacy=a.get('versao_aquisicao') is None and not adv
    if not legacy and a.get('versao_aquisicao')!='intervalo_monitor_v1': raise Revisar('Versão de aquisição não reconhecida; não inferir eventos')
    if modo=='fronteiras' and num(a.get('duracao_configurada_s'))!=180: raise Revisar('Duração configurada diferente de 180 s')
    if legacy:
        # O analisador original admite formato antigo: usa eventos/clock/poses da bag.
        # Não se cria journal fictício nem se inventam timestamps.
        if modo=='rota_fixa':
            exigir(a.get('rota_concluida') is True,'Rota legada sem conclusão documentada; falta protocolo para falha parcial')
            exigir(bool(a.get('rota_sha256')),'Hash da rota ausente')
    else:
        t0,t1,tf=(num(a.get(k)) for k in ('inicio_simulado_s','fim_previsto_simulado_s','fim_observado_simulado_s'))
        exigir(None not in (t0,t1,tf) and 0<t0<t1 and tf>=t1-(.15 if modo=='rota_fixa' else .1),'Intervalo oficial ausente/incompleto')
        if modo=='fronteiras':
            if num(a.get('duracao_configurada_s'))!=180: raise Revisar('Duração configurada diferente de 180 s')
            exigir(abs(t1-t0-180)<.00001,'Janela oficial diferente de 180 s')
        try:
            j=b/'eventos_monitor.json'; ev=read_json(j)
            exigir(sha(j)==a.get('eventos_monitor_sha256') and ev.get('versao')==1 and isinstance(ev.get('eventos'),list) and len(ev['eventos'])==a.get('eventos_monitor_quantidade'),'Journal de eventos não confere com manifest')
            ev=ev['eventos']; exigir(all(isinstance(e,dict) and isinstance(e.get('event'),str) and num(e.get('timestamp')) is not None for e in ev),'Eventos inválidos')
        except (OSError,ValueError) as e: raise DadosInsuficientes('Registro de eventos inválido: '+str(e)) from e
        start=a.get('inicio_evento_tipo','GOAL_SENT'); sent=[e for e in ev if e['event']=='GOAL_SENT']; starts=[e for e in ev if e['event']==start]
        exigir(bool(starts) and abs(float(starts[0]['timestamp'])-t0)<1e-6,'Início oficial não confirmado')
        if start=='EXPLORATION_STARTED': exigir(modo=='fronteiras' and a.get('resultado_operacional')=='sem_objetivo' and not any(float(e['timestamp'])<=t1 for e in sent),'Janela sem objetivo incoerente')
        else:
            exigir(start=='GOAL_SENT' and bool(sent) and sent[0].get('waypoint_index' if modo=='rota_fixa' else 'goal_id')==1,'Primeiro objetivo não registrado')
        if modo=='rota_fixa':
            log=a.get('rota_concluida'); exigir(isinstance(log,bool),'Conclusão lógica não documentada')
            term='ROUTE_COMPLETED' if log else 'ROUTE_FAILED'; oposto='ROUTE_FAILED' if log else 'ROUTE_COMPLETED'
            finais=[e for e in ev if e['event']==term]
            exigir(bool(finais) and abs(float(finais[-1]['timestamp'])-t1)<1e-6 and not any(e['event']==oposto and float(e['timestamp'])<=t1 for e in ev),'Evento terminal ausente ou contraditório')
            if not log: exigir(a.get('resultado_operacional')=='falha_funcional','Falha de rota sem classificação documentada')
            exigir(bool(a.get('rota_sha256')),'Hash da rota ausente')
    bag=b/'dados/ground_truth'; meta=bag/'metadata.yaml'
    if not meta.is_file(): raise DadosInsuficientes('metadata.yaml ausente: '+str(meta))
    try: import yaml
    except ImportError as e: raise Revisar('PyYAML indisponível; instale python3-yaml') from e
    try:
        info=yaml.safe_load(meta.read_text())['rosbag2_bagfile_information']
        storage=info.get('storage_identifier'); exigir(storage in ('mcap','sqlite3'),'Formato de bag não suportado')
        files=info.get('relative_file_paths'); exigir(isinstance(files,list) and bool(files),'Nenhum arquivo de dados listado')
        for f in files:
            p=(bag/f).resolve(); exigir(p.is_relative_to(bag.resolve()) and p.is_file() and p.stat().st_size>0,'Arquivo de dados ausente/vazio: '+str(f))
        counts={t['topic_metadata']['name']:int(t['message_count']) for t in info['topics_with_message_count']}
        required={'/clock':2,'/odom':2,'/ground_truth/odom':2,'/tf':2,'/scan':1,'/imu/data':1,'/tf_static':1}
        if legacy: required['/exploration/events']=1
        if adv: required.update({'/raw/scan':1,'/raw/imu/data':1,'/raw/odom':2,'/raw/tf':1,'/sensor_uncertainty/status':1})
        missing=[f'{k} ({counts.get(k,0)})' for k,n in required.items() if counts.get(k,0)<n]
        exigir(not missing,'Tópicos insuficientes: '+', '.join(missing))
        # O journal pode recuperar eventos perdidos na bag. /map ausente pode ser falha funcional;
        # não se presume zero de erro, nem se rejeita automaticamente.
        return b,a,bag,storage,counts
    except (OSError,KeyError,TypeError,ValueError,yaml.YAMLError) as e: raise DadosInsuficientes('Metadata/arquivos da bag inválidos: '+str(e)) from e
