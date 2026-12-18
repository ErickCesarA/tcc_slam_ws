#!/usr/bin/env python3
"""Auditoria independente das mensagens nominais e adversas gravadas, por timestamp de sensor.
Nao depende do Gazebo ativo; nao usa ground truth para produzir dados perturbados.
Resultado ok certifica verificacoes preliminares de integridade, nao desempenho SLAM.
"""
import argparse
from collections import defaultdict
import json
import math
from pathlib import Path
import numpy as np
from experimento_paths import localizar_experimento


def key(msg):
    return int(msg.header.stamp.sec)*10**9+int(msg.header.stamp.nanosec)

def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def wrap(x): return np.arctan2(np.sin(x),np.cos(x))
def vec(v): return np.array([v.x,v.y,v.z],dtype=float)
def pose(p): return np.array([p.position.x,p.position.y,p.position.z,yaw(p.orientation)])
def tf_pose(tr): return np.array([tr.transform.translation.x,tr.transform.translation.y,tr.transform.translation.z,yaw(tr.transform.rotation)])
def info(x):
    x=np.asarray(x,dtype=float); x=x[np.isfinite(x)]
    return {"n":int(x.size),"media":float(x.mean()) if x.size else None,"dp":float(x.std(ddof=1)) if x.size>1 else None,
            "rmse":float(np.sqrt(np.mean(x*x))) if x.size else None,"max_abs":float(np.max(np.abs(x))) if x.size else None}
def freq(d):
    t=np.sort(list(d)); return float(1e9/np.median(np.diff(t))) if len(t)>1 and np.median(np.diff(t))>0 else None

def audit(man,data,status,tf):
    p=man['perfil_sensorial_parametros']; sha=man['perfil_sensorial_sha256']; seed=man['seed_incertezas']
    checks={}; warnings=[]; report={"perfil_sha256":sha,"seed":seed,"verificacoes":checks,"avisos":warnings}
    checks['status_perfil_seed']=bool(status and all((man.get('versao_protocolo') not in ('bateria_oficial_v1','bateria_oficial_v2') or s.get('mode')=='adverso') and s.get('profile_sha256')==sha and s.get('seed')==seed and s.get('profile')==p for s in status))
    checks['status_final_disponivel']=bool(status)
    last=status[-1] if status else man.get('status_sensorial_final') or {}
    checks['status_sem_reset']=bool(status and all(all(s.get('count',{}).get(k,0)>=status[i-1].get('count',{}).get(k,0) for k in ('scan','imu','odom')) for i,s in enumerate(status) if i))
    checks['status_modelos_ativos']=all(last.get('count',{}).get(k,0)>0 for k in ('scan','imu','odom','tf_raw_odom'))
    report['status_final']=last
    pairs={}
    for s in ('scan','imu/data','odom'):
        a=data.get('/raw/'+s,{}); b=data.get('/'+s,{})
        ts=sorted(a.keys() & b.keys()); union=a.keys() | b.keys()
        pairs[s]=ts
        ratio=len(ts)/len(union) if union else 0.
        report[s]={'n_raw':len(a),'n_perturbado':len(b),'n_pares':len(ts),'fracao_pareada':ratio,'hz_raw':freq(a),'hz_perturbado':freq(b)}
        checks['pareamento_'+s]=len(ts)>=2 and ratio>=.95
        if ratio<.99: warnings.append(f'{s}: pareamento {ratio:.1%}; consultar timestamps e perdas.')
    # LiDAR: conservacao da estrutura e reducao do alcance; NaN nao vira hit artificial.
    n_eligible=0; n_lost=0; n_far=0; n_far_nan=0; noise=[]; lidar_ok=True
    c=p['lidar']; sigma=c['range_noise_std_m']
    for t in pairs['scan']:
        a=data['/raw/scan'][t]; b=data['/scan'][t]
        raw,out=a['ranges'],b['ranges']; rmin=a['range_min']; eff=a['range_max']*c['effective_range_factor']
        if len(raw)!=len(out) or abs(b['range_max']-eff)>1e-5 or a['structure']!=b['structure']:
            lidar_ok=False; continue
        valid=np.isfinite(raw)&(raw>=rmin)&(raw<a['range_max'])
        far=valid&(raw>=eff); n_far+=int(far.sum()); n_far_nan+=int(np.isnan(out[far]).sum())
        if not np.all(np.isnan(out[far])) or np.any(np.isfinite(out[valid]) & ((out[valid]<rmin-1e-6)|(out[valid]>eff+1e-6))): lidar_ok=False
        if man.get('versao_protocolo') in ('relay_sensorial_comum_v1','bateria_oficial_v1','bateria_oficial_v2') and not np.all(np.isnan(out[~valid])):
            lidar_ok=False
        safe=valid&(raw>=rmin+4*sigma)&(raw<eff-4*sigma)
        n_eligible+=int(safe.sum()); n_lost+=int(np.isnan(out[safe]).sum())
        retained=safe & np.isfinite(out); noise.extend((out[retained]-raw[retained]).tolist())
    report['scan'].update({'feixes_elegiveis_longe_limites':n_eligible,'dropout_observado':n_lost/n_eligible if n_eligible else None,
                           'feixes_atenuados':n_far,'feixes_atenuados_nan':n_far_nan,'residuo_distancia_m':info(noise)})
    checks['lidar_limites_estrutura']=bool(pairs['scan'] and lidar_ok)
    if n_eligible>=1000:
        dropout=n_lost/n_eligible
        dp=report['scan']['residuo_distancia_m']['dp']
        if abs(dropout-c['dropout_probability'])>.02 or dp is None or abs(dp-sigma)>.008:
            warnings.append('Estatistica LiDAR fora da faixa piloto; investigar antes da bateria definitiva.')
    else: warnings.append('Poucos feixes elegiveis para confirmar estatisticamente dropout/ruido.')
    # IMU: remove sinusoidais/bias configurados para medir ruido residual.
    ar=[]; wr=[]; imu_ok=True; c=p['imu']; ph=np.asarray(last.get('imu_phases',[])); bias=np.asarray(last.get('imu_bias_rad_s',[])); origin=last.get('imu_origin_s')
    if ph.shape==(2,3) and bias.shape==(3,) and origin is not None:
        for t in pairs['imu/data']:
            a,b=data['/raw/imu/data'][t],data['/imu/data'][t]
            if not np.all(np.isfinite(b['a'])) or not np.all(np.isfinite(b['w'])) or a['orientation']!=b['orientation'] or a['frame']!=b['frame']: imu_ok=False
            phase=2*np.pi*c['vibration_frequency_hz']*(t/1e9-origin)+ph
            ar.extend((b['a']-a['a']-c['acceleration_amplitude_m_s2']*np.sin(phase[0])).tolist())
            wr.extend((b['w']-a['w']-c['angular_amplitude_rad_s']*np.sin(phase[1])-bias).tolist())
    else: imu_ok=False
    report['imu/data'].update({'ruido_residual_aceleracao':info(ar),'ruido_residual_giroscopio':info(wr),'bias_rad_s':bias.tolist(),'frequencia_modelada_hz':c['vibration_frequency_hz']})
    checks['imu_estrutura']=bool(pairs['imu/data'] and imu_ok)
    for vals,expected,label in ((ar,c['acceleration_noise_std_m_s2'],'acelerometro'),(wr,c['angular_noise_std_rad_s'],'giroscopio')):
        if len(vals)>=100 and abs(np.std(vals,ddof=1)-expected)>max(.003,.25*expected): warnings.append(f'Ruido residual {label} fora da faixa piloto.')
    hz=report['imu/data']['hz_raw']
    if hz is None or hz<=2*c['vibration_frequency_hz']: warnings.append('Frequencia real da IMU insuficiente para evitar aliasing de 15 Hz.')
    # Odometria/TF: comparar TODOS os elos canonicos presentes, inclusive duplicatas.
    od=data.get('/odom',{}); ts=set(od)&set(tf); total=set(od)|set(tf)
    errs=[]; ang=[]
    for t in ts:
        for tr in tf[t]:
            errs.append(float(np.linalg.norm(od[t]['pose'][:3]-tr[:3]))); ang.append(float(abs(wrap(od[t]['pose'][3]-tr[3]))))
    report['odom'].update({'n_tf_stamps':len(tf),'n_tf_pareados':len(ts),'fracao_tf_pareada':len(ts)/len(total) if total else 0.,
                           'erro_tf_posicao_m':info(errs),'erro_tf_yaw_rad':info(ang),'tf_duplicados':sum(len(v)-1 for v in tf.values()),
                           'escala_rodas_R_L':last.get('wheel_scale_R_L'),'eventos_slip':last.get('slip_events',[])})
    checks['odom_tf_coerentes']=bool(ts and len(ts)/len(total)>=.95 and max(errs)<=1e-6 and max(ang)<=1e-6)
    if man.get('versao_protocolo') in ('relay_sensorial_comum_v1','bateria_oficial_v1','bateria_oficial_v2'):
        checks['odom_tf_sem_duplicatas']=all(len(v)==1 for v in tf.values())
    checks['odom_frames']=all(x['frames']==('odom','base_link') for k in ('/raw/odom','/odom') for x in data.get(k,{}).values())
    # Reconstrucao independente do incremento esperado com o estado sorteado.
    # Usa a pose anterior perturbada como condicao inicial; exclui pares nao consecutivos.
    raw=data.get('/raw/odom',{}); common=pairs['odom']; c=p['odometry']; scale=np.asarray(last.get('wheel_scale_R_L',[])); slip=last.get('slip_events',[])
    ep=[]; ey=[]; ev=[]
    if scale.shape==(2,):
        union=sorted(set(raw)|set(od))
        for t0,t1 in zip(union,union[1:]):
            if t0 not in raw or t0 not in od or t1 not in raw or t1 not in od: continue
            dt=(t1-t0)/1e9
            if dt<=0: continue
            a,b=raw[t0]['pose'],raw[t1]['pose']; prev=od[t0]['pose']; out=od[t1]['pose']
            theta=float(wrap(b[3]-a[3])); mid=a[3]+theta/2
            v=b[:2]-a[:2]; H=np.sinc(theta/(2*np.pi))
            s=float((v[0]*np.cos(mid)+v[1]*np.sin(mid))/H); lat=float((-v[0]*np.sin(mid)+v[1]*np.cos(mid))/H)
            add=np.zeros(2)
            for e in slip:
                # Integracao exata em intervalos de transicao do evento.
                d=max(0.,min(t1/1e9,e['end_s'])-max(t0/1e9,e['start_s']))
                add[e['wheel']]+=d*e['extra']/dt
            dr,dl=np.array([s+c['wheel_separation_m']*theta/2,s-c['wheel_separation_m']*theta/2])*(scale+add)
            ds=(dr+dl)/2; dtheta=(dr-dl)/c['wheel_separation_m']; m=prev[3]+dtheta/2; H2=np.sinc(dtheta/(2*np.pi))
            xy=prev[:2]+H2*np.array([ds*np.cos(m)-lat*np.sin(m),ds*np.sin(m)+lat*np.cos(m)])
            ep.append(float(np.linalg.norm(xy-out[:2]))); ey.append(float(abs(wrap(prev[3]+dtheta-out[3]))))
            ev.append(float(np.linalg.norm(np.array([ds/dt,lat/dt,dtheta/dt])-od[t1]['twist'])))
    report['odom'].update({'residuo_modelo_incremental_pos_m':info(ep),'residuo_modelo_incremental_yaw_rad':info(ey),'residuo_modelo_twist':info(ev)})
    checks['odom_modelo_incremental']=bool(ep and max(ep)<=1e-5 and max(ey)<=1e-5 and max(ev)<=1e-4)
    report['status']='ok' if all(checks.values()) else 'inconclusivo'
    report['escopo']='Integridade e coerencia das perturbacoes; estatisticas descritivas de piloto. Nao certifica desempenho SLAM nem causalidade.'
    return report


def audit_nominal(man, data, status, tf):
    """Compara dados do relay nominal com dados raw, sem ground truth."""
    checks = {}; report = {"verificacoes": checks, "avisos": [], "modo": "nominal"}
    sha=man.get("hashes_configuracao_instalada_sha256", {}).get("perfil_sensorial")
    checks["status_modo_seed"] = bool(status and all(
        x.get("mode") == "nominal" and x.get("seed") == man.get("seed_experimental")
        and x.get("profile_sha256") == sha for x in status))
    checks["status_sem_reset"] = bool(status and all(
        all(b.get("count",{}).get(k,0)>=a.get("count",{}).get(k,0) for k in ("scan","imu","odom"))
        for a,b in zip(status,status[1:])))
    def equal(a,b):
        return np.array_equal(np.asarray(a),np.asarray(b),equal_nan=True)
    for sensor in ("scan","imu/data","odom"):
        raw, out = data.get("/raw/"+sensor,{}),data.get("/"+sensor,{})
        ts = sorted(raw.keys() & out.keys())
        union = raw.keys() | out.keys()
        ratio = len(ts)/len(union) if union else 0.
        report[sensor] = {"n_raw":len(raw),"n_nominal":len(out),"n_pares":len(ts),
                          "fracao_pareada":ratio,"hz_raw":freq(raw),"hz_nominal":freq(out)}
        checks["pareamento_"+sensor] = len(ts)>=2 and ratio>=.95
        good = bool(ts)
        for t in ts:
            a,b=raw[t],out[t]
            if sensor=="scan":
                valid = np.isfinite(a["ranges"]) & (a["ranges"]>=a["range_min"]) & (a["ranges"]<a["range_max"])
                expected=np.where(valid,a["ranges"],np.nan)
                good &= (equal(expected,b["ranges"]) and a["structure"]==b["structure"]
                         and a["range_max"]==b["range_max"])
            elif sensor=="imu/data":
                good &= (a["frame"]==b["frame"] and equal(a["orientation"],b["orientation"])
                         and equal(a["a"],b["a"]) and equal(a["w"],b["w"]))
            else:
                good &= (a["frames"]==b["frames"]==("odom","base_link")
                         and equal(a["pose"],b["pose"]) and equal(a["twist"],b["twist"]))
        checks["identidade_"+sensor]=bool(good)
    od=data.get("/odom",{}); ts=set(od)&set(tf); union=set(od)|set(tf)
    checks["odom_tf_coerentes"]=bool(ts and len(ts)/len(union)>=.95 and
        all(len(tf[t])==1 and np.allclose(tf[t][0][:3],od[t]["pose"][:3],atol=1e-6,rtol=0)
            and abs(wrap(tf[t][0][3]-od[t]["pose"][3]))<=1e-6 for t in ts))
    report["status"]="ok" if all(checks.values()) else "inconclusivo"
    report["escopo"]="Identidade do relay nominal e canonicalizacao LiDAR; nao certifica desempenho SLAM."
    return report


def main():
    ap=argparse.ArgumentParser(description=__doc__); ap.add_argument('numero',type=int,nargs='?'); ap.add_argument('--workspace',type=Path,default=Path(__file__).resolve().parent); ap.add_argument('--ensaio',type=Path); ap.add_argument('--saida',type=Path); args=ap.parse_args()
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    if args.ensaio is not None:
        if args.numero is not None or args.saida is None: ap.error('--ensaio exige --saida e dispensa numero')
        bagdir,res=args.ensaio,args.saida
        if res.resolve().is_relative_to(bagdir.resolve()): ap.error('Saida nao pode alterar a aquisicao')
    else:
        if args.numero is None or args.saida is not None: ap.error('Informe numero ou --ensaio e --saida')
        ws=args.workspace.expanduser(); bagdir,res=localizar_experimento(ws,args.numero)
    man=json.loads((bagdir/'manifest.json').read_text())
    numero=man.get('experimento',args.numero)
    if man.get('perfil_sensores') not in ('nominal','adverso'): raise ValueError('Perfil desconhecido')
    data=defaultdict(dict); status=[]; tf=defaultdict(list)
    official_lo=int(round(float(man['inicio_simulado_s'])*1e9)); official_hi=int(round(float(man['fim_previsto_simulado_s'])*1e9))
    # Aquisicao inclui margem de prontidao e drenagem. Uma rejeicao imediata
    # pode ter menos que 2 scans no intervalo oficial, mas dados sensoriais
    # pre/post verificaveis. Registrar ambas as janelas, sem alterar metricas SLAM.
    lo=max(0,official_lo-10**9); hi=official_hi+10**9
    r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=str(bagdir/'dados/ground_truth'),storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
    selected={'/scan','/raw/scan','/imu/data','/raw/imu/data','/odom','/raw/odom','/tf','/sensor_uncertainty/status'}
    types={x.name:x.type for x in r.get_all_topics_and_types() if x.name in selected}
    classes={n:get_message(t) for n,t in types.items()}
    r.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    while r.has_next():
        topic,raw,_=r.read_next()
        # O filtro do storage pode entregar mensagens de outros canais.
        # Nunca desserializar um topico que nao pertence a auditoria sensorial.
        if topic not in classes:
            continue
        msg=deserialize_message(raw,classes[topic])
        if topic=='/sensor_uncertainty/status':
            status.append(json.loads(msg.data)); continue
        if topic=='/tf':
            for tr in msg.transforms:
                if tr.header.frame_id.lstrip('/')=='odom' and tr.child_frame_id.lstrip('/')=='base_link' and lo<=key(tr)<=hi: tf[key(tr)].append(tf_pose(tr))
            continue
        t=key(msg)
        if not lo<=t<=hi: continue
        if topic.endswith('/scan'):
            data[topic][t]={'ranges':np.asarray(msg.ranges,dtype=np.float64),'range_min':msg.range_min,'range_max':msg.range_max,
                'structure':(msg.header.frame_id,msg.range_min,msg.angle_min,msg.angle_max,msg.angle_increment,msg.time_increment,msg.scan_time,len(msg.intensities))}
        elif topic.endswith('/imu/data'):
            q=msg.orientation; data[topic][t]={'a':vec(msg.linear_acceleration),'w':vec(msg.angular_velocity),'orientation':(q.x,q.y,q.z,q.w),'frame':msg.header.frame_id}
        else:
            data[topic][t]={'pose':pose(msg.pose.pose),'frames':(msg.header.frame_id,msg.child_frame_id),'twist':np.array([msg.twist.twist.linear.x,msg.twist.twist.linear.y,msg.twist.twist.angular.z])}
    report=(audit(man,data,status,tf) if man['perfil_sensores']=='adverso' else audit_nominal(man,data,status,tf)); report['experimento']=numero; report['intervalo_oficial_s']=[official_lo/1e9,official_hi/1e9]; report['janela_validacao_sensorial_s']=[lo/1e9,hi/1e9]; report['topicos_presentes']=sorted(types)
    res.mkdir(parents=True,exist_ok=True); out=res/'validacao_sensorial.json'; out.write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    print(f"Validacao sensorial: {report['status']} | {out}")
    for k,v in report['verificacoes'].items(): print(f'{k}: {v}')
    for w in report['avisos']: print('AVISO:',w)
    # O executor verifica status no JSON; nao confundir efeito estocastico com erro de programa.
    return 0

if __name__=='__main__': raise SystemExit(main())
