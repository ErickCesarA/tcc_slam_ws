#!/usr/bin/env python3
"""Post-acquisition integrity only. No SLAM scoring or algorithm-dependent filtering."""
from __future__ import annotations
import argparse
import json
from collections import Counter,defaultdict
import math
from pathlib import Path
import statistics
from protocolo_oficial import atomic, read, sha

def stamp(msg):
    return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec

def window_stats(values,start,end,min_hz):
    values=sorted(set(t for t in values if start-500_000_000 <= t <= end+500_000_000))
    duration=(end-start)/1e9
    hz=len([t for t in values if start<=t<=end])/duration if duration>0 else 0.
    gap=max((b-a for a,b in zip(values,values[1:])),default=0)/1e9
    return {"n":len(values),"hz":hz,"max_gap_s":gap,
            "covered":bool(values and values[0]<=start+500_000_000 and values[-1]>=end-500_000_000),
            "ok":bool(values and values[0]<=start+500_000_000 and values[-1]>=end-500_000_000
                      and hz>=min_hz and gap<=1.0)}

def evaluate(stamps,clock,counts,events,monitor,manifest,boot,tf_dups=0):
    obs=manifest["observacao"];start=obs["inicio_simulado_s"];end=obs["fim_previsto_simulado_s"]
    checks={}; details={}; warnings=[]
    if not (isinstance(start,(int,float)) and isinstance(end,(int,float)) and
            math.isfinite(start) and math.isfinite(end) and end>start):
        return {"status":"inconclusivo","category":"inconclusivo","reason":"intervalo invalido"}
    # Core data must span bootstrap AND the observed interval. Do not invent any poses.
    if boot and boot.get("start_sim_s") is not None:
        start=min(start,boot["start_sim_s"])
    lo,hi=int(round(start*1e9)),int(round(end*1e9))
    # Sampling floors are preregistered acquisition criteria, not SLAM accuracy.
    for topic,floor in (("/raw/scan",8),("/scan",8),("/raw/imu/data",40),("/imu/data",40),
                         ("/raw/odom",5),("/odom",5),("/ground_truth/odom",5),("/tf_odom",5)):
        d=window_stats(stamps.get(topic,[]),lo,hi,floor)
        details[topic]=d;checks["cobertura_"+topic]=d["ok"]
    for a,b in (("/raw/scan","/scan"),("/raw/imu/data","/imu/data"),("/raw/odom","/odom"),("/odom","/tf_odom")):
        x={i for i in stamps.get(a,[]) if lo<=i<=hi};y={i for i in stamps.get(b,[]) if lo<=i<=hi}
        ratio=len(x&y)/len(x|y) if x|y else 0.
        details[a+"__"+b]={"paired":len(x&y),"ratio":ratio}
        checks["pareamento_"+a+"__"+b]=ratio>=.95 and bool(x&y)
    checks["clock_sem_reset"]=bool(clock and all(b>=a-1_000_000 for a,b in zip(clock,clock[1:])))
    checks["clock_cobertura"]=bool(clock and min(clock)<=lo and max(clock)>=hi-100_000_000)
    checks["tf_static"]=counts.get("/tf_static",0)>0
    checks["status_sensorial"]=counts.get("/sensor_uncertainty/status",0)>0
    checks["tf_odom_sem_duplicatas"]=tf_dups==0
    failed=[k for k,v in checks.items() if not v]
    if failed:
        return {"status":"inconclusivo","category":"infraestrutura","reason":"dados centrais incompletos/coerencia temporal",
                "checks":checks,"failed":failed,"details":details}
    # Navigation event provenance; no fabricated event. Failure before navigation
    # can be accepted only if the monitor has already classified it from evidence.
    kind=obs.get("inicio_evento_tipo")
    same=lambda a,b: a.get("event")==b.get("event") and a.get("timestamp")==b.get("timestamp")
    if kind in ("EXPLORATION_STARTED","ROUTE_STARTED"):
        ms=[e for e in monitor if e.get("event")==kind]
        checks["evento_inicio"]=len(ms)==1 and any(same(ms[0],b) for b in events)
    terminal=[e for e in monitor if e.get("event") in ("ROUTE_COMPLETED","ROUTE_FAILED")]
    if manifest["plano_experimento"]["movimentacao"]=="rota_fixa" and obs["classificacao"] in ("concluido","falha_operacional"):
        checks["evento_terminal"]=len(terminal)==1 and any(same(terminal[0],b) for b in events)
    if obs["classificacao"] in ("concluido","falha_operacional"):
        checks["mapa_presente"]=counts.get("/map",0)>0
        checks["bootstrap_comum"]=bool(boot and boot.get("status")=="ok")
    failed=[k for k,v in checks.items() if not v]
    return {"status":"ok" if not failed else "inconclusivo",
            "category":"ok" if not failed else "inconclusivo",
            "reason":"integridade minima verificada" if not failed else "evidencia do evento/mapa insuficiente",
            "checks":checks,"failed":failed,"details":details,"avisos":warnings,
            "intervalo_auditado_s":[start,end]}

def run(directory):
    import rosbag2_py
    import yaml
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    directory=Path(directory);bag=directory/"dados/ground_truth"
    meta=yaml.safe_load((bag/"metadata.yaml").read_text())["rosbag2_bagfile_information"]
    files=meta["relative_file_paths"]
    if not files or not all((bag/f).is_file() and (bag/f).stat().st_size>0 and
                            (bag/f).resolve().is_relative_to(bag.resolve()) for f in files):
        raise RuntimeError("Arquivo(s) MCAP ausente(s)")
    counts={t["topic_metadata"]["name"]:int(t["message_count"]) for t in meta["topics_with_message_count"]}
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr","cdr"))
    selected={"/raw/scan","/scan","/raw/imu/data","/imu/data","/raw/odom","/odom",
              "/ground_truth/odom","/tf","/clock","/exploration/events","/sensor_uncertainty/status"}
    classes={t.name:get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in selected}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(classes)))
    stamps=defaultdict(list); clock=[]; events=[];duplicates=0; seen_tf=set()
    odom={};tf={}; sensor_status=[]
    manifest=read(directory/"manifest.json")
    obs=manifest["observacao"]
    boot=read(directory/"bootstrap.json")
    lo=int(round(min(obs["inicio_simulado_s"],(boot or {}).get("start_sim_s") or obs["inicio_simulado_s"])*1e9))
    hi=int(round(obs["fim_previsto_simulado_s"]*1e9))
    def planar(p,q):
        return (float(p.x),float(p.y),float(p.z),math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
    while reader.has_next():
        topic,raw,_=reader.read_next()
        if topic not in classes:continue
        msg=deserialize_message(raw,classes[topic])
        if topic=="/clock":clock.append(msg.clock.sec*10**9+msg.clock.nanosec)
        elif topic=="/sensor_uncertainty/status":
            sensor_status.append(json.loads(msg.data))
        elif topic=="/exploration/events":
            e=json.loads(msg.data)
            if e.get("event")!="EVENTS_READY_PROBE":events.append(e)
        elif topic=="/tf":
            for tr in msg.transforms:
                if tr.header.frame_id=="odom" and tr.child_frame_id=="base_link":
                    t=stamp(tr);stamps["/tf_odom"].append(t)
                    if lo<=t<=hi:
                        if t in seen_tf:duplicates+=1
                        seen_tf.add(t);tf[t]=planar(tr.transform.translation,tr.transform.rotation)
        else:
            t=stamp(msg);stamps[topic].append(t)
            if topic=="/odom" and lo<=t<=hi:
                odom[t]=planar(msg.pose.pose.position,msg.pose.pose.orientation)
    journal=read(directory/"eventos_monitor.json",{}).get("eventos",[])
    result=evaluate(stamps,clock,counts,events,journal,manifest,boot,duplicates)
    # Numerical coherence of every paired odometry/TF pose.
    common=set(odom)&set(tf)
    ok=bool(common) and all(max(abs(a-b) for a,b in zip(odom[t][:3],tf[t][:3]))<=1e-6
        and abs(math.atan2(math.sin(odom[t][3]-tf[t][3]),math.cos(odom[t][3]-tf[t][3])))<=1e-6 for t in common)
    if not ok and result["status"]=="ok":
        result.update(status="inconclusivo",category="infraestrutura",reason="TF odometrico numericamente divergente")
    result["odom_tf_numerico"]=ok
    trial=manifest["plano_experimento"]
    expected_profile=manifest["hashes_configuracao_sha256"]["perfil_sensorial"]
    expected_mode="adverso" if trial["incertezas"]=="sim" else "nominal"
    profile_ok=bool(sensor_status) and all(s.get("mode")==expected_mode and s.get("seed")==trial["seed"] and
        s.get("profile_sha256")==expected_profile and s.get("relay_version")=="common_v2" for s in sensor_status)
    result["perfil_efetivo_ok"]=profile_ok
    result["status_sensorial_registros"]=len(sensor_status)
    result["topicos_bootstrap_ok"]=all(counts.get(t,0)>0 for t in ("/raw/tf","/cmd_vel"))
    if result["status"]=="ok" and not (profile_ok and result["topicos_bootstrap_ok"]):
        result.update(status="inconclusivo",category="infraestrutura",reason="Perfil sensorial ou topicos de bootstrap nao confirmados")
    result["topic_counts"]=counts
    result["metadata_sha256"]=sha(bag/"metadata.yaml")
    result["bag_files"]=[{"name":f,"bytes":(bag/f).stat().st_size} for f in files]
    return result

def main():
    p=argparse.ArgumentParser();p.add_argument("directory",type=Path);d=p.parse_args().directory
    try: result=run(d)
    except Exception as ex:
        import traceback;traceback.print_exc()
        result={"status":"erro_auditoria","category":"erro_auditoria","reason":f"Auditoria MCAP: {type(ex).__name__}: {ex}"}
    atomic(d/"auditoria_aquisicao.json",result)
    print(result["status"],result["reason"])
    return 0

if __name__=="__main__":raise SystemExit(main())
