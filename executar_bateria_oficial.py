#!/usr/bin/env python3
"""Supervisor da bateria experimental. Processos de aquisicao isolados e sequenciais."""
from __future__ import annotations
import argparse
import csv
import fcntl
import json
import os
from pathlib import Path
import platform
import re
import shutil
import signal
import subprocess
import sys
import time
import uuid
from protocolo_oficial import (VERSION, COMMON, DIAGNOSTICS, make_plan, atomic, read,
                               digest, sha, accepted_valid, accepted_category, retryable,
                               execution_dirs, execution_directory, repetitions_for_mode)

WS=Path(__file__).resolve().parent
ROOT=WS/"baterias_tcc"
class PausaBateria(RuntimeError): pass

def cmd(args, env=None, timeout=30):
    return subprocess.run(args,cwd=WS,env=env,check=True,capture_output=True,text=True,timeout=timeout).stdout.strip()

def snapshot_local(ws):
    """Assina todos os arquivos rastreados e nao ignorados sem alterar o index."""
    raw=subprocess.check_output(["git","ls-files","--cached","--others","--exclude-standard","-z"],cwd=ws)
    entries={}
    for name in sorted(set(os.fsdecode(x) for x in raw.split(b"\0") if x)):
        path=ws/name
        if path.is_symlink():
            entries[name]={"link":os.readlink(path),"sha256":sha(path) if path.is_file() else None}
        elif path.is_file():
            entries[name]={"sha256":sha(path)}
        elif not path.exists():
            entries[name]={"ausente":True}
        else:
            raise PausaBateria("Snapshot local nao pode assinar diretorio/submodulo: "+name)
    return {"sha256":digest(entries),"arquivos":len(entries)}


def fingerprint(args):
    from executar_experimento import registrar_proveniencia
    from ament_index_python.packages import get_package_share_directory
    if Path(cmd(["git","rev-parse","--show-toplevel"])).resolve()!=WS:
        raise PausaBateria("Execute no repositorio original.")
    local=getattr(args,"piloto_local",False)
    if local and args.modo!="piloto":
        raise PausaBateria("--piloto-local e exclusivo para validacao; oficial exige commit limpo.")
    if cmd(["git","status","--porcelain"]) and not local:
        raise PausaBateria("Git possui alteracoes. Para validacao sem commit, use --modo piloto --piloto-local.")
    worlds=WS/"src/tcc_slam_description/worlds"
    prov=registrar_proveniencia(WS,worlds/"tcc_world.sdf")
    installed=Path(get_package_share_directory("tcc_slam_description"))/"worlds"
    maps={}
    for file in sorted(worlds.glob("tcc_world*.sdf")):
        maps[file.name]=sha(file)
        if maps[file.name]!=sha(installed/file.name):
            raise PausaBateria(f"Mundo instalado divergente: {file.name}")
    packages={}
    for name in ("nav2_bringup","nav2_controller","nav2_smoother","nav2_planner",
                 "nav2_behaviors","nav2_velocity_smoother","nav2_collision_monitor",
                 "nav2_route","nav2_waypoint_follower",
                 "nav2_bt_navigator","nav2_lifecycle_manager",
                 "ros_gz_sim","ros_gz_bridge","rosbag2_transport","rosbag2_storage_mcap","rclpy"):
        p=Path(get_package_share_directory(name))/"package.xml"
        packages[name]=sha(p)
    nav2_launch=Path(get_package_share_directory("nav2_bringup"))/"launch/navigation_launch.py"
    packages["nav2/navigation_launch.py"]=sha(nav2_launch)
    try: dpkg=digest(cmd(["dpkg-query","-W","-f=${Package}=${Version}\\n"],timeout=30))
    except (OSError,subprocess.SubprocessError): dpkg=None
    # O piloto local nao pode liberar a bateria oficial: sua assinatura e
    # distinta e inclui o snapshot completo do codigo ainda nao commitado.
    if local:
        prov["snapshot_piloto_local"]=snapshot_local(WS)
    return {"proveniencia":prov,"worlds":maps,"packages":packages,"dpkg_sha256":dpkg,
            "host":platform.node(),"machine":platform.machine(),"cpu_count":os.cpu_count(),
            "environment":{k:os.environ.get(k) for k in ("ROS_DISTRO","RMW_IMPLEMENTATION","CYCLONEDDS_URI","FASTRTPS_DEFAULT_PROFILES_FILE","AMENT_PREFIX_PATH","ROS_SECURITY_ENABLE")},
            "headless":not args.gui,"domain":args.domain,"timeout_real":args.timeout_real,
            "min_livre_gb":args.min_livre_gb,"version":VERSION}

def available_space():return shutil.disk_usage(ROOT).free/1024**3

def token_pids(token):
    # Linux process ownership is identified by the unique token, not process name.
    needle=("TCC_RUN_TOKEN="+token).encode()
    pids=[]
    for p in Path("/proc").iterdir():
        if not p.name.isdigit():continue
        try:
            if needle in (p/"environ").read_bytes().split(b"\0"):pids.append(int(p.name))
        except (OSError,PermissionError):pass
    return pids

def stop(proc, timeout=12):
    if proc is None:return
    for sig,wait in ((signal.SIGINT,timeout),(signal.SIGTERM,4),(signal.SIGKILL,3)):
        try:os.killpg(proc.pid,sig)
        except ProcessLookupError:pass
        try:proc.wait(timeout=wait)
        except subprocess.TimeoutExpired:continue
        return
    raise PausaBateria("Nao foi possivel finalizar processo filho.")

def scrub(token):
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGKILL):
        pids=token_pids(token)
        if not pids:return
        for pid in pids:
            try:os.kill(pid,sig)
            except ProcessLookupError:pass
        time.sleep(1)
    if token_pids(token):raise PausaBateria("Processos da execucao ainda ativos. Bateria pausada.")

def launch(args,env,log):
    with log.open("wb") as f:
        return subprocess.Popen(args,cwd=WS,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)

def graph_empty(env):
    listing=cmd(["ros2","node","list","--no-daemon"],env,timeout=20)
    if any(l.strip().startswith("/") and not l.strip().startswith("/_ros2") for l in listing.splitlines()):
        raise PausaBateria("Dominio ROS ocupado; encerre o launch/bags externos ou escolha dominio exclusivo:\n"+listing)

def sample(writer,token,started,directory):
    now=time.monotonic()
    hb=read(directory/"monitor.json",{}) or {}
    for pid in token_pids(token):
        try:
            raw=Path(f"/proc/{pid}/stat").read_text()
            name=raw[raw.index("(")+1:raw.rindex(")")]
            f=raw[raw.rindex(")")+2:].split()
            cpu=(int(f[11])+int(f[12]))/os.sysconf("SC_CLK_TCK")
            rss=int(f[21])*os.sysconf("SC_PAGE_SIZE")/1024**2
            command=Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0",b" ").decode(errors="replace")
            writer.writerow([round(now-started,3),hb.get("sim_s"),pid,f[19],name,round(cpu,4),round(rss,3),command])
        except (OSError,ValueError,IndexError):pass

def progress_message(directory, elapsed):
    """Read existing heartbeat only; no ROS calls or additional subscribers."""
    hb=read(directory/"monitor.json",{}) or {}
    sim=hb.get("sim_s");start=hb.get("start_sim_s")
    sim_text=f"{sim:.1f}s" if isinstance(sim,(float,int)) else "-"
    exp_text=(f"{max(0.,sim-start):.1f}s" if isinstance(sim,(float,int)) and
              isinstance(start,(float,int)) else "-")
    states=hb.get("nav_states",{})
    nav_pending=", ".join(f"{name}:{state}" for name,state in states.items() if state!="active")
    chain_pending=", ".join(t for t,ok in hb.get("nav_velocity_chain",{}).items() if not ok)
    return (f"  fase={hb.get('phase','aguardando_monitor')} | real={elapsed:.0f}s | "
            f"sim={sim_text} | experimento={exp_text} | "
            f"sensores={hb.get('infra_fresh','-')} | recorder={hb.get('recorder','-')}"+
            (f" | Nav2 pendente: {nav_pending}" if nav_pending else "")+
            (f" | cadeia de comando pendente: {chain_pending}" if chain_pending else ""))

def verified_bag(directory,trial,fp):
    man=read(directory/"manifest.json")
    if not accepted_valid(man,trial,fp):return False
    audit=man["auditoria_aquisicao"];bag=directory/"dados/ground_truth"
    try:
        if sha(bag/"metadata.yaml")!=audit["metadata_sha256"]:return False
        for item in audit["bag_files"]:
            p=bag/item["name"]
            if not p.resolve().is_relative_to(bag.resolve()) or p.stat().st_size!=item["bytes"] or sha(p)!=item["sha256"]:return False
        return bool(audit["bag_files"]) and sha(directory/"eventos_monitor.json")==man["eventos_monitor_sha256"]
    except (OSError,KeyError,ValueError):return False

def manifest_for(trial,fp,provenance,idx,token):
    m=trial["mapa"]; route=WS/f"src/tcc_slam_exploration/routes/mapa_{m}.json"
    return {"experimento":trial["id"],"slam_method":trial["metodo"],"map_id":m,
            "world_name":"tcc_world"+(f"_{m}" if m>1 else ""),"modo_experimento":trial["movimentacao"],
            "duracao_configurada_s":trial["duracao"],"nome_pasta":trial["pasta"],
            "criterio_encerramento":"route_completed_or_failed" if trial["duracao"] is None else "duracao_simulada",
            "rota_id":m if trial["duracao"] is None else None,"rota_sha256":sha(route) if trial["duracao"] is None else None,
            "perfil_sensores":"adverso" if trial["incertezas"]=="sim" else "nominal",
            "incertezas":trial["incertezas"]=="sim","seed_incertezas":trial["seed"] if trial["incertezas"]=="sim" else None,
            "seed_experimental":trial["seed"],"experimento_nominal":trial["id_nominal"] if trial["incertezas"]=="sim" else None,
            "plano_experimento":trial,"fingerprint_sha256":fp,"execucao":idx,"repeticao":trial["repeticao"],"run_token":token,
            "estado_execucao":"iniciado","versao_protocolo":VERSION,"versao_aquisicao":"oficial_v1",
            **provenance["proveniencia"]}

def acquire(args,trial,fp,provenance,attempt,idx,baseenv):
    d=attempt/"ensaio";d.mkdir(parents=True)
    (d/"dados").mkdir();(d/"ros_logs").mkdir()
    token=uuid.uuid4().hex
    env={**baseenv,"TCC_RUN_TOKEN":token,"GZ_PARTITION":"tcc_"+token,
         "ROS_LOG_DIR":str(d/"ros_logs"),"TCC_PHASE_REPORT_DIR":str(d),
         "TCC_BOOTSTRAP_REPORT":str(d/"bootstrap.json"),"TCC_REQUIRE_RECORDER":"1"}
    atomic(attempt/"token.json",{"token":token})
    man=manifest_for(trial,fp,provenance,idx,token);atomic(d/"manifest.json",man)
    atomic(d/"config.json",{"trial":trial,"directory":str(d)})
    obs={"classificacao":"inconclusivo","motivo":"Observacao ausente"}
    recorder=monitor=sim=None;started=time.monotonic();pause=None
    try:
        rec_cmd=["ros2","bag","record","-s","mcap","--output",str(d/"dados/ground_truth"),
                 "--include-hidden-topics","--topics",*COMMON,*DIAGNOSTICS[trial["metodo"]]]
        recorder=launch(rec_cmd,env,d/"gravacao.log")
        monitor=launch([sys.executable,str(WS/"monitor_ensaio_oficial.py"),"--config",str(d/"config.json")],env,d/"monitor.log")
        deadline=time.monotonic()+45
        while not (d/"monitor_ready.json").exists():
            if recorder.poll() is not None:obs={"classificacao":"infraestrutura","motivo":"Recorder encerrou na inicializacao"};break
            if monitor.poll() is not None:obs=read(d/"observacao.json",obs);break
            if time.monotonic()>deadline:obs={"classificacao":"infraestrutura","motivo":"Recorder nao pronto"};break
            time.sleep(.2)
        else:
            sim=launch(["ros2","launch","tcc_slam_bringup","navigation.launch.py",
                        f"map:={trial['mapa']}",f"slam_method:={trial['metodo']}",
                        f"incertezas:={trial['incertezas']}",f"uncertainty_seed:={trial['seed']}",
                        f"headless:={str(not args.gui).lower()}","autostart_nav2:=false",f"graph_output_directory:={d/'graph_output'}"],env,d/"launch.log")
            exit_since=None; last_progress=0.
            with (d/"recursos.csv").open("w",newline="") as resources:
                writer=csv.writer(resources);writer.writerow(["wall_s","sim_s","pid","pid_start_ticks","processo","cpu_s_acumulados","rss_MiB","comando"])
                while True:
                    if available_space()<args.min_livre_gb:
                        obs={"classificacao":"interrompido","motivo":"Espaco livre abaixo da reserva"};pause="Espaco insuficiente";break
                    if recorder.poll() is not None:
                        obs={"classificacao":"infraestrutura","motivo":"Recorder terminou durante aquisicao"};break
                    if monitor.poll() is not None:
                        obs=read(d/"observacao.json",obs);break
                    if sim.poll() is not None:
                        exit_since=exit_since or time.monotonic()
                        if time.monotonic()-exit_since>5:
                            obs=read(d/"observacao.json",{"classificacao":"inconclusivo","motivo":"Launch terminou sem evidencia causal"})
                            break
                    if time.monotonic()-started>args.timeout_real:
                        obs={"classificacao":"inconclusivo","motivo":"Limite real de seguranca excedido; causa nao estabelecida"};break
                    sample(writer,token,started,d);resources.flush()
                    if time.monotonic()-last_progress>=10.:
                        print(progress_message(d,time.monotonic()-started),flush=True)
                        last_progress=time.monotonic()
                    time.sleep(1)
            # Allow the monitor to cancel motion and finish its own journal.
            if (d/"observacao.json").exists() and monitor.poll() is None:
                try:monitor.wait(timeout=8)
                except subprocess.TimeoutExpired:pass
            if exit_since and obs.get("classificacao")=="infraestrutura" and not any((read(d/f,{}) or {}).get("status")=="failed" for f in ("navigation_gate_pre_slam.json","readiness_monitor_pre_slam.json","readiness_monitor_pre_nav.json")):
                obs={"classificacao":"inconclusivo","motivo":"Launch terminou; causa da perda da infraestrutura nao demonstrada"}
    except KeyboardInterrupt:
        obs={"classificacao":"interrompido","motivo":"Interrupcao solicitada pelo usuario"};pause="Interrompido pelo usuario"
    except Exception as ex:
        obs={"classificacao":"inconclusivo","motivo":f"Supervisor: {type(ex).__name__}: {ex}"}
        if isinstance(ex,PausaBateria):pause=str(ex)
    finally:
        try:
            # Stop motion first, then simulator, then flush the recorder.
            stop(monitor);stop(sim);stop(recorder,30);scrub(token)
        except (PausaBateria,KeyboardInterrupt) as ex:
            pause=f"Limpeza de processos incompleta: {ex}";obs={"classificacao":"interrompido","motivo":pause}
    man.update(observacao=obs,classificacao=obs["classificacao"],motivo_encerramento=obs["motivo"],
               wall_total_s=time.monotonic()-started,bootstrap=read(d/"bootstrap.json"),
               status_sensorial_inicial=obs.get("status_sensorial_inicial"),status_sensorial_final=obs.get("status_sensorial_final"),
               seed_slam_efetiva=obs.get("seed_slam_efetiva"),
               inicio_simulado_s=obs.get("inicio_simulado_s"),fim_previsto_simulado_s=obs.get("fim_previsto_simulado_s"),
               fim_observado_simulado_s=obs.get("fim_observado_simulado_s"),
               rota_concluida=obs.get("rota_concluida"),
               perfil_sensorial_sha256=(obs.get("status_sensorial_inicial") or {}).get("profile_sha256"),
               perfil_sensorial_parametros=(obs.get("status_sensorial_inicial") or {}).get("profile"),
               consumidores_sensores_antes_gravacao=obs.get("consumidores_sensores"))
    atomic(d/"manifest.json",man)
    if not pause and accepted_category(man["classificacao"]):
        try:
            print("  Simulacao encerrada; auditando integridade da bag...",flush=True)
            with (d/"auditoria.log").open("wb") as f:
                subprocess.run([sys.executable,str(WS/"auditar_aquisicao_oficial.py"),str(d)],env=baseenv,cwd=WS,
                               stdout=f,stderr=subprocess.STDOUT,check=True,timeout=900)
            audit=read(d/"auditoria_aquisicao.json")
            man["auditoria_aquisicao"]=audit
            if audit["status"]=="ok":
                bag=d/"dados/ground_truth"
                for item in audit["bag_files"]:item["sha256"]=sha(bag/item["name"])
                man.update(status_validacao_aquisicao="validado",estado_execucao="gravacao_concluida",registro_pre_bootstrap=True,
                           eventos_monitor_sha256=sha(d/"eventos_monitor.json"))
            else:
                man.update(classificacao=audit["category"],motivo_encerramento=audit["reason"])
                if audit["category"]=="erro_auditoria":
                    pause="Erro no auditor: gravacao preservada; corrija e reaudite antes de executar novas simulacoes."

        except KeyboardInterrupt:
            man.update(classificacao="interrompido",motivo_encerramento="Interrompido durante auditoria");pause="Interrompido pelo usuario"
        except Exception as ex:
            man.update(classificacao="erro_auditoria",motivo_encerramento=f"Auditoria nao finalizada: {ex}");pause="Auditoria nao finalizada; gravacao preservada"
    if man.get("status_validacao_aquisicao")!="validado":man.update(status_validacao_aquisicao="nao_validado",estado_execucao="execucao_nao_validada")
    atomic(d/"manifest.json",man)
    atomic(attempt/"recibo.json",{"classificacao":man["classificacao"],"motivo":man["motivo_encerramento"],"validado":man["status_validacao_aquisicao"]=="validado"})
    return man,pause

def recover(camp,trial,fp):
    dest=camp/"bags"/trial["pasta"]
    if dest.exists():
        if not verified_bag(dest,trial,fp):raise PausaBateria(f"Bag aceita divergente/corrompida: {dest}")
        return read(dest/"manifest.json")["classificacao"]
    dirs=execution_dirs(camp,trial)
    if not dirs:return None
    for attempt in dirs:
        d=attempt/"ensaio"
        if verified_bag(d,trial,fp):
            dest.parent.mkdir(parents=True,exist_ok=True);d.rename(dest)
            return read(dest/"manifest.json")["classificacao"]
    last=dirs[-1]
    token=read(last/"token.json",{}).get("token")
    if token and token_pids(token):raise PausaBateria(f"Execucao anterior ainda ativa: {last}. Encerre antes de retomar.")
    return read(last/"recibo.json",{}).get("classificacao","inconclusivo")

def summary(camp,plan):
    rows=[]
    for t in plan:
        dest=camp/"bags"/t["pasta"];executions=execution_dirs(camp,t)
        if dest.exists():status=read(dest/"manifest.json")["classificacao"]
        elif executions:status=read(executions[-1]/"recibo.json",{}).get("classificacao","inconclusivo")
        else:status="pendente"
        rows.append({**t,"status":status,"execucoes":len(executions),"validado":dest.exists()})
    from collections import Counter
    counts=dict(Counter(r["status"] for r in rows))
    atomic(camp/"resumo.json",{"total_planejado":len(plan),"total_validado":sum(r["validado"] for r in rows),"contagens":counts,"experimentos":rows})
    with (camp/"resumo.csv.tmp").open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    (camp/"resumo.csv.tmp").replace(camp/"resumo.csv")
    return counts

def name(value):
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}",value):raise argparse.ArgumentTypeError("Nome de bateria invalido")
    return value

def pilot_check(args,fp):
    if not args.tag or not args.piloto_aprovado:raise PausaBateria("Oficial exige --tag e --piloto-aprovado.")
    if cmd(["git","rev-parse","--verify",args.tag+"^{commit}"])!=cmd(["git","rev-parse","HEAD"]):
        raise PausaBateria("Tag nao corresponde ao commit atual.")
    if cmd(["git","tag","--list",args.tag])!=args.tag:raise PausaBateria("Informe uma tag Git real.")
    pilot=ROOT/args.piloto_aprovado;meta=read(pilot/"bateria.json",{})
    if meta.get("modo")!="piloto" or meta.get("fingerprint_sha256")!=fp:
        raise PausaBateria("Piloto deve ter o mesmo codigo, ambiente e configuracao.")
    plan=make_plan("piloto")
    if read(pilot/"plano.json")!=plan or meta.get("plano_sha256")!=digest(plan):
        raise PausaBateria("Plano piloto divergente.")
    last=read(pilot/"ultima_analise.json",{}) or {}
    rid=last.get("id_analise")
    if not rid or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}",rid):
        raise PausaBateria("Analise do piloto ausente.")
    analysis=pilot/"analises"/rid
    am=read(analysis/"analise_manifest.json",{}) or {}
    if (am.get("fingerprint_aquisicao")!=fp or am.get("plano_sha256")!=digest(plan)
        or am.get("git_head_analise")!=cmd(["git","rev-parse","HEAD"])):
        raise PausaBateria("Analise do piloto divergente da aquisicao ou versao atual.")
    expected_code={"analisar_bateria_oficial.py","comparar_bateria_oficial.py","validar_incertezas.py",
       *("src/tcc_slam_analysis/tcc_slam_analysis/"+x for x in ("analisar_experimento.py","analise_protocolo_oficial.py","integrar_geometria_tcc.py","avaliacao_geometrica_tcc.py"))}
    hashes=am.get("sha256_codigo_analise",{})
    if set(hashes)!=expected_code or any(sha(WS/k)!=v for k,v in hashes.items()):
        raise PausaBateria("Codigo de analise mudou apos o piloto.")
    csvpath=analysis/"resumo_analise.csv"
    if not csvpath.is_file() or sha(csvpath)!=last.get("resumo_sha256"):
        raise PausaBateria("Resumo da analise ausente ou divergente.")
    comparison=analysis/"comparacoes"
    cm=read(comparison/"comparacao_manifest.json",{}) or {}
    report=comparison/"relatorio_comparativo.html"
    if (cm.get("resumo_sha256")!=last.get("resumo_sha256")
        or cm.get("comparador_sha256")!=sha(WS/"comparar_bateria_oficial.py")
        or not report.is_file() or cm.get("relatorio_sha256")!=sha(report)):
        raise PausaBateria("Execute e revise a comparacao do piloto antes da coleta oficial.")
    with csvpath.open(newline="") as f:
        rows=list(csv.DictReader(f))
    if len(rows)!=len(plan) or {r["id"] for r in rows}!={str(t["id"]) for t in plan}:
        raise PausaBateria("Analise do piloto incompleta.")
    byid={r["id"]:r for r in rows}
    for trial in plan:
        d=pilot/"bags"/trial["pasta"]
        if not verified_bag(d,trial,fp):raise PausaBateria(f"Piloto sem bag valida: {trial['id']}")
        row=byid[str(trial["id"])]
        if row.get("manifest_sha256")!=sha(d/"manifest.json") or row.get("aquisicao_validada")!="True":
            raise PausaBateria(f"Analise nao verificou a bag {trial['id']}")
        if row.get("validacao_sensorial_status")!="ok" or row.get("analise_status") not in ("ok","falha_registrada"):
            raise PausaBateria(f"Revise os controles da analise do piloto: {trial['id']}")
        if row.get("classificacao")!=read(d/"manifest.json")["classificacao"]:
            raise PausaBateria(f"Classificacao divergente: {trial['id']}")
        if row.get("classificacao")=="concluido" and row.get("apto_metricas_completas")!="True":
            raise PausaBateria(f"Metricas de ensaio concluido incompletas: {trial['id']}")
        obs=read(d/"manifest.json")["observacao"]
        if obs.get("inicio_evento_tipo") not in ("EXPLORATION_STARTED","ROUTE_STARTED"):
            raise PausaBateria(f"Piloto nao demonstrou movimentacao: {trial['id']}")

def run(args,plan):
    ROOT.mkdir(exist_ok=True)
    lock=(WS/".tcc_bateria.lock").open("a+")
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:raise PausaBateria("Outra bateria ja esta em execucao.")
    with lock:
        provenance=fingerprint(args);fp=digest(provenance)
        if args.modo=="oficial":pilot_check(args,fp)
        camp=ROOT/args.bateria
        meta={"modo":args.modo,"version":VERSION,"fingerprint_sha256":fp,"proveniencia":provenance,
              "plano_sha256":digest(plan),"tag":args.tag,"piloto_aprovado":args.piloto_aprovado,
              "max_execucoes":args.max_execucoes,"repeticoes":repetitions_for_mode(args.modo,args.repeticoes)}
        if camp.exists():
            previous=read(camp/"bateria.json")
            if isinstance(previous,dict) and "repeticoes" not in previous:
                previous={**previous,"repeticoes":repetitions_for_mode(previous.get("modo"))}
            if previous!=meta or read(camp/"plano.json")!=plan:
                raise PausaBateria("Bateria existente com configuracao diferente; nao sera alterada.")
        else:
            camp.mkdir();atomic(camp/"plano.json",plan);atomic(camp/"bateria.json",meta)
        env={**os.environ,"ROS_DOMAIN_ID":str(args.domain),"ROS_AUTOMATIC_DISCOVERY_RANGE":"LOCALHOST","PYTHONUNBUFFERED":"1"}
        env.pop("ROS_LOCALHOST_ONLY",None)
        env.pop("ROS_STATIC_PEERS",None)
        # The run token scopes cleanup, and Gazebo partition scopes discovery.
        graph_empty(env)
        for trial in plan:
            status=recover(camp,trial,fp)
            if status=="erro_auditoria":raise PausaBateria(f"Auditoria pendente na execucao {trial['id']}; preserve e reaudite antes de prosseguir.")
            if accepted_category(status) or (status and not retryable(status)):continue
            while len(execution_dirs(camp,trial))<args.max_execucoes+args.execucoes_extras:
                if available_space()<args.min_livre_gb:raise PausaBateria("Espaco livre insuficiente; preserve as bags antes de retomar.")
                if digest(fingerprint(args))!=fp:raise PausaBateria("Codigo/ambiente mudou durante a bateria.")
                graph_empty(env)
                idx=len(execution_dirs(camp,trial))+1
                attempt=execution_directory(camp,trial,idx)
                print(f"[{trial['ordem']}/{len(plan)}] {trial['pasta']} {trial['incertezas']} execucao {idx}",flush=True)
                man,pause=acquire(args,trial,fp,provenance,attempt,idx,env)
                # Do not promote if the provenance changes between start and finish.
                if man.get("status_validacao_aquisicao")=="validado":
                    if digest(fingerprint(args))!=fp:
                        man.update(status_validacao_aquisicao="nao_validado",classificacao="inconclusivo",motivo_encerramento="Ambiente mudou durante o ensaio")
                        atomic(attempt/"ensaio/manifest.json",man)
                        atomic(attempt/"recibo.json",{"classificacao":"inconclusivo","motivo":man["motivo_encerramento"],"validado":False})
                        raise PausaBateria("Ambiente mudou durante o ensaio; investigue antes de retomar.")
                    recover(camp,trial,fp)
                print("  "+man["classificacao"]+": "+str(man["motivo_encerramento"]),flush=True)
                print(summary(camp,plan),flush=True)
                if pause:raise PausaBateria(pause)
                if not retryable(man["classificacao"]):break
            # All exhausted attempts remain preserved; continue independent trials.
        counts=summary(camp,plan);print("Resumo:",counts)
        valid=read(camp/"resumo.json")["total_validado"]
        return 0 if valid==len(plan) else 2

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--modo",choices=["piloto","oficial"],default="piloto")
    p.add_argument("--bateria",type=name)
    p.add_argument("--repeticoes",type=int,default=None,help="Repeticoes por condicao no modo oficial (padrao: 3). Piloto fixo: 1 (12 ensaios).")
    p.add_argument("--planejar",action="store_true",help="Imprime plano JSON sem iniciar ROS")
    p.add_argument("--domain",type=int,default=41)
    p.add_argument("--gui",action="store_true",help="Executa todos os ensaios com GUI, em vez de headless")
    p.add_argument("--piloto-local",action="store_true",help="Valida codigo local sem git add/commit; nunca libera aquisicao oficial")
    p.add_argument("--tag")
    p.add_argument("--piloto-aprovado",type=name)
    p.add_argument("--max-execucoes",type=int,default=2)
    p.add_argument("--execucoes-extras",type=int,default=0,help="Aumenta o teto apenas para pendentes ou execucoes de infraestrutura/interrompidas; nao repete falhas do metodo")
    p.add_argument("--timeout-real",type=int,default=3600)
    p.add_argument("--min-livre-gb",type=float,default=8)
    a=p.parse_args()
    try:
        a.repeticoes=repetitions_for_mode(a.modo,a.repeticoes)
        plan=make_plan(a.modo,repeticoes=a.repeticoes)
    except ValueError as e:
        p.error(str(e))
    if a.planejar:print(json.dumps(plan,ensure_ascii=False,indent=2));return 0
    if not a.bateria:p.error("--bateria obrigatorio")
    if not 0<=a.domain<=101 or a.max_execucoes<1 or a.execucoes_extras<0 or a.max_execucoes+a.execucoes_extras>999 or a.timeout_real<600 or a.min_livre_gb<1:p.error("Limites invalidos")
    try:return run(a,plan)
    except (PausaBateria,KeyboardInterrupt,OSError,RuntimeError,subprocess.SubprocessError) as e:
        print(f"Bateria pausada: {e}",file=sys.stderr);return 2
if __name__=="__main__":raise SystemExit(main())
