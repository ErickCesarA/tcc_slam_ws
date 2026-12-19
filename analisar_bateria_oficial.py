#!/usr/bin/env python3
"""Analisa offline a matriz congelada de uma bateria piloto ou oficial, sem modificar as bags."""
from __future__ import annotations
import argparse
from collections import Counter
from datetime import datetime, timezone
import os
from pathlib import Path
import subprocess
import sys
import traceback

import numpy as np
import pandas as pd
from executar_bateria_oficial import name, verified_bag
from protocolo_oficial import read, atomic, digest, sha, accepted_category, SUPPORTED_VERSIONS, valid_plan, execution_dirs, repetitions_for_mode

WS=Path(__file__).resolve().parent
SRC=WS/"src/tcc_slam_analysis"
MOD=SRC/"tcc_slam_analysis"
ANALYSIS_VERSION="analise_oficial_v1"

def load_bateria(path):
    meta=read(path/"bateria.json");plan=read(path/"plano.json")
    if not isinstance(meta,dict) or not isinstance(plan,list):
        raise ValueError("bateria.json ou plano.json ausente")
    if meta.get("version") not in SUPPORTED_VERSIONS or meta.get("modo") not in ("piloto","oficial"):
        raise ValueError("Versao/modo de aquisicao nao reconhecidos")
    if digest(plan)!=meta["plano_sha256"] or digest(meta["proveniencia"])!=meta["fingerprint_sha256"]:
        raise ValueError("Plano ou proveniencia divergente do hash registrado")
    # Baterias antigas, sem o campo, mantem 3 repeticoes oficiais e 1 piloto.
    if "repeticoes" in meta and type(meta["repeticoes"]) is not int:
        raise ValueError("Numero de repeticoes invalido no manifesto da bateria")
    n=repetitions_for_mode(meta["modo"],meta.get("repeticoes"))
    if len(plan)!=(12 if meta["modo"]=="piloto" else 48*n):
        raise ValueError("Numero de ensaios diferente do protocolo")
    if len({t["id"] for t in plan})!=len(plan) or len({t["pasta"] for t in plan})!=len(plan):
        raise ValueError("Ensaios duplicados no plano")
    if not valid_plan(meta["modo"],meta["version"],plan,n):
        raise ValueError("Plano diverge da matriz/caminhos previstos")
    return meta,plan

def boolval(v):
    return str(v).strip().lower() in ("true","1")

def finite(v):
    try:return bool(np.isfinite(float(v)))
    except (TypeError,ValueError):return False

def resource_metrics(path,start,end):
    """CPU observada e RSS agregada; processos da simulacao inteira, nao SLAM isolado."""
    if not path.is_file() or not finite(start) or not finite(end):return {}
    df=pd.read_csv(path)
    for c in ("wall_s","sim_s","cpu_s_acumulados","rss_MiB"):
        df[c]=pd.to_numeric(df[c],errors="coerce")
    df=df[df.sim_s.between(start,end)].dropna(subset=["wall_s","sim_s","cpu_s_acumulados","rss_MiB"])
    if df.empty:return {}
    df=df.sort_values("wall_s")
    by=df.groupby(["pid","pid_start_ticks"])["cpu_s_acumulados"]
    dif=by.last()-by.first()
    cpu=float(dif.sum())
    wall=df.groupby("wall_s").agg(sim_s=("sim_s","first"),rss_MiB=("rss_MiB","sum"))
    elapsed=float(wall.index[-1]-wall.index[0]); sim=float(wall.sim_s.iloc[-1]-wall.sim_s.iloc[0])
    return {"recursos_amostras":len(wall),"recursos_cpu_observada_s":cpu if len(wall)>1 else np.nan,
            "recursos_pico_rss_soma_MiB":float(wall.rss_MiB.max()),
            "recursos_tempo_real_amostrado_s":elapsed,
            "recursos_rtf_amostrado":sim/elapsed if elapsed>0 else np.nan,
            "recursos_cobertura_temporal_pct":100*sim/(end-start) if end>start else np.nan}

def quality(metrics, category):
    reasons=[]
    if not boolval(metrics.get("experimento_intervalo_completo")):reasons.append("clock/intervalo incompleto")
    if not boolval(metrics.get("qualidade_odom_grade_ok")):reasons.append("GT/odom abaixo da cobertura minima")
    if not boolval(metrics.get("qualidade_slam_grade_ok")):reasons.append("pose nativa pareada abaixo da cobertura minima")
    if not finite(metrics.get("slam_ATE_m_RMSE")):reasons.append("ATE indisponivel")
    if not finite(metrics.get("slam_RPE_1s_translacao_m_RMSE")):reasons.append("RPE 1s indisponivel")
    if metrics.get("geometria_status")!="ok":reasons.append("geometria indisponivel")
    if metrics.get("validacao_sensorial_status")!="ok":reasons.append("validacao sensorial independente indisponivel/inconclusiva")
    if not finite(metrics.get("mapa_idade_final_s")):reasons.append("mapa final indisponivel")
    elif float(metrics["mapa_idade_final_s"])<0:reasons.append("mapa posterior ao fim")
    if not boolval(metrics.get("qualidade_slam_tf_grade_ok")):reasons.append("TF de navegacao abaixo da cobertura minima")
    if category!="concluido":
        return "falha_registrada",False,"; ".join(reasons)
    return ("revisar" if reasons else "ok"),not reasons,"; ".join(reasons)

def analyse_trial(path, out, t, fp, index, total):
    dest=path/"bags"/t["pasta"]
    target=out/"experimentos"/t["pasta"]
    target.mkdir(parents=True)
    row={**t,"classificacao":"pendente","aquisicao_validada":False,"analise_status":"sem_bag",
         "apto_metricas_completas":False,"motivo_encerramento":"","pendencias_analise":""}
    print(f"[{index}/{total}] {t['pasta']} ({t['incertezas']})",flush=True)
    try:
        if not dest.is_dir():
            receipts=[d/"recibo.json" for d in execution_dirs(path,t) if (d/"recibo.json").is_file()]
            if receipts:
                receipt=read(receipts[-1],{})
                row.update(classificacao=receipt.get("classificacao","inconclusivo"),motivo_encerramento=receipt.get("motivo",""))
            return row
        man=read(dest/"manifest.json",{})
        row.update(classificacao=man.get("classificacao","inconclusivo"),
                   motivo_encerramento=man.get("motivo_encerramento",""))
        if not verified_bag(dest,t,fp):
            row.update(analise_status="integridade_invalida",pendencias_analise="Manifest ou SHA-256 divergente")
            return row
        row["aquisicao_validada"]=True
        row["manifest_sha256"]=sha(dest/"manifest.json")
        obs=man["observacao"]
        row.update(inicio_evento_tipo=obs.get("inicio_evento_tipo"),seed_slam_efetiva=str(man.get("seed_slam_efetiva")),
                   wall_total_s=man.get("wall_total_s"),rota_concluida=man.get("rota_concluida"),
                   inicio_simulado_s=man["inicio_simulado_s"],fim_simulado_s=man["fim_previsto_simulado_s"])
        row["duracao_observada_s"]=row["fim_simulado_s"]-row["inicio_simulado_s"]
        atomic(target/"aquisicao_verificada.json",{"manifest_sha256":row["manifest_sha256"],
               "auditoria":man["auditoria_aquisicao"],"observacao":obs,
               "fingerprint_sha256":fp})
        try:
            row.update(resource_metrics(dest/"recursos.csv",row["inicio_simulado_s"],row["fim_simulado_s"]))
        except (ValueError,KeyError,OSError) as exc:
            row["recursos_aviso"]=str(exc)
        # Auditoria independente dos valores raw e tratados, alem dos hashes e
        # da auditoria minima de aquisicao; jamais altera a classificacao original.
        with (target/"validacao_sensorial.log").open("wb") as f:
            try:
                subprocess.run([sys.executable,str(WS/"validar_incertezas.py"),"--ensaio",str(dest),
                                "--saida",str(target)],cwd=WS,stdout=f,stderr=subprocess.STDOUT,check=True)
                sv=read(target/"validacao_sensorial.json",{})
                row.update(validacao_sensorial_status=sv.get("status","inconclusivo"),
                           validacao_sensorial_avisos="; ".join(sv.get("avisos",[])),
                           validacao_sensorial_falhas="; ".join(k for k,v in sv.get("verificacoes",{}).items() if not v))
            except (OSError,ValueError,subprocess.SubprocessError) as exc:
                row.update(validacao_sensorial_status="erro",validacao_sensorial_falhas=str(exc))
        if obs.get("inicio_evento_tipo") not in ("EXPLORATION_STARTED","ROUTE_STARTED"):
            row.update(analise_status="falha_antes_movimentacao",pendencias_analise="Sem janela de movimentacao; metricas nao calculadas")
            return row
        cmd=[sys.executable,"-m","tcc_slam_analysis.analisar_experimento",str(dest/"dados/ground_truth"),
             "--manifest",str(dest/"manifest.json"),"--storage-id","mcap",
             "--metodo",t["metodo"],"--movimentacao",t["movimentacao"],
             "--duracao",str(t["duracao"] or 0),"--alinhamento","inicial",
             "--saida-trajetoria",str(target/"trajetoria.csv"),"--saida-metricas",str(target/"metricas.csv")]
        env={**os.environ,"PYTHONPATH":str(SRC)+os.pathsep+os.environ.get("PYTHONPATH",""),"MPLBACKEND":"Agg"}
        with (target/"analise.log").open("wb") as f:
            result=subprocess.run(cmd,cwd=WS,env=env,stdout=f,stderr=subprocess.STDOUT)
        if result.returncode:
            row.update(analise_status="erro_analise",pendencias_analise=f"Analisador retornou {result.returncode}; veja analise.log")
            return row
        metrics=pd.read_csv(target/"metricas.csv")
        if len(metrics)!=1:raise ValueError("CSV individual invalido")
        row.update(metrics.iloc[0].to_dict())
        status,apto,reasons=quality(row,row["classificacao"])
        row.update(analise_status=status,apto_metricas_completas=apto,pendencias_analise=reasons)
        return row
    except Exception as exc:
        (target/"erro.txt").write_text(traceback.format_exc())
        row.update(analise_status="erro_analise",apto_metricas_completas=False,pendencias_analise=f"{type(exc).__name__}: {exc}")
        return row

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bateria",type=name,required=True)
    parser.add_argument("--id-analise",type=name,default=None,help="Nova pasta; por padrao timestamp UTC")
    args=parser.parse_args()
    path=WS/"baterias_tcc"/args.bateria
    meta,plan=load_bateria(path)
    rid=args.id_analise or datetime.now(timezone.utc).strftime("analise_%Y%m%d_%H%M%S")
    out=path/"analises"/rid
    out.mkdir(parents=True,exist_ok=False)
    code=[Path(__file__),WS/"comparar_bateria_oficial.py",WS/"validar_incertezas.py",*[MOD/x for x in ("analisar_experimento.py","analise_protocolo_oficial.py","integrar_geometria_tcc.py","avaliacao_geometrica_tcc.py")]]
    try:commit=subprocess.check_output(["git","rev-parse","HEAD"],cwd=WS,text=True).strip()
    except subprocess.SubprocessError:commit=None
    atomic(out/"analise_manifest.json",{"versao":ANALYSIS_VERSION,"bateria":args.bateria,
           "modo":meta["modo"],"fingerprint_aquisicao":meta["fingerprint_sha256"],
           "plano_sha256":meta["plano_sha256"],"git_head_analise":commit,
           "git_head_aquisicao":meta["proveniencia"]["proveniencia"]["git_commit"],
           "sha256_codigo_analise":{str(p.relative_to(WS)):sha(p) for p in code},
           "grade_hz":5,"cobertura_min_pct":95,"lacuna_max_s":.5,
           "alinhamento":"SE2 inicial; SLAM/odom pareadas","total":len(plan),"repeticoes":repetitions_for_mode(meta["modo"],meta.get("repeticoes"))})
    rows=[]
    for i,t in enumerate(plan,1):
        row=analyse_trial(path,out,t,meta["fingerprint_sha256"],i,len(plan))
        rows.append(row)
        print(f"  {row['classificacao']} | {row['analise_status']} {row['pendencias_analise']}",flush=True)
        pd.DataFrame(rows).to_csv(out/"resumo_analise.csv",index=False)
    atomic(out/"resumo_analise.json",{"total":len(rows),"aquisicoes_validas":sum(r["aquisicao_validada"] for r in rows),
            "aptos_metricas_completas":sum(r["apto_metricas_completas"] for r in rows),
            "classificacoes":dict(Counter(r["classificacao"] for r in rows)),
            "status_analise":dict(Counter(r["analise_status"] for r in rows))})
    # Um marcador e criado somente depois de todas as linhas, mesmo que haja falhas.
    atomic(path/"ultima_analise.json",{"id_analise":rid,"resumo_sha256":sha(out/"resumo_analise.csv")})
    print(f"Analise salva em {out}",flush=True)
    print("Proximo: python3 comparar_bateria_oficial.py --bateria "+args.bateria,flush=True)
    return 0 if all(r["analise_status"] in ("ok","falha_registrada","falha_antes_movimentacao") for r in rows) else 2

if __name__=="__main__":raise SystemExit(main())
