#!/usr/bin/env python3
"""Comparacoes estratificadas e pareadas; o mesmo programa serve ao piloto e a baterias oficiais com N repeticoes."""
from __future__ import annotations
import argparse
from html import escape
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from analisar_bateria_oficial import WS, load_bateria, boolval, finite, ANALYSIS_VERSION
from executar_bateria_oficial import name
from protocolo_oficial import read, atomic, sha

METRICS={
 "slam_ATE_m_RMSE":"ATE da pose SLAM (m)",
 "slam_ATE_angular_graus_RMSE":"ATE angular (graus)",
 "odom_pareada_ATE_m_RMSE":"ATE da odometria pareada (m)",
 "reducao_ATE_vs_odom_pct":"Reducao do ATE vs odometria (%)",
 "slam_tf_ATE_m_RMSE":"ATE da pose TF (m)",
 **{f"slam_RPE_{t}s_{k}_RMSE":f"RPE {t}s {desc}" for t in (1,5,10) for k,desc in (("translacao_m","(m)"),("rotacao_graus","(graus)"))},
 **{f"odom_pareada_RPE_{t}s_{k}_RMSE":f"RPE odom pareada {t}s {desc}" for t in (1,5,10) for k,desc in (("translacao_m","(m)"),("rotacao_graus","(graus)"))},
 "geometria_iou_conhecido":"IoU em area conhecida",
 "geometria_iou_global":"IoU global",
 "geometria_f1_conhecido":"F1 em area conhecida",
 "geometria_precisao_obstaculos":"Precisao de obstaculos",
 "geometria_recall_obstaculos_global":"Recall global de obstaculos",
 "geometria_cobertura_conhecida_pct":"Cobertura conhecida (%)",
 "geometria_cobertura_livre_real_pct":"Cobertura livre real (%)",
 "geometria_erro_bordas_medio_m":"Erro medio das bordas (m)",
 "geometria_erro_centroide_medio_m":"Erro medio de centroides (m)",
 "geometria_area_falsos_ocupados_m2":"Falsos ocupados (m²)",
 "mapa_area_final_m2":"Area conhecida final (m²)",
 "mapa_variacao_area_conhecida_m2":"Area conhecida acrescentada (m²)",
 "mapa_idade_final_s":"Idade da ultima grade no fim (s)",
 "exploracao_objetivos_enviados":"Objetivos enviados",
 "exploracao_objetivos_alcancados":"Objetivos alcancados",
 "exploracao_taxa_sucesso_percentual":"Sucesso de objetivos terminados (%)",
 "exploracao_eficiencia_m2_por_m":"Area acrescentada por distancia (m²/m)",
 "rota_taxa_waypoints_alcancados_percentual":"Waypoints alcancados Nav2 (%)",
 "rota_percentual_visitados_gt":"Waypoints visitados GT (%)",
 "rota_erro_chegada_gt_m_RMSE":"Erro de chegada GT (m)",
 "odom_distancia_referencia_m":"Distancia real (m)",
 "experimento_duracao_analisada_s":"Duracao simulada (s)",
 "recursos_cpu_observada_s":"CPU observada, processos da simulacao (s)",
 "recursos_pico_rss_soma_MiB":"Pico da soma RSS (MiB)",
 "recursos_rtf_amostrado":"Fator de tempo real amostrado",
 "qualidade_slam_grade_cobertura_pct":"Cobertura temporal pareada (%)",
}
CORE=["slam_ATE_m_RMSE","slam_RPE_1s_translacao_m_RMSE","slam_ATE_angular_graus_RMSE",
      "geometria_iou_global","geometria_cobertura_conhecida_pct","odom_distancia_referencia_m",
      "qualidade_slam_grade_cobertura_pct","recursos_rtf_amostrado"]
METHODS=("ekf","graph","rbpf")

def eligible(row, metric):
    # Nao excluir falhas das contagens; nao usar janelas parciais como desempenho
    # de ensaio completo. Disponibilidade avaliada por familia de metricas.
    if not boolval(row.get("aquisicao_validada")) or row.get("classificacao")!="concluido":
        return False
    if row.get("validacao_sensorial_status")!="ok":return False
    if not finite(row.get(metric)):return False
    if metric.startswith("recursos_"):
        return finite(row.get("recursos_cobertura_temporal_pct")) and float(row["recursos_cobertura_temporal_pct"])>=90
    if row.get("analise_status")=="erro_analise" or not boolval(row.get("experimento_intervalo_completo")):return False
    if metric.startswith(("slam_","odom_pareada_","reducao_ATE")):
        # Nao premiar um robo parado com ATE/RPE baixo. O valor bruto deve
        # continuar visivel no CSV; o desfecho de navegacao e separado.
        distance=row.get("odom_distancia_referencia_m")
        if not finite(distance) or float(distance)<.1:return False
    if metric.startswith("slam_tf_"):return boolval(row.get("qualidade_slam_tf_grade_ok"))
    if metric.startswith(("slam_","odom_pareada_","reducao_ATE")):
        return boolval(row.get("qualidade_slam_grade_ok"))
    if metric.startswith("geometria_"):return row.get("geometria_status")=="ok"
    if metric.startswith("mapa_"):return finite(row.get("mapa_idade_final_s"))
    if metric in ("odom_distancia_referencia_m","exploracao_eficiencia_m2_por_m"):
        return boolval(row.get("qualidade_odom_grade_ok"))
    return True

def stat(v):
    a=np.asarray(v,dtype=float)
    return {"n":len(a),"media":float(a.mean()) if len(a) else np.nan,
            "mediana":float(np.median(a)) if len(a) else np.nan,
            "dp":float(a.std(ddof=1)) if len(a)>1 else np.nan,
            "min":float(a.min()) if len(a) else np.nan,"max":float(a.max()) if len(a) else np.nan}

def paired_table(df, axis, strata, levels):
    # Pares exatos pela repeticao e demais fatores. Sem imputacao.
    rows=[]
    for key, group in df.groupby(strata,dropna=False,sort=True):
        key=key if isinstance(key,tuple) else (key,)
        base=dict(zip(strata,key))
        for metric in METRICS:
            for rep,g in group.groupby("repeticao"):
                values={}
                for level in levels:
                    match=g[g[axis]==level]
                    if len(match)==1:
                        r=match.iloc[0]
                        if eligible(r,metric):values[level]=r
                for i,a in enumerate(levels):
                    for b in levels[i+1:]:
                        if a not in values or b not in values:continue
                        ra,rb=values[a],values[b]
                        va,vb=float(ra[metric]),float(rb[metric])
                        rows.append({**base,"repeticao":rep,"metrica":metric,"grupo_a":a,"grupo_b":b,
                                     "id_a":ra["id"],"id_b":rb["id"],"seed_a":ra["seed"],"seed_b":rb["seed"],
                                     "valor_a":va,"valor_b":vb,"delta_b_menos_a":vb-va,
                                     "delta_percentual":100*(vb-va)/abs(va) if va!=0 else np.nan})
    return pd.DataFrame(rows,columns=[*strata,"repeticao","metrica","grupo_a","grupo_b","id_a","id_b","seed_a","seed_b",
                                       "valor_a","valor_b","delta_b_menos_a","delta_percentual"])

def paired_summary(table,strata):
    groups=[*strata,"metrica","grupo_a","grupo_b"]
    if table.empty:return pd.DataFrame(columns=groups+["n","media","mediana","dp","min","max"])
    rows=[]
    for k,g in table.groupby(groups):
        rows.append({**dict(zip(groups,k)),**stat(g.delta_b_menos_a)})
    return pd.DataFrame(rows)

def method_summary(df):
    rows=[]
    for k,g in df.groupby(["mapa","movimentacao","incertezas"]):
        base=dict(zip(["mapa","movimentacao","incertezas"],k))
        for metric in METRICS:
            available={}
            for method in METHODS:
                available[method]={r["repeticao"]:float(r[metric]) for _,r in g[g.metodo==method].iterrows()
                                   if eligible(r,metric)}
            matched=set.intersection(*(set(v) for v in available.values()))
            for method in METHODS:
                vals=available[method]
                rows.append({**base,"metodo":method,"metrica":metric,
                             "n_planejado":int((g.metodo==method).sum()),"n_disponivel":len(vals),
                             "media_disponivel":stat(list(vals.values()))["media"],
                             **stat([vals[r] for r in sorted(matched)])})
    return pd.DataFrame(rows)

def success_counts(df):
    rows=[]
    for k,g in df.groupby(["mapa","movimentacao","incertezas","metodo"]):
        valid=g.aquisicao_validada.map(boolval)
        n=int(valid.sum())
        rows.append(dict(zip(["mapa","movimentacao","incertezas","metodo"],k))|
                    {"planejados":len(g),"aquisicoes_validas":n,
                     "concluidos":int((valid & g.classificacao.eq("concluido")).sum()),
                     "falhas_funcionais":int((valid & g.classificacao.eq("falha_funcional")).sum()),
                     "falhas_operacionais":int((valid & g.classificacao.eq("falha_operacional")).sum()),
                     "nao_validados":len(g)-n,
                     "aptos_todas_metricas":int(g.apto_metricas_completas.map(boolval).sum()),
                     "taxa_conclusao_pct":100*int((valid & g.classificacao.eq("concluido")).sum())/n if n else np.nan})
    return pd.DataFrame(rows)

def chart(data,metric,out):
    sel=data[data.metrica==metric].copy()
    sel["cenario"]=sel.apply(lambda r:f"M{r.mapa} {r.movimentacao}\n{'adverso' if r.incertezas=='sim' else 'nominal'}",axis=1)
    labels=list(sel.cenario.unique())
    fig,ax=plt.subplots(figsize=(max(8,len(labels)*1.4),4.8))
    xs=np.arange(len(labels))
    for i,m in enumerate(METHODS):
        d=sel[sel.metodo==m].set_index("cenario").reindex(labels)
        means=d["media"].astype(float).to_numpy()
        sd=d["dp"].astype(float).to_numpy()
        pos=xs+(i-1)*.25
        ax.bar(pos,means,.24,label=m.upper())
        valid=np.isfinite(means)&np.isfinite(sd)
        if valid.any():ax.errorbar(pos[valid],means[valid],yerr=sd[valid],fmt="none",ecolor="#343434",capsize=3,lw=1)
        for x,y,n in zip(pos,means,d["n"]):
            if np.isfinite(y):ax.annotate(f"n={int(n)}",(x,y),xytext=(0,3),textcoords="offset points",ha="center",fontsize=8)
    ax.set_xticks(xs,labels,rotation=25,ha="right"); ax.set_ylabel(METRICS[metric]);ax.grid(axis="y",alpha=.2)
    ax.legend();ax.set_title("Comparacao em repeticoes comuns aos tres metodos")
    fig.tight_layout();fig.savefig(out,dpi=140);plt.close(fig)

def table(df):
    return df.to_html(index=False,na_rep="N/D",float_format=lambda x:f"{x:.4g}",escape=True,border=0)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--bateria",required=True,type=name);p.add_argument("--id-analise",type=name)
    a=p.parse_args();path=WS/"baterias_tcc"/a.bateria
    meta,plan=load_bateria(path)
    rid=a.id_analise or read(path/"ultima_analise.json",{}).get("id_analise")
    if not rid:p.error("Execute a analise antes da comparacao")
    name(rid)
    analysis=path/"analises"/rid
    man=read(analysis/"analise_manifest.json")
    if (man.get("versao")!=ANALYSIS_VERSION or man["fingerprint_aquisicao"]!=meta["fingerprint_sha256"]
        or man["plano_sha256"]!=meta["plano_sha256"]):raise ValueError("Analise divergente da bateria")
    df=pd.read_csv(analysis/"resumo_analise.csv")
    if len(df)!=len(plan) or set(df.id)!={t["id"] for t in plan} or df.id.duplicated().any():
        raise ValueError("Analise incompleta ou IDs divergentes")
    for t in plan:
        r=df[df.id==t["id"]].iloc[0]
        for k in ("metodo","mapa","movimentacao","incertezas","repeticao","seed","pasta"):
            if r[k]!=t[k]:raise ValueError(f"Plano divergente: {t['id']} {k}")
    if all(k in df for k in ("slam_ATE_m_RMSE","odom_pareada_ATE_m_RMSE")):
        base=df["odom_pareada_ATE_m_RMSE"].where(df["odom_pareada_ATE_m_RMSE"]>0)
        df["reducao_ATE_vs_odom_pct"]=100*(base-df["slam_ATE_m_RMSE"])/base
    dist=pd.to_numeric(df.get("odom_distancia_referencia_m",pd.Series(np.nan,index=df.index)),errors="coerce")
    df["movimento_efetivo_gt"]=dist.map(lambda v:"indeterminado" if not finite(v) else ("sim" if v>=.1 else "nao"))
    out=analysis/"comparacoes";out.mkdir(exist_ok=True)
    df.to_csv(out/"todos_experimentos.csv",index=False)
    stats=method_summary(df);stats.to_csv(out/"metodos_repeticoes_comuns.csv",index=False)
    counts=success_counts(df);counts.to_csv(out/"sucessos_falhas.csv",index=False)
    for axis,strata,levels,n in [
        ("metodo",["mapa","movimentacao","incertezas"],METHODS,"metodos_pareados"),
        ("incertezas",["metodo","mapa","movimentacao"],("nao","sim"),"incertezas_pareadas"),
        ("movimentacao",["metodo","mapa","incertezas"],("fronteiras","rota_fixa"),"movimentacoes_pareadas")]:
        pairs=paired_table(df,axis,strata,levels)
        pairs.to_csv(out/f"{n}.csv",index=False)
        paired_summary(pairs,strata).to_csv(out/f"{n}_resumo.csv",index=False)
    charts=[]
    for m in CORE:
        file=m+".png";chart(stats,m,out/file);charts.append(f'<h3>{escape(METRICS[m])}</h3><img src="{file}" alt="{escape(METRICS[m])}">')
    cols=["id","metodo","mapa","movimentacao","incertezas","repeticao","classificacao","aquisicao_validada",
          "analise_status","validacao_sensorial_status","validacao_sensorial_falhas","validacao_sensorial_avisos","pendencias_analise","motivo_encerramento","movimento_efetivo_gt",*CORE]
    display=df.reindex(columns=cols).sort_values("id")
    valid=int(df.aquisicao_validada.map(boolval).sum())
    aptos=int(df.apto_metricas_completas.map(boolval).sum())
    title=f"Bateria {a.bateria} — {meta['modo']}"
    note=("Piloto: uma repeticao e mapas diferentes por movimentacao. Nao estima variabilidade entre repeticoes nem isola o efeito da movimentacao; nao use como resultado oficial." if meta["modo"]=="piloto" else f"Oficial: {len(plan)//48} repeticoes planejadas por condicao; medias por repeticoes comuns, DP amostral somente quando n≥2.")
    html=f'''<!doctype html><html lang="pt-BR"><meta charset="utf-8"><title>{escape(title)}</title>
<style>body{{font:15px system-ui,sans-serif;margin:28px;color:#123}}table{{border-collapse:collapse;font-size:12px}}td,th{{border:1px solid #ddd;padding:7px;text-align:left}}th{{background:#edf3fa}}.scroll{{overflow:auto}}img{{max-width:100%;display:block}}h2{{margin-top:35px}}</style>
<h1>{escape(title)}</h1><p>{valid}/{len(df)} aquisicoes verificadas; {aptos}/{len(df)} ensaios concluidos aptos em todos os criterios de analise.</p>
<p>{escape(note)} Ausencia de dados = N/D, nunca zero. Falhas funcionais/operacionais permanecem nos denominadores das aquisicoes validas; seus valores parciais ficam no CSV individual, fora das medias de ensaios concluidos. Uma falha de analise nao e atribuida ao SLAM. Trajetorias com distancia GT menor que 0,10 m nao entram nas medias de ATE/RPE, mas permanecem nos resultados individuais e contagens.</p>
<h2>Confiabilidade e metricas individuais</h2><div class="scroll">{table(display)}</div>
<h2>Conclusoes operacionais e falhas</h2><div class="scroll">{table(counts)}</div>
<h2>Comparacao de metodos</h2><p>Somente repeticoes comuns aos tres metodos, por cenario e metrica. CSV preserva contagem de valores disponiveis; DP ausente para n=1.</p>{"".join(charts)}
<h2>Arquivos de comparacao</h2><ul>{"".join(f'<li><a href="{f.name}">{f.name}</a></li>' for f in sorted(out.glob("*.csv")))}</ul>
<p>Recursos: RSS soma de processos pode incluir paginas compartilhadas; CPU observada subestima processos entre amostras. RTF e diagnostico da execucao, nao tempo computacional isolado do SLAM. As metricas de trajetoria usam alinhamento inicial SE(2), grade de 5 Hz, sem extrapolacao. As rotas fisicas sao verificadas por ground truth.</p>'''
    (out/"relatorio_comparativo.html").write_text(html,encoding="utf-8")
    atomic(out/"comparacao_manifest.json",{"resumo_sha256":sha(analysis/"resumo_analise.csv"),
           "total":len(plan),"repeticoes":1 if meta["modo"]=="piloto" else len(plan)//48,
           "comparador_sha256":sha(Path(__file__)),"relatorio_sha256":sha(out/"relatorio_comparativo.html")})
    print(f"Relatorio: {out/'relatorio_comparativo.html'}")
    print(f"{valid}/{len(df)} aquisicoes validadas; {aptos}/{len(df)} aptos em todas as metricas")
    return 0

if __name__=="__main__":raise SystemExit(main())
