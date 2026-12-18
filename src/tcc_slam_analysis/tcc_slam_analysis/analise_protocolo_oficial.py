"""Janela, grade temporal e verificacoes exclusivas das bags oficial_v1."""
from __future__ import annotations
import hashlib
import json
import math
from pathlib import Path
import numpy as np

TOPICOS_POSE = {"graph": "/feedback/robot_position", "rbpf": "/rbpf/pose_at_update",
                "ekf": "/ekf/pose_at_update"}
HZ = 5
COBERTURA_MIN = 95.
LACUNA_MAX = .5

def igual(a,b):
    return math.isclose(float(a),float(b),rel_tol=0,abs_tol=1e-6)

def eventos_oficiais(dados, path, man, modo, duracao, metodo):
    from tcc_slam_analysis.analisar_experimento import unir_eventos
    obs=man["observacao"]
    cat=obs["classificacao"]
    if (man.get("status_validacao_aquisicao")!="validado" or
        man.get("auditoria_aquisicao",{}).get("status")!="ok" or
        man["classificacao"]!=cat or cat not in ("concluido","falha_funcional","falha_operacional")):
        raise RuntimeError("Aquisicao nao validada")
    if man["modo_experimento"]!=modo or man["slam_method"]!=metodo:
        raise RuntimeError("Metodo/movimentacao divergem do manifest")
    for k in ("inicio_simulado_s","fim_previsto_simulado_s","fim_observado_simulado_s"):
        if not math.isfinite(float(obs[k])) or not igual(obs[k],man[k]):
            raise RuntimeError("Janela divergente: "+k)
    start,end=obs["inicio_simulado_s"],obs["fim_previsto_simulado_s"]
    kind=obs["inicio_evento_tipo"]
    expected="EXPLORATION_STARTED" if modo=="fronteiras" else "ROUTE_STARTED"
    if kind!=expected:
        raise RuntimeError("Nao houve inicio experimental verificavel")
    bruto=(Path(path).parent/"eventos_monitor.json").read_bytes()
    if hashlib.sha256(bruto).hexdigest()!=man["eventos_monitor_sha256"]:
        raise RuntimeError("Journal divergente")
    journal=json.loads(bruto)
    events=journal["eventos"]
    if journal["versao"]!=1 or len(events)!=obs["eventos_monitor_quantidade"]:
        raise RuntimeError("Journal invalido")
    bag=[e for e in dados["eventos_brutos"] if e.get("event")!="EVENTS_READY_PROBE"]
    for e in events:
        e["tempo_s"]=float(e["timestamp"])
        if not math.isfinite(e["tempo_s"]) or e["tempo_s"]<0:raise RuntimeError("Evento temporal invalido")
    starts=[e for e in events if e["event"]==expected]
    if len(starts)!=1 or not igual(starts[0]["tempo_s"],start) or not any(
        e["event"]==expected and igual(e["tempo_s"],start) for e in bag):
        raise RuntimeError("Inicio nao demonstrado no monitor e bag")
    if modo=="fronteiras":
        if not igual(man["duracao_configurada_s"],duracao):
            raise RuntimeError("Duracao diverge do plano")
        if cat!="falha_funcional" and not igual(end,start+duracao):
            raise RuntimeError("Janela fronteiras divergente")
        if cat=="falha_funcional" and end>start+duracao+0.1:
            raise RuntimeError("Janela de falha fora do limite")
    else:
        if starts[0].get("route_sha256")!=man.get("rota_sha256"):
            raise RuntimeError("Hash de rota divergente")
        if cat!="falha_funcional":
            terminal="ROUTE_COMPLETED" if cat=="concluido" else "ROUTE_FAILED"
            fins=[e for e in events if e["event"] in ("ROUTE_COMPLETED","ROUTE_FAILED")]
            if len(fins)!=1 or fins[0]["event"]!=terminal or not igual(fins[0]["tempo_s"],end):
                raise RuntimeError("Fim da rota divergente")
            if not any(e["event"]==terminal and igual(e["tempo_s"],end) for e in bag):
                raise RuntimeError("Evento terminal ausente na bag")
            if (cat=="concluido")!=bool(man["rota_concluida"]):
                raise RuntimeError("Estado da rota divergente")
    if modo=="rota_fixa":
        total=int(starts[0]["waypoints"])
        if total<1:raise RuntimeError("Rota sem waypoints")
        seq={}
        for e_type in ("GOAL_SENT","GOAL_REACHED"):
            seq[e_type]=[int(e["waypoint_index"]) for e in events if e["event"]==e_type and start<=e["tempo_s"]<=end]
            target=list(range(1,total+1))
            if seq[e_type]!=(target if cat=="concluido" else target[:len(seq[e_type])]):
                raise RuntimeError("Sequencia de rota invalida: "+e_type)
        if len(seq["GOAL_REACHED"])>len(seq["GOAL_SENT"]):
            raise RuntimeError("Waypoints atingidos sem envio")
    merged, n=unir_eventos(bag,events)
    # A origem da janela e o monitor; a uniao apenas recupera eventos redundantes.
    man={**man,"inicio_evento_tipo":kind,"resultado_operacional":cat}
    return merged, man, {"experimento_fonte_intervalo":"manifest_oficial",
                         "qualidade_eventos_rosbag":len(bag),
                         "qualidade_eventos_monitor":len(events),
                         "qualidade_eventos_recuperados_monitor":n}

def intervalo_oficial(man, clocks, referencia, odom):
    inicio=float(man["inicio_simulado_s"]); fim=float(man["fim_previsto_simulado_s"])
    if not inicio<fim or float(man["fim_observado_simulado_s"])<fim-.1:
        raise RuntimeError("Janela invalida")
    clk=np.asarray(clocks,dtype=float)
    ok=bool(len(clk) and np.isfinite(clk).all() and clk.min()<=inicio+.1 and clk.max()>=fim-.1
            and not np.any(np.diff(clk)<-.001))
    for tabela in (referencia,odom):
        if tabela is None or len(tabela)<2:ok=False;continue
        t=np.asarray(tabela["tempo_s"],dtype=float)
        ok=ok and bool(t.min()<=inicio+.5 and t.max()>=fim-.5)
    return inicio,fim,fim,bool(ok)

def grade_oficial(inicio,fim):
    # Grade uniforme relativa ao inicio. Nao extrapolar a janela.
    return inicio+np.arange(int(math.floor((fim-inicio)*HZ+1e-8))+1)/HZ

def qualidade_grade(tabela, grade, inicio, fim, prefixo):
    t=tabela["tempo_s"].to_numpy() if not tabela.empty else np.array([])
    p="qualidade_"+prefixo
    cobertura=100*len(t)/len(grade)
    atraso=float(t[0]-inicio) if len(t) else float("nan")
    gap=float(np.max(np.diff(np.r_[inicio,t,fim]))) if len(t) else float("nan")
    return {p+"_grade_amostras":len(t),p+"_grade_esperadas":len(grade),
            p+"_grade_cobertura_pct":cobertura,p+"_grade_lacuna_max_s":gap,
            p+"_grade_atraso_inicial_s":atraso,
            p+"_grade_ok":bool(len(t)>=2 and cobertura>=COBERTURA_MIN and gap<=LACUNA_MAX+1e-8)}
