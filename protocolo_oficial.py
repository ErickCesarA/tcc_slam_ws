"""Pure functions shared by official acquisition, audit and offline tests."""
from __future__ import annotations
import hashlib
import json
import random
from pathlib import Path
from matriz_tcc import (EXPECTED, seed, matriz_oficial, seed_condicao,
                        validar_repeticoes, REPETICOES_PADRAO)
from experimento_paths import nome_experimento

LEGACY_VERSION = "bateria_oficial_v1"
VERSION = "bateria_oficial_v2"
SUPPORTED_VERSIONS = (LEGACY_VERSION, VERSION)
SEED_BASE = 1000
ORDER_SEED = 20261218
FRONTIER_S = 180.0
PILOT_FRONTIER_S = 45.0
ROUTE_GOAL_S = 60.0
ROUTE_MAX_S = 300.0

CORE = ("/clock", "/raw/scan", "/raw/odom", "/raw/imu/data", "/raw/tf",
        "/scan", "/odom", "/imu/data", "/tf", "/tf_static", "/ground_truth/odom",
        "/sensor_uncertainty/status")
COMMON = CORE + ("/map", "/cmd_vel", "/cmd_vel_nav", "/cmd_vel_smoothed",
                 "/exploration/events", "/exploration/events_ack", "/plan",
                 "/global_costmap/costmap", "/local_costmap/costmap",
                 "/navigate_to_pose/_action/status", "/navigate_to_pose/_action/feedback",
                 "/compute_path_to_pose/_action/status", "/parameter_events", "/rosout")
DIAGNOSTICS = {
    "graph": ("/feedback/graphslam_stats", "/feedback/robot_position"),
    "rbpf": ("/particlecloud", "/rbpf/pose_at_update"),
    "ekf": ("/landmark_observations", "/ekf/pose_at_update", "/ekf/map_builder_status",
            "/state_viz", "/data_association_viz"),
}
NODES = {"graph": ("mrpt_graphslam_2d",), "rbpf": ("mrpt_rbpf_slam",),
         "ekf": ("mrpt_ekf_slam_2d", "landmark_detector", "ekf_map_builder")}

def sha(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for chunk in iter(lambda: f.read(1024*1024), b""):
            h.update(chunk)
    return h.hexdigest()

def atomic(path, obj):
    path = Path(path); path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name(path.name+".tmp")
    with temp.open("w", encoding="utf-8") as f:
        json.dump(obj, f, indent=2, ensure_ascii=False, allow_nan=False, sort_keys=True)
        f.write("\n"); f.flush()
        import os
        os.fsync(f.fileno())
    temp.replace(path)

def read(path, default=None):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except FileNotFoundError:
        return default

def digest(obj):
    return hashlib.sha256(json.dumps(obj, sort_keys=True, separators=(",", ":"),
                                     ensure_ascii=False, allow_nan=False).encode()).hexdigest()

def repetitions_for_mode(mode, repeticoes=None):
    if mode not in ("piloto", "oficial"):
        raise ValueError("modo invalido")
    n = validar_repeticoes(repeticoes if repeticoes is not None else
                           (1 if mode == "piloto" else REPETICOES_PADRAO))
    if mode == "piloto" and n != 1:
        raise ValueError("O piloto tem uma repeticao fixa (12 ensaios); --repeticoes vale para o modo oficial.")
    return n

def make_plan(mode, version=VERSION, repeticoes=None):
    if version not in SUPPORTED_VERSIONS:raise ValueError("versao invalida")
    n = repetitions_for_mode(mode, repeticoes)
    if version == LEGACY_VERSION and mode == "oficial" and n != REPETICOES_PADRAO:
        raise ValueError("O protocolo legado possui tres repeticoes fixas.")
    # O piloto mantem seus IDs e seeds historicos, independente de N oficial.
    rows = matriz_oficial(REPETICOES_PADRAO if mode == "piloto" else n)
    blocks = {}
    for i,method,motion,mapid,rep,adverse,nominal in rows:
        if mode == "piloto" and (rep != 1 or mapid != (1 if motion == "fronteiras" else 2)):
            continue
        blocks.setdefault((mapid,motion,rep), []).append({
            "id":i if mode=="oficial" else 900+i,
            "id_canonico":i,
            "metodo":method,"movimentacao":motion,"mapa":mapid,"repeticao":rep,
            "incertezas":"sim" if adverse else "nao",
            "seed":seed_condicao(motion, mapid, rep, SEED_BASE),
            "id_nominal":nominal+(900 if mode=="piloto" else 0),
            "duracao":(FRONTIER_S if mode=="oficial" else PILOT_FRONTIER_S) if motion=="fronteiras" else None,
            "goal_timeout_sim_s":ROUTE_GOAL_S,"route_timeout_sim_s":ROUTE_MAX_S
        })
    rng=random.Random(ORDER_SEED)
    keys=sorted(blocks); rng.shuffle(keys)
    plan=[]
    for key in keys:
        members=sorted(blocks[key],key=lambda x:x["id"])
        rng.shuffle(members); plan.extend(members)
    for seq,row in enumerate(plan,1):
        row["ordem"]=seq
        if version==LEGACY_VERSION:
            row["pasta"]=nome_experimento(row["id"],row["metodo"],row["duracao"],row["mapa"])
        else:
            perfil="adverso" if row["incertezas"]=="sim" else "nominal"
            grupo=nome_experimento(row["id"]-row["repeticao"]+1,row["metodo"],row["duracao"],row["mapa"])+"_perfil_"+perfil
            row["grupo"]=grupo
            row["pasta"]=f"{grupo}/repeticao_{row['repeticao']:02d}_exp_{row['id']}"

    return plan

def retryable(category):
    return category in ("infraestrutura", "interrompido")

def accepted_category(category):
    return category in ("concluido", "falha_funcional", "falha_operacional")

def accepted_valid(man, trial, fingerprint):
    """Fail closed; never accept a legacy or mismatched acquisition."""
    return bool(man and man.get("status_validacao_aquisicao") == "validado" and
                man.get("versao_protocolo") == (VERSION if "grupo" in trial else LEGACY_VERSION) and
                man.get("plano_experimento") == trial and
                man.get("fingerprint_sha256") == fingerprint and
                accepted_category(man.get("classificacao")) and
                man.get("auditoria_aquisicao",{}).get("status") == "ok")

def startup_classification(gate, bootstrap):
    # Only a reported map/TF failure with the common infrastructure healthy
    # and the common motion completed is evidence of functional initialization failure.
    if gate and gate.get("status")=="failed":
        missing=set(gate.get("missing",[]))
        if gate.get("mode")=="pre_slam":
            return "infraestrutura"
        if gate.get("mode")=="pre_nav" and bootstrap and bootstrap.get("status")=="ok":
            if missing and missing <= {"map","tf_map_base"}:
                return "falha_funcional"
            if missing & {"clock","ground_truth","publicadores_sensores","scan","odom","tf_odom_lidar","recorder"}:
                return "infraestrutura"
    return "inconclusivo"

def execution_root(camp,trial):
    """Separar repeticao cientifica da reexecucao administrativa."""
    if "grupo" in trial:
        return Path(camp)/"execucoes"/trial["pasta"]
    # Compatibilidade de leitura de baterias antigas; nao renomear os manifests.
    return Path(camp)/"tentativas"/str(trial["id"])

def execution_dirs(camp,trial):
    root=execution_root(camp,trial)
    pattern="execucao_[0-9][0-9][0-9]" if "grupo" in trial else "[0-9][0-9][0-9]"
    return sorted(p for p in root.glob(pattern) if p.is_dir())

def execution_directory(camp,trial,number):
    label=f"execucao_{number:03d}" if "grupo" in trial else f"{number:03d}"
    return execution_root(camp,trial)/label

def valid_plan(mode,version,plan,repeticoes=None):
    # Nomes, IDs, relacao de pareamento e sementes devem ser os planejados.
    return plan==make_plan(mode,version,repeticoes)
