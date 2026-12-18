#!/usr/bin/env python3
"""ROS child: observe infra, record independent event journal, control one trial.
The supervisor owns the recorder and simulator, not this node.
"""
from __future__ import annotations
import argparse
import json
import math
import os
import re
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan, Imu
from lifecycle_msgs.srv import GetState, ChangeState
from lifecycle_msgs.msg import State
from action_msgs.srv import CancelGoal
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ManageLifecycleNodes
from executar_experimento import (MonitorExperimento, verificar_perfil_sensorial,
                                  verificar_seed_slam)
from protocolo_oficial import CORE, DIAGNOSTICS, NODES, atomic, read, startup_classification

FRESH_S = 10.0  # wall time infrastructure watchdog, not a scientific timeout
# Mesma lista do Lifecycle Manager do navigation.launch.py original.
NAV_ACTIVE = ("controller_server", "smoother_server", "planner_server",
              "route_server", "behavior_server", "velocity_smoother",
              "collision_monitor", "bt_navigator", "waypoint_follower")
STARTUP_MAX = 550.0
NAV_MANAGER_MAX = 45.0  # apos a prontidao pre-Nav2
NAV_ACTIVATION_MAX = 150.0  # limite de seguranca real, nao experimental
NAV_MANAGER = "lifecycle_manager_navigation"
CONTROLLER_START_MAX = 35.0


class TrialFailure(RuntimeError):
    def __init__(self, category, reason):
        super().__init__(reason); self.category=category


class Monitor(MonitorExperimento):
    def __init__(self, trial, directory):
        self.trial=trial; self.directory=directory
        self.clock_wall=0.; self.last_wall={}; self.first_clock=None
        self.event_start=None; self.event_start_kind=None
        self.event_terminal=None; self.first_goal=None
        self.last_event_ts=None; self.status_write=0.
        self.map_info=None; self.map_known=False
        self.nav_states={name:"sem_servico" for name in NAV_ACTIVE}
        self.nav_actions_ready=False
        self.nav_velocity_chain={}
        self.nav_velocity_endpoints={}
        self.nav_log_pos=0
        self.nav_log_tail=""
        self.last_gate={}
        self.journal=(directory/"eventos_monitor.jsonl").open("a",encoding="utf-8",buffering=1)
        super().__init__(trial["movimentacao"])
        self.coletando_eventos=True
        for topic,cls in (("/scan",LaserScan),("/raw/scan",LaserScan),
                          ("/odom",Odometry),("/raw/odom",Odometry),
                          ("/imu/data",Imu),("/raw/imu/data",Imu),
                          ("/ground_truth/odom",Odometry)):
            self.create_subscription(cls,topic,lambda msg,t=topic:self.touch(t,msg),qos_profile_sensor_data)
        from rclpy.qos import QoSProfile, DurabilityPolicy
        self.create_subscription(OccupancyGrid,"/map",self.on_map,
                                 QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.plan_client=ActionClient(self,ComputePathToPose,"/compute_path_to_pose")
        self.state_clients={name:self.create_client(GetState,f"/{name}/get_state") for name in NAV_ACTIVE}
        self.change_clients={name:self.create_client(ChangeState,f"/{name}/change_state") for name in NAV_ACTIVE}
        self.startup_client=self.create_client(ManageLifecycleNodes,f"/{NAV_MANAGER}/manage_nodes")
        self.nav_startup_future=None
        self.nav_discovered_since=None
        self.costmap_readiness={}


    def touch(self, topic, msg):
        if msg.header.stamp.sec or msg.header.stamp.nanosec:
            self.last_wall[topic]=time.monotonic()

    def on_map(self, msg):
        self.map_info={"frame":msg.header.frame_id,"resolution":float(msg.info.resolution),
                       "width":int(msg.info.width),"height":int(msg.info.height)}
        self.map_known=(msg.header.frame_id=="map" and msg.info.width>0 and msg.info.height>0
                        and len(msg.data)==msg.info.width*msg.info.height and any(v>=0 for v in msg.data))

    def clock_callback(self,msg):
        old=self.tempo_simulado
        super().clock_callback(msg)
        if old is None or self.tempo_simulado>old:
            self.clock_wall=time.monotonic()
        if self.first_clock is None and self.tempo_simulado>0:
            self.first_clock=self.tempo_simulado

    def event_callback(self,msg):
        # Existing event protocol ACK; do not use legacy first-goal window.
        try:
            e=json.loads(msg.data); name=e["event"]
            if not isinstance(name,str): raise ValueError("event")
        except (KeyError,TypeError,ValueError):
            self.erro_eventos="Evento invalido"; return
        if name=="EVENTS_READY_PROBE":
            super().event_callback(msg); return
        try:
            t=float(e["timestamp"])
            if not math.isfinite(t) or t<0: raise ValueError()
        except (KeyError,TypeError,ValueError):
            self.erro_eventos=f"Timestamp invalido: {name}"; return
        if self.last_event_ts is not None and t < self.last_event_ts-1e-6:
            self.erro_eventos="Eventos fora de ordem temporal"
        self.last_event_ts=t
        self.eventos_monitor.append(e)
        self.journal.write(json.dumps(e,allow_nan=False,ensure_ascii=False)+"\n")
        expected="EXPLORATION_STARTED" if self.movimentacao=="fronteiras" else "ROUTE_STARTED"
        if name==expected:
            if self.event_start is not None:
                self.erro_eventos="Evento inicial duplicado"
            else:
                self.event_start=t; self.event_start_kind=name
        if name=="GOAL_SENT" and self.first_goal is None:
            if e.get("goal_id")!=1 or (self.movimentacao=="rota_fixa" and e.get("waypoint_index")!=1):
                self.erro_eventos="Primeiro GOAL_SENT nao corresponde ao objetivo 1"
            self.first_goal=t
        if name=="NAV2_RESULT_INCONSISTENT":
            self.erro_eventos="Resultado de navegacao inconclusivo: "+str(e.get("reason","sem motivo"))
        if name in ("ROUTE_COMPLETED","ROUTE_FAILED"):
            if self.event_terminal is not None:
                self.erro_eventos="Evento terminal duplicado"
            self.event_terminal=e

    def fresh(self):
        now=time.monotonic()
        return (self.tempo_simulado is not None and now-self.clock_wall < FRESH_S
                and all(now-self.last_wall.get(t,0)<FRESH_S for t in
                        ("/scan","/raw/scan","/odom","/raw/odom","/imu/data","/raw/imu/data","/ground_truth/odom")))

    def graph(self):
        names=[name for name,_ in self.get_node_names_and_namespaces()]
        recorder=names.count("rosbag2_recorder")==1
        return names,recorder

    def recorder_subscribed(self, topics):
        return all(any(x.node_name=="rosbag2_recorder" for x in
            self.get_subscriptions_info_by_topic(t)) for t in topics)

    def heartbeat(self, phase):
        now=time.monotonic()
        if now-self.status_write>=1.0:
            methods,recorder=self.graph()
            atomic(self.directory/"monitor.json",{"phase":phase,"sim_s":self.tempo_simulado,
                "wall_monotonic":now,"infra_fresh":self.fresh(),"recorder":recorder,
                "nodes":methods,"start_sim_s":self.event_start,
                "event_count":len(self.eventos_monitor),
                "nav_states":self.nav_states,"nav_actions_ready":self.nav_actions_ready,
                "nav_velocity_chain":self.nav_velocity_chain,
                "nav_velocity_endpoints":self.nav_velocity_endpoints,
                "lifecycle_managers":[n for n in methods if n.startswith("lifecycle_manager")]})
            self.status_write=now

    def step(self, phase):
        rclpy.spin_once(self,timeout_sec=.05)
        self.heartbeat(phase)
        if self.erro_clock:
            raise TrialFailure("infraestrutura","Retrocesso no /clock")
        if self.erro_eventos:
            raise TrialFailure("inconclusivo",self.erro_eventos)

    def request_nav_startup(self):
        """Apenas uma transicao, depois da descoberta estavel dos servicos."""
        if self.nav_startup_future is not None:
            if not self.nav_startup_future.done():return False
            try:ok=bool(self.nav_startup_future.result().success)
            except Exception as ex:
                raise TrialFailure("infraestrutura",f"Resposta do startup Nav2: {ex}") from ex
            if not ok:raise TrialFailure("infraestrutura","Lifecycle manager rejeitou STARTUP")
            return True
        ready=(self.startup_client.service_is_ready() and
               all(c.service_is_ready() for c in (*self.state_clients.values(),*self.change_clients.values())))
        if not ready:
            self.nav_discovered_since=None
            return False
        now=time.monotonic()
        if self.nav_discovered_since is None:
            self.nav_discovered_since=now
            return False
        if now-self.nav_discovered_since<2.:return False
        request=ManageLifecycleNodes.Request()
        request.command=ManageLifecycleNodes.Request.STARTUP
        self.nav_startup_future=self.startup_client.call_async(request)
        atomic(self.directory/"nav_startup_request.json",{"command":"STARTUP","sim_s":self.tempo_simulado})
        return False

    def await_costmaps(self):
        """Checagem temporaria antes da movimentacao; nao exige mapa livre."""
        topics=("/global_costmap/costmap","/local_costmap/costmap")
        def on_costmap(msg,topic):
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            if msg.info.width<=0 or msg.info.height<=0 or len(msg.data)!=msg.info.width*msg.info.height:return
            old=self.costmap_readiness.get(topic,{})
            count=old.get("samples",0)+(stamp>old.get("stamp_s",-1))
            self.costmap_readiness[topic]={"stamp_s":stamp,"samples":count,"wall":time.monotonic()}
        subs=[self.create_subscription(OccupancyGrid,t,lambda msg,t=t:on_costmap(msg,t),qos_profile_sensor_data) for t in topics]
        deadline=time.monotonic()+30.
        try:
            while time.monotonic()<deadline:
                self.step("pre_motion_costmaps")
                now=time.monotonic();sim=self.tempo_simulado
                if sim is not None and all(
                    (d:=self.costmap_readiness.get(t,{})).get("samples",0)>=2 and
                    0<=sim-d["stamp_s"]<=3. and now-d["wall"]<=5. for t in topics):
                    atomic(self.directory/"costmaps_pre_motion.json",{"status":"ok","topics":self.costmap_readiness})
                    return
                if not self.fresh() or self.nav_launch_failure():
                    raise TrialFailure("infraestrutura","Clock/sensores/Nav2 indisponiveis antes dos costmaps")
            atomic(self.directory/"costmaps_pre_motion.json",{"status":"failed","topics":self.costmap_readiness})
            raise TrialFailure("infraestrutura","Prontidao dos costmaps comuns nao confirmada")
        finally:
            for sub in subs:self.destroy_subscription(sub)

    def method_process_failure(self):
        """Ausencia no grafo DDS, sozinha, nao prova crash do metodo."""
        try:lines=(self.directory/"launch.log").read_text(errors="replace").splitlines()
        except OSError:return None
        patterns={"ekf":("mrpt_ekf_slam_2d","ekf_map_builder","landmark_detector"),
                  "graph":("mrpt_graphslam_2d","mrpt_graphslam_2d_node"),
                  "rbpf":("mrpt_rbpf_slam",)}[self.trial["metodo"]]
        for line in lines:
            if "process has died" in line and any(re.search(r"\["+re.escape(n)+r"-\d+\]",line) for n in patterns):
                return line.strip()
        return None

    def nav_ready(self, phase='pre_nav'):
        self.nav_actions_ready=bool(self.nav_disponivel() and self.plan_client.server_is_ready())
        futures={}
        for name,client in self.state_clients.items():
            self.nav_states[name]="sem_servico"
            if client.service_is_ready():
                futures[name]=client.call_async(GetState.Request())
        deadline=time.monotonic()+3.
        while time.monotonic()<deadline and not all(f.done() for f in futures.values()):
            self.step(phase)
        for name,f in futures.items():
            if not f.done():
                f.cancel()
                self.nav_states[name]="sem_resposta"
                continue
            try:
                state=f.result().current_state
                self.nav_states[name]=state.label
            except Exception:
                self.nav_states[name]="erro_resposta"
        managers=[n for n in self.graph()[0] if n.startswith("lifecycle_manager")]
        def endpoints(topic):
            return (
                {p.node_name for p in self.get_publishers_info_by_topic(topic)},
                {p.node_name for p in self.get_subscriptions_info_by_topic(topic)},
            )
        # Verifica apenas as ligacoes obrigatorias; recorder/observadores nao
        # interferem na validacao. O collision_monitor deve continuar a publicar
        # o comando final entregue ao bridge, sem bypass pelo controlador.
        for topic,publisher,subscriber in (
            ("/cmd_vel_nav","controller_server","velocity_smoother"),
            ("/cmd_vel_smoothed","velocity_smoother","collision_monitor"),
            ("/cmd_vel","collision_monitor","sensor_bridge"),
        ):
            pubs,subs=endpoints(topic)
            self.nav_velocity_endpoints[topic]={"publishers":sorted(pubs),"subscribers":sorted(subs)}
            self.nav_velocity_chain[topic]=bool(publisher in pubs and subscriber in subs)
            if topic=="/cmd_vel":
                # O bridge deve receber o monitor de colisao, nao o comando
                # direto dos servidores de movimento. Entidades adicionais
                # observadas (ex.: bootstrap em retirada DDS) ficam no log.
                self.nav_velocity_chain[topic]=self.nav_velocity_chain[topic] and not (
                    pubs & {"controller_server","behavior_server","velocity_smoother"})
        return (managers==[NAV_MANAGER] and self.nav_actions_ready and
                all(state=="active" for state in self.nav_states.values()))

    def nav_launch_failure(self):
        """Reaproveita a deteccao de falha fatal do worker original."""
        try:
            with (self.directory/"launch.log").open("rb") as f:
                f.seek(self.nav_log_pos)
                raw=f.read()
                self.nav_log_pos=f.tell()
        except FileNotFoundError:
            return None
        text=self.nav_log_tail+raw.decode("utf-8",errors="replace")
        lines=text.split("\n")
        self.nav_log_tail=lines.pop()
        for line in lines:
            if "lifecycle_manager" in line and "Failed to bring up all requested nodes" in line:
                return line.strip()
        return None

    def gate(self):
        pre_nav=read(self.directory/"readiness_monitor_pre_nav.json")
        pre_slam=read(self.directory/"navigation_gate_pre_slam.json")
        boot=read(self.directory/"bootstrap.json")
        for g in (read(self.directory/"readiness_monitor_pre_slam.json"),pre_slam,pre_nav):
            if g and g.get("status")=="failed":
                return startup_classification(g,boot),f"gate {g.get('mode')}: {g.get('missing')}"
        if boot and boot.get("status")=="failed":
            return "inconclusivo","Pre-condicao comum bootstrap: "+str(boot.get("reason"))
        return None

    def cancel_nav(self):
        clients=[self.create_client(CancelGoal,f"{name}/_action/cancel_goal")
                 for name in ("/navigate_to_pose","/compute_path_to_pose")]
        futures=[c.call_async(CancelGoal.Request()) for c in clients if c.service_is_ready()]
        deadline=time.monotonic()+1.
        while futures and not all(f.done() for f in futures) and time.monotonic()<deadline:
            rclpy.spin_once(self,timeout_sec=.05)
        for c in clients:self.destroy_client(c)


def stop_child(proc):
    if proc is None or proc.poll() is not None: return
    try:
        proc.send_signal(signal.SIGINT);proc.wait(timeout=3)
    except subprocess.TimeoutExpired:
        proc.terminate()
        try:proc.wait(timeout=2)
        except subprocess.TimeoutExpired:proc.kill();proc.wait()
    except ProcessLookupError:pass


def execute(config):
    directory=Path(config["directory"]); trial=config["trial"]
    outcome={"classificacao":"inconclusivo","motivo":"monitor nao finalizado",
             "inicio_simulado_s":None,"fim_previsto_simulado_s":None}
    movement=None; node=None; motion_start=None; phase="recorder"
    rclpy.init()
    try:
        node=Monitor(trial,directory)
        deadline=time.monotonic()+30
        while time.monotonic()<deadline:
            node.step(phase)
            if node.graph()[1]:
                atomic(directory/"monitor_ready.json",{"recorder":True});break
        else:raise TrialFailure("infraestrutura","Recorder nao descoberto antes do launch")
        phase="startup"; deadline=time.monotonic()+STARTUP_MAX
        last_probe=0.; first_infra_healthy=None; nav_start=None
        while time.monotonic()<deadline:
            node.step(phase)
            gate=node.gate()
            if gate:
                raise TrialFailure(*gate)
            if not node.graph()[1]:
                raise TrialFailure("infraestrutura","Recorder desapareceu na inicializacao")
            if node.fresh():
                first_infra_healthy=first_infra_healthy or time.monotonic()
            elif first_infra_healthy and time.monotonic()-first_infra_healthy>FRESH_S:
                # A launch may have just shut down after writing a gate report.
                gate=node.gate()
                raise TrialFailure(*(gate or ("infraestrutura","Clock/sensores indisponiveis apos prontidao")))
            boot=read(directory/"bootstrap.json")
            if not boot or boot.get("status")!="ok":continue
            pre_nav=read(directory/"readiness_monitor_pre_nav.json") or {}
            if pre_nav.get("status")!="ok":continue
            nav_start=nav_start if nav_start is not None else time.monotonic()
            elapsed=time.monotonic()-nav_start
            managers=[n for n in node.graph()[0] if n.startswith("lifecycle_manager")]
            if len(managers)>1:
                raise TrialFailure("infraestrutura",f"Lifecycle managers duplicados: {managers}")
            if elapsed>=NAV_MANAGER_MAX and managers!=[NAV_MANAGER]:
                raise TrialFailure("infraestrutura",f"Lifecycle manager Nav2 esperado ausente: {managers}")
            if time.monotonic()-last_probe<1.:continue
            last_probe=time.monotonic()
            failure=node.nav_launch_failure()
            if failure:
                raise TrialFailure("infraestrutura","Falha fatal de inicializacao Nav2: "+failure)
            if node.request_nav_startup() and node.nav_ready():break
            if elapsed>=NAV_ACTIVATION_MAX:
                raise TrialFailure("infraestrutura",f"Prontidao comum Nav2 nao confirmada antes da movimentacao; estados={node.nav_states}, actions={node.nav_actions_ready}, cmd_vel={node.nav_velocity_chain}")
        else:
            gate=node.gate()
            raise TrialFailure(*(gate or ("inconclusivo","Limite real de inicializacao; origem nao confirmada")))
        # O worker original liberava a aquisicao apos lifecycle ativo/actions.
        # Antes da movimentacao oficial, aguarde separadamente a descoberta
        # dos endpoints da cadeia de comando, sem confundir com lifecycle.
        phase="pre_motion"
        chain_deadline=time.monotonic()+20.
        nav_ok=True
        while not (nav_ok and len(node.nav_velocity_chain)==3 and all(node.nav_velocity_chain.values())):
            if time.monotonic()>=chain_deadline:
                raise TrialFailure("infraestrutura",f"Prontidao de comando nao confirmada: estados={node.nav_states}, endpoints={node.nav_velocity_endpoints}")
            node.step(phase)
            nav_ok=node.nav_ready(phase)
            failure=node.nav_launch_failure()
            if failure:
                raise TrialFailure("infraestrutura","Nav2 perdeu a prontidao antes da movimentacao: "+failure)
        if not node.fresh():
            raise TrialFailure("infraestrutura","Sensores/clock ausentes antes do inicio da movimentacao")
        if not node.map_known or not node.map_info or abs(node.map_info["resolution"]-.05)>1e-6:
            raise TrialFailure("inconclusivo",f"Mapa/resolucao nativa invalida: {node.map_info}")
        if [n for n in node.graph()[0] if n.startswith("lifecycle_manager")]!=[NAV_MANAGER]:
            raise TrialFailure("infraestrutura","Numero incorreto de lifecycle managers")
        outcome["status_sensorial_inicial"]=verificar_perfil_sensorial(node,trial["incertezas"]=="sim",trial["seed"])
        outcome["seed_slam_efetiva"]=verificar_seed_slam(node,trial["metodo"],trial["seed"])
        outcome["mapa_inicial_info"]=node.map_info
        outcome["consumidores_sensores"]={t:sorted({i.node_name for i in node.get_subscriptions_info_by_topic(t)})
                                         for t in ("/scan","/odom","/imu/data")}
        required=CORE+("/map","/exploration/events")+tuple(DIAGNOSTICS[trial["metodo"]][:3 if trial["metodo"]=="ekf" else 2])
        deadline=time.monotonic()+30
        while not node.recorder_subscribed(required):
            node.step("pre_motion")
            if not node.graph()[1] or time.monotonic()>=deadline:
                raise TrialFailure("infraestrutura","Assinaturas essenciais do recorder nao confirmadas")
        if not node.fresh():
            raise TrialFailure("infraestrutura","Sensores/clock ausentes na liberacao")
        node.await_costmaps()
        phase="motion"; motion_start=node.tempo_simulado
        exe="fixed_route" if trial["movimentacao"]=="rota_fixa" else "frontier_explorer"
        cmd=["ros2","run","tcc_slam_exploration",exe,"--ros-args","-p","use_sim_time:=true",
             "-p","require_event_ack:=true"]
        if exe=="fixed_route":
            cmd += ["-p",f"map_id:={trial['mapa']}","-p",f"goal_timeout_sim_s:={trial['goal_timeout_sim_s']}",
                    "-p",f"route_timeout_sim_s:={trial['route_timeout_sim_s']}"]
        movement=subprocess.Popen(cmd,stdout=None,stderr=None)
        deadline_start=time.monotonic()+CONTROLLER_START_MAX
        method_missing_since=None
        nav_missing_since=None
        while rclpy.ok():
            node.step(phase)
            names,recorder=node.graph()
            if not recorder or not node.fresh():
                raise TrialFailure("infraestrutura","Recorder, clock ou sensores deixaram de atualizar")
            if not set(NODES[trial["metodo"]])<=set(names):
                method_missing_since=method_missing_since or time.monotonic()
                if time.monotonic()-method_missing_since>=3.:
                    failure=node.method_process_failure()
                    if failure:
                        raise TrialFailure("falha_funcional","Componente do metodo encerrou durante a movimentacao: "+failure)
                    if time.monotonic()-method_missing_since>=8.:
                        raise TrialFailure("inconclusivo","Componente ausente no grafo DDS, sem prova de encerramento do processo")
            else: method_missing_since=None
            if node.event_terminal and trial["movimentacao"]=="rota_fixa":
                t=float(node.event_terminal["timestamp"]);kind=node.event_terminal["event"]
                if node.event_start is None:
                    raise TrialFailure("inconclusivo",f"{kind} sem ROUTE_STARTED; origem nao demonstrada")
                reason=node.event_terminal.get("reason",kind)
                if kind=="ROUTE_FAILED" and "costmap timed out waiting for update" in str(reason).lower():
                    # Falha no custo de navegacao: nao ha evidencia suficiente
                    # para atribui-la ao estimador ou ao ambiente comum.
                    raise TrialFailure("inconclusivo","Causa de timeout do costmap nao isolada: "+str(reason))
                outcome.update(classificacao="concluido" if kind=="ROUTE_COMPLETED" else "falha_operacional",
                    motivo=reason,fim_previsto_simulado_s=t)
                break
            if node.event_start is None and time.monotonic()>=deadline_start:
                raise TrialFailure("inconclusivo","Controlador nao enviou evento inicial; causa indeterminada")
            if movement.poll() is not None:
                raise TrialFailure("inconclusivo","Controlador encerrou sem evento terminal verificavel")
            if not node.nav_disponivel():
                nav_missing_since=nav_missing_since or time.monotonic()
                if time.monotonic()-nav_missing_since>10.:
                    raise TrialFailure("inconclusivo","Action Nav2 indisponivel, causa nao demonstrada")
            else:nav_missing_since=None
            if node.event_start is None:continue
            elapsed=node.tempo_simulado-node.event_start
            if trial["movimentacao"]=="fronteiras" and elapsed>=trial["duracao"]:
                end=node.event_start+trial["duracao"]
                no_goal=node.first_goal is None or node.first_goal>end
                outcome.update(classificacao="falha_operacional" if no_goal else "concluido",
                    motivo="sem_objetivo" if no_goal else "janela_concluida",
                    fim_previsto_simulado_s=end)
                break
            if trial["movimentacao"]=="rota_fixa" and elapsed>trial["route_timeout_sim_s"]+15.:
                raise TrialFailure("inconclusivo","Limite simulado excedido sem evento terminal")
    except TrialFailure as exc:
        outcome.update(classificacao=exc.category,motivo=str(exc))
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        outcome.update(classificacao="interrompido",motivo="monitor interrompido")
    except Exception as exc:
        outcome.update(classificacao="inconclusivo",motivo=f"{type(exc).__name__}: {exc}")
        import traceback;traceback.print_exc()
    finally:
        if node:
            outcome["fase"]=phase
            if outcome["classificacao"] in ("concluido","falha_funcional","falha_operacional"):
                start=node.event_start
                kind=node.event_start_kind
                if start is None:
                    boot=read(directory/"bootstrap.json") or {}
                    start=motion_start if motion_start is not None else boot.get("start_sim_s")
                    kind="CONTROLLER_LAUNCH" if motion_start is not None else "BOOTSTRAP"
                end=outcome["fim_previsto_simulado_s"]
                if end is None:end=node.tempo_simulado
                outcome.update(inicio_simulado_s=start,inicio_evento_tipo=kind,
                               fim_previsto_simulado_s=end,fim_observado_simulado_s=node.tempo_simulado,
                               inicio_exploracao_s=node.event_start,primeiro_goal_s=node.first_goal,
                               rota_concluida=(node.event_terminal or {}).get("event")=="ROUTE_COMPLETED" if trial["movimentacao"]=="rota_fixa" else None)
                if start is None or end is None or end<=start:
                    outcome.update(classificacao="inconclusivo",motivo="Intervalo observado invalido")
            # Tambem preservar a janela observada de resultados inconclusivos,
            # sem converte-los em aquisicoes aceitas.
            if outcome.get("inicio_simulado_s") is None and node.event_start is not None:
                observed=node.tempo_simulado
                terminal=(node.event_terminal or {}).get("timestamp")
                outcome.update(inicio_simulado_s=node.event_start,inicio_evento_tipo=node.event_start_kind,
                               fim_previsto_simulado_s=terminal if terminal is not None else observed,
                               fim_observado_simulado_s=observed,
                               inicio_exploracao_s=node.event_start,primeiro_goal_s=node.first_goal)
            outcome["status_sensorial_final"]=node.status_incertezas
            outcome["eventos_monitor_quantidade"]=len(node.eventos_monitor)
            outcome["infra_fresh_final"]=node.fresh()
            outcome["ultimo_clock_s"]=node.tempo_simulado
            node.journal.flush();os.fsync(node.journal.fileno());node.journal.close()
            atomic(directory/"eventos_monitor.json",{"versao":1,"eventos":node.eventos_monitor})
            # Persist observation before cancellation/cleanup (no success inferred from process return).
            atomic(directory/"observacao.json",outcome)
            stop_child(movement)
            if rclpy.ok() and motion_start is not None:
                try:node.cancel_nav()
                except Exception:pass
            node.destroy_node()
        else:atomic(directory/"observacao.json",outcome)
        if rclpy.ok():rclpy.shutdown()
    return 0

def main():
    ap=argparse.ArgumentParser();ap.add_argument("--config",required=True,type=Path)
    return execute(read(ap.parse_args().config))

if __name__=="__main__":raise SystemExit(main())
