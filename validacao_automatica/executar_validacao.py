#!/usr/bin/env python3
"""Executa os controles A/B/C/D em sequencia. Nao escreve em bags/results oficiais."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid
from datetime import datetime

LOCAL = Path(__file__).resolve().parent
BASE = ['/clock','/scan','/odom','/ground_truth/odom','/imu/data','/tf','/tf_static','/map']
INPUT = [t for t in BASE if t != '/map']
NAV = ['/cmd_vel','/cmd_vel_nav','/cmd_vel_smoothed','/plan','/global_costmap/costmap','/local_costmap/costmap','/transformed_global_plan','/exploration/events']
EKF = ['/landmark_observations','/data_association_viz','/state_viz']
NODES = ['/controller_server','/planner_server','/bt_navigator','/velocity_smoother','/collision_monitor']


def say(s): print(f'[{datetime.now():%H:%M:%S}] {s}', flush=True)
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def write_json(p, obj):
    tmp=p.with_suffix('.tmp'); tmp.write_text(json.dumps(obj,indent=2,ensure_ascii=False)+'\n'); tmp.replace(p)
def metadata(p):
    import yaml
    return yaml.safe_load((p/'metadata.yaml').read_text())['rosbag2_bagfile_information']
def counts(p):
    return {x['topic_metadata']['name']:int(x['message_count']) for x in metadata(p)['topics_with_message_count']}

def discover(ws, mid, route_hash):
    found=[]
    for p in sorted((ws/'bags').glob('*/manifest.json')):
        try:
            m=json.loads(p.read_text()); method=m.get('slam_method')
            if method not in ('graph','rbpf') or int(m['map_id'])!=mid or m.get('modo_experimento')!='rota_fixa' or m.get('rota_concluida') is not True or m.get('rota_sha256')!=route_hash or m.get('estado_execucao') not in ('analisado','gravacao_concluida'): continue
            bag=p.parent/'dados'/'ground_truth'; c=counts(bag)
            if not all(c.get(t,0)>0 for t in INPUT): continue
            found.append((bag,m))
        except Exception as ex: say(f'Ignorando manifest/bag {p.parent.name}: {ex}'); continue
    return sorted(found,key=lambda x:(x[1]['slam_method']!='graph',int(x[1]['experimento'])))

class Process:
    def __init__(self, cmd, log, env):
        self.log=log; self.f=log.open('w'); self.f.write('COMANDO: '+repr(cmd)+'\n'); self.f.flush()
        try: self.p=subprocess.Popen(cmd,stdout=self.f,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,env=env,start_new_session=True)
        except BaseException: self.f.close(); raise
    def text(self): return self.log.read_text(errors='replace')
    def alive(self): return self.p.poll() is None
    def stop(self):
        forced=False
        # Send SIGINT to the launcher itself first; let ROS launch shut down children.
        if self.alive():
            self.p.send_signal(signal.SIGINT)
            try: self.p.wait(timeout=15)
            except subprocess.TimeoutExpired:
                forced=True
                for sig,seconds in [(signal.SIGTERM,5),(signal.SIGKILL,3)]:
                    try: os.killpg(self.p.pid,sig)
                    except ProcessLookupError: pass
                    try: self.p.wait(timeout=seconds); break
                    except subprocess.TimeoutExpired: pass
        # Also remove any lingering children in this process group only.
        try: os.killpg(self.p.pid,0)
        except ProcessLookupError: pass
        else:
            forced=True
            try: os.killpg(self.p.pid,signal.SIGTERM)
            except ProcessLookupError: pass
            time.sleep(.5)
            try: os.killpg(self.p.pid,signal.SIGKILL)
            except ProcessLookupError: pass
        self.f.close(); return forced

class Runner:
    def __init__(self, args, root, share):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from rosgraph_msgs.msg import Clock
        from std_msgs.msg import String
        from nav_msgs.msg import Odometry
        from tf2_ros import Buffer, TransformListener
        self.r=rclpy; self.a=args; self.root=root; self.share=share; self.procs=[]; self.events=[]; self.clock=None; self.clock_changed=0; self.gt=None; self.backwards=False; self.final=None; self.event_enabled=False
        self.n=Node('validacao_executor_'+uuid.uuid4().hex[:8],parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
        q=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.n.create_subscription(Clock,'/clock',self.on_clock,q)
        self.n.create_subscription(Odometry,'/ground_truth/odom',self.on_gt,q)
        self.n.create_subscription(String,'/exploration/events',self.on_event,1000)
        self.probe=self.n.create_publisher(String,'/exploration/events',10)
        self.ack=self.n.create_publisher(String,'/exploration/events_ack',10)
        self.String=String; self.buf=Buffer(); self.listener=TransformListener(self.buf,self.n)
    def on_clock(self,m):
        t=m.clock.sec+m.clock.nanosec/1e9
        if self.clock is not None and t<self.clock: self.backwards=True
        if self.clock!=t: self.clock_changed=time.monotonic()
        self.clock=t
    def on_gt(self,m): self.gt=m
    def on_event(self,m):
        if not self.event_enabled: return
        try: e=json.loads(m.data)
        except ValueError: return
        if e.get('event')=='EVENTS_READY_PROBE':
            if e.get('token'): self.ack.publish(self.String(data=e['token']))
            return
        self.events.append(e)
        if e.get('event') in ('ROUTE_COMPLETED','ROUTE_FAILED','ROUTE_START_TIMEOUT'): self.final=e
        if e.get('event') in ('GOAL_SENT','GOAL_REACHED','GOAL_TF_RETRY','GOAL_INVALID_PATH_RETRY','GOAL_TIMEOUT','ROUTE_FAILED','ROUTE_COMPLETED'): say(str(e.get('event'))+' '+str(e.get('waypoint_index','')))
    def spin(self,sec=.1): self.r.spin_once(self.n,timeout_sec=sec)
    def delay(self,sec):
        end=time.monotonic()+sec
        while time.monotonic()<end: self.spin(.05); time.sleep(.01)
    def wait(self, pred, timeout, label, procs=()):
        end=time.monotonic()+timeout; report=0
        while time.monotonic()<end:
            self.spin(.05)
            for p in procs:
                if not p.alive(): raise RuntimeError(f'Processo encerrou antes de {label}: {p.log.name}')
            if pred(): return
            if time.monotonic()>report: say('Aguardando '+label); report=time.monotonic()+10
            time.sleep(.05)
        raise RuntimeError('Timeout aguardando '+label)
    def start(self,cmd,log,env):
        p=Process(cmd,log,env); self.procs.append(p); return p
    def pubs(self,t): return {x.node_name for x in self.n.get_publishers_info_by_topic(t)}
    def subs(self,t): return {x.node_name for x in self.n.get_subscriptions_info_by_topic(t)}
    def recorder_ready(self, topics): return all('rosbag2_recorder' in self.subs(t) for t in topics)
    def nodes(self): return {('/'+ns.strip('/')+'/' if ns.strip('/') else '/')+name for name,ns in self.n.get_node_names_and_namespaces()}
    def foreign(self): return self.nodes()-{self.n.get_fully_qualified_name()}
    def state_ready(self, launch, mode):
        from lifecycle_msgs.srv import GetState
        clients=[self.n.create_client(GetState,n+'/get_state') for n in NODES]
        try:
            def pre():
                if 'Failed to bring up all requested nodes' in launch.text(): raise RuntimeError('Nav2 falhou na ativacao; ver navigation.log')
                return all(c.service_is_ready() for c in clients) and self.clock is not None and self.clock>0
            self.wait(pre,self.a.timeout_inicio,'servicos Nav2 e clock',[launch])
            def active():
                if 'Failed to bring up all requested nodes' in launch.text(): raise RuntimeError('Nav2 falhou na ativacao')
                futures=[c.call_async(GetState.Request()) for c in clients]
                end=time.monotonic()+3
                while time.monotonic()<end and not all(f.done() for f in futures): self.spin(.05)
                ok=all(f.done() and not f.exception() and f.result().current_state.id==3 for f in futures)
                for f in futures:
                    if not f.done(): f.cancel()
                return ok
            self.wait(active,self.a.timeout_inicio,'lifecycle ACTIVE',[launch])
            expected='ekf_map_builder' if mode=='C' else 'validation_reference'
            self.wait(lambda:self.pubs('/map')=={expected} and all(self.pubs(t) for t in BASE),40,'mapa exclusivo e sensores',[launch])
            from rclpy.time import Time
            self.wait(lambda:self.gt is not None and self.buf.can_transform('map','base_link',Time()),20,'ground truth e TF',[launch])
            self.initial_alignment(mode)
        finally:
            for c in clients: self.n.destroy_client(c)
    def initial_alignment(self,mode):
        from rclpy.time import Time
        tf=self.buf.lookup_transform('map','base_link',Time()).transform
        p=self.gt.pose.pose
        def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        err=math.hypot(tf.translation.x-p.position.x,tf.translation.y-p.position.y)
        ang=abs(math.atan2(math.sin(yaw(tf.rotation)-yaw(p.orientation)),math.cos(yaw(tf.rotation)-yaw(p.orientation))))
        self.alignment={'erro_xy_m':err,'erro_yaw_rad':ang}
        if err>.20 or ang>.20: raise RuntimeError(f'Referenciais iniciais incompatíveis no teste {mode}: {self.alignment}')
    def case(self,mode,mid,rep,folder,route,source):
        self.events=[]; self.final=None; self.clock=None; self.gt=None; self.clock_changed=0; self.backwards=False; self.event_enabled=mode!='D'; self.alignment=None
        # New TF cache for every simulation (sim time starts again at zero).
        self.buf.clear()
        folder.mkdir(); env=os.environ.copy(); env['GZ_PARTITION']='tcc_validation_'+uuid.uuid4().hex
        result={'teste':mode,'mapa':mid,'repeticao':rep,'rota_sha256':sha(route),'waypoints_planejados':len(json.loads(route.read_text())['waypoints']),'estado':'infraestrutura','dados_validos':False,'validacao_dados':'preliminar: contagens e eventos; analise temporal/TF posterior','rota_concluida':None}
        write_json(folder/'resultado.json',result)
        bag=folder/'bag'; recorder=None; launch=None; movement=None; player=None; stage='inicio'; forced=[]; error=None
        try:
            if mode=='D':
                if source is None: raise RuntimeError('Nenhuma rosbag Graph/RBPF concluida com hash da rota atual e entradas completas')
                src,man=source; result['bag_origem']=str(src); result['manifest_origem']=man; result['taxa_reproducao']=self.a.taxa
                launch=self.start(['ros2','launch',str(LOCAL/'offline.launch.py')],folder/'navigation.log',env)
                self.wait(lambda:all('/'+x in self.nodes() for x in ('validation_tf_relay','landmark_detector','mrpt_ekf_slam_2d','ekf_map_builder')),self.a.timeout_inicio,'nos offline',[launch])
                player=self.start(['ros2','bag','play',str(src),'--rate',str(self.a.taxa),'--start-paused','--topics',*INPUT,'--remap','/tf:=/validation/input_tf','/tf_static:=/validation/input_tf_static'],folder/'reproducao.log',env)
                from rosbag2_interfaces.srv import Resume
                client=self.n.create_client(Resume,'/rosbag2_player/resume')
                self.wait(lambda:client.service_is_ready() and all(self.pubs(t) for t in INPUT if t not in ('/tf','/tf_static')) and all(self.pubs(t) and 'validation_tf_relay' in self.subs(t) for t in ('/validation/input_tf','/validation/input_tf_static')),45,'player pausado e relay TF',[launch,player])
                topics=BASE+EKF; required=BASE+['/landmark_observations']; stage='gravacao'
                recorder=self.start(['ros2','bag','record','-s','mcap','-o',str(bag),'--topics',*topics],folder/'gravacao.log',env)
                self.wait(lambda:self.recorder_ready(required),60,'assinaturas da rosbag offline',[launch,player,recorder]); self.delay(1)
                fut=client.call_async(Resume.Request()); self.wait(fut.done,15,'resposta resume',[launch,recorder]); response=fut.result()
                if response is None or (hasattr(response,'return_code') and response.return_code!=0): raise RuntimeError(f'Falha resume: {response}')
                self.n.destroy_client(client); stage='execucao'; say('Reproducao offline iniciada')
                duration=metadata(src)['duration']['nanoseconds']/1e9
                self.wait(lambda:not player.alive(),max(120,duration/self.a.taxa+90),'fim da reproducao',[launch,recorder])
                if player.p.returncode!=0: raise RuntimeError('Player encerrou com erro')
                self.delay(2); result['estado']='reproducao_concluida'
            else:
                launch=self.start(['ros2','launch',str(LOCAL/'validacao.launch.py'),'slam_method:='+mode.lower(),'map:='+str(mid)],folder/'navigation.log',env)
                self.state_ready(launch,mode); result['alinhamento_inicial']=self.alignment
                topics=BASE+NAV+(EKF if mode=='B' else []); required=BASE+['/exploration/events']+(['/landmark_observations'] if mode=='B' else [])
                stage='gravacao'; recorder=self.start(['ros2','bag','record','-s','mcap','-o',str(bag),'--topics',*topics],folder/'gravacao.log',env)
                self.wait(lambda:self.recorder_ready(required) and self.probe.get_subscription_count()>=2,60,'assinaturas essenciais do gravador',[launch,recorder]); self.delay(1)
                stage='execucao'; movement=self.start(['ros2','run','tcc_slam_exploration','fixed_route','--ros-args','-p','use_sim_time:=true','-p',f'map_id:={mid}','-p',f'route_file:={route}','-p','require_event_ack:=true','-p','goal_timeout_sim_s:=60.0','-p','route_timeout_sim_s:=300.0'],folder/'rota.log',env)
                def done():
                    if self.final: return True
                    if not movement.alive(): raise RuntimeError('Executor encerrou sem evento terminal')
                    if self.clock_changed and time.monotonic()-self.clock_changed>30: raise RuntimeError('Clock parado por 30 s reais')
                    if self.backwards: raise RuntimeError('Clock retrocedeu durante o teste')
                    return False
                self.wait(done,self.a.timeout_execucao,'evento terminal da rota',[launch,recorder]); self.delay(1.5)
                result['evento_terminal']=self.final
                result['rota_concluida']=self.final['event']=='ROUTE_COMPLETED'
                result['estado']='rota_concluida' if result['rota_concluida'] else 'falha_navegacao'
        except KeyboardInterrupt:
            error='Interrompido pelo usuario'; result['estado']='interrompido'; raise
        except Exception as ex:
            error=str(ex); result['estado']='infraestrutura' if stage!='execucao' else 'execucao_invalida'; say(error)
        finally:
            # Stop movement/player first, then recorder, then launch. Never terminate unrelated processes.
            order=[p for p in (movement,player,recorder,launch) if p is not None]
            for p in order:
                if p.stop(): forced.append(p.log.name)
            self.procs=[]
            self.delay(1)
            write_json(folder/'eventos.json',self.events)
            result['erro']=error; result['encerramento_forcado']=forced
            result['clock_retrocedeu']=self.backwards
            result['waypoints_alcancados']=len({e.get('goal_id') for e in self.events if e.get('event')=='GOAL_REACHED'}) if mode!='D' else None
            try:
                c=counts(bag); result['mensagens']=c
                essential=BASE+(['/landmark_observations'] if mode in ('B','D') else [])+(['/exploration/events'] if mode!='D' else [])
                valid=all(c.get(t,0)>0 for t in essential) and not self.backwards and 'gravacao.log' not in forced
                if mode!='D':
                    sent=[e for e in self.events if e.get('event')=='GOAL_SENT']; reached=[e.get('goal_id') for e in self.events if e.get('event')=='GOAL_REACHED']
                    valid=valid and bool(sent and sent[0].get('goal_id')==1 and self.final) and c.get('/exploration/events',0)>=len(self.events)
                    if result['rota_concluida']: valid=valid and reached==list(range(1,result['waypoints_planejados']+1))
                    if sent and self.final: result['duracao_sim_s']=self.final['timestamp']-sent[0]['timestamp']
                elif source:
                    # Count input samples to detect gross losses; actual temporal/TF quality is assessed offline.
                    orig=counts(source[0]); result['fracao_entrada_gravada']={t:c.get(t,0)/orig[t] for t in ('/scan','/odom','/ground_truth/odom','/imu/data','/clock')}
                    valid=valid and min(result['fracao_entrada_gravada'].values())>=.95
                result['dados_validos']=bool(valid and error is None)
            except Exception as ex: result['erro_validacao_bag']=str(ex)
            if not result['dados_validos'] and result['estado'] in ('rota_concluida','falha_navegacao','reproducao_concluida'): result['estado']='dados_incompletos'
            write_json(folder/'resultado.json',result)
        return result
    def close(self):
        for p in reversed(self.procs): p.stop()
        self.n.destroy_node()


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--workspace',type=Path,default=Path.home()/'tcc_slam_ws'); ap.add_argument('--mapas',nargs='+',type=int,choices=[1,2,3,4],default=[2,3,4]); ap.add_argument('--testes',nargs='+',choices=list('ABCD'),default=list('ABCD')); ap.add_argument('--repeticoes',type=int,default=1); ap.add_argument('--taxa',type=float,default=.5); ap.add_argument('--timeout-inicio',type=float,default=240); ap.add_argument('--timeout-execucao',type=float,default=900); ap.add_argument('--simular',action='store_true')
    a=ap.parse_args(); ws=a.workspace.resolve()
    if a.repeticoes<1 or not math.isfinite(a.taxa) or a.taxa<=0 or min(a.timeout_inicio,a.timeout_execucao)<=0: ap.error('Valores de tempo, taxa e repeticoes devem ser positivos')
    from ament_index_python.packages import get_package_share_directory
    route_share=Path(get_package_share_directory('tcc_slam_exploration'))/'routes'; bringup=Path(get_package_share_directory('tcc_slam_bringup')); desc=Path(get_package_share_directory('tcc_slam_description'))
    routes={m:route_share/f'mapa_{m}.json' for m in a.mapas}
    import numpy as np
    for m,p in routes.items():
        data=json.loads(p.read_text()); assert data['mapa']==m and data['referencial']=='map' and not data.get('repetir',False)
        with np.load(LOCAL/f'mapa_ref_{m}.npz') as f:
            sdf=desc/'worlds'/('tcc_world.sdf' if m==1 else f'tcc_world_{m}.sdf'); assert str(f['sha256'])==sha(sdf),f'SDF mudou no mapa {m}'
    sources={m:discover(ws,m,sha(routes[m])) for m in a.mapas} if 'D' in a.testes else {}
    cases=[(t,m,r) for t in dict.fromkeys(a.testes) for m in dict.fromkeys(a.mapas) for r in range(1,a.repeticoes+1)]
    for t,m,r in cases:
        s=sources.get(m,[]); say(f'{t}-M{m}-R{r}: '+(str(s[r-1][0]) if t=='D' and len(s)>=r else 'SEM BAG COMPATIVEL' if t=='D' else str(routes[m])))
    if a.simular: return 0
    if not os.environ.get('ROS_DOMAIN_ID'): raise RuntimeError('Use executar_validacao.sh para configurar dominio')
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO); runner=None
    root=ws/'resultados_validacao'/('bateria_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]); root.mkdir(parents=True)
    cfg={'dominio_ros':os.environ['ROS_DOMAIN_ID'],'mapas':a.mapas,'testes':a.testes,'repeticoes':a.repeticoes,'taxa_D':a.taxa,'sha256':{str(p):sha(p) for p in [*routes.values(),bringup/'config/nav2_params.yaml',bringup/'config/mrpt/ekf_slam.ini',*LOCAL.glob('*.py'),*LOCAL.glob('*.npz'),bringup/'scripts/landmark_detector.py',bringup/'scripts/ekf_map_builder.py']}}
    write_json(root/'configuracao.json',cfg); rows=[]
    with (root/'versoes_pacotes.txt').open('w') as f:
        subprocess.run(['dpkg-query','-W','ros-lyrical-nav2*','ros-lyrical-mrpt*','ros-lyrical-rosbag2*'],stdout=f,stderr=subprocess.STDOUT,check=False)
    try:
        for t,m,r in cases:
            runner=Runner(a,root,bringup); runner.delay(2)
            # Allow DDS discovery/lease expiration after the preceding shutdown.
            runner.wait(lambda:not runner.foreign(),15,'dominio ROS livre')
            folder=root/f'{t}_M{m}_R{r}'; s=sources.get(m,[]); source=s[r-1] if t=='D' and len(s)>=r else None
            say(f'INICIO {folder.name}'); row=runner.case(t,m,r,folder,routes[m],source); rows.append(row); say(f'FIM {folder.name}: {row["estado"]}, dados_validos={row["dados_validos"]}')
            runner.close(); runner=None
            fields=['teste','mapa','repeticao','estado','dados_validos','rota_concluida','waypoints_planejados','waypoints_alcancados','duracao_sim_s','erro','rota_sha256','bag_origem']
            with (root/'resumo.csv').open('w',newline='') as f:
                w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore'); w.writeheader(); w.writerows(rows)
            time.sleep(3)
    except KeyboardInterrupt: say('Interrompido pelo usuario; resultados preservados')
    finally:
        if runner: runner.close()
        if rclpy.ok(): rclpy.shutdown()
        say('Resultados: '+str(root))
    return 0 if len(rows)==len(cases) and all(x['dados_validos'] for x in rows) else 1

if __name__=='__main__': sys.exit(main())
