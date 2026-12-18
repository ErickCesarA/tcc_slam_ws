#!/usr/bin/env python3
"""Coleta sequencial de diagramas ROS 2 do TCC, sem executor experimental."""
import argparse
import datetime as dt
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time
import uuid

SCENARIOS = {
    f'{method}_{mode}_{label}': (method, mode, profile)
    for label, profile in [('nominal', 'nao'), ('adverso', 'sim')]
    for mode in ('fronteiras', 'rota_fixa')
    for method in ('graph', 'rbpf', 'ekf')
}
SLAM = {'graph':'/mrpt_graphslam_2d','rbpf':'/mrpt_rbpf_slam','ekf':'/mrpt_ekf_slam_2d'}
NAV = ['/controller_server','/smoother_server','/planner_server','/route_server', '/behavior_server','/velocity_smoother','/collision_monitor','/bt_navigator','/waypoint_follower']
CORE = {'/scan','/imu/data','/odom','/tf','/tf_static','/map','/clock','/cmd_vel','/cmd_vel_nav','/cmd_vel_smoothed','/ground_truth/odom','/landmark_observations','/exploration/events','/exploration/events_ack'}

def save(p,x):
    p.write_text(json.dumps(x,ensure_ascii=False,indent=2,default=str)+'\n',encoding='utf-8')
def quote(x): return json.dumps(str(x),ensure_ascii=False)
def fullname(n,ns): return ns.rstrip('/')+'/'+n

def render(p, lines):
    p.with_suffix('.dot').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    for fmt in ('svg','pdf','png'):
        cmd=['dot','-T'+fmt]+(['-Gdpi=200'] if fmt=='png' else [])+[str(p.with_suffix('.dot')),'-o',str(p.with_suffix('.'+fmt))]
        subprocess.run(cmd,check=True,timeout=90,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE)

def graph(out,name,data,select=lambda t,d:True,isolated=False,actions=False):
    topics={t:d for t,d in data['topicos'].items() if select(t,d)}
    nodes=set(data['nos']) if isolated else set()
    for d in topics.values(): nodes.update(d['publicadores']+d['assinantes'])
    acts={a:d for a,d in data['acoes'].items() if actions and (set(d['clientes']+d['servidores']) & nodes)}
    for d in acts.values(): nodes.update(d['clientes']+d['servidores'])
    lines=['digraph ROS2 {','graph [rankdir=LR,bgcolor=white,pad=0.35,nodesep=0.28,ranksep=0.7,label='+quote(name.replace('_',' ')) + ',labelloc=t,fontname="DejaVu Sans",fontsize=16];','node [fontname="DejaVu Sans",fontsize=10,color="#475569"];','edge [color="#64748b",arrowsize=0.65];']
    for n in sorted(nodes): lines.append(f'{quote("n:"+n)} [label={quote(n)},shape=box,style="rounded,filled",fillcolor="#dbeafe"];')
    for t,d in sorted(topics.items()):
        tid=quote('t:'+t)
        lines.append(f'{tid} [label={quote(t)},shape=ellipse,style=filled,fillcolor="#dcfce7"];')
        for n in d['publicadores']: lines.append(f'{quote("n:"+n)} -> {tid};')
        for n in d['assinantes']: lines.append(f'{tid} -> {quote("n:"+n)};')
    for a,d in sorted(acts.items()):
        aid=quote('a:'+a)
        lines.append(f'{aid} [label={quote(a+" (acao)")},shape=diamond,style=filled,fillcolor="#fef3c7"];')
        for n in d['clientes']: lines.append(f'{quote("n:"+n)} -> {aid} [style=dashed];')
        for n in d['servidores']: lines.append(f'{aid} -> {quote("n:"+n)} [style=dashed];')
    lines.append('}')
    render(out/name,lines)

def visible(t): return t not in ('/rosout','/parameter_events') and not any(s.startswith('_') for s in t.split('/'))
def principal(t): return visible(t) and (t in CORE or t.startswith('/raw/') or any(x in t for x in ('/costmap','/plan','/path','/frontier','/waypoint','/route','/goal','landmark','sensor_uncertainty')))
def sensorial(t): return visible(t) and (t.startswith('/raw/') or t.startswith('/sensor_uncertainty/') or t in {'/scan','/imu/data','/odom','/tf','/tf_static','/clock','/ground_truth/odom','/landmark_observations'})

class Processes:
    def __init__(self, env): self.env=env; self.items=[]; self.token=env['TCC_DIAGRAM_CAPTURE_TOKEN']
    def start(self,cmd,log,cwd):
        with log.open('w') as f:
            p=subprocess.Popen(cmd,cwd=cwd,env=self.env,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        self.items.append(p); return p
    def owned(self):
        result=[]; mark=('TCC_DIAGRAM_CAPTURE_TOKEN='+self.token).encode()
        for p in Path('/proc').iterdir():
            if not p.name.isdigit(): continue
            try:
                if mark in (p/'environ').read_bytes().split(b'\0'): result.append(int(p.name))
            except (OSError,PermissionError): pass
        return result
    def close(self):
        # ROS launch may put children in separate process groups. Only signal our tagged processes.
        for p in reversed(self.items):
            if p.poll() is None:
                try: p.send_signal(signal.SIGINT)
                except ProcessLookupError: pass
        deadline=time.monotonic()+12
        while time.monotonic()<deadline:
            for p in self.items: p.poll()
            if not self.owned(): return
            time.sleep(.2)
        for sig,wait in ((signal.SIGTERM,5),(signal.SIGKILL,3)):
            for pid in self.owned():
                try: os.kill(pid,sig)
                except ProcessLookupError: pass
            deadline=time.monotonic()+wait
            while time.monotonic()<deadline:
                for p in self.items: p.poll()
                if not self.owned(): return
                time.sleep(.2)
        if self.owned(): raise RuntimeError('Processos da captura ainda ativos: '+str(self.owned()))

def screenshot(out,procs):
    if not (os.environ.get('DISPLAY') and shutil.which('wmctrl') and shutil.which('import')):
        return 'Captura RViz indisponivel: requer X11, wmctrl e ImageMagick.'
    try:
        rows=subprocess.check_output(['wmctrl','-lp'],text=True,timeout=5).splitlines()
        owned=set(procs.owned())
        for row in rows:
            f=row.split(maxsplit=4)
            if len(f)==5 and f[2].isdigit() and int(f[2]) in owned and 'rviz' in f[4].lower():
                subprocess.run(['import','-window',f[0],str(out/'rviz.png')],check=True,timeout=15)
                return 'Captura de janela RViz realizada; displays dependem da configuracao instalada.'
        return 'Janela RViz da captura nao encontrada.'
    except Exception as e: return 'Captura RViz falhou: '+str(e)

def capture(args,scenario,out,domain):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rclpy.action.graph import get_action_names_and_types, get_action_client_names_and_types_by_node, get_action_server_names_and_types_by_node
    from lifecycle_msgs.srv import GetState
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan, Imu
    from nav_msgs.msg import Odometry, OccupancyGrid
    from tf2_ros import Buffer, TransformListener
    from rclpy.time import Time
    import yaml
    method,mode,profile=SCENARIOS[scenario]
    env=dict(os.environ, ROS_DOMAIN_ID=str(domain), GZ_PARTITION='tcc_diagram_'+uuid.uuid4().hex, TCC_DIAGRAM_CAPTURE_TOKEN=uuid.uuid4().hex, ROS_LOG_DIR=str(out/'ros_logs'))
    out.mkdir(parents=True); (out/'tf').mkdir(); (out/'nos').mkdir(); (out/'acoes').mkdir(); (out/'ros_logs').mkdir()
    proc=Processes(env); ctx=Context(); node=None; executor=None; status={'cenario':scenario,'metodo':method,'movimentacao':mode,'incertezas':profile,'mapa':args.mapa,'seed':args.seed,'dominio':domain,'movimentacao_autorizada':args.movimentar,'estado':'iniciando','avisos':[]}
    save(out/'ambiente.json',status)
    try:
        rclpy.init(context=ctx,domain_id=domain)
        node=rclpy.create_node('coletor_diagramas_tcc',context=ctx,enable_rosout=False,start_parameter_services=False)
        executor=SingleThreadedExecutor(context=ctx)
        executor.add_node(node)
        def ignore(n): return n.rsplit('/',1)[-1].startswith(('_ros2cli','coletor_diagramas_tcc','transform_listener_impl'))
        def names(): return sorted({fullname(n,ns) for n,ns in node.get_node_names_and_namespaces() if not ignore(fullname(n,ns))})
        def spin(seconds):
            end=time.monotonic()+seconds
            while time.monotonic()<end: executor.spin_once(timeout_sec=.1)
        spin(3)
        if names(): raise RuntimeError('Dominio ja ocupado: '+', '.join(names()))
        received={}; counts={}
        def cb(topic):
            def inner(msg):
                received[topic]=msg; counts[topic]=counts.get(topic,0)+1
            return inner
        for t,typ in [('/clock',Clock),('/scan',LaserScan),('/odom',Odometry),('/imu/data',Imu),('/ground_truth/odom',Odometry)]:
            node.create_subscription(typ,t,cb(t),qos_profile_sensor_data)
        node.create_subscription(OccupancyGrid,'/map',cb('/map'),QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        tf=Buffer(); listener=TransformListener(tf,node,spin_thread=False)
        cmd=['ros2','launch','tcc_slam_bringup','navigation.launch.py',f'slam_method:={method}',f'map:={args.mapa}',f'incertezas:={profile}',f'uncertainty_seed:={args.seed}','use_sim_time:=true']
        status['launch']=cmd; save(out/'ambiente.json',status)
        launch=proc.start(cmd,out/'navigation.log',args.workspace)
        def await_condition(test,label,seconds):
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                if launch.poll() is not None: raise RuntimeError('Launch encerrou antes de '+label+'; consulte navigation.log')
                executor.spin_once(timeout_sec=.15)
                if test(): return
            raise RuntimeError('Timeout: '+label)
        def publishers(t): return sorted(fullname(x.node_name,x.node_namespace) for x in node.get_publishers_info_by_topic(t) if not ignore(fullname(x.node_name,x.node_namespace)))
        def profile_ready():
            expected='/sensor_uncertainty' if profile=='sim' else '/sensor_bridge'
            return all(publishers(t)==[expected] for t in ('/scan','/odom','/imu/data')) and (profile!='sim' or all(publishers('/raw'+t)==['/sensor_bridge'] for t in ('/scan','/odom','/imu/data')))
        def ready():
            ns=names()
            return (SLAM[method] in ns and all(n in ns for n in NAV) and (method!='ekf' or all(n in ns for n in ('/landmark_detector','/ekf_map_builder'))) and all(t in received for t in ('/clock','/scan','/odom','/imu/data','/ground_truth/odom','/map')) and counts.get('/clock',0)>1 and tf.can_transform('map','base_link',Time()) and profile_ready())
        await_condition(ready,'sensores, SLAM, mapa, TF e nos Nav2',args.timeout)
        states={}; clients={n:node.create_client(GetState,n+'/get_state') for n in NAV}
        end=time.monotonic()+args.timeout
        while time.monotonic()<end:
            futures={n:c.call_async(GetState.Request()) for n,c in clients.items() if c.service_is_ready()}
            until=time.monotonic()+3
            while time.monotonic()<until and not all(f.done() for f in futures.values()):
                if launch.poll() is not None: raise RuntimeError('Launch encerrou durante prontidao Nav2')
                executor.spin_once(timeout_sec=.1)
            states={n:f.result().current_state.id for n,f in futures.items() if f.done() and not f.exception() and f.result() is not None}
            if all(states.get(n)==3 for n in NAV): break
            for n,f in futures.items():
                if not f.done(): clients[n].remove_pending_request(f)
            spin(.5)
        else: raise RuntimeError('Nav2 nao ficou ativo: '+str(states))
        status['lifecycle']=states
        for c in clients.values(): node.destroy_client(c)
        exe='fixed_route' if mode=='rota_fixa' else 'frontier_explorer'
        movement='/fixed_route_runner' if mode=='rota_fixa' else '/frontier_explorer'
        move_cmd=['ros2','run','tcc_slam_exploration',exe,'--ros-args','-p','use_sim_time:=true','-p','require_event_ack:='+('false' if args.movimentar else 'true')]
        if mode=='rota_fixa': move_cmd+=['-p',f'map_id:={args.mapa}']
        mov=proc.start(move_cmd,out/'movimentacao.log',args.workspace)
        def mov_ready():
            if mov.poll() is not None: raise RuntimeError('No de movimentacao encerrou antes da captura')
            return movement in names() and movement in publishers('/exploration/events')
        await_condition(mov_ready,'no de movimentacao',30)
        spin(args.estabilizar)
        if launch.poll() is not None or mov.poll() is not None: raise RuntimeError('Componente encerrou durante estabilizacao')
        if not profile_ready(): raise RuntimeError('Perfil sensorial mudou durante a captura')
        ns=names(); topics={}; services={}; actions={}
        def endpoints(t,fn):
            return [{'no':fullname(e.node_name,e.node_namespace),'tipo':e.topic_type,'qos':str(e.qos_profile),'gid':list(e.endpoint_gid)} for e in fn(t) if not ignore(fullname(e.node_name,e.node_namespace))]
        for t,types in node.get_topic_names_and_types():
            p=endpoints(t,node.get_publishers_info_by_topic); s=endpoints(t,node.get_subscriptions_info_by_topic)
            if p or s: topics[t]={'tipos':types,'publicadores':sorted({x['no'] for x in p}),'assinantes':sorted({x['no'] for x in s}),'endpoints_publicadores':p,'endpoints_assinantes':s}
        for a,types in get_action_names_and_types(node): actions[a]={'tipos':types,'clientes':[],'servidores':[]}
        for s,types in node.get_service_names_and_types(): services[s]={'tipos':types,'clientes':[],'servidores':[]}
        for n in ns:
            namespace,short=n.rsplit('/',1); namespace=namespace or '/'
            detail={'no':n,'publica':{t:d['tipos'] for t,d in topics.items() if n in d['publicadores']},'assina':{t:d['tipos'] for t,d in topics.items() if n in d['assinantes']}}
            for key,fn,table,field in [('clientes_acao',get_action_client_names_and_types_by_node,actions,'clientes'),('servidores_acao',get_action_server_names_and_types_by_node,actions,'servidores'),('clientes_servico',node.get_client_names_and_types_by_node,services,'clientes'),('servidores_servico',node.get_service_names_and_types_by_node,services,'servidores')]:
                try:
                    pairs=fn(node,short,namespace) if table is actions else fn(short,namespace)
                    detail[key]=dict(pairs)
                    for k,types in pairs: table.setdefault(k,{'tipos':types,'clientes':[],'servidores':[]})[field].append(n)
                except Exception as e: status['avisos'].append(f'{n} {key}: {e}')
            save(out/'nos'/(n.strip('/').replace('/','__')+'.json'),detail)
        data={'nos':ns,'topicos':topics,'servicos':services,'acoes':actions}
        save(out/'grafo_ros.json',data)
        (out/'lista_nos.txt').write_text('\n'.join(ns)+'\n')
        for key,table in [('topicos',topics),('servicos',services),('acoes',actions)]:
            (out/f'lista_{key}.txt').write_text('\n'.join(f'{k}: {", ".join(v["tipos"])}' for k,v in sorted(table.items()))+'\n')
        (out/'lista_lifecycle.txt').write_text('\n'.join(f'{k}: active ({v})' for k,v in states.items())+'\n')
        for a,d in actions.items(): save(out/'acoes'/(a.strip('/').replace('/','__')+'.json'),d)
        frames_text=tf.all_frames_as_yaml(); (out/'tf'/'frames.yaml').write_text(frames_text)
        frames=yaml.safe_load(frames_text) or {}
        if not frames: raise RuntimeError('Arvore TF vazia')
        lines=['digraph TF {','graph [rankdir=TB,bgcolor=white,pad=0.3];','node [shape=box,style="rounded,filled",fillcolor="#dbeafe",fontname="DejaVu Sans"];']
        for child,d in sorted(frames.items()):
            if isinstance(d,dict) and d.get('parent'): lines.append(f'{quote(d["parent"])} -> {quote(child)};')
        render(out/'tf'/'arvore_tf',lines+['}'])
        status['rviz']=screenshot(out,proc)
        # Snapshot antes do encerramento; renderizacao de grafos nao requer ROS ativo.
        status['mensagens_observadas']=counts; status['publicadores_sensoriais']={t:publishers(t) for t in ('/scan','/odom','/imu/data')}; status['estado']='capturado'
        save(out/'ambiente.json',status)
        if args.tf_nativo:
            try:
                subprocess.run(['ros2','run','tf2_tools','view_frames'],cwd=out/'tf',env=env,timeout=25,check=True,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
            except Exception as e: status['avisos'].append('view_frames: '+str(e))
    finally:
        try: proc.close()
        finally:
            try:
                if executor is not None:
                    if node is not None: executor.remove_node(node)
                    executor.shutdown()
            finally:
                try:
                    if node is not None: node.destroy_node()
                finally:
                    if ctx.ok(): rclpy.shutdown(context=ctx)
    graph(out,'01_grafo_completo',data,isolated=True)
    graph(out,'02_grafo_sem_topicos_internos',data,lambda t,d:visible(t))
    graph(out,'03_grafo_principal',data,lambda t,d:principal(t),actions=True)
    graph(out,'04_grafo_sensorial',data,lambda t,d:sensorial(t))
    focus={SLAM[method],movement}
    if method=='ekf': focus.update(['/landmark_detector','/ekf_map_builder'])
    graph(out,'05_comunicacao_slam',data,lambda t,d:visible(t) and bool(set(d['publicadores']+d['assinantes']) & (focus-{movement})))
    graph(out,'06_comunicacao_movimentacao',data,lambda t,d:visible(t) and movement in d['publicadores']+d['assinantes'],actions=True)
    status['estado']='concluido'; save(out/'ambiente.json',status)
    return status

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--workspace',type=Path,default=Path(__file__).resolve().parent)
    p.add_argument('--cenarios',nargs='+',choices=list(SCENARIOS),default=list(SCENARIOS))
    p.add_argument('--mapa',type=int,choices=range(1,5),default=1)
    p.add_argument('--seed',type=int,default=1001)
    p.add_argument('--dominio',type=int,default=81,help='Primeiro dominio; cada captura usa um dominio distinto')
    p.add_argument('--timeout',type=int,default=240)
    p.add_argument('--estabilizar',type=float,default=8)
    p.add_argument('--movimentar',action='store_true',help='Permite missao curta para captura visual (sem gravar bags)')
    p.add_argument('--tf-nativo',action=argparse.BooleanOptionalAction,default=True,help='Executa tambem tf2_tools view_frames (padrao: sim)')
    p.add_argument('--simular',action='store_true')
    args=p.parse_args(); args.workspace=args.workspace.expanduser().resolve()
    if not 0<=args.dominio<=232-len(args.cenarios)+1 or args.timeout<=0 or args.estabilizar<0 or not 0<=args.seed<2**32: p.error('Dominio, timeout, estabilizacao ou seed invalidos')
    if len(set(args.cenarios))!=len(args.cenarios): p.error('Cenarios duplicados')
    if args.simular or os.environ.get('TCC_DIAGRAM_ENV_READY')=='1':
        for i,s in enumerate(args.cenarios): print(f'{i+1}. {s} | mapa {args.mapa} | dominio {args.dominio+i}',flush=True)
    if args.simular: return 0
    if os.environ.get('TCC_DIAGRAM_ENV_READY')!='1':
        setup=args.workspace/'install/setup.bash'
        if not setup.is_file() or not Path('/opt/ros/lyrical/setup.bash').is_file(): p.error('ROS Lyrical ou workspace instalado nao encontrado')
        os.execv('/bin/bash',['bash','-c','set -e; source /opt/ros/lyrical/setup.bash; source "$1"; shift; export TCC_DIAGRAM_ENV_READY=1; exec python3 "$@"','bash',str(setup),str(Path(__file__).resolve()),*sys.argv[1:]])
    if not shutil.which('dot'): p.error('Instale graphviz: sudo apt install graphviz')
    try: import rclpy, yaml
    except ImportError as e: p.error(str(e))
    root=args.workspace/'diagramas_tcc'/('captura_'+dt.datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]); root.mkdir(parents=True)
    summary=[]
    for i,s in enumerate(args.cenarios):
        print('\nCapturando '+s,flush=True)
        try: status=capture(args,s,root/s,args.dominio+i)
        except KeyboardInterrupt:
            summary.append({'cenario':s,'estado':'interrompido'}); save(root/'resumo.json',summary); return 130
        except Exception as e:
            status={'cenario':s,'estado':'falha','erro':str(e)}; save(root/s/'erro.json',status); print('ERRO:',e,flush=True)
            # Se a limpeza falhou, nao iniciar outra simulacao.
            if 'Processos da captura ainda ativos' in str(e):
                summary.append(status); save(root/'resumo.json',summary); break
        summary.append(status); save(root/'resumo.json',summary)
    archive=shutil.make_archive(str(root),'gztar',root_dir=root.parent,base_dir=root.name)
    print('\nResultados:',root,'\nArquivo:',archive,flush=True)
    return 0 if len(summary)==len(args.cenarios) and all(x['estado']=='concluido' for x in summary) else 1

if __name__=='__main__':
    def interromper(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interromper)
    sys.exit(main())
