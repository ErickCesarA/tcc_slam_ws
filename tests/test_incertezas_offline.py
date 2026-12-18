#!/usr/bin/env python3
"""Testes offline: nao requer ROS instalado. Execute python3 -m unittest -v tests.test_incertezas_offline."""
import ast
import copy
import csv
import hashlib
import json
import math
from collections import Counter,defaultdict
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import numpy as np
import pandas as pd
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/tcc_slam_uncertainty'))
from tcc_slam_uncertainty.models import make_models,wrap
from validar_incertezas import audit
import executar_bateria_tcc as battery
P=json.loads((ROOT/'src/tcc_slam_uncertainty/config/adverso.json').read_text())

# Importa somente as funcoes matematicas e de eventos, sem dependencias ROS.
source=ROOT/'src/tcc_slam_analysis/tcc_slam_analysis/analisar_experimento.py'
functions={'normalizar_angulo','estatisticas','interpolar_pose','preparar_eventos','chave_evento','unir_eventos','carregar_eventos_experimentais','identificar_intervalo_experimental','avaliar_waypoints_gt'}
ns={'np':np,'pd':pd,'math':math,'json':json,'hashlib':hashlib,'Path':Path,'Counter':Counter,'VERSAO_AQUISICAO':'intervalo_monitor_v1'}
exec(compile(ast.Module(body=[n for n in ast.parse(source.read_text()).body if isinstance(n,ast.FunctionDef) and n.name in functions],type_ignores=[]),str(source),'exec'),ns)

class ModelTests(unittest.TestCase):
    def test_lidar_statistics(self):
        l,_,_=make_models(P,1001); out,eff=l.apply(np.full(100000,2.),.12,8.)
        self.assertAlmostEqual(eff,6.4); self.assertAlmostEqual(np.isnan(out).mean(),.05,delta=.003)
        self.assertAlmostEqual(np.nanstd(out-2),.03,delta=.001)
    def test_lidar_range_and_invalid(self):
        l,_,_=make_models(P,1001); out,_=l.apply([7.,8.,np.inf,np.nan,-np.inf],.12,8.)
        self.assertTrue(np.isnan(out[:2]).all()); self.assertTrue(np.isposinf(out[2])); self.assertTrue(np.isnan(out[3])); self.assertTrue(np.isneginf(out[4]))
    def test_stream_independence_and_seed(self):
        a,b,c=make_models(P,42); a2,b2,c2=make_models(P,42)
        for t in range(100): a.apply([1.,2.,3.],.12,8.)
        for t in range(100):
            x,y=b.apply(t*.02,[0,0,9.8],[0,0,0]); x2,y2=b2.apply(t*.02,[0,0,9.8],[0,0,0]);np.testing.assert_array_equal(x,x2);np.testing.assert_array_equal(y,y2)
            np.testing.assert_array_equal(c.apply(t*.02,[.001*t,0,0])[0],c2.apply(t*.02,[.001*t,0,0])[0])
    def test_odom_stationary_and_slip(self):
        _,_,o=make_models(P,1001)
        for i in range(20000):
            pos,vel=o.apply(i*.02,[0,0,0]); np.testing.assert_array_equal(pos,[0,0,0]); np.testing.assert_array_equal(vel,[0,0,0])
        self.assertGreater(len(o.events),0)
        for e in o.events:
            self.assertTrue(1<=e['end_s']-e['start_s']<=2);self.assertTrue(.15<=e['extra']<=.25)
        self.assertTrue(all(b['start_s']>=a['end_s'] for a,b in zip(o.events,o.events[1:])))
    def test_odom_zero_perturbation_identity(self):
        p=copy.deepcopy(P);p['odometry'].update(wheel_scale_bias=0,wheel_scale_std=0,slip_min=0,slip_max=0)
        _,_,o=make_models(p,123)
        for i in range(1000):
            t=i*.02; raw=[math.sin(t),1-math.cos(t),wrap(t)]
            pos,_=o.apply(t,raw);np.testing.assert_allclose(pos,raw,atol=1e-11)
    def test_odom_scale_and_turn(self):
        p=copy.deepcopy(P);p['odometry'].update(wheel_scale_bias=.05,wheel_scale_std=0,slip_min=0,slip_max=0)
        _,_,o=make_models(p,1001);o.apply(0,[0,0,0]);pos,vel=o.apply(1,[1,0,0]);np.testing.assert_allclose(pos,[1.05,0,0]);np.testing.assert_allclose(vel,[1.05,0,0])
        pos,_=o.apply(2,[1,0,.5]);self.assertAlmostEqual(pos[2],.525)
    def test_odom_retrocesso(self):
        _,_,o=make_models(P,1);o.apply(1,[0,0,0]);self.assertIsNone(o.apply(1,[0,0,0]));self.assertRaises(ValueError,o.apply,.9,[0,0,0])
    def test_imu_vibration(self):
        _,im,_=make_models(P,1001);t=np.arange(0,60,.02);a=np.array([im.apply(x,[0,0,9.8],[0,0,0])[0] for x in t]); a[:,2]-=9.8
        f=np.fft.rfftfreq(len(t),.02);amp=2*np.abs(np.fft.rfft(a[:,0]))/len(t)
        self.assertAlmostEqual(f[amp.argmax()],15,delta=.02);self.assertAlmostEqual(amp.max(),.3,delta=.02)
    def test_sensor_audit_and_conflicting_tf(self):
        l,im,o=make_models(P,123); d=defaultdict(dict);tf=defaultdict(list)
        for i in range(2500):
            t=i*20_000_000;sec=t/1e9
            raw=[.25*sec,0,0];pos,v=o.apply(sec,raw)
            d['/raw/odom'][t]={'pose':np.array([raw[0],raw[1],0,raw[2]]),'frames':('odom','base_link'),'twist':np.array([.25,0,0])}
            d['/odom'][t]={'pose':np.array([pos[0],pos[1],0,pos[2]]),'frames':('odom','base_link'),'twist':v};tf[t].append(d['/odom'][t]['pose'].copy())
            acc=np.array([0.,0.,9.8]);w=np.zeros(3);a,w2=im.apply(sec,acc,w)
            d['/raw/imu/data'][t]={'a':acc,'w':w,'orientation':(0,0,0,1),'frame':'imu_link'};d['/imu/data'][t]={'a':a,'w':w2,'orientation':(0,0,0,1),'frame':'imu_link'}
            if i%5==0:
                ranges=np.linspace(.3,7.8,360);out,rm=l.apply(ranges,.12,8.)
                d['/raw/scan'][t]={'ranges':ranges,'range_min':.12,'range_max':8.,'structure':('lidar',)};d['/scan'][t]={'ranges':out,'range_min':.12,'range_max':rm,'structure':('lidar',)}
        st={'profile_sha256':'x','profile':P,'seed':123,'count':{'scan':500,'imu':2500,'odom':2500,'tf_raw_odom':2500},'imu_phases':im.phases.tolist(),'imu_bias_rad_s':im.bias.tolist(),'imu_origin_s':im.origin,'wheel_scale_R_L':o.scale.tolist(),'slip_events':o.events}
        man={'perfil_sensorial_parametros':P,'perfil_sensorial_sha256':'x','seed_incertezas':123}
        res=audit(man,d,[st],tf);self.assertEqual(res['status'],'ok',res['verificacoes']);json.dumps(res,allow_nan=False)
        tf[20_000_000].append(np.array([100.,0.,0.,0.]));self.assertEqual(audit(man,d,[st],tf)['status'],'inconclusivo')

class ExperimentTests(unittest.TestCase):
    def route(self,terminal='ROUTE_FAILED',n=1):
        e=[{'event':'ROUTE_STARTED','tempo_s':9.,'waypoints':3,'route_sha256':'x'}, {'event':'GOAL_SENT','tempo_s':10.,'waypoint_index':1,'goal_id':1,'x':1.,'y':0.}]
        if n>=1: e.extend([{'event':'GOAL_REACHED','tempo_s':11.,'waypoint_index':1,'goal_id':1,'x':1.,'y':0.},{'event':'GOAL_SENT','tempo_s':11.,'waypoint_index':2,'goal_id':2,'x':2.,'y':0.}])
        if terminal=='ROUTE_COMPLETED': e.extend([{'event':'GOAL_REACHED','tempo_s':12.,'waypoint_index':2,'goal_id':2,'x':2.,'y':0.},{'event':'GOAL_SENT','tempo_s':12.,'waypoint_index':3,'goal_id':3,'x':3.,'y':0.},{'event':'GOAL_REACHED','tempo_s':13.,'waypoint_index':3,'goal_id':3,'x':3.,'y':0.}])
        e.append({'event':terminal,'tempo_s':13.})
        return pd.DataFrame(e)
    def man(self,success=False):
        return {'perfil_sensores':'adverso','rota_concluida':success,'resultado_operacional':'rota_concluida_nav2' if success else 'falha_funcional','inicio_simulado_s':10.,'fim_previsto_simulado_s':13.,'fim_observado_simulado_s':13.1,'rota_sha256':'x'}
    def test_plan_exact(self):
        p=battery.criar_plano(101,['graph','rbpf','ekf'],[1,2,3,4],['fronteiras','rota_fixa'],3,3,180,'sim',1000,[2,3,4]);self.assertEqual(len(p),63)
        self.assertTrue(all(t.id==t.experimento_nominal+100 for t in p));self.assertEqual(len({t.id for t in p}),63)
        self.assertEqual(p[0].seed_incertezas,p[12].seed_incertezas);self.assertEqual(p[0].seed_incertezas,p[24].seed_incertezas)
        self.assertEqual(p[-1].id,163);self.assertEqual(p[-1].mapa,1)
    def test_nominal_plan_unchanged(self):
        p=battery.criar_plano(1,['graph','rbpf','ekf'],[1,2,3,4],['fronteiras','rota_fixa'],3,3,180);self.assertEqual(len(p),72)
    def test_partial_route(self):
        r=ns['identificar_intervalo_experimental'](self.route(),np.arange(9,14,.01),'rota_fixa',None,self.man());self.assertEqual(r,(10.,13.,13.,True))
    def test_zero_goals_reached(self):
        r=ns['identificar_intervalo_experimental'](self.route(n=0),np.arange(9,14,.01),'rota_fixa',None,self.man());self.assertTrue(r[-1])
    def test_no_fabricated_success(self):
        self.assertRaises(RuntimeError,ns['identificar_intervalo_experimental'],self.route(),np.arange(9,14,.01),'rota_fixa',None,self.man(True))
    def test_partial_bad_prefix(self):
        e=self.route();e.loc[(e.event=='GOAL_SENT')&(e.waypoint_index==2),'waypoint_index']=3
        self.assertRaises(RuntimeError,ns['identificar_intervalo_experimental'],e,np.arange(9,14,.01),'rota_fixa',None,self.man())
    def test_nominal_completed(self):
        m=self.man(True);m['perfil_sensores']='nominal';self.assertTrue(ns['identificar_intervalo_experimental'](self.route('ROUTE_COMPLETED'),np.arange(9,14,.01),'rota_fixa',None,m)[-1])
    def test_no_goal_exploration(self):
        e=pd.DataFrame([{'event':'EXPLORATION_STARTED','tempo_s':10.},{'event':'EXPLORATION_PERFORMANCE','tempo_s':20.}]);m={'perfil_sensores':'adverso','resultado_operacional':'sem_objetivo','inicio_evento_tipo':'EXPLORATION_STARTED','inicio_simulado_s':10.,'fim_previsto_simulado_s':30.,'fim_observado_simulado_s':30.1}
        self.assertTrue(ns['identificar_intervalo_experimental'](e,np.arange(9,31,.01),'fronteiras',20,m)[-1])
        e.loc[len(e)]={'event':'GOAL_SENT','tempo_s':25.};self.assertRaises(RuntimeError,ns['identificar_intervalo_experimental'],e,np.arange(9,31,.01),'fronteiras',20,m)
    def test_physical_waypoints(self):
        t=np.arange(9,14,.01);ref=pd.DataFrame({'tempo_s':t,'x':np.minimum(t-10,1.5),'y':0.,'theta':0.})
        m,table=ns['avaliar_waypoints_gt'](self.route(),ref,10.,13.,3);self.assertEqual(m['rota_waypoints_visitados_gt'],1);self.assertEqual(m['rota_chegadas_confirmadas_gt'],1);self.assertIs(m['rota_concluida_fisicamente'],False)
    def test_resume_valid_failure(self):
        with tempfile.TemporaryDirectory() as d:
            ws=Path(d);t=battery.Teste(140,'graph',2,'rota_fixa',1,3,None,'sim',123,40)
            p=ws/'src/tcc_slam_uncertainty/config/adverso.json';p.parent.mkdir(parents=True);p.write_text('profile');h=hashlib.sha256(p.read_bytes()).hexdigest()
            r=ws/'src/tcc_slam_exploration/routes/mapa_2.json';r.parent.mkdir(parents=True);r.write_text('route');rh=hashlib.sha256(r.read_bytes()).hexdigest()
            b=ws/'bags/exp_140_mtd_graph_time_auto_map_2';s=ws/'results/exp_140_mtd_graph_time_auto_map_2';b.mkdir(parents=True);s.mkdir(parents=True)
            (b/'manifest.json').write_text(json.dumps({'slam_method':'graph','map_id':2,'modo_experimento':'rota_fixa','estado_execucao':'analisado','perfil_sensores':'adverso','seed_incertezas':123,'perfil_sensorial_sha256':h,'validacao_sensorial_preliminar':'ok','rota_sha256':rh,'rota_concluida':False,'resultado_operacional':'falha_funcional'}))
            (s/'metricas.csv').write_text('experimento_intervalo_completo,rota_concluida\nTrue,False\n');self.assertTrue(battery.completo(ws,t))
    def test_clean_failure_continues_batch(self):
        with tempfile.TemporaryDirectory() as d:
            ws=Path(d);(ws/'executar_experimento.py').touch();(ws/'comparar_experimento.py').touch();seen=[]
            def fake(ws,t,*a,**k):
                seen.append(t.id)
                if len(seen)==1: raise battery.FalhaTentativa('aquisicao incompleta','execucao',True)
            argv=['executar_bateria_tcc.py','--workspace',d,'--inicio','901','--incertezas','sim','--metodos','graph','--mapas','1','2','--movimentacao','rota_fixa','--repeticoes','1','--pausa','0']
            with patch.object(sys,'argv',argv),patch.dict('os.environ',{'DISPLAY':':99'}),patch.object(battery,'localizar_terminal',return_value='gnome-terminal'),patch.object(battery,'executar_um',side_effect=fake),patch.object(battery.time,'sleep'):
                self.assertEqual(battery.main(),0)
            self.assertEqual(seen,[901,902])
    def test_unsafe_cleanup_stops_batch(self):
        with tempfile.TemporaryDirectory() as d:
            ws=Path(d);(ws/'executar_experimento.py').touch();(ws/'comparar_experimento.py').touch();seen=[]
            def fake(ws,t,*a,**k): seen.append(t.id); raise battery.FalhaTentativa('limpeza falhou','execucao',False)
            argv=['executar_bateria_tcc.py','--workspace',d,'--inicio','901','--incertezas','sim','--metodos','graph','--mapas','1','2','--movimentacao','rota_fixa','--repeticoes','1','--pausa','0']
            with patch.object(sys,'argv',argv),patch.dict('os.environ',{'DISPLAY':':99'}),patch.object(battery,'localizar_terminal',return_value='gnome-terminal'),patch.object(battery,'executar_um',side_effect=fake),patch.object(battery.time,'sleep'):
                self.assertRaises(RuntimeError,battery.main)
            self.assertEqual(seen,[901])

if __name__=='__main__': unittest.main(verbosity=2)
