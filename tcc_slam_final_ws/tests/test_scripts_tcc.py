#!/usr/bin/env python3
"""Testes offline. Arquivos MCAP fictícios verificam apenas pré-validação,
não simulam a decodificação de mensagens ROS. O processamento é mockado.
"""
import argparse,copy,csv,hashlib,json,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
from types import SimpleNamespace
from matriz_tcc import EXPECTED,grupos,plano,seed
from auditoria_bags_tcc import preflight,DadosInsuficientes,Revisar,sha
import comparador_tcc as c
import analisar_bateria as a
import yaml

class Tests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory(); self.ws=Path(self.tmp.name); (self.ws/'bags').mkdir(); (self.ws/'results').mkdir(); self.dest=self.ws/'results'/'auditorias_analise'/'teste'; (self.dest/'logs').mkdir(parents=True)
    def tearDown(self): self.tmp.cleanup()
    def json(self,p,d): p.write_text(json.dumps(d),encoding='utf-8')
    def make(self,i=64,success=False,legacy=False):
        m,modo,w,rep=EXPECTED[i]; adv=i>100; name=f'exp_{i}_mtd_{m}_time_{"auto" if modo=="rota_fixa" else "180"}_map_{w}'; b=self.ws/'bags'/name; bag=b/'dados/ground_truth'; bag.mkdir(parents=True); r=self.ws/'results'/name; r.mkdir(); end=13. if modo=='rota_fixa' else 190.; outcome=('rota_concluida_nav2' if success else 'falha_funcional') if modo=='rota_fixa' else 'janela_concluida'
        ev=[{'event':'GOAL_SENT','timestamp':10.,'goal_id':1,'waypoint_index':1}]
        if modo=='rota_fixa':
            ev.insert(0,{'event':'ROUTE_STARTED','timestamp':9.,'waypoints':2,'route_sha256':'r'})
            ev.extend([{'event':'GOAL_REACHED','timestamp':11.,'waypoint_index':1,'goal_id':1},{'event':'GOAL_SENT','timestamp':11.,'waypoint_index':2,'goal_id':2}])
            if success: ev.append({'event':'GOAL_REACHED','timestamp':12.,'waypoint_index':2,'goal_id':2})
            ev.append({'event':'ROUTE_COMPLETED' if success else 'ROUTE_FAILED','timestamp':end})
        j=b/'eventos_monitor.json'; self.json(j,{'versao':1,'eventos':ev})
        man={'experimento':f'{i:03d}','slam_method':m,'modo_experimento':modo,'map_id':w,'perfil_sensores':'adverso' if adv else 'nominal','incertezas':adv,'estado_execucao':'analisado','versao_aquisicao':'intervalo_monitor_v1','inicio_simulado_s':10.,'fim_previsto_simulado_s':end,'fim_observado_simulado_s':end+.1,'eventos_monitor_sha256':sha(j),'eventos_monitor_quantidade':len(ev),'resultado_operacional':outcome,'rota_concluida':success if modo=='rota_fixa' else None,'rota_sha256':'r','duracao_configurada_s':180 if modo=='fronteiras' else None,'hashes_configuracao_sha256':{'mundo_sdf':'sdf','modelo_xacro':'xacro','nav2_yaml':'nav2','ekf_ini':'ini','graph_ini':'ini','rbpf_ini':'ini','rbpf_yaml':'yaml','frontier_explorer_py':'front'}}
        if adv: man.update(experimento_nominal=i-100,perfil_sensorial_sha256='profile',seed_incertezas=seed(i),validacao_sensorial_preliminar='ok',hashes_codigo_incertezas_sha256={'models.py':'model'})
        if legacy:
            for k in ('versao_aquisicao','inicio_simulado_s','fim_previsto_simulado_s','fim_observado_simulado_s','eventos_monitor_sha256','eventos_monitor_quantidade','resultado_operacional'): man.pop(k,None)
            j.unlink()
        self.json(b/'manifest.json',man); (bag/'bag.mcap').write_bytes(b'fixture')
        topics=['/clock','/odom','/ground_truth/odom','/tf','/scan','/imu/data','/tf_static','/exploration/events']
        if adv: topics+=['/raw/scan','/raw/imu/data','/raw/odom','/raw/tf','/sensor_uncertainty/status']
        (bag/'metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information':{'storage_identifier':'mcap','relative_file_paths':['bag.mcap'],'topics_with_message_count':[{'topic_metadata':{'name':k},'message_count':100} for k in topics]}}))
        z={'experimento_metodo_slam':m,'experimento_modo_movimentacao':modo,'experimento_perfil_sensores':'adverso' if adv else 'nominal','experimento_resultado_operacional':'nao_documentado' if legacy else outcome,'experimento_intervalo_completo':True,'experimento_inicio_simulado_s':10.,'experimento_fim_previsto_s':end,'experimento_duracao_analisada_s':end-10.,'experimento_alinhamento':'inicial','experimento_fonte_intervalo':'rosbag_legada' if legacy else 'manifest_monitor','slam_ATE_m_RMSE':.3,'geometria_status':'ok','geometria_sha256_sdf':'sdf','geometria_iou_global':.6}
        if modo=='rota_fixa': z.update(rota_concluida=success,rota_waypoints_planejados=2,rota_waypoints_alcancados=2 if success else 1,rota_tolerancia_fisica_m=.2,rota_waypoints_visitados_gt=1,rota_waypoints_visita_indeterminada_gt=0,rota_concluida_fisicamente=False,rota_tempo_execucao_s=3,rota_tempo_ate_falha_s=3 if not success else '',rota_distancia_ate_falha_m=1 if not success else '')
        c.write_csv(r/'metricas.csv',[z],list(z)); c.write_csv(r/'eventos_exploracao.csv',[{**e,'tempo_s':e['timestamp']} for e in ev],['event','timestamp','tempo_s','goal_id','waypoint_index']); (r/'trajetoria.csv').write_text('x,y\n0,0\n')
        if adv: self.json(r/'validacao_sensorial.json',{'experimento':i,'status':'ok','verificacoes':{'a':True},'perfil_sha256':'profile','seed':seed(i),'intervalo_oficial_s':[10.,end]})
        return b,r,bag,man,z
    def test_plan(self):
        self.assertEqual(len(EXPECTED),144); self.assertEqual([len(plano(x)) for x in ('nominal','adverso','incertezas')],[44,44,24]); self.assertEqual(grupos()[('ekf',1,4)],[70,71,72]); self.assertEqual(grupos(100)[('ekf',1,4)],[170,171,172]); self.assertEqual(seed(125),1020232832); self.assertEqual(seed(101),seed(125)); self.assertEqual(a.selecionar(['1-172']),sorted(EXPECTED)); self.assertEqual(len(a.selecionar(['1-24','101-124'])),48)
    def test_valid_nominal_partial_and_adverse(self):
        self.make(64); self.make(164); self.assertEqual(c.carregar(self.ws,64)['status'],'valido'); self.assertEqual(c.carregar(self.ws,164)['status'],'valido'); d=c.carregar(self.ws,64); self.assertEqual(d['logico'],False); self.assertIsNone(c.valor(d,'rota_tempo_execucao_s','rotas_concluidas_nav2')); self.assertEqual(c.valor(d,'rota_tempo_ate_falha_s','rotas_interrompidas'),3)
    def test_legacy(self):
        b,r,bag,man,z=self.make(1,legacy=True); self.assertEqual(c.carregar(self.ws,1)['status'],'valido'); z.pop('experimento_fonte_intervalo'); c.write_csv(r/'metricas.csv',[z],list(z)); self.assertNotEqual(c.carregar(self.ws,1)['status'],'valido')
    def test_empty_bag_and_missing_files(self):
        (self.ws/'bags/exp_2_mtd_graph_time_180_map_1').mkdir(); self.assertRaises(DadosInsuficientes,preflight,self.ws,2); b,r,bag,man,z=self.make(1); (bag/'bag.mcap').unlink(); self.assertRaises(DadosInsuficientes,preflight,self.ws,1)
    def test_bad_journal(self):
        b,*_=self.make(64); (b/'eventos_monitor.json').write_text('{}'); self.assertRaises(DadosInsuficientes,preflight,self.ws,64)
    def test_duplicate(self):
        self.make(1); (self.ws/'bags/experimento_001').mkdir(); self.assertRaises(Revisar,preflight,self.ws,1)
    def test_missing_and_partial_not_repeated(self):
        self.make(64); args=SimpleNamespace(forcar=False,somente_auditoria=True,timeout=10); valid=a.analisar(self.ws,64,self.dest,args); absent=a.analisar(self.ws,65,self.dest,args); self.assertEqual(valid['estado'],'ja_analisado_valido'); self.assertEqual(absent['estado'],'bag_ausente'); a.save_report(self.dest,[valid,absent]); self.assertEqual(json.loads((self.dest/'resumo.json').read_text())['ids_refazer'],[65])
    def test_invalid_data_after_processing(self):
        b,r,bag,man,z=self.make(64); (self.ws/'install').mkdir(); setup=self.ws/'install/setup.bash'; setup.touch(); args=SimpleNamespace(forcar=True,somente_auditoria=False,timeout=10)
        def mock(ws,cmd,log,timeout):
            out=Path(cmd[cmd.index('--saida-metricas')+1]); z['experimento_intervalo_completo']=False; c.write_csv(out,[z],list(z)); return 0
        with patch.object(a,'ROS_SETUP',str(setup)),patch.object(a,'run_ros',side_effect=mock): row=a.analisar(self.ws,64,self.dest,args)
        self.assertEqual(row['estado'],'dados_insuficientes'); self.assertTrue(Path(row['backup_resultados']).is_dir()); self.assertTrue(Path(row['resultados_parciais']).is_dir()); self.assertFalse(r.exists()); self.assertTrue(bag.is_dir())
    def test_reanalysis_receipt_and_success(self):
        b,r,bag,man,z=self.make(64); man['estado_execucao']='gravacao_concluida'; self.json(b/'manifest.json',man); (self.ws/'install').mkdir(); setup=self.ws/'install/setup.bash'; setup.touch(); args=SimpleNamespace(forcar=True,somente_auditoria=False,timeout=10)
        def mock(ws,cmd,log,timeout):
            out=Path(cmd[cmd.index('--saida-metricas')+1]); c.write_csv(out,[z],list(z)); (out.parent/'trajetoria.csv').write_text('x,y\n0,0\n'); return 0
        with patch.object(a,'ROS_SETUP',str(setup)),patch.object(a,'run_ros',side_effect=mock): row=a.analisar(self.ws,64,self.dest,args)
        self.assertEqual(row['estado'],'analisado_valido',row['motivo']); self.assertEqual(json.loads((b/'manifest.json').read_text())['estado_execucao'],'gravacao_concluida'); self.assertEqual(c.carregar(self.ws,64)['status'],'valido'); (r/'metricas.csv').write_text('changed'); self.assertNotEqual(c.carregar(self.ws,64)['status'],'valido')
    def test_sensor_invalid(self):
        b,r,*_=self.make(164); v=json.loads((r/'validacao_sensorial.json').read_text()); v['status']='inconclusivo'; self.json(r/'validacao_sensorial.json',v); self.assertNotEqual(c.carregar(self.ws,164)['status'],'valido')
    def test_comparison_statistics(self):
        self.make(64); self.make(65,True); ds={i:c.carregar(self.ws,i) for i in (64,65,66)}; op=c.operacional('EKF',[64,65,66],ds); self.assertEqual(op['taxa_conclusao_nav2_pct'],50); self.assertEqual(op['n_ausentes'],1); self.assertEqual(op['n_rotas_falhas'],1); self.assertEqual(c.estatistica('g',[64,65,66],'slam_ATE_m_RMSE','intervalo_observado',[1,2])['amplitude'],1)
    def test_export_all(self):
        self.make(64); self.make(164,True)
        for tipo,n,folder in [('nominal',44,'comparacoes_1_72'),('adverso',44,'comparacoes_101_172'),('incertezas',24,'comparacoes_incertezas')]:
            self.assertEqual(c.main(tipo,['--workspace',str(self.ws),'--sem-graficos']),0); out=next((self.ws/'results'/folder).iterdir()); self.assertEqual(len(list(out.glob('*/*/relatorio.html'))),n); self.assertTrue((out/'diferencas_consolidadas.csv').is_file()); self.assertEqual(json.loads((out/'resumo_execucao.json').read_text())['comparacoes'],n)
if __name__=='__main__': unittest.main()
