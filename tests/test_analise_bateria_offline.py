"""Testes de regressao sem ROS/Gazebo; dados sinteticos, nao resultados do TCC."""
import json
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch
import numpy as np
import pandas as pd
from protocolo_oficial import make_plan
from analisar_bateria_oficial import quality, resource_metrics
from comparar_bateria_oficial import method_summary, paired_table, success_counts
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"src/tcc_slam_analysis"))
from tcc_slam_analysis.analise_protocolo_oficial import grade_oficial, qualidade_grade, intervalo_oficial, eventos_oficiais

class Analysis(unittest.TestCase):
    def setUp(self):
        self.rows=[]
        for t in make_plan("piloto"):
            self.rows.append({**t,"classificacao":"concluido","aquisicao_validada":True,
                "analise_status":"ok","apto_metricas_completas":True,
                "validacao_sensorial_status":"ok","experimento_intervalo_completo":True,
                "qualidade_slam_grade_ok":True,"slam_ATE_m_RMSE":.1,"odom_distancia_referencia_m":1.0})
    def test_grade(self):
        grid=grade_oficial(3.123,48.123)
        self.assertEqual(len(grid),226)
        self.assertTrue(qualidade_grade(pd.DataFrame({"tempo_s":grid}),grid,3.123,48.123,"slam")["qualidade_slam_grade_ok"])
        self.assertFalse(qualidade_grade(pd.DataFrame({"tempo_s":grid[50:]}),grid,3.123,48.123,"slam")["qualidade_slam_grade_ok"])
    def test_no_fabricated_statistics(self):
        df=pd.DataFrame(self.rows)
        m=method_summary(df)
        s=m[m.metrica=="slam_ATE_m_RMSE"]
        self.assertEqual(len(s),12)
        self.assertTrue((s.n==1).all())
        self.assertTrue(s.dp.isna().all())
        moves=paired_table(df,"movimentacao",["metodo","mapa","incertezas"],("fronteiras","rota_fixa"))
        self.assertEqual(len(moves),0)  # no matched map in pilot
        adv=paired_table(df,"incertezas",["metodo","mapa"],("nao","sim"))
        self.assertEqual(len(adv),6)
    def test_real_failure_not_removed(self):
        self.rows[0]["classificacao"]="falha_funcional"
        df=pd.DataFrame(self.rows)
        counts=success_counts(df)
        self.assertEqual(counts.falhas_funcionais.sum(),1)
        self.assertEqual(counts.aquisicoes_validas.sum(),12)
        m=method_summary(df)
        s=m[m.metrica=="slam_ATE_m_RMSE"]
        self.assertEqual((s.n==0).sum(),3)
        self.assertEqual(s.n_disponivel.sum(),11)
    def test_stationary_trajectory_not_ranked(self):
        self.rows[0]["odom_distancia_referencia_m"]=0.
        s=method_summary(pd.DataFrame(self.rows))
        s=s[s.metrica=="slam_ATE_m_RMSE"]
        self.assertEqual((s.n==0).sum(),3)
    def test_sensor_invalid_not_compared(self):
        self.rows[0]["validacao_sensorial_status"]="inconclusivo"
        s=method_summary(pd.DataFrame(self.rows))
        s=s[s.metrica=="slam_ATE_m_RMSE"]
        self.assertEqual((s.n==0).sum(),3)
    def test_interval(self):
        man={"inicio_simulado_s":10,"fim_previsto_simulado_s":55,"fim_observado_simulado_s":55.05}
        gt=pd.DataFrame({"tempo_s":[10,55]})
        self.assertEqual(intervalo_oficial(man,[10,55],gt,gt),(10,55,55,True))
        self.assertFalse(intervalo_oficial(man,[10,40],gt,gt)[-1])
    def test_events(self):
        # Stub apenas a uniao para testar o protocolo fora do ROS.
        import hashlib
        e={"event":"EXPLORATION_STARTED","timestamp":10.}
        raw=json.dumps({"versao":1,"eventos":[e]}).encode()
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/"manifest.json";(p.parent/"eventos_monitor.json").write_bytes(raw)
            obs={"classificacao":"concluido","inicio_evento_tipo":"EXPLORATION_STARTED","inicio_simulado_s":10.,
                 "fim_previsto_simulado_s":55.,"fim_observado_simulado_s":55.,"eventos_monitor_quantidade":1}
            man={**obs,"observacao":obs,"status_validacao_aquisicao":"validado","auditoria_aquisicao":{"status":"ok"},
                 "modo_experimento":"fronteiras","slam_method":"ekf","duracao_configurada_s":45.,
                 "eventos_monitor_sha256":hashlib.sha256(raw).hexdigest()}
            stub=types.ModuleType("tcc_slam_analysis.analisar_experimento")
            stub.unir_eventos=lambda bag,events:(pd.DataFrame(events),0)
            with patch.dict(sys.modules,{"tcc_slam_analysis.analisar_experimento":stub}):
                _,m,_=eventos_oficiais({"eventos_brutos":[{**e,"tempo_s":10.}]},p,man,"fronteiras",45.,"ekf")
                self.assertEqual(m["inicio_evento_tipo"],"EXPLORATION_STARTED")
                with self.assertRaises(RuntimeError):
                    eventos_oficiais({"eventos_brutos":[]},p,man,"fronteiras",45.,"ekf")
    def test_resources(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/"recursos.csv"
            pd.DataFrame({"wall_s":[1,1,3,3],"sim_s":[10,10,11,11],"pid":[1,2,1,2],
                "pid_start_ticks":[1,1,1,1],"cpu_s_acumulados":[2,1,3,1.5],"rss_MiB":[100,50,110,50]}).to_csv(p,index=False)
            r=resource_metrics(p,10,11)
            self.assertEqual(r["recursos_cpu_observada_s"],1.5)
            self.assertEqual(r["recursos_pico_rss_soma_MiB"],160)
            self.assertEqual(r["recursos_rtf_amostrado"],.5)

if __name__=="__main__":unittest.main()
