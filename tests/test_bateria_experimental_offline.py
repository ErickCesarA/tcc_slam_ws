import collections
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
from protocolo_oficial import *
from executar_bateria_oficial import verified_bag, token_pids, scrub, recover, summary
from auditar_aquisicao_oficial import evaluate, window_stats

class Plan(unittest.TestCase):
    def test_matrix(self):
        p=make_plan("oficial")
        self.assertEqual(len(p),144)
        self.assertEqual({r["id"] for r in p},set(EXPECTED))
        self.assertEqual(p,make_plan("oficial"))
        self.assertEqual(len({r["pasta"] for r in p}),144)
        for start in range(0,144,6):
            b=p[start:start+6]
            self.assertEqual(len({(r["mapa"],r["movimentacao"],r["repeticao"],r["seed"]) for r in b}),1)
            self.assertEqual({(r["metodo"],r["incertezas"]) for r in b},{(m,i) for m in ("graph","rbpf","ekf") for i in ("sim","nao")})
        self.assertEqual([r["ordem"] for r in p],list(range(1,145)))
    def test_pilot(self):
        p=make_plan("piloto")
        self.assertEqual(len(p),12)
        self.assertTrue(all(r["id"]>900 for r in p))
        self.assertEqual({(r["metodo"],r["incertezas"],r["movimentacao"]) for r in p},
                         {(m,i,n) for m in ("graph","rbpf","ekf") for i in ("sim","nao") for n in ("fronteiras","rota_fixa")})
    def test_categories(self):
        self.assertTrue(retryable("infraestrutura"));self.assertTrue(retryable("interrompido"))
        for c in ("falha_funcional","falha_operacional","concluido","inconclusivo"):self.assertFalse(retryable(c))
        self.assertTrue(accepted_category("falha_funcional"));self.assertFalse(accepted_category("inconclusivo"))
    def test_startup(self):
        g={"status":"failed","mode":"pre_nav","missing":["map","tf_map_base"]}
        self.assertEqual(startup_classification(g,{"status":"ok"}),"falha_funcional")
        self.assertEqual(startup_classification(g,None),"inconclusivo")
        g["missing"].append("clock")
        self.assertEqual(startup_classification(g,{"status":"ok"}),"infraestrutura")

class Integrity(unittest.TestCase):
    def fixture(self):
        start=2.;end=4.;t=make_plan("oficial")[0].copy();t["movimentacao"]="fronteiras"
        stamp=lambda hz:[int(i*1e9/hz) for i in range(hz,5*hz+1)]
        stamps={}
        for k in ("/raw/scan","/scan","/raw/odom","/odom","/ground_truth/odom","/tf_odom"):stamps[k]=stamp(10)
        for k in ("/raw/imu/data","/imu/data"):stamps[k]=stamp(50)
        events=[{"event":"EXPLORATION_STARTED","timestamp":start}]
        man={"plano_experimento":t,"observacao":{"classificacao":"concluido","inicio_simulado_s":start,"fim_previsto_simulado_s":end,"inicio_evento_tipo":"EXPLORATION_STARTED"}}
        return stamps,stamp(100),{"/tf_static":1,"/sensor_uncertainty/status":2,"/map":1},events,list(events),man,{"status":"ok","start_sim_s":1.5}
    def test_valid(self):
        self.assertEqual(evaluate(*self.fixture())["status"],"ok")
    def test_missing_raw(self):
        f=self.fixture();f[0]["/raw/scan"]=[]
        self.assertEqual(evaluate(*f)["category"],"infraestrutura")
    def test_wrong_event(self):
        f=self.fixture();f[3].clear()
        self.assertEqual(evaluate(*f)["category"],"inconclusivo")
    def test_clock_reset(self):
        f=self.fixture();f[1].append(0)
        self.assertEqual(evaluate(*f)["category"],"infraestrutura")
    def test_partial(self):
        f=self.fixture();f[5]["observacao"]["classificacao"]="falha_funcional";f[2]["/map"]=0
        self.assertEqual(evaluate(*f)["status"],"ok")
    def test_duplicate_tf(self):
        self.assertEqual(evaluate(*self.fixture(),tf_dups=1)["category"],"infraestrutura")

class Resume(unittest.TestCase):
    def test_bag_integrity_resume(self):
        t=make_plan("piloto")[0];fp="test"
        with tempfile.TemporaryDirectory() as tmp:
            camp=Path(tmp);d=camp/"tentativas"/str(t["id"])/"001"/"ensaio";bag=d/"dados/ground_truth";bag.mkdir(parents=True)
            (bag/"metadata.yaml").write_text("m");(bag/"data.mcap").write_bytes(b"123")
            (d/"eventos_monitor.json").write_text("[]")
            m={"status_validacao_aquisicao":"validado","versao_protocolo":VERSION,"plano_experimento":t,
              "fingerprint_sha256":fp,"classificacao":"falha_funcional","eventos_monitor_sha256":sha(d/"eventos_monitor.json"),
              "auditoria_aquisicao":{"status":"ok","metadata_sha256":sha(bag/"metadata.yaml"),
                "bag_files":[{"name":"data.mcap","bytes":3,"sha256":sha(bag/"data.mcap")}]}}
            atomic(d/"manifest.json",m)
            self.assertTrue(verified_bag(d,t,fp));self.assertFalse(verified_bag(d,t,"different"))
            self.assertEqual(recover(camp,t,fp),"falha_funcional")
            dest=camp/"bags"/t["pasta"];self.assertTrue(dest.exists());self.assertFalse(d.exists())
            self.assertEqual(summary(camp,[t]),{"falha_funcional":1})
            (dest/"dados/ground_truth/data.mcap").write_bytes(b"456")
            self.assertFalse(verified_bag(dest,t,fp))
            with self.assertRaises(RuntimeError):recover(camp,t,fp)
    def test_incomplete_never_overwrites(self):
        t=make_plan("piloto")[0]
        with tempfile.TemporaryDirectory() as tmp:
            camp=Path(tmp);(camp/"tentativas"/str(t["id"])/"001"/"ensaio").mkdir(parents=True)
            self.assertEqual(recover(camp,t,"fp"),"inconclusivo")
    def test_cleanup_token(self):
        import os,uuid
        token=uuid.uuid4().hex
        p=subprocess.Popen([sys.executable,"-c","import time;time.sleep(60)"],env={**os.environ,"TCC_RUN_TOKEN":token},start_new_session=True,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        try:
            for _ in range(20):
                if p.pid in token_pids(token):break
                time.sleep(.05)
            self.assertIn(p.pid,token_pids(token))
            scrub(token);p.wait(timeout=5);self.assertNotIn(p.pid,token_pids(token))
        finally:
            if p.poll() is None:p.kill();p.wait()

class Nav2Bringup(unittest.TestCase):
    def test_centralized_bringup_without_second_map(self):
        import ast
        root=Path(__file__).resolve().parents[1]
        tree=ast.parse((root/"src/tcc_slam_bringup/launch/navigation.launch.py").read_text())
        matches=[]
        for node in ast.walk(tree):
            if isinstance(node,ast.Call) and isinstance(node.func,ast.Name) and node.func.id=="IncludeLaunchDescription":
                literals={n.value for n in ast.walk(node) if isinstance(n,ast.Constant) and isinstance(n.value,str)}
                if "bringup_launch.py" in literals and "nav2_bringup" in literals:
                    matches.append(node)
        self.assertEqual(len(matches),1)
        arg=next(k.value for k in matches[0].keywords if k.arg=="launch_arguments")
        options={k.value:v.value for k,v in zip(arg.func.value.keys,arg.func.value.values) if isinstance(v,ast.Constant)}
        self.assertEqual(options["autostart"],"True")
        for key in ("slam","use_localization","serve_static_map","use_speed_zones","use_keepout_zones","use_composition"):
            self.assertEqual(options[key],"False")

    def test_status_progress(self):
        from executar_bateria_oficial import progress_message
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            atomic(d/"monitor.json",{"phase":"motion","sim_s":22.0,"start_sim_s":20.0,
                                     "infra_fresh":True,"recorder":True,
                                     "nav_states":{"planner_server":"active","controller_server":"inactive"}})
            msg=progress_message(d,30.)
            self.assertIn("experimento=2.0s",msg)
            self.assertIn("controller_server:inactive",msg)
            self.assertNotIn("planner_server",msg)

if __name__=="__main__":unittest.main()
