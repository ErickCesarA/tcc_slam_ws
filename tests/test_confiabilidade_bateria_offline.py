"""Regressoes de confiabilidade observadas no piloto; sem ROS/Gazebo."""
import ast
import collections
import json
from pathlib import Path
import tempfile
import types
import unittest
from unittest.mock import patch
import sys
from protocolo_oficial import *
import auditar_aquisicao_oficial as aud
from analisar_bateria_oficial import load_bateria
from executar_bateria_oficial import execution_dirs

class TestNomenclatura(unittest.TestCase):
    def test_grupos(self):
        plan=make_plan("oficial")
        groups=collections.defaultdict(list)
        for t in plan:
            groups[t["grupo"]].append(t)
            self.assertTrue(t["pasta"].startswith(t["grupo"]+"/repeticao_"))
        self.assertEqual(len(groups),48)
        for rows in groups.values():
            self.assertEqual({r["repeticao"] for r in rows},{1,2,3})
            self.assertEqual(len({(r["metodo"],r["mapa"],r["movimentacao"],r["incertezas"]) for r in rows}),1)
        old=make_plan("oficial",LEGACY_VERSION)
        self.assertEqual([{k:v for k,v in x.items() if k not in ("pasta","grupo")} for x in plan],
                         [{k:v for k,v in x.items() if k!="pasta"} for x in old])
        self.assertTrue(all("/" not in x["pasta"] for x in old))
    def test_paths(self):
        t=make_plan("oficial")[0]
        with tempfile.TemporaryDirectory() as tmp:
            camp=Path(tmp);d=execution_directory(camp,t,1);d.mkdir(parents=True)
            self.assertIn("repeticao_",str(d))
            self.assertTrue(d.name=="execucao_001")
            self.assertEqual(execution_dirs(camp,t),[d])
            legacy=make_plan("piloto",LEGACY_VERSION)
            self.assertEqual(execution_directory(camp,legacy[0],1).parent.name,str(legacy[0]["id"]))
    def test_frozen_legacy_and_v2(self):
        for ver in SUPPORTED_VERSIONS:
            plan=make_plan("piloto",ver)
            with tempfile.TemporaryDirectory() as tmp:
                p=Path(tmp);prov={"fixture":True}
                atomic(p/"bateria.json",{"version":ver,"modo":"piloto","plano_sha256":digest(plan),
                       "proveniencia":prov,"fingerprint_sha256":digest(prov)})
                atomic(p/"plano.json",plan)
                self.assertEqual(load_bateria(p)[1],plan)

class TestAuditor(unittest.TestCase):
    def test_json_used_by_live_reader(self):
        # Fake selected ROS messages exercising auditar.run itself, not just evaluate.
        ros=types.ModuleType("rosbag2_py");rl=types.ModuleType("rclpy.serialization")
        ri=types.ModuleType("rosidl_runtime_py.utilities")
        status={"mode":"nominal","seed":1,"profile_sha256":"sha","relay_version":"common_v2"}
        messages=[("/sensor_uncertainty/status",types.SimpleNamespace(data=json.dumps(status)),0),
                  ("/exploration/events",types.SimpleNamespace(data=json.dumps({"event":"EXPLORATION_STARTED","timestamp":3})),0)]
        class Reader:
            def open(self,*a):self.i=0
            def get_all_topics_and_types(self):return [types.SimpleNamespace(name=x[0],type="String") for x in messages]
            def set_filter(self,*a):pass
            def has_next(self):return self.i<len(messages)
            def read_next(self):x=messages[self.i];self.i+=1;return x
        ros.SequentialReader=Reader
        ros.StorageOptions=ros.ConverterOptions=ros.StorageFilter=lambda *a,**k:None
        rl.deserialize_message=lambda raw,typ:raw
        ri.get_message=lambda typ:typ
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);bag=p/"dados/ground_truth";bag.mkdir(parents=True)
            (bag/"test.mcap").write_bytes(b"abc")
            (bag/"metadata.yaml").write_text("rosbag2_bagfile_information:\n  relative_file_paths: [test.mcap]\n  topics_with_message_count: []\n")
            atomic(p/"manifest.json",{"observacao":{"inicio_simulado_s":3,"fim_previsto_simulado_s":4},
                   "plano_experimento":{"incertezas":"nao","seed":1},
                   "hashes_configuracao_sha256":{"perfil_sensorial":"sha"}})
            atomic(p/"eventos_monitor.json",{"eventos":[]})
            with patch.dict(sys.modules,{"rosbag2_py":ros,"rclpy.serialization":rl,"rosidl_runtime_py.utilities":ri}), \
                 patch.object(aud,"evaluate",return_value={"status":"inconclusivo","category":"infraestrutura"}):
                result=aud.run(p)
            self.assertTrue(result["perfil_efetivo_ok"])
            self.assertEqual(result["status_sensorial_registros"],1)

class TestMonitor(unittest.TestCase):
    def test_process_death_evidence(self):
        import re
        tree=ast.parse((Path(__file__).resolve().parents[1]/"monitor_ensaio_oficial.py").read_text())
        f=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=="method_process_failure")
        ns={"re":re};exec(compile(ast.Module(body=[f],type_ignores=[]),"<log>","exec"),ns)
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);context=types.SimpleNamespace(directory=p,trial={"metodo":"ekf"})
            (p/"launch.log").write_text("[ERROR] [parameter_bridge-4]: process has died")
            self.assertIsNone(ns["method_process_failure"](context))
            (p/"launch.log").write_text("[ERROR] [ekf_map_builder-13]: process has died [exit code -11]")
            self.assertIn("ekf_map_builder",ns["method_process_failure"](context))

if __name__=="__main__":unittest.main()
