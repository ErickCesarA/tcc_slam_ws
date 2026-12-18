"""Regressoes do piloto de confiabilidade, sem depender de ROS em execucao."""
import ast
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import types
import unittest
from unittest.mock import patch
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
PKG=ROOT/"src/tcc_slam_exploration"
sys.path.insert(0,str(PKG))
from tcc_slam_exploration.validacao_chegada import verificar_chegada
from executar_bateria_oficial import snapshot_local
import validar_incertezas

def method(filename,name):
    path=PKG/"tcc_slam_exploration"/filename
    f=next(n for n in ast.walk(ast.parse(path.read_text())) if isinstance(n,ast.FunctionDef) and n.name==name)
    return f

class Sensores(unittest.TestCase):
    def test_filtro_nao_confiavel(self):
        status=types.SimpleNamespace(data='{"mode":"nominal"}')
        messages=[("/navigate_to_pose/_action/status",b"nao desserializar",0),
                  ("/sensor_uncertainty/status",status,0),
                  ("/compute_path_to_pose/_action/status",b"nao desserializar",0)]
        class Reader:
            def open(self,*a):self.i=0
            def get_all_topics_and_types(self):
                return [types.SimpleNamespace(name=t,type="String") for t,*_ in messages]
            def set_filter(self,*a):pass  # reproduz topicos extras da bag real
            def has_next(self):return self.i<len(messages)
            def read_next(self):
                x=messages[self.i];self.i+=1;return x
        ros=types.ModuleType("rosbag2_py")
        ros.SequentialReader=Reader;ros.StorageOptions=ros.StorageFilter=ros.ConverterOptions=lambda *a,**k:None
        ser=types.ModuleType("rclpy.serialization")
        def deserialize(raw,typ):
            if isinstance(raw,bytes):raise AssertionError("Topico fora da selecao desserializado")
            return raw
        ser.deserialize_message=deserialize
        util=types.ModuleType("rosidl_runtime_py.utilities")
        util.get_message=lambda t:t
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);bag=p/"ensaio";bag.mkdir();out=p/"saida"
            (bag/"manifest.json").write_text(json.dumps({"experimento":1,"perfil_sensores":"nominal",
                "inicio_simulado_s":2.0,"fim_previsto_simulado_s":5.0}))
            with patch.dict(sys.modules,{"rosbag2_py":ros,"rclpy.serialization":ser,"rosidl_runtime_py.utilities":util}), \
                 patch.object(sys,"argv",["validar_incertezas.py","--ensaio",str(bag),"--saida",str(out)]), \
                 patch.object(validar_incertezas,"audit_nominal",return_value={"status":"ok","verificacoes":{"fixture":True},"avisos":[]}) as audit:
                self.assertEqual(validar_incertezas.main(),0)
                self.assertEqual(audit.call_args.args[2],[{"mode":"nominal"}])
            self.assertEqual(json.loads((out/"validacao_sensorial.json").read_text())["status"],"ok")

class Fronteiras(unittest.TestCase):
    def test_detecao_probabilistica_sem_relaxar_seguranca(self):
        names=["is_frontier","frontier_mask_numpy","safe_cell"]
        ns={"np":np,"math":math}
        exec(compile(ast.Module(body=[method("frontier_explorer.py",n) for n in names],type_ignores=[]),"<frontier>","exec"),ns)
        # Celulas 40% junto a desconhecidas: fronteira, mas nao destino seguro.
        g=np.array([[-1,-1,-1], [40,40,40], [0,0,0]],dtype=np.int16)
        obj=types.SimpleNamespace(grid=g,frontier_free_threshold=49,free_threshold=25,
            map_data=types.SimpleNamespace(info=types.SimpleNamespace(resolution=1.0)),
            perf={"safe_calls":0},safety_radius_m=0.0,safe_disk_mask=None,
            safe_disk_radius_cells=None,safe_disk_resolution=None)
        mask=ns["frontier_mask_numpy"](obj)
        self.assertTrue(mask[1].all())
        self.assertFalse(mask[2].any())
        for y in range(3):
            for x in range(3):
                self.assertEqual(bool(mask[y,x]),ns["is_frontier"](obj,x,y,3,3,g.ravel()))
        self.assertFalse(ns["safe_cell"](obj,(1,1)))
        self.assertTrue(ns["safe_cell"](obj,(1,2)))
        g[1,1]=50
        self.assertFalse(ns["frontier_mask_numpy"](obj)[1,1])

    def test_fallback_somente_sem_alvo_seguro(self):
        f=method("frontier_explorer.py","candidates")
        ns={}
        exec(compile(ast.Module(body=[f],type_ignores=[]),"<standoff>","exec"),ns)
        calls=[];events=[]
        def search(groups,x,y,radius):
            calls.append(radius)
            return [{"x":1}] if radius>0.85 else []
        obj=types.SimpleNamespace(standoff_max_m=.85,standoff_fallback_max_m=1.5,
            _candidates_at_standoff=search,publish_event=lambda n,**k:events.append(n))
        self.assertEqual(ns["candidates"](obj,[[(0,0)]],0,0),[{"x":1}])
        self.assertEqual(calls,[.85,1.5])
        self.assertEqual(events,["FRONTIER_STANDOFF_EXPANDED"])
        calls.clear();events.clear()
        obj._candidates_at_standoff=lambda *a:[{"x":2}]
        self.assertEqual(ns["candidates"](obj,[[(0,0)]],0,0),[{"x":2}])
        self.assertEqual(events,[])

class Chegada(unittest.TestCase):
    def test_distancia_e_tf(self):
        self.assertTrue(verificar_chegada(3.95,-0.30,3.8,-0.35,10.0,10.1)[0])
        self.assertFalse(verificar_chegada(3.95,-0.30,3.83,-3.60,10.0,10.1)[0])
        self.assertFalse(verificar_chegada(3.95,-0.30,3.95,-0.30,7.0,10.0)[0])
        self.assertFalse(verificar_chegada(1,2,float("nan"),2,10.0,10.1)[0])
    def test_rota_nao_pula_objetivo(self):
        f=method("fixed_route.py","_on_goal_result")
        goal_status=types.SimpleNamespace(STATUS_SUCCEEDED=4,STATUS_CANCELED=5,STATUS_ABORTED=6)
        ns={"GoalStatus":goal_status,"validar_tf_chegada":lambda *args:(False,{"reason":"incoerente","distancia_estimada_m":3.3})}
        exec(compile(ast.Module(body=[f],type_ignores=[]),"<route>","exec"),ns)
        events=[]; failures=[]; sends=[]
        obj=types.SimpleNamespace(completed=False,goal_handle=None,timeout_reason=None,points=[(0,0,None),(3,4,None)],
             current_index=0,goal_sent_id=1,tf_buffer=None,_event=lambda ev,**kwargs:events.append(ev),
             _fail=lambda ev,detail:failures.append((ev,detail)),_send_next_goal=lambda:sends.append(True))
        future=types.SimpleNamespace(result=lambda:types.SimpleNamespace(status=4,result=types.SimpleNamespace()))
        ns["_on_goal_result"](obj,future)
        self.assertEqual(obj.current_index,0)
        self.assertEqual(events,["NAV2_RESULT_INCONSISTENT"])
        self.assertEqual(failures,[("ROUTE_FAILED","incoerente")])
        self.assertFalse(sends)
        ns["validar_tf_chegada"]=lambda *args:(True,{"distancia_estimada_m":0.1})
        obj.loop=False;obj.now_sim=lambda:10.
        ns["_on_goal_result"](obj,future)
        self.assertEqual(obj.current_index,1)
        self.assertEqual(obj.next_goal_at,11.)
        self.assertFalse(sends)

class Proveniencia(unittest.TestCase):
    def test_snapshot_sem_index(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)
            subprocess.run(["git","init","-q",str(p)],check=True)
            (p/".gitignore").write_text("baterias_tcc/\n")
            (p/"codigo.py").write_text("print(1)")
            s=snapshot_local(p)
            (p/"baterias_tcc").mkdir();(p/"baterias_tcc"/"resultado.csv").write_text("1")
            self.assertEqual(s,snapshot_local(p))
            (p/"codigo.py").write_text("print(2)")
            self.assertNotEqual(s,snapshot_local(p))
            self.assertEqual(subprocess.check_output(["git","ls-files","--cached"],cwd=p),b"")

if __name__=="__main__":unittest.main()
