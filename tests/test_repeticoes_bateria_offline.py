"""Regressoes da matriz parametrica: testes sinteticos, sem ROS."""
import argparse
import json
import subprocess
import sys
import tempfile
import unittest
from collections import defaultdict
from pathlib import Path
from unittest.mock import patch

import pandas as pd
import executar_bateria_oficial as runner
from analisar_bateria_oficial import load_bateria
from comparar_bateria_oficial import method_summary, paired_table, success_counts
from matriz_tcc import EXPECTED, seed
from protocolo_oficial import VERSION, LEGACY_VERSION, make_plan, digest, atomic


class Repeticoes(unittest.TestCase):
    def test_matrizes_pareadas(self):
        for n in (1, 3, 4, 5, 10):
            with self.subTest(repeticoes=n):
                plan = make_plan("oficial", repeticoes=n)
                self.assertEqual(len(plan), 48*n)
                self.assertEqual(plan, make_plan("oficial", repeticoes=n))
                self.assertEqual(len({r["id"] for r in plan}), len(plan))
                self.assertEqual(len({r["pasta"] for r in plan}), len(plan))
                ids = {r["id"]:r for r in plan}
                groups = defaultdict(list)
                for r in plan:
                    groups[r["grupo"]].append(r)
                    nominal = ids[r["id_nominal"]]
                    self.assertEqual(nominal["incertezas"], "nao")
                    for key in ("metodo", "mapa", "movimentacao", "repeticao", "seed"):
                        self.assertEqual(r[key], nominal[key])
                self.assertEqual(len(groups),48)
                self.assertEqual(sum(r["incertezas"]=="sim" for r in plan),24*n)
                for rows in groups.values():
                    self.assertEqual(sorted(r["repeticao"] for r in rows),list(range(1,n+1)))
                    self.assertEqual(len({(r["metodo"],r["mapa"],r["movimentacao"],r["incertezas"]) for r in rows}),1)
                seeds = set()
                for k in range(0,len(plan),6):
                    rows = plan[k:k+6]
                    self.assertEqual(len({(r["mapa"],r["movimentacao"],r["repeticao"],r["seed"]) for r in rows}),1)
                    self.assertEqual(len({(r["metodo"],r["incertezas"]) for r in rows}),6)
                    seeds.add(rows[0]["seed"])
                self.assertEqual(len(seeds),8*n)

    def test_historico_e_seeds_estaveis(self):
        plan = make_plan("oficial", repeticoes=3)
        self.assertEqual(plan,make_plan("oficial"))
        self.assertEqual({r["id"] for r in plan},set(EXPECTED))
        other = {(r["metodo"],r["mapa"],r["movimentacao"],r["incertezas"],r["repeticao"]):r
                 for r in make_plan("oficial",repeticoes=5)}
        for r in plan:
            self.assertEqual((r["metodo"],r["movimentacao"],r["mapa"],r["repeticao"]),EXPECTED[r["id"]])
            self.assertEqual(r["seed"],seed(r["id"]))
            self.assertEqual(r["seed"],other[tuple(r[k] for k in ("metodo","mapa","movimentacao","incertezas","repeticao"))]["seed"])
        self.assertEqual(make_plan("piloto"),make_plan("piloto",repeticoes=1))
        self.assertEqual(len(make_plan("piloto")),12)
        for n in (0,-1,True,1.5,"5"):
            with self.assertRaises(ValueError):make_plan("oficial",repeticoes=n)
        with self.assertRaises(ValueError):make_plan("piloto",repeticoes=5)
        with self.assertRaises(ValueError):make_plan("oficial",LEGACY_VERSION,repeticoes=5)

    @staticmethod
    def fixture(path, n, mode="oficial", version=VERSION, record=True):
        plan=make_plan(mode,version,n)
        prov={"fixture":True}
        meta={"version":version,"modo":mode,"plano_sha256":digest(plan),
              "proveniencia":prov,"fingerprint_sha256":digest(prov)}
        if record:meta["repeticoes"]=n
        atomic(path/"bateria.json",meta)
        atomic(path/"plano.json",plan)
        return meta,plan

    def test_leitura_e_congelamento(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)
            for n in (1,3,4,5,10):
                meta,plan=self.fixture(p,n)
                self.assertEqual(load_bateria(p),(meta,plan))
                atomic(p/"bateria.json",{**meta,"repeticoes":n+1})
                with self.assertRaises(ValueError):load_bateria(p)
                bad=[dict(r) for r in plan]
                bad[0]["seed"]+=1
                atomic(p/"plano.json",bad)
                atomic(p/"bateria.json",{**meta,"plano_sha256":digest(bad)})
                with self.assertRaises(ValueError):load_bateria(p)
            for ver in (LEGACY_VERSION,VERSION):
                for mode,n in (("oficial",3),("piloto",1)):
                    meta,plan=self.fixture(p,n,mode,ver,False)
                    self.assertEqual(load_bateria(p),(meta,plan))

    def test_comparacoes_e_denominadores(self):
        for n in (3,4,5):
            with self.subTest(repeticoes=n):
                rows=[{**t,"classificacao":"concluido","aquisicao_validada":True,
                       "analise_status":"ok","apto_metricas_completas":True,
                       "validacao_sensorial_status":"ok","experimento_intervalo_completo":True,
                       "qualidade_slam_grade_ok":True,"slam_ATE_m_RMSE":.1*t["repeticao"],
                       "odom_distancia_referencia_m":1.0} for t in make_plan("oficial",repeticoes=n)]
                df=pd.DataFrame(rows)
                # Comparacao real de ATE; demais familias nao precisam de dados artificiais.
                with patch.dict("comparar_bateria_oficial.METRICS",{"slam_ATE_m_RMSE":"ATE"},clear=True):
                    s=method_summary(df)
                    self.assertEqual(len(s),48)
                    self.assertTrue((s.n==n).all())
                    self.assertTrue((s.n_planejado==n).all())
                    self.assertTrue(s.dp.notna().all())
                    for axis,strata,levels,total in (
                        ("metodo",["mapa","movimentacao","incertezas"],("ekf","graph","rbpf"),48*n),
                        ("incertezas",["metodo","mapa","movimentacao"],("nao","sim"),24*n),
                        ("movimentacao",["metodo","mapa","incertezas"],("fronteiras","rota_fixa"),24*n)):
                        pairs=paired_table(df,axis,strata,levels)
                        self.assertEqual(len(pairs),total)
                        if axis!="movimentacao":self.assertTrue((pairs.seed_a==pairs.seed_b).all())
                    df.loc[0,"classificacao"]="falha_funcional"
                    result=method_summary(df)
                    self.assertEqual((result.n==n-1).sum(),3)
                    counts=success_counts(df)
                    self.assertEqual(counts.planejados.sum(),48*n)
                    self.assertEqual(counts.falhas_funcionais.sum(),1)
                    self.assertEqual(counts.concluidos.sum(),48*n-1)

    def test_cli_e_retomada(self):
        script=Path(runner.__file__)
        for n in (3,4,5):
            output=subprocess.check_output([sys.executable,str(script),"--modo","oficial","--repeticoes",str(n),"--planejar"])
            self.assertEqual(len(json.loads(output)),48*n)
        for cmd in (["--modo","oficial","--repeticoes","0"],["--modo","piloto","--repeticoes","4"]):
            proc=subprocess.run([sys.executable,str(script),*cmd,"--planejar"],capture_output=True)
            self.assertEqual(proc.returncode,2)
        with tempfile.TemporaryDirectory() as tmp:
            ws=Path(tmp);root=ws/"baterias_tcc";camp=root/"oficial";camp.mkdir(parents=True)
            prov={"fixture":True};plan=make_plan("oficial",repeticoes=3)
            old={"modo":"oficial","version":VERSION,"fingerprint_sha256":digest(prov),"proveniencia":prov,
                 "plano_sha256":digest(plan),"tag":"tag","piloto_aprovado":"piloto","max_execucoes":2,"repeticoes":3}
            atomic(camp/"bateria.json",old);atomic(camp/"plano.json",plan)
            args=argparse.Namespace(modo="oficial",bateria="oficial",tag="tag",piloto_aprovado="piloto",max_execucoes=2,repeticoes=5)
            with patch.object(runner,"WS",ws),patch.object(runner,"ROOT",root),patch.object(runner,"fingerprint",return_value=prov),patch.object(runner,"pilot_check"):
                with self.assertRaisesRegex(runner.PausaBateria,"configuracao diferente"):
                    runner.run(args,make_plan("oficial",repeticoes=5))
            self.assertEqual(json.loads((camp/"bateria.json").read_text()),old)
            self.assertEqual(json.loads((camp/"plano.json").read_text()),plan)

if __name__=="__main__":unittest.main()
