"""Regression checks of stage 2 mathematics/configuration; no ROS runtime."""
import json
from pathlib import Path
import sys
import unittest
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"src/tcc_slam_uncertainty"))
from tcc_slam_uncertainty.models import normalize_ranges, make_models
from matriz_tcc import EXPECTED, seed
from executar_bateria_tcc import criar_plano
from validar_incertezas import audit_nominal

P=json.loads((ROOT/"src/tcc_slam_uncertainty/config/adverso.json").read_text())

class Stage2Tests(unittest.TestCase):
    def test_lidar_canonical(self):
        v=normalize_ranges([0,.12,.5,7.99,8,9,np.inf,-np.inf,np.nan],.12,8)
        np.testing.assert_allclose(v,[np.nan,.12,.5,7.99,np.nan,np.nan,np.nan,np.nan,np.nan],equal_nan=True)

    def test_beam_draws_independent_of_validity(self):
        a,_,_=make_models(P,121); b,_,_=make_models(P,121)
        for _ in range(50):
            x=np.full(360,2.); y=x.copy(); y[::3]=np.nan
            aa,_=a.apply(x,.12,8.); bb,_=b.apply(y,.12,8.)
            np.testing.assert_array_equal(aa[np.isfinite(y)],bb[np.isfinite(y)])

    def test_planned_seeds_all_144(self):
        ids=[]
        for start,mode in ((1,"nao"),(101,"sim")):
            plan=criar_plano(start,["graph","rbpf","ekf"],[1,2,3,4],
                           ["fronteiras","rota_fixa"],3,3,180,mode)
            for t in plan:
                ids.append(t.id)
                self.assertEqual((t.metodo,t.movimentacao,t.mapa,t.repeticao),EXPECTED[t.id])
                self.assertEqual(t.seed_incertezas,seed(t.id))
        self.assertEqual(set(ids),set(EXPECTED))
        self.assertEqual(len({seed(i) for i in ids}),24)

    def test_map_policy_and_resolution(self):
        import re
        for name in ("src/mrpt_graphslam_2d/config/ros_laser_odometry.ini",
                     "src/tcc_slam_bringup/config/mrpt/rbpf_slam.ini"):
            text=(ROOT/name).read_text()
            self.assertRegex(text,r"(?m)^resolution\s*=\s*0\.05")
            self.assertTrue(all(v=="0" for v in re.findall(r"(?m)^considerInvalidRangesAsFreeSpace\s*=\s*([01])",text)))
        nav=(ROOT/"src/tcc_slam_bringup/launch/navigation.launch.py").read_text()
        self.assertNotIn("bootstrap_graphslam.py",nav)
        self.assertIn("rbpf_launch, bootstrap_process",nav)
        self.assertIn("ekf_map_builder, bootstrap_process",nav)
        self.assertIn("graph_launch, bootstrap_process",nav)

    def test_nominal_integrity(self):
        t=[1_000_000_000,1_100_000_000]; data={}; tf={}
        for sensor in ("scan","imu/data","odom"):
            data["/raw/"+sensor]={}; data["/"+sensor]={}
        for i in t:
            raw={"ranges":np.array([2.,np.inf,8.]),"range_min":.12,"range_max":8.,"structure":("lidar",)}
            data["/raw/scan"][i]=raw
            data["/scan"][i]={**raw,"ranges":np.array([2.,np.nan,np.nan])}
            imu={"frame":"imu_link","orientation":(0,0,0,1),"a":np.array([0.,0.,9.8]),"w":np.zeros(3)}
            data["/raw/imu/data"][i]=imu;data["/imu/data"][i]=imu
            odom={"frames":("odom","base_link"),"pose":np.array([1.,0.,0.,0.]),"twist":np.zeros(3)}
            data["/raw/odom"][i]=odom;data["/odom"][i]=odom;tf[i]=[odom["pose"]]
        man={"seed_experimental":42,"hashes_configuracao_instalada_sha256":{"perfil_sensorial":"x"}}
        st=[{"mode":"nominal","seed":42,"profile_sha256":"x","count":{"scan":2,"imu":2,"odom":2}}]
        self.assertEqual(audit_nominal(man,data,st,tf)["status"],"ok")
        data["/scan"][t[0]]["ranges"][0]=2.1
        self.assertEqual(audit_nominal(man,data,st,tf)["status"],"inconclusivo")
        data["/scan"][t[0]]["ranges"][0]=2.
        tf[t[0]].append(tf[t[0]][0])
        self.assertEqual(audit_nominal(man,data,st,tf)["status"],"inconclusivo")

if __name__=="__main__": unittest.main()
