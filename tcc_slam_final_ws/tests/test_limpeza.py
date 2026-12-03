"""Regression tests for the final workspace cleanup (no ROS required)."""
import tempfile
import unittest
from pathlib import Path

import executar_bateria_tcc as battery
from matriz_tcc import EXPECTED
from tests import test_incertezas_offline as fixtures
ns = fixtures.ns
import numpy as np
import pandas as pd


class CleanupTests(unittest.TestCase):
    def test_complete_adverse_matrix_references(self):
        plan = battery.criar_plano(101, ['graph', 'rbpf', 'ekf'], [1, 2, 3, 4],
                                   ['fronteiras', 'rota_fixa'], 3, 3, 180, 'sim')
        self.assertEqual(len(plan), 72)
        for t in plan:
            self.assertEqual(t.experimento_nominal, t.id - 100)
            self.assertEqual((t.metodo, t.movimentacao, t.mapa, t.repeticao), EXPECTED[t.id])

    def test_find_zero_padded_ids(self):
        with tempfile.TemporaryDirectory() as d:
            ws = Path(d)
            a = ws / 'bags/exp_028_mtd_ekf_time_180_map_2'
            b = ws / 'results/exp_28_mtd_ekf_time_180_map_2'
            c = ws / 'bags/exp_228_mtd_ekf_time_180_map_2'
            for p in (a, b, c):
                p.mkdir(parents=True)
            self.assertEqual(set(battery.pastas_do_id(ws, 28)), {a, b})

    def test_nominal_partial_route_is_measured_not_success(self):
        fixture = fixtures.ExperimentTests()
        m = fixture.man()
        m['perfil_sensores'] = 'nominal'
        result = ns['identificar_intervalo_experimental'](
            fixture.route(), np.arange(9, 14, .01), 'rota_fixa', None, m)
        self.assertEqual(result, (10., 13., 13., True))
        self.assertFalse(m['rota_concluida'])

    def test_nominal_no_objective_interval(self):
        events = pd.DataFrame([{'event':'EXPLORATION_STARTED','tempo_s':10.},
                               {'event':'EXPLORATION_PERFORMANCE','tempo_s':20.}])
        manifest = {'perfil_sensores':'nominal', 'resultado_operacional':'sem_objetivo',
                    'inicio_evento_tipo':'EXPLORATION_STARTED', 'inicio_simulado_s':10.,
                    'fim_previsto_simulado_s':30., 'fim_observado_simulado_s':30.1}
        self.assertTrue(ns['identificar_intervalo_experimental'](
            events, np.arange(9, 31, .01), 'fronteiras', 20, manifest)[-1])
