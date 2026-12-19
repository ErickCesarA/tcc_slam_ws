"""Geometric regressions for the actual landmark detector, without ROS/Gazebo."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
DETECTOR = ROOT / 'src/tcc_slam_bringup/scripts/landmark_detector.py'


def load_geometry():
    """Extract only pure geometry methods and actual parameter defaults.

    This deliberately avoids mocking sensor publishing, TF or the ROS runtime.
    The test executes the same functions that the live detector uses.
    """
    tree = ast.parse(DETECTOR.read_text(encoding='utf-8'))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef)
               and n.name == 'LandmarkDetector')
    init = next(n for n in cls.body if isinstance(n, ast.FunctionDef)
                and n.name == '__init__')
    params = {}
    for node in ast.walk(init):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                and node.func.attr == 'declare_parameter'):
            params[ast.literal_eval(node.args[0])] = eval(
                compile(ast.Expression(node.args[1]), '<parameter>', 'eval'),
                {'math': math, '__builtins__': {}})
    names = {'fit_line', 'split_lines', 'get_clusters', 'line_intersection',
             'evaluate_corner', 'detect_corners'}
    cls.bases = []
    cls.body = [n for n in cls.body if isinstance(n, ast.FunctionDef)
                and n.name in names]
    namespace = {'np': np, 'math': math}
    exec(compile(ast.Module(body=[cls], type_ignores=[]),
                 str(DETECTOR), 'exec'), namespace)
    detector = namespace['LandmarkDetector']()
    detector.get_parameter = lambda name: SimpleNamespace(value=params[name])
    return detector


def l_shape(a, b, spacing=0.03):
    first = np.column_stack((np.linspace(0, a, math.ceil(a/spacing)+1),
                             np.zeros(math.ceil(a/spacing)+1)))
    second = np.column_stack((np.full(math.ceil(b/spacing), a),
                              np.linspace(0, b, math.ceil(b/spacing)+1)[1:]))
    return np.concatenate((first, second))


def scan(ranges, angle_increment):
    return SimpleNamespace(
        angle_min=-math.pi, angle_increment=angle_increment,
        range_min=0.12, range_max=8.0, ranges=np.asarray(ranges, dtype=float))


class DetectorLandmarksTests(unittest.TestCase):
    def setUp(self):
        self.d = load_geometry()

    def test_asymmetric_corner_pca_endpoint_does_not_discard(self):
        for a, b in ((2., .3), (.3, 2.), (1., .2), (.5, 2.)):
            with self.subTest(lengths=(a, b)):
                pts = l_shape(a, b)
                # The old method picked the endpoint and dropped every point.
                error = self.d.fit_line(pts)[-1]
                self.assertIn(int(np.argmax(error)), (0, len(pts)-1))
                lines = self.d.split_lines(pts)
                self.assertEqual(len(lines), 2)
                c = self.d.detect_corners([pts])
                self.assertEqual(len(c), 1)
                np.testing.assert_allclose(c[0], [a, 0.], atol=0.025)

    def test_rotation_translation_invariance(self):
        pts = l_shape(1.7, .35)
        c, s = math.cos(.8), math.sin(.8)
        R = np.array([[c, -s], [s, c]])
        t = np.array([2.2, -1.5])
        result = self.d.detect_corners([pts @ R.T + t])
        self.assertEqual(len(result), 1)
        np.testing.assert_allclose(result[0], R @ [1.7, 0.] + t, atol=.03)

    def test_straight_line_no_artificial_landmark(self):
        pts = np.column_stack((np.linspace(0, 3, 100), np.zeros(100)))
        self.assertEqual(len(self.d.split_lines(pts)), 1)
        self.assertEqual(self.d.detect_corners([pts]), [])

    def test_small_noisy_corner_still_detected(self):
        pts = l_shape(1.5, .5)
        pts += np.random.default_rng(42).normal(0, .008, pts.shape)
        result = self.d.detect_corners([pts])
        self.assertTrue(any(np.linalg.norm(c-[1.5, 0.]) < .06 for c in result))

    def test_cached_segmentation_matches_detection(self):
        clusters = [l_shape(2., .3), l_shape(.4, 1.3) + [4., 0.]]
        expected = self.d.detect_corners(clusters)
        lines = [self.d.split_lines(c) for c in clusters]
        np.testing.assert_allclose(
            self.d.detect_corners(clusters, lines), expected, atol=1e-12)

    def test_short_invalid_line_not_promoted(self):
        pts = np.array([[0., 0.], [.1, .4], [.2, 0.], [.3, .4]])
        self.assertEqual(self.d.split_lines(pts), [])

    def test_circular_scan_merges_only_contiguous_extremes(self):
        rr = np.full(360, np.nan)
        rr[:4] = 2.0
        rr[-4:] = 2.0
        self.assertEqual([len(c) for c in self.d.get_clusters(
            scan(rr, 2*math.pi/360))], [8])
        self.assertEqual(len(self.d.get_clusters(scan(rr, math.pi/360))), 2)

    def test_circular_invalid_endpoint_not_connected(self):
        rr = np.full(360, np.nan)
        rr[1:5] = 2.
        rr[-4:] = 2.
        self.assertEqual(len(self.d.get_clusters(scan(rr, 2*math.pi/360))), 2)

    def test_circular_discontinuity_not_connected(self):
        rr = np.full(360, np.nan)
        rr[:4] = 2.
        rr[-4:] = 3.
        self.assertEqual(len(self.d.get_clusters(scan(rr, 2*math.pi/360))), 2)

    def test_no_observation_for_invalid_scan(self):
        rr = np.full(360, np.nan)
        self.assertEqual(self.d.detect_corners(self.d.get_clusters(
            scan(rr, 2*math.pi/360))), [])


if __name__ == '__main__':
    unittest.main()
