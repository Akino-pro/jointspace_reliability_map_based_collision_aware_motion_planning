import unittest
from collections import Counter

from scripts.planar3R_np_seeding_replay import COVERS, order
from scripts.summarize_planar3R_np_seeding_replay import metrics, verify


class ReplayTests(unittest.TestCase):
    def test_balanced(self):
        orders = [order(i) for i in range(4)]
        self.assertTrue(all(set(col)==set(COVERS) for col in zip(*orders)))
        pairs = Counter(pair for o in orders for pair in zip(o,o[1:]))
        self.assertEqual(len(pairs),12)
        self.assertEqual(set(pairs.values()),{1})

    def test_replacement_vs_gain(self):
        s = dict(success=True,slice_success=True,slice_status="success",slice_seconds=.01,total_online_seconds=.01)
        g = dict(s,slice_success=False,slice_status="no_path_in_iris_coverage",
                 fallback_seconds=.02,fallback_status="success",total_online_seconds=.03)
        f = dict(g,success=False,fallback_status="no_path_found")
        rows = [dict(A=a,D12=b) for a,b in [(g,s),(f,s),(s,f),(s,g)]]
        m = metrics(rows,"D12")
        for k in ("grid_to_slice","slice_to_grid","gained","lost"):
            self.assertEqual(m[k],1)
        verify(g,g)
        with self.assertRaises(ValueError):
            verify(g,dict(g,locked_angle=.3))
        with self.assertRaises(ValueError):
            verify(g,dict(g,success=False))
