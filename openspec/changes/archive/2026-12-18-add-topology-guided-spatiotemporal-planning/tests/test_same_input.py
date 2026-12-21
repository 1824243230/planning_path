import unittest
from same_input import compare, GROUPS


class SameInput(unittest.TestCase):
    def test_exact_identity_and_missing_evidence(self):
        def frame(model):
            def item(x, time):
                return dict(route=[[0, 0], [2, 0]], accepted=model != 'C1_P2',
                            seed_profile=[[1., 0., 0., 0., 0., 0.], [time, x, 0., 0., .2, 0.]])
            return dict(snapshot=7, observation_stamp=1., stamp=1.05, tracks=[{'id': 8}],
                        candidates=[item(.2, 1.5), item(.4, 1.6), item(.6, 3.)])
        data = {g: [frame(g)] for g in GROUPS}
        spec = dict(walls=[[2., 2., .1, .1]], actors=[], body=[.458, .416], offset=[20, 0])
        record = dict(t0=1., truth=[[1. + i*.1] for i in range(11)])
        data['C2_P2'][0]['candidates'][1]['seed_profile'][1][4] += 1e-12
        result = compare(data, spec, record, 2.)
        self.assertEqual(result['matched'], 2)
        self.assertEqual(result['out_of_window'], 1)
        self.assertEqual(result['safe'], 1)
        self.assertEqual(result['groups']['C1_P2']['false_rejection_rate'], 1.)
        self.assertEqual(result['groups']['C3_P2']['false_rejection_rate'], 0.)
        self.assertIsNone(result['groups']['C3_P2']['miss_rate'])
        data['C2_P2'][0]['tracks'][0]['id'] += 1
        self.assertEqual(compare(data, spec, record, 2.)['matched'], 0)
