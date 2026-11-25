"""noc/control/k_policy.py and noc/control/impedance_loop.py."""

import unittest

import numpy as np

from noc.common.ref_shaping import shaped_reference
from noc.control.impedance_loop import ImpedanceLoop, ManeuverHold, ReferencePublisher
from noc.control.k_policy import ConstantK
from noc.tests.fake_genomix import make_module, FakeWorld

G06A = {'Kpxy': 5.0, 'Kpz': 25.0, 'Kvxy': 7.0, 'Kvz': 18.0, 'Kixy': 0.0, 'Kiz': 1.0}
KBP, KBV = np.array([5.0, 5.0, 25.0]), np.array([7.0, 7.0, 18.0])


class TestConstantK(unittest.TestCase):
    def test_kbar_from_gains(self):
        k = ConstantK.from_uavpos_gains(G06A)
        K, Kv = k.update(0.0, {})
        np.testing.assert_array_equal(K, KBP)
        np.testing.assert_array_equal(Kv, KBV)
        K[0] = 99.0                                   # callers cannot mutate the policy
        self.assertEqual(k.update(1.0, {})[0][0], 5.0)

    def test_identity_shaping(self):
        """K = Kbar: p_r = p_d and v_r = v_d for any state (ref_shaping with Kbar^-1 Kbar = I)."""
        k = ConstantK.from_uavpos_gains(G06A)
        rng = np.random.default_rng(0)
        for _ in range(200):
            p, v, p_d, v_d, a_d = (rng.normal(0, 2, 3) for _ in range(5))
            K, Kv = k.update(0.0, {})
            p_r, v_r, a_r = shaped_reference(p, v, p_d, v_d, a_d, K, Kv, KBP, KBV)
            np.testing.assert_allclose(p_r, p_d, atol=1e-12)
            np.testing.assert_allclose(v_r, v_d, atol=1e-12)
            np.testing.assert_array_equal(a_r, a_d)

    def test_rejects_bad_gain(self):
        with self.assertRaises(ValueError):
            ConstantK([1, 2], [1, 2, 3])


class _Man:
    """maneuver.desired reader stand-in."""

    def __init__(self):
        self.pos = None
        self.ts = 0.0

    def read(self, _):
        self.ts += 0.005
        valid = self.pos is not None
        p = self.pos if valid else [np.nan] * 3
        return (dict(ts=self.ts, pos=np.array(p, float), att=np.full(4, np.nan), vel=np.array([0.1, 0, 0]),
                     acc=np.array([0.2, 0, 0])),
                dict(ts=True, pos=valid, att=False, vel=valid, acc=valid))


class TestManeuverHold(unittest.TestCase):
    def test_hold_follow_hold(self):
        mm = _Man()
        h = ManeuverHold(None, [0, 0, 0.2], reader=mm.read)
        r = h.update()
        self.assertFalse(r['live'])
        np.testing.assert_array_equal(r['p_d'], [0, 0, 0.2])
        np.testing.assert_array_equal(r['v_d'], [0, 0, 0])
        mm.pos = [0.0, 0.0, 0.6]
        r = h.update()
        self.assertTrue(r['live'])
        np.testing.assert_array_equal(r['p_d'], [0, 0, 0.6])
        np.testing.assert_array_equal(r['v_d'], [0.1, 0, 0])
        mm.pos = None                                   # maneuver idle again: hold the last position
        r = h.update()
        self.assertFalse(r['live'])
        np.testing.assert_array_equal(r['p_d'], [0, 0, 0.6])
        np.testing.assert_array_equal(r['a_d'], [0, 0, 0])

    def test_freeze(self):
        mm = _Man()
        h = ManeuverHold(None, [1, 2, 3], reader=mm.read)
        h.freeze(True)
        mm.pos = [5, 5, 5]
        r = h.update()
        self.assertFalse(r['live'])
        np.testing.assert_array_equal(r['p_d'], [1, 2, 3])
        self.assertTrue(h.last_sample[1]['pos'])        # the maneuver sample is still recorded


class TestLoop(unittest.TestCase):
    def setUp(self):
        self.m = make_module(FakeWorld())
        self.w = ReferencePublisher(self.m.uavpos)
        self.w.open()
        self.nom = ManeuverHold(self.m.maneuver, [0, 0, 0.21])
        self.loop = ImpedanceLoop(self.m.pom, self.nom, ConstantK(KBP, KBV), KBP, KBV, self.w)

    def test_step_writes_identity_and_logs(self):
        r1 = self.loop.step(0.0)
        r2 = self.loop.step(0.02)
        self.assertIsNone(r2['error'])
        self.assertTrue(r2['written'])
        np.testing.assert_allclose(r2['p_r'], r2['p_d'], atol=1e-12)
        np.testing.assert_array_equal(r2['K'], KBP)
        np.testing.assert_array_equal(r2['K_v'], KBV)
        self.assertIsNone(r1['period_s'])
        self.assertGreaterEqual(r2['period_s'], 0.0)
        self.assertGreaterEqual(r2['write_s'], 0.0)
        self.assertEqual(self.m.world.pub_writes, 2)
        np.testing.assert_allclose(self.w.last[0], r2['p_r'])

    def test_write_error_returned(self):
        self.m.world.write_raise = RuntimeError('port closed')
        r = self.loop.step(0.0)
        self.assertIn('write: RuntimeError', r['error'])
        self.assertFalse(r['written'])

    def test_pom_invalid_no_write(self):
        def bad(port):
            raise RuntimeError('pom down')
        self.m.pom.frame = bad
        r = self.loop.step(0.0)
        self.assertIn('pom read', r['error'])
        self.assertEqual(self.m.world.pub_writes, 0)


if __name__ == '__main__':
    unittest.main()
