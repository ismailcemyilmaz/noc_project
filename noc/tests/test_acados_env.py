import os
import shutil
import tempfile
import unittest

import numpy as np

from noc.common import acados_env as E


def _fake_acados(root):
    for lib in E.LIBS:
        p = os.path.join(root, 'lib', lib)
        os.makedirs(os.path.dirname(p), exist_ok=True)
        with open(p, 'wb') as f:
            f.write(b'lib ' + lib.encode())
    for inc in E.INCLUDES:
        os.makedirs(os.path.join(root, 'include', inc), exist_ok=True)
    tera = os.path.join(root, 'bin', 't_renderer')
    os.makedirs(os.path.dirname(tera))
    with open(tera, 'w') as f:
        f.write('#!/bin/sh\n')
    os.chmod(tera, 0o755)


def _imports_ok(name):
    return type('M', (), {'__version__': 'x'})


class TestAcadosEnv(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.src = os.path.join(self.tmp, 'acados')
        _fake_acados(self.src)
        self.env = {'ACADOS_SOURCE_DIR': self.src,
                    'LD_LIBRARY_PATH': os.path.join(self.src, 'lib')}

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def errs(self, env):
        return E.problems(env, import_module=_imports_ok)[0]

    def test_complete_env_ok(self):
        self.assertEqual(self.errs(self.env), [])

    def test_missing_source_dir(self):
        errs = self.errs({'LD_LIBRARY_PATH': ''})
        self.assertTrue(any('ACADOS_SOURCE_DIR is not set' in e for e in errs))

    def test_missing_ld_path(self):
        errs = self.errs(dict(self.env, LD_LIBRARY_PATH='/nonexistent'))
        self.assertTrue(any('LD_LIBRARY_PATH does not contain' in e for e in errs))

    def test_shadowing_identical_copy_ok(self):
        other = os.path.join(self.tmp, 'install', 'lib')
        os.makedirs(other)
        shutil.copy(os.path.join(self.src, 'lib', 'libacados.so'), other)
        env = dict(self.env, LD_LIBRARY_PATH=other + os.pathsep + self.env['LD_LIBRARY_PATH'])
        self.assertEqual(self.errs(env), [])

    def test_shadowing_different_copy_fails(self):
        other = os.path.join(self.tmp, 'install', 'lib')
        os.makedirs(other)
        with open(os.path.join(other, 'libacados.so'), 'wb') as f:
            f.write(b'stale')
        env = dict(self.env, LD_LIBRARY_PATH=other + os.pathsep + self.env['LD_LIBRARY_PATH'])
        self.assertTrue(any('differs from' in e for e in self.errs(env)))

    def test_missing_tera_and_lib(self):
        os.remove(os.path.join(self.src, 'bin', 't_renderer'))
        os.remove(os.path.join(self.src, 'lib', 'libhpipm.so'))
        errs = self.errs(self.env)
        self.assertTrue(any('t_renderer' in e for e in errs))
        self.assertTrue(any('libhpipm.so' in e for e in errs))

    def test_missing_python_module(self):
        def imp(name):
            raise ImportError('nope')
        errs = E.problems(self.env, import_module=imp)[0]
        self.assertEqual(sum('cannot import' in e for e in errs), 2)

    def test_check_raises_listing_all(self):
        with self.assertRaises(E.AcadosEnvError) as cm:
            E.check({})
        self.assertIn('ACADOS_SOURCE_DIR', str(cm.exception))

    def test_genomix_host(self):
        self.assertEqual(E.genomix_host({'GENOMIX_HOST': '172.17.0.2:8080'}), '172.17.0.2:8080')
        for bad in ({}, {'GENOMIX_HOST': '172.17.0.2'}, {'GENOMIX_HOST': ':8080'}):
            with self.assertRaises(E.AcadosEnvError):
                E.genomix_host(bad)


_ENV_ERRS = E.problems()[0]


@unittest.skipIf(_ENV_ERRS, 'acados env not available: ' + '; '.join(_ENV_ERRS))
class TestAcadosQpCheck(unittest.TestCase):
    """Builds and solves the smoke-test QP with HPIPM and qpOASES (~10 s)."""

    @classmethod
    def setUpClass(cls):
        import warnings
        from noc.control import acados_qp_check as C
        cls.C = C
        cls.build = tempfile.mkdtemp()
        with warnings.catch_warnings():
            warnings.simplefilter('ignore')
            cls.r = C.run(build_dir=cls.build)

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.build)

    def test_both_solvers_converge(self):
        for s in self.C.SOLVERS:
            self.assertEqual(self.r['solutions'][s]['status'], 0, s)

    def test_solvers_agree(self):
        c = self.r['comparison']['hpipm_vs_qpoases']
        self.assertLess(c['max_abs_dx'], 1e-8)
        self.assertLess(c['max_abs_du'], 1e-8)

    def test_kkt_certificate(self):
        for s, k in self.r['kkt_certificate'].items():
            self.assertLess(k['max_primal_violation'], 1e-8, s)
            self.assertLess(k['max_stationarity_residual'], 1e-6 * k['max_abs_grad'], s)
            np.testing.assert_allclose(k['condensed_cost'], self.r['solutions'][s]['cost'],
                                       rtol=1e-9)

    def test_constraints_active(self):
        a = self.r['active_constraints_hpipm']
        self.assertGreater(a['x_at_lower'], 0)
        self.assertGreater(a['x_at_upper'], 0)
        self.assertGreater(a['u_at_bound'], 0)


if __name__ == '__main__':
    unittest.main()
