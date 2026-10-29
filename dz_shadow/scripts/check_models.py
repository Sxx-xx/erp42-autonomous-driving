#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""check_models.py -- verify dz_shadow/config: t50 = -b0/b1, the five joblib pipelines load, sklearn version.

  python3 scripts/check_models.py [--config-dir dz_shadow/config] [--backend sklearn|numpy|both]
Exit code 0 = all checks passed (this is the same check dz_decider.py performs at start-up).
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))

from dz_shadow.models import T50Model, MLPSet, LEADS, sha256_of  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config-dir', default=os.path.join(HERE, '..', 'config'))
    ap.add_argument('--backend', default='sklearn', choices=['sklearn', 'numpy', 'both'])
    ap.add_argument('--policy', default='strict', choices=['strict', 'warn'])
    a = ap.parse_args()
    cfg = os.path.abspath(a.config_dir)
    ok = True
    print('config dir:', cfg)
    print('python     :', sys.version.split()[0])
    try:
        import sklearn
        print('sklearn    :', sklearn.__version__)
    except Exception as e:
        print('sklearn    : NOT IMPORTABLE (%s)' % e)
    try:
        import numpy
        print('numpy      :', numpy.__version__)
    except Exception as e:
        print('numpy      : NOT IMPORTABLE (%s)' % e)

    t50 = T50Model.load(os.path.join(cfg, 't50_params.yaml'))
    print('t50_params : b0=%.6f b1=%.6f -> t50 = -b0/b1 = %.4f s (yaml t50_s=%s)' % (t50.b0, t50.b1, t50.t50, t50.meta.get('t50_s')))
    if abs(t50.t50 - 2.674) > 0.001:
        print('  !! expected 2.674 s'); ok = False
    print('  P0(d=20, v=6)  d/v=3.33 s -> %.3f' % t50.p_go(20.0, 6.0))
    print('  P0(d=10, v=6)  d/v=1.67 s -> %.3f' % t50.p_go(10.0, 6.0))

    X = [(10.0, 5.0, 0.0), (30.0, 5.0, 0.0), (5.0, 8.0, 1.0), (20.0, 8.0, -2.0)]
    results = {}
    for backend in (['sklearn', 'numpy'] if a.backend == 'both' else [a.backend]):
        try:
            ms = MLPSet.load(cfg, backend=backend, version_policy=a.policy, log=lambda s: print('  ', s))
        except Exception as e:
            print('%s backend: FAILED: %s' % (backend, e)); ok = False
            continue
        print('%s backend: OK (required sklearn %s)' % (backend, ms.info.get('required_sklearn')))
        for f, h in ms.info['files'].items():
            print('  %s  %s' % (h[:16], f))
        for L in LEADS:
            ps = [ms.p_go(L, *x) for x in X]
            results.setdefault(L, {})[backend] = ps
            print('  t=%.1f  P(go) for (d,v,a) in %s = %s' % (L, X, ['%.4f' % p for p in ps]))
    if a.backend == 'both' and all(len(v) == 2 for v in results.values()):
        diff = max(abs(p - q) for L in results for p, q in zip(results[L]['sklearn'], results[L]['numpy']))
        print('max |sklearn - numpy| = %.2e' % diff)
        if diff > 1e-6:
            ok = False
    print('RESULT:', 'OK' if ok else 'FAILED')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
