#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""export_mlp_weights.py -- extract StandardScaler + MLPClassifier weights from the five joblib pipelines into
config/mlp_dva_weights.json so dz_decider.py can run with ~model_backend:=numpy (no scikit-learn needed, e.g. on a
ROS Noetic / Python 3.8 laptop that cannot install the required scikit-learn version).

Run this in an environment with the REQUIRED scikit-learn version (config/mlp_dva.yaml), e.g. the paper repo .venv:
  ../dilemma-zone-prediction/.venv/bin/python scripts/export_mlp_weights.py
It verifies that the numpy forward pass reproduces predict_proba on a (d, v, a) grid (max abs diff < 1e-9).
"""
import datetime
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
from dz_shadow.models import LEADS, lead_key, mlp_filename, sha256_of, _NumpyMLP  # noqa: E402


def main():
    import joblib
    import sklearn
    cfg = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, '..', 'config'))
    out = {'sklearn': sklearn.__version__, 'python': sys.version.split()[0],
           'exported': datetime.datetime.now().isoformat(timespec='seconds'), 'input_columns': ['d', 'v', 'a'],
           'output': 'P(go)', 'models': {}}
    grid = np.array([[d, v, a] for d in np.linspace(-5, 80, 18) for v in np.linspace(0, 20, 11) for a in np.linspace(-6, 3, 10)])
    worst = 0.0
    for L in LEADS:
        path = os.path.join(cfg, mlp_filename(L))
        pipe = joblib.load(path)
        sc, mlp = pipe.steps[0][1], pipe.steps[-1][1]
        w = {'file': os.path.basename(path), 'sha256': sha256_of(path),
             'scaler_mean': sc.mean_.tolist(), 'scaler_scale': sc.scale_.tolist(),
             'coefs': [c.tolist() for c in mlp.coefs_], 'intercepts': [b.tolist() for b in mlp.intercepts_],
             'activation': mlp.activation, 'out_activation': mlp.out_activation_,
             'hidden_layer_sizes': list(mlp.hidden_layer_sizes)}
        p_ref = pipe.predict_proba(grid)[:, 1]
        p_np = _NumpyMLP(w).predict_proba(grid)[:, 1]
        diff = float(np.max(np.abs(p_ref - p_np)))
        worst = max(worst, diff)
        print('%s: layers %s, max |sklearn - numpy| = %.2e' % (w['file'], [c.shape for c in mlp.coefs_], diff))
        out['models'][lead_key(L)] = w
    if worst > 1e-9:
        print('MISMATCH too large'); return 1
    dst = os.path.join(cfg, 'mlp_dva_weights.json')
    with open(dst, 'w') as f:
        json.dump(out, f)
    print('wrote', dst, '(%d bytes)' % os.path.getsize(dst))
    return 0


if __name__ == '__main__':
    sys.exit(main())
