# -*- coding: utf-8 -*-
"""Model loading / inference for the staged decision (no ROS imports).

Stage 1 : P0 = sigmoid(b0 + b1 * d/v)                         (config/t50_params.yaml)
Stage 2+: P_t = MLP_t(d, v, a), t in {0.0, 0.5, 1.0, 1.5, 2.0} (config/mlp_dva_t{t}.joblib)

Backends
  'sklearn' (default) : joblib.load of the exported sklearn Pipelines. Refuses to start when a file is
                        missing or sklearn.__version__ != the version recorded in config/mlp_dva.yaml
                        (policy='strict'); policy='warn' only logs the mismatch.
  'numpy'             : forward pass from config/mlp_dva_weights.json (StandardScaler + MLP weights
                        extracted by scripts/export_mlp_weights.py). Needs only numpy; intended for a
                        field laptop whose Python cannot install the required scikit-learn.
"""
import hashlib
import json
import math
import os
import warnings
from typing import Dict, List, Optional

import numpy as np

LEADS = [0.0, 0.5, 1.0, 1.5, 2.0]
V_MIN_FOR_TT = 0.1  # m/s: below this d/v is treated as +inf (vehicle (almost) stopped)


def lead_key(lead: float) -> str:
    return '%.1f' % lead


def mlp_filename(lead: float) -> str:
    return 'mlp_dva_t%s.joblib' % lead_key(lead)


def sha256_of(path: str) -> str:
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def sigmoid(z: float) -> float:
    if z >= 0:
        return 1.0 / (1.0 + math.exp(-z))
    ez = math.exp(z)
    return ez / (1.0 + ez)


class T50Model(object):
    """Univariate logistic regression on d/v at yellow onset."""

    def __init__(self, b0: float, b1: float, t50_s: Optional[float] = None, meta: Optional[dict] = None):
        self.b0 = float(b0)
        self.b1 = float(b1)
        self.t50 = -self.b0 / self.b1
        if t50_s is not None and abs(self.t50 - float(t50_s)) > 1e-6:
            raise ValueError('t50_params.yaml inconsistent: -b0/b1 = %.6f but t50_s = %.6f' % (self.t50, t50_s))
        self.meta = meta or {}

    @classmethod
    def load(cls, path: str) -> 'T50Model':
        import yaml
        if not os.path.isfile(path):
            raise FileNotFoundError(path)
        with open(path, 'r') as f:
            p = yaml.safe_load(f)
        for k in ('b0', 'b1'):
            if k not in p:
                raise KeyError('%s missing in %s' % (k, path))
        return cls(p['b0'], p['b1'], p.get('t50_s'), meta=p)

    @staticmethod
    def tt(d: float, v: float) -> float:
        """d/v in seconds. d <= 0 -> 0 (already across). v below V_MIN_FOR_TT -> +inf."""
        if d <= 0.0:
            return 0.0
        if v is None or not (v > V_MIN_FOR_TT):
            return float('inf')
        return d / v

    def p_go(self, d: float, v: float) -> float:
        tt = self.tt(d, v)
        if math.isinf(tt):
            return 0.0
        return sigmoid(self.b0 + self.b1 * tt)


class _NumpyMLP(object):
    def __init__(self, w: dict):
        self.mean = np.asarray(w['scaler_mean'], dtype=float)
        self.scale = np.asarray(w['scaler_scale'], dtype=float)
        self.coefs = [np.asarray(c, dtype=float) for c in w['coefs']]
        self.intercepts = [np.asarray(b, dtype=float) for b in w['intercepts']]
        self.activation = w.get('activation', 'relu')
        self.out_activation = w.get('out_activation', 'logistic')
        if self.activation != 'relu' or self.out_activation != 'logistic':
            raise ValueError('unsupported activation %s / %s' % (self.activation, self.out_activation))

    def predict_proba(self, X):
        h = (np.asarray(X, dtype=float) - self.mean) / self.scale
        for i, (W, b) in enumerate(zip(self.coefs, self.intercepts)):
            h = h @ W + b
            if i < len(self.coefs) - 1:
                h = np.maximum(h, 0.0)
        p1 = 1.0 / (1.0 + np.exp(-h[:, 0]))
        return np.stack([1.0 - p1, p1], axis=1)


class MLPSet(object):
    """The five per-lead MLP(d, v, a) models."""

    def __init__(self, models: Dict[str, object], info: dict):
        self.models = models
        self.info = info

    @classmethod
    def load(cls, config_dir: str, backend: str = 'sklearn', version_policy: str = 'strict',
             required_sklearn: Optional[str] = None, leads: List[float] = LEADS, log=None) -> 'MLPSet':
        log = log or (lambda s: None)
        info = {'backend': backend, 'files': {}}
        meta_path = os.path.join(config_dir, 'mlp_dva.yaml')
        meta = {}
        if os.path.isfile(meta_path):
            import yaml
            with open(meta_path, 'r') as f:
                meta = yaml.safe_load(f) or {}
        if required_sklearn in (None, ''):
            required_sklearn = str(meta.get('sklearn', '')) or None
        info['required_sklearn'] = required_sklearn
        models = {}
        if backend == 'sklearn':
            import sklearn
            import joblib
            info['sklearn'] = sklearn.__version__
            if required_sklearn and sklearn.__version__ != required_sklearn:
                msg = ('scikit-learn %s installed but the models were exported with %s (config/mlp_dva.yaml)'
                       % (sklearn.__version__, required_sklearn))
                if version_policy == 'strict':
                    raise RuntimeError(msg + ' -- refusing to start (set ~sklearn_version_policy:=warn to override, '
                                       'or ~model_backend:=numpy)')
                log('WARNING: ' + msg)
            for lead in leads:
                path = os.path.join(config_dir, mlp_filename(lead))
                if not os.path.isfile(path):
                    raise FileNotFoundError(path)
                with warnings.catch_warnings(record=True) as w:
                    warnings.simplefilter('always')
                    m = joblib.load(path)
                for x in w:
                    log('WARNING: %s: %s' % (os.path.basename(path), str(x.message).splitlines()[0]))
                cls._check_pipeline(m, path)
                models[lead_key(lead)] = m
                info['files'][os.path.basename(path)] = sha256_of(path)
        elif backend == 'numpy':
            path = os.path.join(config_dir, 'mlp_dva_weights.json')
            if not os.path.isfile(path):
                raise FileNotFoundError(path + ' (run scripts/export_mlp_weights.py in an environment with the '
                                        'required scikit-learn)')
            with open(path, 'r') as f:
                w = json.load(f)
            info['files'][os.path.basename(path)] = sha256_of(path)
            info['weights_exported_with_sklearn'] = w.get('sklearn')
            for lead in leads:
                k = lead_key(lead)
                if k not in w['models']:
                    raise KeyError('lead %s missing in %s' % (k, path))
                models[k] = _NumpyMLP(w['models'][k])
        else:
            raise ValueError('unknown model backend %r' % backend)
        return cls(models, info)

    @staticmethod
    def _check_pipeline(m, path):
        steps = getattr(m, 'steps', None)
        if not steps:
            raise TypeError('%s is not a sklearn Pipeline' % path)
        names = [type(s).__name__ for _, s in steps]
        if names != ['StandardScaler', 'MLPClassifier']:
            raise TypeError('%s: unexpected pipeline %s' % (path, names))
        if int(getattr(m, 'n_features_in_', 3)) != 3:
            raise ValueError('%s: expects %s features, not [d, v, a]' % (path, m.n_features_in_))
        classes = list(getattr(steps[-1][1], 'classes_', [0, 1]))
        if classes != [0, 1]:
            raise ValueError('%s: classes %s (expected [0, 1], predict_proba[:, 1] = P(go))' % (path, classes))

    def p_go(self, lead: float, d: float, v: float, a: float) -> float:
        m = self.models[lead_key(lead)]
        X = np.array([[float(d), float(v), float(a)]], dtype=float)
        return float(m.predict_proba(X)[0, 1])
