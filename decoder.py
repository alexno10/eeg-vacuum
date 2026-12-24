"""Pre-processing + motor-imagery classifier (Riemannian tangent space + LR)."""
import joblib
import numpy as np
from pyriemann.estimation import Covariances
from pyriemann.tangentspace import TangentSpace
from scipy.signal import butter, sosfiltfilt
from sklearn.linear_model import LogisticRegression
from sklearn.model_selection import GroupKFold, cross_val_predict
from sklearn.pipeline import make_pipeline

import config


def preprocess(window, fs, band=config.BAND):
    """window: (n_channels, n_samples) in microvolts. Band-pass + common average ref."""
    sos = butter(4, band, btype="bandpass", fs=fs, output="sos")
    x = sosfiltfilt(sos, window - window.mean(axis=1, keepdims=True), axis=1)
    return x - x.mean(axis=0, keepdims=True)


def make_windows(epochs, labels, fs, win_s=config.WINDOW_S, step_s=0.5,
                 prefiltered=False, tmin_s=0.0):
    """Cut sliding windows from every trial. Returns X, y, trial_id (for grouped CV)."""
    n, step = int(win_s * fs), int(step_s * fs)
    X, y, g = [], [], []
    for t, (ep, lab) in enumerate(zip(epochs, labels)):
        for s in range(int(tmin_s * fs), ep.shape[1] - n + 1, step):
            w = ep[:, s:s + n]
            X.append(w if prefiltered else preprocess(w, fs))
            y.append(lab)
            g.append(t)
    return np.asarray(X), np.asarray(y), np.asarray(g)


class MIDecoder:
    def __init__(self, C=1.0):
        self.pipe = make_pipeline(
            Covariances(estimator="oas"),
            TangentSpace(metric="riemann"),
            LogisticRegression(C=C, max_iter=3000),
        )

    @property
    def classes(self):
        return list(self.pipe.classes_)

    def fit(self, X, y):
        self.pipe.fit(X, y)
        return self

    def proba(self, window):
        """window: already pre-processed (n_ch, n_samples) -> {class: probability}"""
        p = self.pipe.predict_proba(window[None])[0]
        return dict(zip(self.classes, p))

    def cv_predict(self, X, y, groups, n_splits=5):
        """Cross-validated predictions; whole trials are kept together (no leakage)."""
        k = min(n_splits, len(np.unique(groups)))
        return cross_val_predict(self.pipe, X, y, groups=groups, cv=GroupKFold(k))

    def save(self, path, meta):
        joblib.dump({"pipe": self.pipe, "meta": meta}, path)

    @classmethod
    def load(cls, path):
        d = joblib.load(path)
        obj = cls()
        obj.pipe = d["pipe"]
        return obj, d["meta"]
