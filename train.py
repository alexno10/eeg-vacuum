"""Train + honestly evaluate a decoder from calibrate.py recordings.

  python train.py data/calib_*.npz --out model.joblib
Cross-validation keeps every trial entirely in train OR test (no leakage).
"""
import argparse
import glob

import numpy as np
from sklearn.metrics import accuracy_score, cohen_kappa_score, confusion_matrix

import config
from decoder import MIDecoder, make_windows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--out", default="model.joblib")
    a = ap.parse_args()

    files = [f for p in a.files for f in glob.glob(p)]
    Xs, ys, fs = [], [], None
    for f in files:
        d = np.load(f, allow_pickle=True)
        Xs.append(d["X"]); ys.append(d["y"]); fs = int(d["fs"])
    X, y = np.concatenate(Xs), np.concatenate(ys)
    W, wy, g = make_windows(X, y, fs, prefiltered=False)
    dec = MIDecoder()
    pred = dec.cv_predict(W, wy, g)
    classes = sorted(set(wy))
    acc = accuracy_score(wy, pred)
    print(f"{len(X)} trials, {len(W)} windows, classes={classes}")
    print(f"CV accuracy {acc:.1%}  (chance {1/len(classes):.0%})  kappa {cohen_kappa_score(wy, pred):.2f}")
    print("confusion (rows=true):\n", confusion_matrix(wy, pred, labels=classes))
    if acc < 0.6:
        print("\n!! Accuracy is low. Do NOT connect a real robot. Re-check electrode contact, "
              "record more trials, or use fewer classes.")
    dec.fit(W, wy)
    dec.save(a.out, {"fs": fs, "classes": classes, "cv_acc": float(acc)})
    print("model ->", a.out)


if __name__ == "__main__":
    main()
