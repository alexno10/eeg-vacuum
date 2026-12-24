"""No hardware: replay real EEG of the public BCI Competition IV-2a data set.

  python demo_offline.py --subject 1 --mode drive
  python demo_offline.py --subject 3 --mode goto

Trains on session 1 (calibration day) and replays session 2 (another day) window by
window, exactly as a live headset would deliver it.  Needs: pip install moabb
(first run downloads ~ 40 MB per subject).  2a has 4 classes: left_hand, right_hand,
feet, tongue (22 channels, 250 Hz).
"""
import argparse
import random

import numpy as np
from moabb.datasets import BNCI2014_001
from moabb.paradigms import MotorImagery

import config
from controller import ControlLoop, EStop
from decoder import MIDecoder, make_windows
from robot import SimRobot
from view import SimView

FS = 250


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--subject", type=int, default=1)
    ap.add_argument("--mode", choices=["drive", "goto"], default="drive")
    ap.add_argument("--no-gui", action="store_true")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    random.seed(a.seed)

    X, y, meta = MotorImagery(n_classes=4, fmin=8, fmax=32).get_data(
        dataset=BNCI2014_001(), subjects=[a.subject])
    sess = sorted(meta.session.unique())
    tr, te = (meta.session == sess[0]).to_numpy(), (meta.session == sess[1]).to_numpy()
    Xtr, ytr, Xte, yte = X[tr], np.asarray(y)[tr], X[te], np.asarray(y)[te]

    W, wy, _ = make_windows(Xtr, ytr, FS, prefiltered=True)
    dec = MIDecoder().fit(W, wy)
    Wt, wty, _ = make_windows(Xte, yte, FS, step_s=config.STEP_S, prefiltered=True)
    probs = [dec.proba(w) for w in Wt]
    acc = np.mean([max(p, key=p.get) == t for p, t in zip(probs, wty)])
    print(f"subject {a.subject}: window accuracy on the other day = {acc:.1%} (chance 25%)")

    robot, estop = SimRobot(), EStop()
    loop = ControlLoop(robot, config.MAP_BNCI2014_001, mode=a.mode, estop=estop)
    view = SimView(robot, estop, enabled=not a.no_gui)

    # imagined "script" for the user
    script = (["feet"] * 3 + ["right_hand"] + ["feet"] * 3 + ["left_hand"] + ["feet"] * 2
              if a.mode == "drive" else
              ["right_hand"] * 2 + ["feet"] * 3)       # menu: next room x2, then confirm
    for intent in script:
        idx = random.choice(np.flatnonzero(yte == intent))
        ep = Xte[idx]
        n = int(config.WINDOW_S * FS)
        print(f"\nuser imagines: {intent}")
        for s in range(0, ep.shape[1] - n + 1, int(config.STEP_S * FS)):
            p = dec.proba(ep[:, s:s + n])
            cmd = loop.step(p)
            top = max(p, key=p.get)
            print(f"  decoded {top:10s} p={p[top]:.2f} -> {cmd.value}")
            view.update(f"{cmd.value:9s} {loop.state}")
    if a.mode == "goto":
        for _ in range(400):                       # let the navigator finish the trip
            loop.step({"left_hand": .25, "right_hand": .25, "feet": .25, "tongue": .25})
            view.update(f"{loop.state}")
            if loop.state == "MENU":
                break
    print("\nfinal pose (x, y, theta):", tuple(round(v, 2) for v in robot.pose))
    if view.enabled:
        input("press Enter to close")


if __name__ == "__main__":
    main()
