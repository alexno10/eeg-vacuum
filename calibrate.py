"""Record your own labelled motor-imagery trials (cue-based).

  python calibrate.py --board synthetic                       # test run, no hardware
  python calibrate.py --board cyton --port COM3 --trials 40   # OpenBCI Cyton dongle port

Per trial: 'ready' 2 s -> cue + imagery 4 s -> rest 2-3 s.
Imagine the KINAESTHETIC feeling of the movement (squeezing a ball / pressing a pedal),
do not move, keep jaw and eyes relaxed.  ~40 trials/class = ~25 minutes.
"""
import argparse
import random
import time
from datetime import datetime
from pathlib import Path

import numpy as np

import config
from streams import BrainFlowStream

CLASSES = ["left_hand", "right_hand", "feet", "rest"]
TEXT = {"left_hand": "<<< LEFT HAND", "right_hand": "RIGHT HAND >>>",
        "feet": "BOTH FEET  vvv", "rest": "REST  (relax, think of nothing)"}
IMAGERY_S, EPOCH = 4.0, (0.5, 4.0)       # epoch kept = 0.5 s .. 4.0 s after the cue


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--board", default="synthetic")
    ap.add_argument("--port", default="")
    ap.add_argument("--trials", type=int, default=30, help="trials per class")
    ap.add_argument("--out", default="data")
    a = ap.parse_args()

    s = BrainFlowStream(a.board, a.port)
    order = [c for c in CLASSES for _ in range(a.trials)]
    random.shuffle(order)
    s.start()
    try:
        time.sleep(2)
        print(f"fs={s.fs} Hz, {len(s.eeg)} channels {config.CHANNEL_NAMES[:len(s.eeg)]}")
        for i, cls in enumerate(order, 1):
            print(f"\n[{i}/{len(order)}] get ready..."); time.sleep(2)
            print("\a" + ">>> " + TEXT[cls]); s.marker(CLASSES.index(cls) + 1)
            time.sleep(IMAGERY_S)
            print("   relax"); time.sleep(random.uniform(2, 3))
        data = s.pop_all()
    finally:
        s.stop()

    marks = np.flatnonzero(data[s.marker_ch] > 0)
    a0, a1 = int(EPOCH[0] * s.fs), int(EPOCH[1] * s.fs)
    X, y = [], []
    for m in marks:
        if m + a1 <= data.shape[1]:
            X.append(data[s.eeg, m + a0:m + a1])
            y.append(CLASSES[int(data[s.marker_ch, m]) - 1])
    Path(a.out).mkdir(exist_ok=True)
    f = Path(a.out) / f"calib_{datetime.now():%Y%m%d_%H%M%S}.npz"
    np.savez(f, X=np.asarray(X), y=np.asarray(y), fs=s.fs, channels=config.CHANNEL_NAMES[:len(s.eeg)])
    print(f"saved {len(X)} trials -> {f}")


if __name__ == "__main__":
    main()
