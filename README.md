# eeg-vacuum

Research prototype: control a (simulated or real) robot vacuum with EEG **motor imagery**,
and pick a destination room by imagery + autonomous path planning.

> **Status: prototype.** Tested only on synthetic EEG, a simulator, a fake serial port and
> BrainFlow's synthetic board. **Not** tested with a real headset, a real robot, or the
> optional ESP32 firmware. Reported accuracy on synthetic data means nothing for real EEG.

> **Safety.** This is not a medical device or a safety system. EEG decoding is slow and
> imperfect. Always keep a physical power cut-off within reach and never rely on the
> software e-stop. Do not use it near stairs, children or pets without hardware cliff/bump protection.

## What it does
```
EEG (BrainFlow) -> band-pass 8-30 Hz -> Riemannian tangent-space + logistic regression
   -> safety gate (confidence, N agreeing votes, max move time) -> robot back-end
```
| class | default command |
|---|---|
| left hand | LEFT |
| right hand | RIGHT |
| both feet | FORWARD |
| rest | STOP |

Separate left-foot / right-foot imagery is intentionally **not** used: the two foot areas lie
next to each other in the longitudinal fissure and cannot be separated reliably from scalp EEG.

Back-ends: `sim` (2-D house simulator), `serial` (ASCII letters to your own ESP32/Arduino board),
`roomba` (iRobot Open Interface through a 5 V TTL adapter). `--mode goto` lets the user choose a room
(left/right hand = previous/next, feet held = confirm); A* planning drives there (needs a robot pose,
so simulator or SLAM robot).

![simulated trip dock -> kitchen](docs/sim_goto.png)

## Quick start
```bash
python -m venv .venv && source .venv/bin/activate     # Windows: .venv\Scripts\activate
pip install -r requirements.txt
python selftest.py                                     # no hardware, no internet

python demo_offline.py --subject 1 --mode drive        # public BCI Competition IV-2a replay
python calibrate.py --board cyton --port COM3 --trials 40
python train.py data/calib_*.npz --out model.joblib    # read the cross-validated accuracy!
python run_live.py --board cyton --port COM3 --model model.joblib --robot sim
```
Electrode names for your board are set in `config.py` (`CHANNEL_NAMES`); C3, Cz and C4 must be covered.

## Known limitations
- **Not validated on real EEG or hardware.** `demo_offline.py` (public data) and the live loop with a real
  headset still need to be run and their accuracy reported here (table below is empty on purpose).
- `train.py` reports **within-session** cross-validation only; accuracy on another day will be lower.
- No EOG/EMG artifact rejection; eye blinks and jaw/neck tension can look like commands.
- With 4 classes and a 2 s window, the safety gate (`P_MIN`, `MARGIN`, `N_CONFIRM` in `config.py`) will
  often say STOP. That is intended; loosen it only after measuring false-command rates.
- The Roomba Open Interface details (baud, byte order, Safe-mode behaviour) must be checked against the
  spec of your model. The robot stops if it does not answer or a bumper/wheel-drop is reported.
- `--mode goto` needs a robot pose (simulator or SLAM robot).

| setup | subjects | accuracy (window level) | chance |
|---|---|---|---|
| BCI IV-2a, train day 1 -> test day 2 | _todo_ | _todo_ | 25% |
| own headset, 4 classes, CV | _todo_ | _todo_ | 25% |

## Privacy
EEG recordings and trained models are personal biometric data. `.gitignore` excludes
`data/`, `*.npz` and `*.joblib` - keep it that way.

## Data
`demo_offline.py` downloads BCI Competition IV dataset 2a through [MOABB](https://moabb.neurotechx.com);
the data are not redistributed here. Please cite the dataset and MOABB if you publish results.

## License
MIT (see `LICENSE`; replace the copyright holder).
