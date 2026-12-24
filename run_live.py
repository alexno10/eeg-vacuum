"""Closed loop: EEG -> decoder -> safety gate -> robot.

  # no hardware at all (random synthetic EEG -> mostly STOP, shows the safety behaviour)
  python run_live.py --board synthetic --model model.joblib --robot sim
  # OpenBCI + simulator
  python run_live.py --board cyton --port COM3 --model model.joblib --robot sim --mode goto
  # OpenBCI + your own vacuum board (ESP32 over USB-serial)
  python run_live.py --board cyton --port COM3 --model model.joblib --robot serial --robot-port COM5
  # OpenBCI + Roomba Open Interface
  python run_live.py --board cyton --port COM3 --model model.joblib --robot roomba --robot-port COM6

Terminal e-stop: type  s  + Enter  (r + Enter resets).  In the simulator: SPACE.
ALWAYS keep a PHYSICAL stop within reach; this software is not a safety system.
"""
import argparse
import signal
import time

import config
from controller import ControlLoop, EStop
from decoder import MIDecoder, preprocess
from robot import Cmd, RoombaOIRobot, SerialASCIIRobot, SimRobot
from streams import BrainFlowStream
from view import SimView


MAX_DATA_AGE_S = 1.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--board", default="synthetic")
    ap.add_argument("--port", default="")
    ap.add_argument("--model", default="model.joblib")
    ap.add_argument("--robot", choices=["sim", "serial", "roomba"], default="sim")
    ap.add_argument("--robot-port", default="")
    ap.add_argument("--robot-baud", type=int, default=115200,
                    help="Roomba: 115200 (600+ series / Create 2) or 57600 (older 500 series)")
    ap.add_argument("--mode", choices=["drive", "goto"], default="drive")
    ap.add_argument("--no-gui", action="store_true")
    a = ap.parse_args()

    dec, meta = MIDecoder.load(a.model)
    stream = BrainFlowStream(a.board, a.port)
    if stream.fs != meta["fs"]:
        raise SystemExit(f"sampling rate {stream.fs} != model {meta['fs']}: re-calibrate")
    robot = {"sim": SimRobot,
             "serial": lambda: SerialASCIIRobot(a.robot_port),
             "roomba": lambda: RoombaOIRobot(a.robot_port, a.robot_baud)}[a.robot]()
    estop = EStop(); estop.listen_stdin()
    loop = ControlLoop(robot, config.MAP_OWN, mode=a.mode, estop=estop)
    view = SimView(robot, estop, enabled=(a.robot == "sim" and not a.no_gui))

    def _term(*_):                      # `kill` / closing the terminal must also stop the robot
        raise KeyboardInterrupt
    for name in ("SIGTERM", "SIGBREAK"):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), _term)

    n = int(config.WINDOW_S * stream.fs)
    last = None
    stream.start()
    try:
        time.sleep(config.WINDOW_S + 0.5)
        t_next = time.time()
        while True:
            t_next += config.STEP_S
            w, age = stream.window_and_age(n)
            if w.shape[1] < n or age > MAX_DATA_AGE_S:      # stalled / disconnected headset
                robot.send(Cmd.STOP)
                if last != Cmd.STOP:
                    print("EEG data stale or missing -> STOP")
                    last = Cmd.STOP
                time.sleep(config.STEP_S)
                t_next = time.time()
                continue
            cmd = loop.step(dec.proba(preprocess(w, stream.fs)))
            if cmd != last:
                print(f"{time.strftime('%H:%M:%S')}  -> {cmd.value}")
                last = cmd
            view.update(f"{cmd.value:9s} {loop.state}")
            time.sleep(max(0.0, t_next - time.time()))
    except KeyboardInterrupt:
        pass
    finally:
        robot.send(Cmd.STOP)
        robot.close()
        stream.stop()


if __name__ == "__main__":
    main()
