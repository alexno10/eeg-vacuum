"""Safety gate, e-stop, room menu and the closed control loop."""
import sys
import threading
from collections import deque

import config
from house_map import ROOM_LETTERS, Navigator
from robot import Cmd


class EStop:
    """Software latch. NOT a substitute for a physical stop switch."""

    def __init__(self):
        self._ev = threading.Event()

    def trigger(self):
        self._ev.set()

    def reset(self):
        self._ev.clear()

    def is_set(self):
        return self._ev.is_set()

    def listen_stdin(self):
        """Type 's'+Enter = emergency stop, 'r'+Enter = reset."""
        def loop():
            for line in sys.stdin:
                if line.strip().lower() == "s":
                    self.trigger(); print("!! E-STOP latched (type r to reset)")
                elif line.strip().lower() == "r":
                    self.reset(); print("e-stop reset")
        threading.Thread(target=loop, daemon=True).start()


class CommandGate:
    """Turns noisy per-window probabilities into conservative commands.

    STOP unless (a) the model is confident, (b) N_CONFIRM decisions in a row agree,
    (c) the movement has not been going on for more than MAX_MOVE_S.
    """

    def __init__(self, mapping, p_min=config.P_MIN, margin=config.MARGIN,
                 n_confirm=config.N_CONFIRM, max_move_s=config.MAX_MOVE_S, step_s=config.STEP_S):
        self.mapping, self.p_min, self.margin = mapping, p_min, margin
        self.votes = deque(maxlen=n_confirm)
        self.max_move_s, self.step_s = max_move_s, step_s
        self.moving_s, self.locked = 0.0, False

    def update(self, proba):
        ranked = sorted(proba.items(), key=lambda kv: kv[1], reverse=True)
        (c1, p1), (_, p2) = ranked[0], ranked[1]
        vote = Cmd.STOP
        if p1 >= self.p_min and (p1 - p2) >= self.margin:
            vote = Cmd(self.mapping.get(c1, "STOP"))
        self.votes.append(vote)
        agreed = len(self.votes) == self.votes.maxlen and all(v == vote for v in self.votes)
        cmd = vote if agreed else Cmd.STOP
        if self.locked:                      # too long in motion: wait for a STOP vote
            if vote == Cmd.STOP:
                self.locked, self.moving_s = False, 0.0
            return Cmd.STOP
        if cmd == Cmd.STOP:
            self.moving_s = 0.0
        else:
            self.moving_s += self.step_s
            if self.moving_s > self.max_move_s:
                self.locked = True
                return Cmd.STOP
        return cmd


class RoomMenu:
    """Choose a destination with imagery: LEFT/RIGHT = previous/next room,
    FORWARD held for `confirm_votes` steps = confirm."""

    def __init__(self, rooms=None, confirm_votes=6, cooldown_s=1.5, step_s=config.STEP_S):
        self.rooms = list(rooms or ROOM_LETTERS)
        self.i, self.hold, self.cool = 0, 0, 0
        self.confirm_votes, self.cool_steps = confirm_votes, int(cooldown_s / step_s)

    @property
    def selected(self):
        return self.rooms[self.i]

    def update(self, cmd):
        self.cool = max(0, self.cool - 1)
        self.hold = self.hold + 1 if cmd == Cmd.FORWARD else 0
        if self.hold >= self.confirm_votes:
            self.hold = 0
            return self.selected
        if cmd in (Cmd.LEFT, Cmd.RIGHT) and self.cool == 0:
            self.i = (self.i + (1 if cmd == Cmd.RIGHT else -1)) % len(self.rooms)
            self.cool = self.cool_steps
        return None


class ControlLoop:
    """One call to step() = one decision. Same code for sim, replay and live."""

    def __init__(self, robot, mapping, mode="drive", estop=None, step_s=config.STEP_S, log=print):
        self.robot, self.mode, self.step_s, self.log = robot, mode, step_s, log
        self.estop = estop or EStop()
        self.gate = CommandGate(mapping, step_s=step_s)
        self.state, self.goal = "DRIVE", None
        if mode == "goto":
            if not hasattr(robot, "pose"):
                raise SystemExit("goto mode needs a robot that reports its pose (simulator, or a "
                                 "robot with SLAM). A bare Roomba has no idea where it is.")
            self.menu, self.nav, self.state = RoomMenu(step_s=step_s), Navigator(), "MENU"

    def step(self, proba):
        if self.estop.is_set():
            gated = Cmd.STOP
            if self.mode == "goto":
                self.state, self.goal = "MENU", None
        else:
            gated = self.gate.update(proba)
        cmd = gated
        if self.mode == "goto" and not self.estop.is_set():
            if self.state == "MENU":
                cmd = Cmd.STOP
                before = self.menu.selected
                chosen = self.menu.update(gated)
                if self.menu.selected != before:
                    self.log(f"menu -> {self.menu.selected}")
                if chosen and self.nav.plan(self.robot.pose[:2], chosen):
                    self.state, self.goal = "NAV", chosen
                    self.log(f"going to: {chosen}")
            else:
                name = self.nav.command(self.robot.pose)
                if name is None:
                    self.log(f"arrived: {self.goal}")
                    self.state, self.goal, cmd = "MENU", None, Cmd.STOP
                else:
                    cmd = Cmd(name)
        self.robot.send(cmd)
        self.robot.advance(self.step_s)
        return cmd
