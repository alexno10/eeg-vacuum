"""Robot back-ends. All of them speak the same 5 commands.

  SimRobot         - 2-D simulator on the house map (no hardware needed)
  SerialASCIIRobot - sends 'F','B','L','R','S' + newline to an ESP32/Arduino
                     that drives the motors of your own vacuum board
  RoombaOIRobot    - iRobot Open Interface (Roomba 500/600/700 series via the
                     Mini-DIN port, Create 2) through a 5 V TTL serial adapter
"""
import math
import struct
import time
from enum import Enum

import config
import house_map as hm


class Cmd(str, Enum):
    STOP = "STOP"
    FORWARD = "FORWARD"
    BACKWARD = "BACKWARD"
    LEFT = "LEFT"
    RIGHT = "RIGHT"


class Robot:
    def send(self, cmd: Cmd):
        raise NotImplementedError

    def advance(self, seconds: float):
        """Only the simulator needs this; real robots move by themselves."""

    def stop(self):
        self.send(Cmd.STOP)

    def close(self):
        self.stop()


# --------------------------------------------------------------------------- sim
class SimRobot(Robot):
    def __init__(self, start_room="dock", speed_m_s=0.30, turn_deg_s=70.0):
        self.x, self.y = hm.center_of(hm.room_cell(start_room))
        self.theta = math.pi              # facing west (left on the plot)
        self.v, self.w = speed_m_s, math.radians(turn_deg_s)
        self.cmd = Cmd.STOP
        self.trail = [(self.x, self.y)]

    @property
    def pose(self):
        return self.x, self.y, self.theta

    def send(self, cmd: Cmd):
        self.cmd = Cmd(cmd)

    def advance(self, seconds, dt=0.05):
        for _ in range(max(1, int(round(seconds / dt)))):
            c = self.cmd
            if c in (Cmd.FORWARD, Cmd.BACKWARD):
                s = self.v * dt * (1 if c == Cmd.FORWARD else -1)
                nx, ny = self.x + s * math.cos(self.theta), self.y + s * math.sin(self.theta)
                if hm.FREE[hm.cell_of(nx, ny)]:       # walls block the robot
                    self.x, self.y = nx, ny
            elif c == Cmd.LEFT:
                self.theta -= self.w * dt             # y is down => left = decreasing angle
            elif c == Cmd.RIGHT:
                self.theta += self.w * dt
        self.theta = hm.wrap(self.theta)
        self.trail.append((self.x, self.y))


# --------------------------------------------------------------- generic serial
class SerialASCIIRobot(Robot):
    """Protocol: one ASCII letter + '\\n' per command (F B L R S).
    The microcontroller MUST stop by itself if it hears nothing for ~0.6 s
    (see firmware_esp32.ino). This script re-sends the command every step."""

    CODES = {Cmd.STOP: "S", Cmd.FORWARD: "F", Cmd.BACKWARD: "B", Cmd.LEFT: "L", Cmd.RIGHT: "R"}

    def __init__(self, port, baud=115200, ser=None):
        if ser is None:
            import serial
            ser = serial.Serial(port, baud, timeout=0.1)
        self.ser = ser

    def send(self, cmd: Cmd):
        self.ser.write((self.CODES[Cmd(cmd)] + "\n").encode())

    def close(self):
        self.stop()
        self.ser.close()


# ------------------------------------------------------------------ iRobot OI
class RoombaOIRobot(Robot):
    START, SAFE, DRIVE_DIRECT, SENSORS = 128, 131, 145, 142
    PACKET_BUMPS_DROPS = 7

    def __init__(self, port, baud=115200, speed_mm_s=config.SPEED_MM_S, ser=None):
        if ser is None:
            import serial
            ser = serial.Serial(port, baud, timeout=0.1)
        self.ser, self.v = ser, int(speed_mm_s)
        self.ser.write(bytes([self.START]))
        time.sleep(0.1)
        # Safe mode: the robot itself drops back to Passive (motors off) on
        # cliff / wheel-drop events. Check this in the OI spec of YOUR model.
        self.ser.write(bytes([self.SAFE]))
        time.sleep(0.1)

    def _drive(self, right, left):   # OI order: RIGHT wheel first, then LEFT (mm/s)
        self.ser.write(struct.pack(">Bhh", self.DRIVE_DIRECT, int(right), int(left)))

    def bumped(self):
        """True if a bumper is pressed or a wheel dropped (bits 0-3 of packet 7)."""
        self.ser.reset_input_buffer()
        self.ser.write(bytes([self.SENSORS, self.PACKET_BUMPS_DROPS]))
        b = self.ser.read(1)
        return bool(b) and (b[0] & 0b1111) != 0

    def send(self, cmd: Cmd):
        cmd, v = Cmd(cmd), self.v
        if cmd == Cmd.FORWARD and self.bumped():
            cmd = Cmd.STOP
        right, left = {
            Cmd.STOP: (0, 0), Cmd.FORWARD: (v, v), Cmd.BACKWARD: (-v, -v),
            Cmd.LEFT: (v // 2, -v // 2), Cmd.RIGHT: (-v // 2, v // 2),
        }[cmd]
        self._drive(right, left)

    def close(self):
        self.stop()
        self.ser.write(bytes([self.START]))   # back to Passive
        self.ser.close()
