"""Optional matplotlib view of the simulated house."""
import matplotlib.pyplot as plt
import numpy as np

import house_map as hm


class SimView:
    def __init__(self, robot, estop=None, enabled=True):
        self.robot, self.estop, self.enabled = robot, estop, enabled
        if not enabled:
            return
        self.fig, self.ax = plt.subplots(figsize=(9, 4.5))
        grid = np.array([[0 if ch == "#" else 1 for ch in row] for row in hm.HOUSE])
        self.ax.imshow(grid, cmap="Greys_r", vmin=-1, vmax=1.4,
                       extent=(0, grid.shape[1] * hm.CELL_M, grid.shape[0] * hm.CELL_M, 0))
        for name, letter in hm.ROOM_LETTERS.items():
            r, c = hm.room_cell(name)
            x, y = hm.center_of((r, c))
            self.ax.text(x, y - 0.6, name, ha="center", fontsize=8, color="tab:blue")
        (self.trail,) = self.ax.plot([], [], "-", color="tab:orange", lw=1)
        (self.dot,) = self.ax.plot([], [], "o", color="tab:red", ms=9)
        (self.nose,) = self.ax.plot([], [], "-", color="tab:red", lw=2)
        self.txt = self.ax.text(0.2, -0.3, "", fontsize=9)
        self.ax.set_xticks([]); self.ax.set_yticks([])
        if estop is not None:
            self.fig.canvas.mpl_connect("key_press_event", self._key)
        plt.ion(); plt.show(block=False)

    def _key(self, ev):
        if ev.key == " ":
            self.estop.trigger()
        elif ev.key == "r":
            self.estop.reset()

    def update(self, text=""):
        if not self.enabled:
            return
        x, y, th = self.robot.pose
        t = np.array(self.robot.trail)
        self.trail.set_data(t[:, 0], t[:, 1])
        self.dot.set_data([x], [y])
        self.nose.set_data([x, x + 0.35 * np.cos(th)], [y, y + 0.35 * np.sin(th)])
        self.txt.set_text(text + ("   [E-STOP]" if self.estop and self.estop.is_set() else "")
                          + "   (space = e-stop, r = reset)")
        self.fig.canvas.draw_idle()
        plt.pause(0.001)
