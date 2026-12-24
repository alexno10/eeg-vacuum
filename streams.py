"""EEG acquisition through BrainFlow (OpenBCI Cyton/Ganglion, Muse, Crown, ... or the
built-in synthetic board for testing without hardware)."""
import time

import numpy as np
from brainflow.board_shim import BoardIds, BoardShim, BrainFlowInputParams

import config

BOARDS = {
    "synthetic": BoardIds.SYNTHETIC_BOARD.value,
    "cyton": BoardIds.CYTON_BOARD.value,
    "cyton_daisy": BoardIds.CYTON_DAISY_BOARD.value,
    "ganglion": BoardIds.GANGLION_BOARD.value,
}


def board_id(name):
    return BOARDS[name] if name in BOARDS else int(name)   # or pass a raw BrainFlow id


class BrainFlowStream:
    def __init__(self, board="synthetic", serial_port="", n_channels=len(config.CHANNEL_NAMES)):
        self.board_id = board_id(board)
        p = BrainFlowInputParams()
        p.serial_port = serial_port
        self.board = BoardShim(self.board_id, p)
        self.fs = BoardShim.get_sampling_rate(self.board_id)
        self.eeg = BoardShim.get_eeg_channels(self.board_id)[:n_channels]
        self.marker_ch = BoardShim.get_marker_channel(self.board_id)
        self.ts_ch = BoardShim.get_timestamp_channel(self.board_id)

    def start(self):
        self.board.prepare_session()
        self.board.start_stream(45000)

    def window(self, n_samples):
        """Newest n samples, shape (n_channels, <=n_samples), microvolts."""
        return self.board.get_current_board_data(n_samples)[self.eeg, :]

    def window_and_age(self, n_samples):
        """(window, seconds since the newest sample arrived). A big age means the
        headset stalled/disconnected and the window is stale."""
        d = self.board.get_current_board_data(n_samples)
        age = time.time() - d[self.ts_ch, -1] if d.shape[1] else float("inf")
        return d[self.eeg, :], age

    def marker(self, code):
        self.board.insert_marker(float(code))

    def pop_all(self):
        return self.board.get_board_data()      # whole buffer, rows = board channels

    def stop(self):
        try:
            self.board.stop_stream()
        finally:
            self.board.release_session()
