"""Central settings. Edit this file, not the other scripts."""

# ---- signal / decoding -------------------------------------------------
BAND = (8.0, 30.0)     # mu + beta band in Hz
WINDOW_S = 2.0         # length of the sliding window the model sees
STEP_S = 0.25          # a new decision every STEP_S seconds

# ---- electrodes (10-20 names) for an 8-channel board ----------------------
# The ORDER must match the channel order of your board. Put electrodes over
# the sensorimotor strip (C3, Cz, C4 are the important ones).
CHANNEL_NAMES = ["FC3", "FC4", "C3", "Cz", "C4", "CP3", "CP4", "Pz"]

# ---- class -> robot command -------------------------------------------------
# NOTE: separate LEFT-foot / RIGHT-foot imagery is not reliable with scalp EEG
# (both foot areas sit next to each other inside the longitudinal fissure),
# so the default is: hand / hand / both feet / rest.
MAP_OWN = {            # used with your own calibration (calibrate.py)
    "left_hand": "LEFT",
    "right_hand": "RIGHT",
    "feet": "FORWARD",
    "rest": "STOP",
}
MAP_BNCI2014_001 = {   # used with the public BCI Competition IV-2a demo
    "left_hand": "LEFT",
    "right_hand": "RIGHT",
    "feet": "FORWARD",
    "tongue": "BACKWARD",
}

# ---- safety gate (see controller.py) ------------------------------------------
P_MIN = 0.55           # top-class probability below this  -> STOP
MARGIN = 0.15          # (top1 - top2) below this          -> STOP
N_CONFIRM = 3          # identical consecutive decisions needed before moving
MAX_MOVE_S = 6.0       # max continuous movement; a STOP decision re-arms it

# ---- real robot ---------------------------------------------------------------
SPEED_MM_S = 150       # linear speed for RoombaOIRobot (keep it slow)
