"""Orchestron 2.47.0+, link format 1 (the firmware's docs/UNIFIED_LINK.md): it says who it is in
<KP>, its servo settings are joint.*, MANUAL is TEST, and it has a status beside the mode.

NAME is the older Orchestron's, so pins, the Pad and takes carry over. No JOINTS: joint.* here is
eight servos, not joints with their own state (<KJ...>, feature 0x100, reserved).
"""
from __future__ import annotations

from types import SimpleNamespace

from . import base, orchestron
from .identity import FEAT_RC_RECORD, FEAT_STATUS

NAME = orchestron.NAME

TEST_MODE = 1               # only the serial link controls the droid: its radio can't stop it
MODE_NAMES: dict[int, str] = {0: "IDLE", 1: "TEST", 2: "CONTROL", 3: "AUTO", 4: "AUTONOMOUS"}
MODE_WORD = "test"          # mode 1 in <KA,mode:...>

STATUS_FIELD = "droidStatus"
STATUS_NAMES: dict[int, str] = {0: "OFF", 1: "ON", 2: "FOLLOWING", 3: "FAULT", 4: "SWEEP", 5: "PARKING",
                                6: "PLAYING", 7: "AUTO", 8: "E-STOP"}

TELE_REC, TELE_STATE = 0x40, 0x40000
TELEMETRY_GROUPS = orchestron.TELEMETRY_GROUPS + [("state", TELE_STATE, [STATUS_FIELD])]

DASHBOARD_CONTROLS = ["mode:test" if c == "mode:manual" else c for c in orchestron.DASHBOARD_CONTROLS]
NAMED_JOINTS = True         # joint.sN.name (<KX>), shown beside s1 to s8


def build(features: int) -> SimpleNamespace:
    """The profile of a build with these feature bits."""
    mask = orchestron.TELEMETRY_MASK_IMPLEMENTED | TELE_STATE
    if not features & FEAT_RC_RECORD:
        mask &= ~TELE_REC
    if not features & FEAT_STATUS:
        mask &= ~TELE_STATE
    return SimpleNamespace(**{**{k: v for k, v in vars(base).items() if k.isupper()},
                              **{k: v for k, v in globals().items() if k.isupper()},
                              "FEATURES": features, "TELEMETRY_MASK_IMPLEMENTED": mask})
