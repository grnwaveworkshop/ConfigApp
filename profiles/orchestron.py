"""Orchestron profile, firmware up to 2.46.0 (2.47.0+: orchestron1.py).

See d:\\OneDrive\\Projects\\Electronics\\Software\\Orchestron\\src\\CommandProtocol.cpp
for the firmware side of this telemetry layout.
"""
from __future__ import annotations

NAME = "Orchestron"

# "stormtrooper" (voice FX, up to firmware 2.24) and "fx" / "react" (2.25.0 regroup)
# don't appear in RX-80B or T4-IMU's ConfigParams.def.
SIGNATURE_PREFIXES = {"stormtrooper", "fx", "react"}

# Fallback only: Orchestron 2.25.0+ sends each key's scale in <KN>. These are the
# pre-2.25 key names; don't add new keys here (add the scale in the firmware).
SCALE: dict[str, int] = {
    "voice.fixedGain": 100,
    "voice.inputGain": 100,
    "stormtrooper.bassGain": 100,
    "stormtrooper.trebleGain": 100,
    "stormtrooper.resonance": 100,
}

TELEMETRY_GROUPS: list[tuple[str, int, list[str]]] = [
    ("servo",    0x01, [f"s{i}" for i in range(1, 9)]),  # matches board labels S1-S8
    ("servoTgt", 0x02, []),                              # RESERVED - not yet emitted
    ("sbus",     0x04, [f"ch{i}" for i in range(1, 13)]),  # firmware 2.26+: as the transmitter numbers them
    ("status",   0x08, ["sbusOk", "sdOk", "masterVol"]),
    ("pin",      0x10, [f"io{i}" for i in range(1, 9)]),  # RC PWM pulse width (us) per IO
    ("seq",      0x20, []),                              # RESERVED
    # SBUS recorder (firmware 2.27.2+): recState 0 idle / 1 recording / 2 writing the CSV,
    # frames, take time and auto-stop time (ms, 0 unless recording), CSV write progress %
    ("rec",      0x40, ["recState", "recFrames", "recMs", "recLimitMs", "recPct"]),
    ("diag",     0x80, ["freeRam"]),
]
TELEMETRY_MASK_IMPLEMENTED = 0x01 | 0x04 | 0x08 | 0x10 | 0x40 | 0x80

# Groups older firmware doesn't emit: group bit -> first firmware (compact int) that does.
# Firmware before 2.27.2 echoed a requested-but-unimplemented bit without sending its
# fields, which would shift every later field, so the app doesn't ask it for these.
TELEMETRY_MIN_FW: dict[int, int] = {0x40: 22702}

MODE_NAMES: dict[int, str] = {0: "IDLE", 1: "MANUAL", 2: "CONTROL", 3: "AUTO"}
MODE_WORD = "manual"        # mode 1 in <KA,mode:...>: this firmware doesn't know "test"
FRAME_MAX = 63              # characters it reads in a frame; a longer one gets no reply

# Dashboard Controls panel (app 0.7.0): action commands shown as buttons when the firmware
# lists actions (<KA>). Only the default - pins/unpins are saved per robot on the PC.
DASHBOARD_CONTROLS: list[str] = [
    "rec:toggle", "stop", "home", "mode:idle", "mode:manual", "mode:control", "mode:auto",
]
