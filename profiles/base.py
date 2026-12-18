"""Fallback profile for an unrecognized robot.

Config editing always works (ConfigManager keys are read generically), but
without a known telemetry layout the Dashboard tab has nothing to decode, so
TELEMETRY_GROUPS is empty and streaming is left off.
"""
from __future__ import annotations

NAME = "Unknown"
SIGNATURE_PREFIXES: set[str] = set()

SCALE: dict[str, int] = {}

TELEMETRY_GROUPS: list[tuple[str, int, list[str]]] = []
TELEMETRY_MASK_IMPLEMENTED = 0

# OPMODE_IDLE/MANUAL/CONTROL/AUTO - the one convention shared by every robot
# in this family so far.
MODE_NAMES: dict[int, str] = {0: "IDLE", 1: "MANUAL", 2: "CONTROL", 3: "AUTO"}

# Default Dashboard Controls (action commands, needs firmware with <KA>); see orchestron.py
DASHBOARD_CONTROLS: list[str] = []

# Joints tab (joints_page.py), for a profile with JOINTS (a robot that answers <KJ>). Defaults:
JOINT_SPEED_KEYS: dict[int, str] = {}           # joint -> the setting its Speed slider sets
JOINT_ACC_KEYS: dict[int, str] = {}             # joint -> its acceleration-limit setting (web bridge /api/state)
JOINT_ID_KEYS: dict[int, str] = {}              # joint -> its CAN id setting: the CAN id + Set column
JOINT_TORQUE = False                            # telemetry t#/c#: the N.m / C column
JOINT_ZERO = False                              # <KJZ>: the Zero column
JOINT_POLL_KEY: str | None = None               # setting takes.py raises while recording (poll rate)
JOINT_BUTTONS: list[tuple[str, str, str]] = []  # (label, action, tooltip): more buttons above the table
ESTOP_HELP = "Every joint's torque goes off at once."
JOINT_HELP = "Sliders move enabled joints only (the robot clamps them to its endpoints)."
