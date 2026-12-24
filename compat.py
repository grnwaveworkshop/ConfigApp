"""Words that changed with Orchestron 2.47.0 and mean the same: a setting's servo. is now joint.,
and the mode MANUAL is now TEST (docs/UNIFIED_LINK.md sections 5 and 8 of the firmware).

What is stored on the PC (pinned buttons, the Pad, events.ini files with their presets) may hold
either. same_command() and find_key() match them; command_for() writes an action in the words the
connected robot knows. No UI, no I/O.
"""
from __future__ import annotations

import re
from collections.abc import Container

_ALIAS = {"servo.": "joint.", "joint.": "servo."}
_MODE = re.compile(r"\bmode:(\s*)(?:manual|test)\b", re.IGNORECASE)      # not audio:manual
_SET_KEY = re.compile(r"\b(set:\s*)([A-Za-z0-9_.]+)", re.IGNORECASE)


def other_name(key: str) -> str | None:
    """servo.s1.home <-> joint.s1.home; None for a setting that kept its name (pin.servo.s1.type)."""
    for old, new in _ALIAS.items():
        if key.startswith(old):
            return new + key[len(old):]
    return None


def find_key(key: str, keys: Container[str]) -> str | None:
    """The setting as `keys` has it, under this name or its other one; None if it has neither."""
    if key in keys:
        return key
    other = other_name(key)
    return other if other is not None and other in keys else None


def set_keys(text: str, keys: Container[str]) -> str:
    """Every set:KEY in an action or an events.ini value, under the name `keys` has it."""
    return _SET_KEY.sub(lambda m: m.group(1) + (find_key(m.group(2), keys) or m.group(2)), text)


def command_for(command: str, mode_word: str | None, keys: Container[str]) -> str:
    """An action as this robot takes it. mode_word: its word for mode 1 ("test", "manual"), None =
    leave the modes alone; keys: its settings."""
    if mode_word:
        command = _MODE.sub(lambda m: f"mode:{m.group(1)}{mode_word}", command)
    return set_keys(command, keys)


def _canonical(command: str) -> str:
    text = _MODE.sub("mode:test", command.strip())
    return _SET_KEY.sub(lambda m: m.group(1) + re.sub(r"^servo\.", "joint.", m.group(2)), text)


def same_command(a: str, b: str) -> bool:
    """mode:manual and mode:test, set:servo.s1.home=80 and set:joint.s1.home=80."""
    return _canonical(a) == _canonical(b)


def command_in(command: str, commands: list[str]) -> bool:
    return any(same_command(command, c) for c in commands)
