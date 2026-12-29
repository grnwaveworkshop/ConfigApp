"""Robot profiles: per-project telemetry layout + scale table + signature keys.

The wire protocol (<K...> framing, ConfigManager get/set/describe) is identical
across every robot in this family, and the config-editing side of the app is
100% generic (pages are derived from key prefixes at runtime). The only thing
that actually differs per robot is:
  - which config keys use a display scale (SCALE)
  - the telemetry field layout baked into each firmware's EmitTelemetry()
    (TELEMETRY_GROUPS / TELEMETRY_MASK_IMPLEMENTED)
  - operating mode names (MODE_NAMES) - the 0..3 IDLE/MANUAL/CONTROL/AUTO
    convention is only a default; T4-IMU (0=SAFE 1=LOOP-ON 2=ARMED 3=E-STOP
    4=TILT), CanBench and Orchestron 2.47.0+ (1=TEST 4=AUTONOMOUS) differ,
    which is exactly why this is per-profile
  - an OPTIONAL richer Dashboard layout (DASHBOARD). Without it a profile gets
    the generic flat "key: value" grid, which is still the right answer for a
    Droid nobody has curated yet. With it you get titled panels and rolling
    plots:
        DASHBOARD = {
          "state_labels": {code: (label, (r, g, b)), ...},   # optional
          "panels": [(title, [(key, label, "{:+8.2f}"), ...]), ...],
          "plots":  [(title, y_label, [(key, series_label), ...]), ...],
        }
    Panels and plot series whose key is not in the active telemetry mask are
    dropped automatically, so the spec never has to track the group checkboxes
  - an OPTIONAL default for the Dashboard's Controls panel (DASHBOARD_CONTROLS):
    action commands (<KA>, e.g. "rec:toggle", "mode:auto") shown as buttons. The
    user pins/unpins from there; app.py saves that per robot, so this is only the
    starting set. Missing = empty (base.py)

`detect()` picks a profile after a param sweep. Firmware of the new kind (Orchestron
2.47.0+) says in <KP> who it is and what it can do (identity.py), and its settings' names
are not looked at. Older firmware sends its version only: then each profile's
SIGNATURE_PREFIXES are matched against the key prefixes actually present.

A profile made from <KP> also has FEATURES (its feature bits; see shows()), and
SETTINGS_ONLY, a text, when this app can only show its settings pages.
"""
from __future__ import annotations

from types import SimpleNamespace

from . import base, canbench, orchestron, orchestron1, rx80b, t4imu
from .identity import LINK_FORMAT, Identity

# First match wins: CanBench first, its "joint" prefix is unique, and a later robot that also
# has a ctrl.* page must not be taken for T4-IMU.
ALL = [canbench, rx80b, orchestron, t4imu]

# Current profile. Reassigned by client.py after a param sweep; models.py reads
# this at parse time so ParamInfo/TelemetryFrame don't need a profile threaded
# through every call.
active = base


def detect(prefixes: set[str], who: Identity | None = None):
    """The robot's profile. `who` is its <KP>: one of the new kind is chosen by its name, format
    and features. Else (or None) the profile whose signature prefixes intersect `prefixes` (the
    top-level key prefixes seen in a param sweep), falling back to `base` (config-only, no
    telemetry decoding) if nothing matches."""
    if who is not None and who.new_kind:
        if who.too_new:
            return _settings_only(who, "Droid Config needs an update for this robot: it speaks link format "
                                       f"{who.format}, this version knows {LINK_FORMAT}. Settings only.")
        if who.name == orchestron1.NAME:
            return orchestron1.build(who.features)
        return _settings_only(who, f"Droid Config doesn't know the program {who.name or '(no name)'}. Settings only.")
    for prof in ALL:
        if prof.SIGNATURE_PREFIXES & prefixes:
            return prof
    return base


def _settings_only(who: Identity, why: str) -> SimpleNamespace:
    return SimpleNamespace(**{**{k: v for k, v in vars(base).items() if k.isupper()},
                              "NAME": who.name or base.NAME, "FEATURES": 0, "SETTINGS_ONLY": why})


def shows(feature: int) -> bool:
    """Whether the connected robot has a feature (identity.FEAT_*). True for older firmware, which
    doesn't say: what it has is found by asking it, as before."""
    features = getattr(active, "FEATURES", None)
    return features is None or bool(features & feature)


def has(feature: int) -> bool:
    """Whether the connected robot says it has a feature. For what came after <KP> could say so: older
    firmware hasn't got it, and CanBench does its own way."""
    return bool((getattr(active, "FEATURES", None) or 0) & feature)
