"""Who the robot says it is: the <KP> answer (Orchestron docs/UNIFIED_LINK.md sections 3 and 4).

Older firmware (Orchestron up to 2.46.0, CanBench, RX-80B, T4-IMU) answers with its version
only: <KP,24600>. Which robot it is then comes from its settings' names (profiles.detect()).
Firmware of the new kind (Orchestron 2.47.0+) says it all, in six fields or more:

    <KP,24700,1,Orchestron,T4VOC-301 R3.1.D,127,8>   version, format, name, board, features, joints
"""
from __future__ import annotations

from dataclasses import dataclass

LINK_FORMAT = 1         # the newest link format this app knows; a higher one: settings pages only
NEW_KIND_FIELDS = 6

# Feature bits (LinkFormat.hpp kFeat*): what the build answers, so which tabs work. 0x100 and 0x400
# up are reserved for what CanBench has (joints, limits, wheels, e-stop, outside computer)
FEAT_AUDIO = 0x01           # <KFL>
FEAT_EVENTS = 0x02          # events.ini: the Events and Pad tabs
FEAT_SEQUENCES = 0x04
FEAT_RC_RECORD = 0x08       # rec:, telemetry 0x40
FEAT_WAV_RECORD = 0x10
FEAT_TEXTS = 0x20           # <KX>
FEAT_STATUS = 0x40          # telemetry 0x40000
FEAT_AUTO = 0x80            # 2.50.0: <KJA>, <KJA##> (the algorithms), auto:
FEAT_TAKES = 0x200          # 2.50.0: <KFT>, <KJR>, play:, log:, and takes and logs with <KFR>

# Frames to the robot, characters between < and >: a longer one is ignored without a reply
FRAME_MAX = 127             # format 1
FRAME_MAX_OLD = 63          # Orchestron up to 2.46.0
WRITE_CHUNK = 61            # bytes per <KFW,hex>, format 1: 4 + 122 = 126 characters
WRITE_CHUNK_OLD = 28


@dataclass(frozen=True)
class Identity:
    version: int
    format: int = 0         # 0 = older firmware, which sends its version only
    name: str = ""
    board: str = ""
    features: int = 0
    joints: int = 0

    @classmethod
    def parse(cls, args: list[str]) -> "Identity":
        """<KP>'s fields. ValueError if a number isn't one."""
        if len(args) < NEW_KIND_FIELDS:
            return cls(int(args[0]))
        who = cls(int(args[0]), int(args[1]), args[2].strip(), args[3].strip(), int(args[4]), int(args[5]))
        if who.format < 1:
            raise ValueError(f"link format {who.format}")
        return who

    @property
    def new_kind(self) -> bool:
        return self.format >= 1

    @property
    def too_new(self) -> bool:
        return self.format > LINK_FORMAT

    def version_text(self) -> str:
        return f"{self.version // 10000}.{(self.version // 100) % 100}.{self.version % 100}"
