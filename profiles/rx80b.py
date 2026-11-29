"""RX-80B (DJ-R3X) profile.

See d:\\OneDrive\\Projects\\DJ-R3X\\Software\\RX-80B\\src\\CommandProtocol.cpp
for the firmware side of this telemetry layout, and src/JointControl.hpp there for the
<KJ...> joint set the Joints tab uses (RX-80B 2.10.0+).
"""
from __future__ import annotations

NAME = "RX-80B"

# "hero" (HeroArm elbow/wrist) and "lift" (lifter) don't appear in the
# Orchestron or BallBot ConfigParams.def - unique to this robot.
SIGNATURE_PREFIXES = {"hero", "lift"}

SCALE: dict[str, int] = {
    "m.endstopAngle": 10,
    "m.endstopCurrent": 100,
    "lift.motion.maxVel": 10,
    "lift.motion.gravComp": 1000,
    "lift.motion.fricComp": 1000,
    "lift.vel.kp": 1000,
    "lift.pos.kp": 1000,
}

# Joints (RX-80B 2.10.0+): JointControl.cpp's order
JOINTS = 10
_J = range(1, JOINTS + 1)
JOINT_NAMES = ["Head pitch", "Head roll", "Head yaw", "Top ring", "Mid ring", "Lower ring",
               "Visor", "Lifter", "Elbow", "Wrist"]

TELEMETRY_GROUPS: list[tuple[str, int, list[str]]] = [
    ("servo",  0x01, ["elbow", "wrist"]),
    ("sbus",   0x04, [f"ch{i}" for i in range(12)]),
    ("status", 0x08, ["sbusOk", "sdOk"]),
    ("joints", 0x10, [f"p{j}" for j in _J]),                         # deg (counts for the lifter)
    ("jstate", 0x20, [f"s{j}" for j in _J] + [f"st{j}" for j in _J]),  # goals, joint states
    ("diag",   0x80, ["freeRam"]),
]
TELEMETRY_MASK_IMPLEMENTED = 0x01 | 0x04 | 0x08 | 0x10 | 0x20 | 0x80

MODE_NAMES: dict[int, str] = {0: "IDLE", 1: "MANUAL", 2: "CONTROL", 3: "AUTO"}

DASHBOARD = {
    "state_labels": {
        0: ("IDLE - everything off", (170, 170, 170)),
        1: ("MANUAL - console / Joints tab", (120, 200, 255)),
        2: ("CONTROL - the RC transmitter", (120, 220, 120)),
        3: ("AUTO - animating", (230, 200, 120)),
    },
    "panels": [
        ("Joints", [(f"p{j}", name, "{:8.1f}") for j, name in zip(_J, JOINT_NAMES)]),
        ("Hero arm servos (deg)", [("elbow", "Elbow", "{:6.1f}"), ("wrist", "Wrist", "{:6.1f}")]),
        ("SBUS", [(f"ch{i}", f"ch{i}", "{:5.0f}") for i in range(12)]),
        ("Status", [("sbusOk", "SBUS link", "{:.0f}"), ("sdOk", "SD card", "{:.0f}"),
                    ("freeRam", "free RAM", "{:8.0f}")]),
    ],
    "plots": [
        ("Head", "deg", [("p1", "pitch"), ("p2", "roll"), ("p3", "yaw")]),
        ("Rings", "deg", [("p4", "top"), ("p5", "mid"), ("p6", "lower")]),
    ],
}

# Start streaming on connect: the Joints tab needs live positions
AUTO_STREAM = (20, TELEMETRY_MASK_IMPLEMENTED)

# Joints tab (joints_page.py): what this robot's joints have
JOINT_SPEED_KEYS: dict[int, str] = {1: "jog.pitchSpeed", 2: "jog.rollSpeed", 3: "jog.yawSpeed",
                                    4: "jog.topRingSpeed", 5: "jog.midRingSpeed", 6: "jog.lowerRingSpeed",
                                    9: "jog.elbowSpeed", 10: "jog.wristSpeed"}
JOINT_BUTTONS: list[tuple[str, str, str]] = [
    ("Calibrate", "calibrate",
     "As the RC home switch: the rings find their end stops, everything centres and the lifter homes.\n"
     "Bob moves. In IDLE only (every joint's torque off). Needed once after power-up."),
]
JOINT_HELP = ("Sliders move enabled joints only (Bob clamps them to the endpoints: the m.*, visor.* and lift.* "
              "settings). Ticking a joint takes Bob from IDLE to MANUAL; unticking the last one, or E-STOP, puts "
              "it back in IDLE. Not in CONTROL or AUTO: the RC mode switch has Bob then. Head pitch and roll share "
              "both head motors, so they switch on and off together. The visor has no feedback (its angle is its "
              "target); the lifter is in encoder counts. Speed = the joint's jog speed (jog.* on the Config tab); "
              "Save to SD keeps it.")
