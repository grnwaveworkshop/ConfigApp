"""CanBench profile: the CAN joint controller (robot lamp, T4CONX6 board).

See D:\\OneDrive\\Projects\\Electronics\\Software\\CanBench\\src\\CommandProtocol.hpp for the
firmware side of this telemetry layout, and docs/PROTOCOL.md there for the <KJ...> joint set
that the Joints tab (joints_page.py) and the web bridge (webbridge.py) use.
"""
from __future__ import annotations

NAME = "CanBench"

# joint.j1.* .. joint.j6.* exist only in CanBench's ConfigParams.def. (Its loop settings are
# loop.*, not ctrl.*, because T4-IMU is detected by "ctrl".) CanBench is first in profiles.ALL.
SIGNATURE_PREFIXES = {"joint"}

SCALE: dict[str, int] = {}          # the firmware sends every key's scale in <KN>

JOINTS = 6
_J = range(1, JOINTS + 1)

TELEMETRY_GROUPS: list[tuple[str, int, list[str]]] = [
    ("pos",      0x01, [f"p{j}" for j in _J]),              # joint angle, deg
    ("setpoint", 0x02, [f"s{j}" for j in _J]),              # after the motion limiter, deg
    ("vel",      0x04, [f"v{j}" for j in _J]),              # deg/s
    ("torque",   0x08, [f"t{j}" for j in _J]),              # N.m at the motor
    ("temp",     0x10, [f"c{j}" for j in _J]),              # deg C (nan = not reported)
    ("state",    0x20, [f"st{j}" for j in _J] + [f"f{j}" for j in _J]),
    ("bus",      0x40, ["rx1", "tx1", "err1", "rx2", "tx2", "err2"]),
    ("diag",     0x80, ["tickHz", "hostAgeMs", "unclaimed"]),
    # The wheels (CanBench 0.8.0+, Sparky's drive; older firmware keeps the low 8 bits of the mask
    # and says so in <KT>, so asking costs nothing). dMode: 0 DISARMED, 1 MANUAL (RC), 2 AUTO,
    # 3 ESTOP, 4 FAULT, 5 BENCH. rc1-rc8: channels 1-8 raw (PWM us on IO1-IO4 / S9-S12, or SBUS
    # counts 172-992-1811), -1 = none
    ("drive",    0x100, ["dMode", "dFaults", "rcLink"] + [f"rc{i}" for i in range(1, 9)] + ["outL", "outR", "hostAge"]),
    ("vesc",     0x200, ["vIn", "vescOn", "erpmL", "erpmR", "ampL", "ampR", "dutyL", "dutyR", "fetL", "fetR"]),
]
TELEMETRY_MASK_IMPLEMENTED = 0x3FF

MODE_NAMES: dict[int, str] = {0: "IDLE", 1: "ENABLED", 2: "LIVE", 3: "FAULT", 4: "SWEEP", 5: "PARK", 6: "PLAY",
                              7: "AUTO", 8: "E-STOP", 9: "HOLD"}

# Joint states (Joints::State), for the Joints tab
JOINT_STATES: dict[int, tuple[str, tuple[int, int, int]]] = {
    0: ("off", (130, 130, 130)),
    1: ("no reply", (230, 170, 80)),
    2: ("ready", (150, 200, 255)),
    3: ("ENABLED", (120, 220, 120)),
    4: ("FAULT", (240, 90, 90)),
    5: ("bad config", (240, 90, 90)),
}

DASHBOARD = {
    "state_labels": {
        0: ("IDLE - torque off", (170, 170, 170)),
        1: ("ENABLED - holding", (120, 220, 120)),
        2: ("LIVE - following the host", (120, 200, 255)),
        3: ("FAULT - clear it to re-enable", (240, 90, 90)),
        4: ("SWEEP - the sweep test", (120, 200, 255)),
        5: ("PARK - going home, then a soft release", (230, 200, 110)),
        9: ("HOLD - gravity hold: push the arm to a pose", (200, 170, 255)),
    },
    "panels": [
        ("Joint angle (deg)", [(f"p{j}", f"J{j}", "{:8.1f}") for j in _J]),
        ("Setpoint (deg)", [(f"s{j}", f"J{j}", "{:8.1f}") for j in _J]),
        ("Torque (N.m)", [(f"t{j}", f"J{j}", "{:+7.2f}") for j in _J]),
        ("Temperature (C)", [(f"c{j}", f"J{j}", "{:6.1f}") for j in _J]),
        ("CAN XTC1", [("rx1", "rx frames/s", "{:6.0f}"), ("tx1", "tx frames/s", "{:6.0f}"),
                      ("err1", "error count", "{:4.0f}")]),
        ("CAN XTC2", [("rx2", "rx frames/s", "{:6.0f}"), ("tx2", "tx frames/s", "{:6.0f}"),
                      ("err2", "error count", "{:4.0f}")]),
        ("Loop", [("tickHz", "control Hz", "{:6.0f}"), ("hostAgeMs", "host target age ms", "{:7.0f}"),
                  ("unclaimed", "unclaimed frames", "{:7.0f}")]),
        ("Drive", [("dMode", "mode: 0 off 1 RC 2 auto 3 estop 4 fault 5 bench", "{:2.0f}"),
                   ("dFaults", "fault bits", "{:4.0f}"), ("rcLink", "RC link (1 = up)", "{:2.0f}"),
                   ("hostAge", "host command age ms (-1 never)", "{:7.0f}")]),
        ("RC input (PWM us on S9-S12 / SBUS counts; -1 = none)",
         [(f"rc{i}", f"ch{i}" + (f" (PWM S{8 + i})" if i <= 4 else ""), "{:5.0f}") for i in range(1, 9)]),
        ("Wheels (fraction of full scale)", [("outL", "left", "{:+6.3f}"), ("outR", "right", "{:+6.3f}")]),
        ("VESCs", [("vIn", "battery V", "{:5.2f}"), ("vescOn", "online (1 L, 2 R, 3 both)", "{:2.0f}"),
                   ("erpmL", "left erpm", "{:6.0f}"), ("erpmR", "right erpm", "{:6.0f}"),
                   ("ampL", "left A", "{:+6.1f}"), ("ampR", "right A", "{:+6.1f}"),
                   ("dutyL", "left duty", "{:+6.3f}"), ("dutyR", "right duty", "{:+6.3f}"),
                   ("fetL", "left FET C", "{:5.1f}"), ("fetR", "right FET C", "{:5.1f}")]),
    ],
    "plots": [
        ("Joint angles", "deg", [(f"p{j}", f"J{j}") for j in _J]),
        ("Torque", "N.m", [(f"t{j}", f"J{j}") for j in _J]),
        ("RC input", "us / counts", [(f"rc{i}", f"ch{i}") for i in range(1, 9)]),
        ("Wheels", "of full scale", [("outL", "left"), ("outR", "right")]),
    ],
}

DASHBOARD_CONTROLS: list[str] = ["enable", "disable", "estop", "clear", "home", "park", "scan"]

# Start streaming on connect (app 0.16.0): the Joints tab needs live positions.
AUTO_STREAM = (20, 0x3FF)        # 0x100 / 0x200 the wheels (0.8.0+); older firmware ignores them

# Joints tab (joints_page.py): what CanBench's joints have
JOINT_SPEED_KEYS: dict[int, str] = {j: f"joint.j{j}.maxVel" for j in _J}
JOINT_ACC_KEYS: dict[int, str] = {j: f"joint.j{j}.maxAcc" for j in _J}    # 0 = no limit
JOINT_ID_KEYS: dict[int, str] = {j: f"joint.j{j}.canId" for j in _J}    # + Set (setid:, RobStride)
JOINT_TORQUE = True             # t1..t6 / c1..c6: the N.m / C column
JOINT_ZERO = True               # <KJZ>: the Set zero column
JOINT_POLL_KEY = "loop.pollHz"   # takes.py raises it while recording: reads of joints with torque off
JOINT_BUTTONS: list[tuple[str, str, str]] = [
    ("Park", "park", "Enabled joints go home at park.speed, settle, let go softly (stiffness fades, damping held), "
                     "then torque off. Set home to a resting pose first"),
    ("Set home here", "sethome", "Each joint's angle now becomes its home (works with torque off: put the arm "
                                 "in its resting pose by hand). Save to SD keeps it"),
    ("Scan buses", "scan", "List the motors answering on XTC1 and XTC2 (only while every joint is off)"),
]
JOINT_NAMES = True              # <KJN>: names (joint.jN.name, set on the Config tab, page 'joint')
JOINT_LIMITS = True             # the Limits tab: coupled limits, jointlimits.ini (<KJL>, <KF...>; 0.6.0+)
ESTOP_HELP = ("First press: every joint brakes and holds with torque on, and nothing new moves them.\n"
              "Press again 0.3 s or more later: they let go softly, then torque goes off.\n"
              "Quick repeated presses count as one, so hammering it never lowers the arm.\n"
              "Clear faults ends it: the joints may move again.\n"
              "(Firmware before CanBench 0.9.2: every joint off at once.)")
JOINT_HELP = ("Sliders move enabled joints only (the robot clamps to the endpoints and limits speed). "
              "Speed = the joint's speed limit (joint.jN.maxVel); acceleration, endpoints, gains, ids and names "
              "are on the Config tab, page 'joint'. Set zero = this angle becomes 0 deg (nothing moves). "
              "Save to SD keeps both. Go to Home / 0 = an enabled joint moves to its home or to 0 deg at its "
              "speed limit. "
              "Disable lets go softly (park.releaseMs). E-STOP brakes and holds with torque on; pressed again "
              "0.3 s or more later it lets go softly; Clear faults lets the joints move again (CanBench 0.9.2+; before "
              "that it dropped every joint at once). "
              "After a fault that joint's torque is off and the others hold (CanBench 0.7.2+): Clear faults, "
              "then tick its Torque again.")
