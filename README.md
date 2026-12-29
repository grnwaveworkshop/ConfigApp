# 🤖 Droid Config

One config + telemetry app for an entire robot family — **RX-80B**, **Orchestron**, **T4-IMU** and **CanBench** — instead of near-identical copies of the same tool.

Connect over USB, **Bluetooth LE or Wi-Fi**, and the app automatically figures out which robot it's talking to, pulls its full parameter list, and gives you a live GUI (or a scriptable CLI) to tune it — no reboot required for most changes.

## Why this exists

Each robot's firmware already exposes the same `<K...>` bracket-framed protocol for reading/writing `ConfigManager` parameters and streaming telemetry. Three separate Python tools had grown up around three separate firmwares, each hand-tuned to one robot's parameter layout. This project asks: *what's actually robot-specific here?*

Turns out — almost nothing:

- **Config editing is 100% generic.** Parameter keys are dotted/namespaced (`sbus.min`, `hero.elbowHome`, `m.headR.address`...), so pages and sub-tabs are derived at runtime purely from the key strings. A brand-new key prefix in any firmware's `ConfigParams.def` just shows up — no app changes.
- **Only telemetry layout differs.** Each firmware bakes a fixed set of live-data fields into its `<KT,...>` frames. That's the one thing this app can't infer from the wire alone.

So there's one app, and a small `profiles/` folder that tells it how to decode telemetry for whichever robot answers the ping.

(T4-IMU is the firmware of BallBot, the balancing robot: version numbers below that say BallBot are T4-IMU's.)

## ✨ Features

- 🔍 **Auto-detection** — connects, sweeps the parameter table, matches key-prefix "fingerprints" against known robots, and picks the right profile. No manual robot selection. Orchestron 2.47.0+ says itself who it is, on which board and what it can do, and the tabs follow that; a robot newer than the app gets its settings pages and a note to update.
- 🧪 **TEST mode** — Orchestron 2.47.0+: only the link controls the droid, and its radio can't stop it. While it is on, a banner with **Stop** and **IDLE** stays above every tab, and disconnecting or closing the app offers to go to IDLE first. The Dashboard shows the droid's status (ON, PLAYING, FAULT ...) beside its mode.
- 🗂️ **Zero-config pagination** — ~200+ parameters organized into navigable groups and sub-tabs, derived entirely from key structure, in the order the firmware lists them.
- 💬 **Parameter descriptions** — hover a parameter for its one-line description, sent by the firmware (`<KD##>`, BallBot v0.6.94+), fetched in the background for the page you're on and cached per firmware version.
- 📊 **Live dashboard** — streamable telemetry at up to 100 Hz. Profiles can declare titled panels and rolling plots (T4-IMU does); anything without a spec still renders generically from whatever fields it streams. Firmware with a loop profiler (`<KQ>`, Orchestron 2.34.0+) adds a **Loop profiler** table: how long each part of the robot's main loop takes and how often it runs, plus the audio interrupt's CPU share.
- ▶️ **Actions** — robots that list actions (`<KA>`, Orchestron 2.27.2+) get an Actions tab of buttons (recorder, modes, home, stop, sequences) and a box to run any action in the robot's `events.ini` vocabulary. Orchestron also gets a **Record** button in the top bar that shows the take time. Pin any action to the **Dashboard** (right-click it) to keep it next to the live telemetry.
- 🎛️ **Events** — Orchestron 2.31.0+: edit what the transmitter's switches, sticks and button pad do (`events.ini`) with dropdowns, **Learn** (move the control, it picks the channel), **Test**, the robot's own check of every line, and a live *fired* marker per rule. Works offline on a file too. 0.9.0 adds an **Activities** tab (random sounds, music playlists, sequences picked now and then, AUTO idle motion) and moving rules up and down. 0.12.0 (Orchestron 2.36.0) adds a **Buttons** tab: named buttons on any channel, each with a live *down* light, and **Capture** (hold the transmitter button, press Capture) to take its channel and value; rules use them with click / double / long / release and banks, and `cycle(...)` takes turns between 2 or 3 actions. 0.13.0 (Orchestron 2.37.0) adds the **repeat** gesture (fires again and again while a button is held, like a key's auto-repeat) and `set:KEY+=N` / `set:KEY-=N` (raise or lower a setting by a step, stopping at its range), for volume up / down buttons. 0.14.0 (Orchestron 2.38.0): random sounds and music are independent switches, so chatter can run during non-stop music; rules and activities can test `norandom` / `nomusic` (that one off). For Orchestron 2.47.0 the mode MANUAL is called `test`: files with either word open, and a file saved to an older robot is written in its words.
- 📂 **Text settings with dropdowns** — firmware with text keys (`<KX>`, BallBot 0.7.9+) gets a dropdown of the robot's own choices on the key's page, with what the robot did beside it. BallBot's `ctrl.policy.file` lists the learned policies on its SD card; picking one loads it (disarmed) and **Rescan** looks again after you copy files over.
- 🔁 **Reboot** — robots whose action list has `reboot` (BallBot 0.7.2+) get a **Reboot** button in the top bar: it asks first, restarts the board (refused while armed) and reconnects by itself, over USB, BLE or Wi-Fi.
- 🦾 **Joints** — robots that answer `<KJ>` get a **Joints** tab: CanBench 0.1.0+ (six CAN joints on the T4CONX6) and RX-80B 2.10.0+ (Bob: head pitch/roll/yaw, three rings, visor, lifter, elbow, wrist). Per joint: a torque switch, a target slider over its endpoints, a speed slider, a Sweep tick box and the measured position; plus Enable all, Disable all, **E-STOP**, Clear faults, Home, Start/Stop sweep and Save to SD. The robot's profile adds the rest: CanBench has CAN id, torque/temperature, **Zero** and Scan buses; Bob has **Calibrate**. Sliders move enabled joints only (the robot clamps them); a disabled joint's slider follows the real joint. **Takes** (0.20.0): Record the joints while you move the arm by hand (torque off), then Play the take back on the joints with torque on, at full or reduced speed. Takes are saved as `takes/<robot>/REC_NNN.csv` in Orchestron's take format. **0.22.0** (CanBench 0.5.0+): joints show their names (`joint.jN.name`, set on the Config tab); **Park** sends the enabled joints home and lets go softly, **Set home here** takes the arm's pose (torque off, posed by hand) as home, and Disable now lets go softly too. **E-STOP** (CanBench 0.9.2+): the first press brakes and holds with torque on, another press 0.3 s or more later lowers the arm softly, and Clear faults ends it; older CanBench firmware and Bob switch every joint off at once.
- 🧭 **Limits** (0.23.0, CanBench 0.6.0+) — coupled joint limits: one joint's range depends on another's (the elbow's by the shoulder's). Record the arm hand-guided through its safe poses, Learn, check the band on the map, Send to robot as `jointlimits.ini`. On the robot, moving the lead folds the follower out of its way and the follower stops at the edge.
- 🕺 **Motion** — Orchestron 2.50.0+: play the takes on the droid's card and save them and the logs to the PC without taking the card out, pick what Record records (channels, joints or both), and run AUTO with the droid's own list of algorithms. From 2.31.0 on it also edits `sequences.ini` as text, with a check of every line, and sends it.
- 🎬 **Board takes and sequences** (0.24.0, CanBench 0.7.0+) — the Joints tab's **Board** rows: Record, Play last take and Log on the board itself (no PC timing in the loop; takes and logs are written to its SD card once every joint is off), list and download its card. Then make a sequence from one or more takes (0.28.0: the Sequence row has its own take list, and a downloaded take is picked there by itself): **Smooth** (low-pass, Hz), **Tolerance** (how far the keys' curve may stray), **Curve** (pchip by default), **Process** writes `[sequence.NAME]` into `takes/<robot>/sequences.ini` and `NAME.json` for Motion Studio; edit it there and **Import JSON** back; **Upload sequences.ini** and **Play sequence** (`seq:NAME`) on the board's Sequencer. The same from the command line: `py takeproc.py takes/CanBench/board_REC_003.csv --tol 0.5 --name nod --ini sequences.ini --json nod.json`.
- 🌱 **AUTO on the board** (0.29.0, CanBench 0.9.0+) — the Board rows' **Auto** row: pick a style (Random move and pause, Spring, Smooth noise, Look around), **Start AUTO**, and the board moves the joints with torque on by itself around the pose they are in; **Size** and **Pace** change it live. No PC needed once it runs; **AUTO off** fades back and holds.
- ✋ **Gravity hold** (CanBench 0.10.0+) — the Board rows' **Hold** row: with torque on, **Start gravity hold** and push the arm to a pose; the joints with a slip torque (`arm.hold.jNSlip`) give way and stay where they are put, the others hold stiff. Then **Save pose as preset** (Pad tab). **End gravity hold** holds the pose stiff. Keep a hand on the arm: a joint close to its slip torque can sink slowly. With `arm.hold.auto` = 1 (CanBench 0.12.0+) joints go into the hold by themselves after each move; the sliders, Home and Play still move them.
- 🎛️ **Pad** (0.30.0) — your own buttons: each runs actions in a row (`seq:nod`, `wait 1.5`, `seq:shake`, `auto:on,4`...), waiting for the board to finish each sequence. Right-click to edit, move or delete. Kept per robot in `takes/<robot>/pad.json`; a robot with none starts with the lamp configurator's gestures that its `sequences.ini` has. To chain sequences with no PC, put a sequence of sequences in `sequences.ini` (`s1 = 0 seq nod`, `s2 = 6000 seq shake`). 0.31.0 adds **Save pose as preset**: where every joint is now becomes `[sequence.pose_NAME]` and a button that goes there and holds; `sequences.ini` goes onto the card at the next park.
- 🛞 **Drive** (0.27.0, CanBench 0.8.0+, Sparky's wheels) — a **Drive** tab: **Bench** puts the board's drive in BENCH (no RC needed), then hold Forward / Back / Left / Right or W/A/S/D / the arrows; `drive:vel` goes out at 10 Hz only while held, a stop on release, Space stops, **Disarm** leaves. In AUTO (the RC's ch4 held 1 s) the same keys drive at full stick. The Dashboard shows the drive (mode, faults, RC link, RC channels 1-8, wheel commands, host age) and the VESCs (battery, ERPM, A, duty, FET temperature). CanBench's docs/DRIVE.md has the rest.
- 🌐 **Web bridge** — `py app.py --bridge` (or headless `py bridge.py --port COM7`) serves the robot-lamp configurator at `http://127.0.0.1:8765/` and lets its J1–J6 sliders drive the real joints, through the same link as the Joints tab. Local only; other web origins are refused unless you pass `--allow-origin`. `py bridge.py --sim` runs it against a simulated CanBench (`sim_canbench.py`), `--sim rx80b` against a simulated Bob (`sim_rx80b.py`), no board needed. 0.21.0: `/api/state` carries each joint's speed and acceleration limits (the configurator's Play on robot checks a sequence against them), `--read-only` watches a board without being able to move it, and `--save-ini` / `--sim-ini` give the simulated board a real board's settings. 0.26.0: for Motion Studio's Robot link (`py bridge.py --port COM6 --page D:/OneDrive/Projects/Electronics/Software/MotionStudio/index.html`), `/api/state` names the robot and its firmware, `/api/config` lists every setting, and `/api/card` reads `sequences.ini` / `jointlimits.ini` and writes `sequences.ini` (torque off).
- 📟 **Terminal** — start with `py app.py --terminal` for a **Terminal** tab: what the robot prints on its console (boot messages after a Reboot, warnings, errors, `[REMOTE]` lines), which no serial monitor can show while the app holds the port. Follows the newest line; Copy all and Save.
- ✅ **Real send/confirm feedback** — you see *sending...* the instant you move a slider, and a clear ✓/✗ once the board actually replies. No more wondering if a change "took."
- ⚠️ **Unsaved-changes banner** — config edits are live/RAM-only until you hit **Save to SD**; a persistent warning reminds you it isn't durable yet.
- 📶 **USB, BLE or Wi-Fi** — wired serial, wireless to an HM-10 class module (BallBot's `bt.*` link), or Wi-Fi to a [TeensyLink](https://github.com/grnwaveworkshop/TeensyLink) module on the robot's USB port. Same protocol, same app; pick one in the connect bar, or pass `--ble` or `--wifi` to the CLI.
- 🖥️ **GUI and CLI** — a full Dear PyGui desktop app for interactive tuning, plus a headless REPL for scripting and quick smoke tests.
- 🧩 **Extensible** — adding support for another robot is a new ~30-line file in `profiles/`, not a new app.

## 🚀 Quick start

```bash
pip install -r requirements.txt

# GUI
py app.py
py app.py --terminal      # plus a Terminal tab: the robot's console output
py app.py --bridge        # plus the web bridge: the lamp configurator drives the joints (CanBench)

# web bridge without the GUI
py bridge.py --list       # COM ports
py bridge.py --port COM7  # or --sim (CanBench) / --sim rx80b (Bob) for a pretend robot
py bridge.py --port COM6 --read-only --save-ini bench.ini   # watch only; keep the board's settings
py bridge.py --sim canbench --sim-ini bench.ini             # a pretend board with those settings

# or headless CLI
py cli.py --list          # see available COM ports
py cli.py --port COM5

# wireless (HM-10 / "DSD TECH" BLE module)
py cli.py --scan-ble      # list nearby BLE devices
py cli.py --ble           # connect by name
py cli.py --ble --address 00:35:FF:20:90:DD

# Wi-Fi (a TeensyLink module on the robot's USB port)
py cli.py --wifi              # teensylink.local
py cli.py --wifi 192.168.1.50 # another module, by name or address
```

In the GUI: pick a port and hit **Connect** — or choose **BLE**, hit **Scan**, pick the module, then **Connect** — or choose **Wi-Fi**, check the module's name (`teensylink.local`), then **Connect**. A TeensyLink module serves one program at a time: connecting here closes a terminal on it, and the other way round. Once connected, the left nav shows every parameter group; the **Dashboard** tab streams live telemetry, the **Actions** tab runs things on the robot, and the **Events** tab edits what the transmitter's controls do (Orchestron).

In the CLI:
```
> dump hero              # list all keys under the "hero" prefix
> set hero.elbowHome 95  # live - servo moves immediately
> save                   # write config.ini to SD
```

## 🔌 Supported robots

| Robot | Signature keys |
|---|---|
| **RX-80B** | `hero.*`, `lift.*` |
| **Orchestron** | 2.47.0+: its name in `<KP>`, whatever its keys. Older: `stormtrooper.*`, `fx.*`, `react.*` |
| **CanBench** | `joint.*` (checked first: a robot with `joint.*` is CanBench even if it also has `ctrl.*`) |
| **T4-IMU** | `ctrl.*`, `est.*`, `cal.*`, `drive.*`, `diag.*` (v0.6.94+); `balance.*`, `velocity.*`, `turn.*`, `kin.*`, `phys.*`, `imu.*`, `move.*` (older) |

An unrecognized robot still works for config editing (`profiles/base.py`) — it just won't have a decoded telemetry dashboard until it gets its own profile.

## 📖 Docs

- [Architecture](docs/ARCHITECTURE.md) — protocol reference, module layout, how auto-detection and paging work
- [Web app plan](docs/WEB_APP_PLAN.md) — Droid Config in a tablet's browser, served by a TeensyLink module (draft; only the desktop app's Wi-Fi link is built)
- [Changelog](CHANGELOG.md)

## 🛠️ Requirements

- Python 3.10+
- `pyserial` (always)
- `dearpygui` (GUI only — the CLI works without it)
- `bleak` (Bluetooth LE only)

Tests, against simulated robots (no board needed): `py -m unittest discover tests`
