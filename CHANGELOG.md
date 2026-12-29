# Changelog
## ConfigApp (Droid Config)

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

---

## [0.35.0] - 2026-12-29

For Orchestron 2.50.0 (and 2.49.0's motors). Tested against the simulated board only: 2.50.0 has not run on a
board yet. 2.46.0, 2.47.0 and CanBench work as before.

### Added
- **Motion tab** (Orchestron, or nothing connected). What it shows goes by what the robot says it has in `<KP>`:
  - **Takes and logs on the card** (feature 0x200): the list (`<KFT>`), by itself on the first look and after each
    new take or log; **Play** (`play:NAME`) and **Save** to the PC (`takes/<robot>/board_REC_NNN.csv`, logs in
    `takes/<robot>/logs/`), so the card stays in the droid. Record, Play last, Log, and what records and plays now.
  - **AUTO** (feature 0x80): the algorithms are the robot's own list (`<KJA##>`), so a new one shows up without
    a new app; size and pace, start and stop. CanBench has no such list and keeps its row on the Joints tab.
  - **Sequences**: `sequences.ini` as text, from the robot or a file, with what the firmware would refuse and why,
    and buttons to add a step (a joint, a sound, a sequence, a take) or set `curve` and `end`. Knows the joint names
    (`headYaw`, `topRing`, `visor`..., a servo's own name), `curve =` and `take NAME`. What you don't edit comes
    back byte for byte. Orchestron 2.31.0+.
- **Beside Record** (2.50.0+): what a take records (`rec.source`: channels, joints or both), and the name and time of
  the take that plays.
- **Events tab**: the actions `play:NAME` / `play:last`, `log:start|stop|toggle`, `auto:on`, `auto:on,N`, `auto:off`
  (2.50.0) and `homemotors` (2.49.0), and the trigger `motor.fault` (2.49.0). A rule the connected firmware is too old
  for is marked. `homemotors` is refused where the firmware refuses it: only `pad.N`, a named button (firmware
  2.50.1) or a channel, on a line without `mode:`, `auto:`, `audio:`, `preset:` or `set:`, and never in an activity.
- `sim_orchestron.py` simulates 2.50.0, with a fifth AUTO algorithm no firmware has.

### Changed
- `homemotors` opens in the rule editor as homing the motors. 0.34.0 and older took it for a sequence of that name,
  and wrote it back as `seq:homemotors` when the rule was edited.
- `sequences.ini` and `events.ini` may be 128 KB on Orchestron 2.50.0+ (32 KB before). A bigger one isn't sent.

## [0.34.0] - 2026-12-27

For CanBench 0.10.0's gravity hold and 0.12.0's `arm.hold.auto`. Tested against the simulated board, not yet on
the arm.

### Added
- **Gravity hold** (Joints tab, the Board rows' **Hold**): the joints with a slip torque (`arm.hold.jNSlip`) stay
  up, give way to a push and stay where they are put; then **Save pose as preset** or record. The button
  starts and ends it, the line beside it says which joints give way and which hold stiff, and a refusal says
  why. Shown when the robot has `arm.hold.maxVel`.
- Robot mode 9 is called `hold` (it showed "?"), also on the Dashboard. A held joint reads "hold", its slider
  follows it as it is pushed, and its Home / 0 wait until the hold ends. `/api/state` of the web bridge has
  `held` for each joint.
- **With `arm.hold.auto` = 1** (CanBench 0.12.0) joints go into the hold by themselves after each move, and
  sliders, Home / 0, a PC take and the browser move them: a joint leaves the hold for the move and goes back into
  it. **End gravity hold** keeps them stiff until the next move. `/api/state` has `autoHold`, and `pushOnly` for
  each joint (held, and no target moves it). With 0, or on older firmware, held joints are moved by hand only.
- `sim_canbench.py` simulates both, and says it is 0.12.0.

### Safety
- A held joint keeps no target from a slider, a PC take or the browser, from before the hold or during it:
  when the hold ends, however it ends, the joint stays where it was pushed. A PC take doesn't start while
  one of its joints is held, and stops when a hold takes one.
- With `arm.hold.auto` = 1 a joint's target is dropped once the joint is held, so one pushed by hand isn't pulled
  back. After a pause in the link the app asks which joints are held before it sends an old target again, and
  without an answer it sends none.

## [0.33.1] - 2026-12-24

### Fixed
- **Stop and IDLE in TEST** (banner, editors, the Pad's Stop, the leave dialog): nothing asked for earlier goes
  out after them. Before, a Pad button with several actions went on with its next one, and actions clicked while
  an upload held the queue ran when it ended. The status line names what wasn't sent.
- **Stop** is now also in the button, modifier and *Edit line* windows and, in TEST, in *Reboot the robot?*:
  while one is open the banner's buttons can't be pressed.
- Leaving TEST: a droid that doesn't answer is asked twice, and then the app still asks what to do; before,
  one lost reply was enough to disconnect or close without a word. Two mode reads at the same time no longer
  cost one of them its reply.
- The rule being edited comes back after **Cancel** when the window's X was pressed twice, and when the droid
  refused IDLE: then the dialog opens again and says why.
- Events tab: **Test now** shows its own help again in the rule and activity editors (since 0.33.0 it was in
  **Stop**'s).

### Documentation
- Review of README, ARCHITECTURE and the web app plan against the code. Corrected: what E-STOP does (README
  said it drops the joints at once; since CanBench 0.9.2 the first press holds them), the robots' mode names
  and key prefixes. Added: the `<KA>`, `<KM>`, `<KFX>`, `<KJR>`, `<KJA>` and `<KE>` messages, the missing files
  in the module table, the threads of the newer tabs, `bleak`, and how to run the tests.
- Joints tab help for CanBench: the second E-STOP press counts from 0.3 s, not "a second later".

## [0.33.0] - 2026-12-24

Orchestron 2.47.0 (link format 1), beside everything the app talked to before. Tested against simulated
robots (2.47.0's answers checked with the firmware's own code), not yet on a droid.

### Added
- **The robot says who it is.** From Orchestron 2.47.0 on, `<KP>` carries its link format, program, board
  and features; the app goes by those, not by the settings' names (a 2.47.0 Orchestron has a `joint` page
  and is not a CanBench). The tabs follow the features. A robot with a newer link format, or a program the
  app doesn't know, gets its settings pages only, and a line that says why. `cli.py` and `bridge.py` too.
- **TEST** (was MANUAL): only the link controls the droid, its radio is off and can't stop it. A banner with
  **Stop** and **IDLE** stays above every tab; both go out at once, not behind an upload. Disconnecting,
  closing the window or quitting `cli.py` asks to go to IDLE first, and a lost link says the droid is still
  in TEST. The mode is read once a second (BLE: every 3 s) while no telemetry runs.
- **Status** beside the mode (OFF, ON, FOLLOWING, FAULT, SWEEP, PARKING, PLAYING, AUTO, E-STOP), and the
  mode AUTONOMOUS.
- **Joint names** (`joint.sN.name`) beside s1-s8 on the `joint` page, the Dashboard and in the activity editor.
- Events tab: the modes `test` and `autonomous` as trigger and condition. `mode:test` is not offered as an
  action (the droid takes it over the link only). A **Stop** button beside **Test now**, and a refused OK
  says why in the rule editor itself.
- `sim_orchestron.py`: a simulated Orchestron, 2.46.0 or 2.47.0.

### Changed
- `mode:manual` and `mode:test`, and `servo.*` and `joint.*` settings, are the same thing in pins, the Pad,
  the Actions box and `cli.py`: each robot gets its own word, and what is stored stays as it was written.
- Events tab: `mode.manual` and `mode.test` are both read, and shown in the connected robot's word. Saving a
  file to 2.46.0 or older writes `mode.manual` and `servo.*` in it; for 2.47.0 it stays as it is.
- Uploads to 2.47.0+ go 61 bytes at a time (28 before). A message longer than the robot reads (127
  characters, Orchestron up to 2.46.0: 63) is refused with a reason; before, it got no answer.
- Incoming lines may be 2048 characters (was 512; a longer telemetry line was dropped).

### Fixed
- `cli.py`'s `kt` always timed out: its answer went to the telemetry stream.
- A page's open sub-tab stays open when a text setting on it changes.

## [0.32.2] - 2026-12-23

### Changed
- For CanBench 0.9.4: on the simulated board, a joint held back by its `maxAcc` no longer swings either
  side of a curve while catching up with it (`follow_step`, the twin of `FollowStep.hpp`). Compared with
  the compiled firmware code; the app itself is unchanged.

## [0.32.1] - 2026-12-20

### Fixed
- **E-STOP is no longer held up by Reload from SD.** Since 0.31.1 a reload waits up to 14 s for CanBench
  to let the joints go softly, and until it answered nothing else could be sent: an E-STOP from the Joints
  tab or a bridge page went out only after the reload. Now the reload waits on its own and other requests
  go out meanwhile. CanBench 0.9.2 answers an E-STOP during that soft release with "the joints are already
  releasing": they carry on sinking slowly. Tested against the simulated board, not yet on Max.

### Changed
- For CanBench 0.9.3: the simulated board takes a second E-STOP press 0.3 s or more after the last
  (was 1 s) and lowers the joints over 1 s whatever `park.releaseMs` is; the E-STOP tooltip and the
  bridge's API notes say 0.3 s.

## [0.32.0] - 2026-12-20

Droid Config over Wi-Fi, for a robot with a TeensyLink module on its USB port (BallBot). Tested against
a stand-in module, not yet on the robot.

### Added
- **Wi-Fi in the connect bar.** The bar has one list, USB / BLE / Wi-Fi, in place of the BLE tick box.
  Wi-Fi asks for the module's name or address (`teensylink.local` unless changed) and remembers the last
  one that connected (`~/.droid_config/wifi.json`). It connects straight to the module's TCP port 2323,
  so no COM port, driver or bridge program is involved.
- **`cli.py --wifi [host[:port]]`**, the same from the command line.
- `TcpTransport` in `transport.py`. Reboot reconnects over it. A module that loses power is noticed in
  about 11 s, and when another program takes the link (the module serves one at a time), the status line
  says so.

### Changed
- Over Wi-Fi a request waits up to 4 s for its reply instead of 1.5 s, because Wi-Fi can stall.
- **Enter MTP Mode** is hidden over Wi-Fi: the module holds the robot's USB port, so no PC would see the
  card. Use TeensyLink's `link.py` or its page for files. Exit MTP Mode still shows.

### Fixed
- A reply that arrives after its request gave up no longer answers the next request. During a key sweep
  that could pair one key's id with another key's name, so a slider would have set the wrong key.
- A key that doesn't answer in the sweep is asked once more before it is left out, and a link that dies
  during the sweep is reported instead of giving a short list.

## [0.31.1] - 2026-12-15

For CanBench 0.9.2, where E-STOP holds the arm instead of dropping it. Works with older firmware
too. Tested against the simulated board, not yet on Max.

### Changed
- **E-STOP (Joints tab, bridge pages)** shows what the robot says it did: holding with torque on, or
  lowering. It says "every joint off" only when that is so. The button has a tooltip.
- `/api/estop` also returns `holding` (torque is still on).
- Robot mode 8, E-STOP.

### Fixed
- After an E-STOP, `JointLink` took every joint as off without asking; it now reads the robot's answer.
- While the robot holds an e-stop, targets from a slider, a page or a take are dropped, not kept, so
  Clear faults can't move the arm to one. A take playing from the PC stops.
- Reload from SD waits for CanBench to let the joints go softly (up to 14 s; it used to give up
  after 1.5 s), and says so if the robot didn't reload.
- A refused setting shows the robot's reason when it gives one.
- A held Esc key on the bridge's test page sends one E-STOP, not a stream of them.

## [0.31.0] - 2026-12-15

### Added
- **Save pose as preset** on the Pad tab: reads every joint's angle now (live telemetry, under 1 s
  old) and saves it as a one-pose sequence, `[sequence.pose_NAME]`, in `takes/<robot>/sequences.ini`
  (the other sequences stay), with a button that plays `seq:pose_NAME`. The board moves to a
  sequence's first pose at `play.leadSpeed` and holds, so a preset is "go there and stay"; it plays
  with no PC too. The `pose_` prefix keeps a preset from replacing a gesture; saving a name again
  replaces that preset and adds no second button. CanBench writes its card only with every joint
  off, so `sequences.ini` is uploaded at once when torque is off, else by itself at the next park
  (a refused upload waits 5 s, then tries again once torque is off).
- `pad.preset_name`, `pose_from_snapshot`, `preset_section`, `add_preset_button`; tests in
  `tests/test_pad.py` and `tests/test_pad_page.py` (saved with torque on, uploaded at the park,
  played back on the simulated board).

## [0.30.0] - 2026-12-13

### Added
- **Pad** tab (`pad.py`, `pad_page.py`): your own buttons, each running one or more of the robot's
  actions in a row (`seq:nod`, `wait 1.5`, `auto:on,4`, `park`...). After `seq:` or `play:` the next
  action waits for the board's player to finish (`<KJR>`, CanBench 0.7.0+), then the button's gap;
  a robot without `<KJR>` (Orchestron) waits for the sequence's length from the local
  `sequences.ini`. Click to run, right-click to edit, move or delete; + Add button opens an editor
  with the sequences in `sequences.ini` to put in. Stop ends the button and sends `stop`. Kept per
  robot in `takes/<robot>/pad.json`; a robot with none starts with the lamp configurator's
  gestures its `sequences.ini` has (Nod yes, Shake no, Curious tilt, Look around, Scan the desk,
  Wake up) and a "Gesture show" of them in a row.
- Tests: `tests/test_pad.py` (pad.json, the runner with a fake board and two sequences in a row on
  the simulated board), `tests/test_pad_page.py` (the tab without a window).

### Changed
- The simulated board follows a play the way CanBench 0.9.1 does (`sim_canbench.follow_step`, a
  copy of `FollowStep.hpp`): it brakes so it stops at an endpoint, or at a goal a limit holds back,
  instead of overshooting. `tests/test_follow_braking.py` checks the firmware test's numbers and a
  sequence asking for 60° past a 30° endpoint.

## [0.29.0] - 2026-12-13

AUTO on the board (CanBench 0.9.0): Trevor found Motion Studio's Alive motion stopped when its
page wasn't in front, and wanted it on the board.

### Added
- **Joints tab, Board rows: an Auto row** (shown when the robot answers `<KJA>`): the style
  (Random move and pause, Spring, Smooth noise, Look around), **Start AUTO / AUTO off**
  (`auto:on,N` / `auto:off`; changing the style while it runs switches it), **Size** and **Pace**
  sliders (`arm.auto.amount` / `pace`, sent live to RAM; the board eases to them), and its status
  (`<KJA>`, polled with `<KJR>`). Once started, ConfigApp and Motion Studio can be closed.
- `RobotClient.board_auto()`, `JointLink.board_auto()`, `models.BoardAuto`; robot modes 6 PLAY and
  7 AUTO named.
- **Simulated CanBench:** AUTO (`auto:on/off`, `<KJA>`, entering, fades, switches, what ends it);
  every style moves with smooth noise there. Tests: `tests/test_board_auto.py` and the panel's
  Auto row (207 pass).

## [0.28.0] - 2026-12-13

Trevor: a take downloaded from the card wasn't picked for Process, and Add picked couldn't reach it.

### Changed
- **Joints tab, Board rows: the Sequence row has its own take list** (`bp_take`, takes/<robot>,
  newest first) next to **Add** (was Add picked, which used the PC takes row's pick, out of
  sight). Process uses the added takes, else the one shown; the row says so when none are added.
- **Download picks the take** in the Sequence row and in the PC takes row, and says so ("Picked
  for Process").
- **A take the board just wrote is picked in the Card list** when the card is listed by itself,
  so Download takes the new one (it stayed on the old pick before).
- **Process no longer stops the board's sequence at 200 poses.** `sequences.ini` gets up to the
  Sequencer's 4096 steps (`takeproc.process(max_keys=)`); only `NAME.json` for Motion Studio keeps
  its 200 poses, and the note gives both errors when that copy is coarser. Trevor's board_REC_006
  (28 s) had stopped at 200 poses, 4.67 deg from the take at a 0.5 deg tolerance.
- Tests: the downloaded take picked in both rows, the pose cap passed through `process` (202 pass).

## [0.27.0] - 2026-12-06

### Added
- **Drive tab** (drive_page.py): drive a CanBench drive (Sparky) from the laptop in the board's BENCH mode
  (CanBench `drive:bench`, no RC needed). Bench / Disarm / Clear, hold Forward / Back / Left / Right or
  W/A/S/D / the arrows; `drive:vel:vx,wz` goes out at 10 Hz only while held, a stop on release, Space or
  STOP stops. Its own thread, never the render loop. Shown while a joint robot (CanBench) is connected.
  `drive` actions no longer drop the joints' keep-alive pose (JointLink). It drives AUTO too (CanBench
  0.8.0: hold the RC's ch4 1 s, then the same keys, at full stick instead of bench scale).
- **CanBench Dashboard: the wheels** (CanBench 0.8.0+ telemetry 0x100 / 0x200): Drive (mode, faults, RC
  link, host age), RC input (channels 1-8, PWM us or SBUS counts, -1 = none), Wheels, VESCs (battery, online, ERPM, A, duty,
  FET C) panels and RC / Wheels plots. Streams 0x3FF on connect; older CanBench ignores the high bits.

## [0.26.0] - 2026-12-06

### Added
- **Web bridge for Motion Studio's Robot link:** a page can now read the robot's whole setup and send it a
  sequence.
  - `/api/state` says which robot it is and its firmware (`robot`, `fw`). `bridge.py` now fills `fw` too,
    as the GUI already did.
  - `GET /api/config`: every setting the robot reported (`<KN>`), with key, value, range, raw value and
    scale, plus the coupled-limits status (`<KJL>`) on CanBench.
  - `GET /api/card?name=sequences.ini` (or `jointlimits.ini`) reads that file from the card.
  - `POST /api/card {"name": "sequences.ini", "text"}` writes it, up to 128 KB. The board keeps the old one
    as `.bak`. It is refused while a joint has torque on (503, the board's reason) and by a `--read-only`
    bridge (403). jointlimits.ini stays with the Limits tab.
  - Every `/api/` path now checks the origin, not just `/api/state`.
- Tests: the robot name and firmware in `/api/state`, `/api/config` (and its origin check), a card round
  trip with a body over 4 KB, the files a page may not touch, the refusal with torque on, and a read-only
  bridge refusing `/api/card`.

## [0.25.2] - 2026-12-05

### Changed
- **Simulated CanBench 0.7.4:** board logs have a `jN.glitch` column after `jN.state` (always 0 in
  the simulator: its readings don't jump), and the new `safety.glitchDeg` / `safety.glitchMs`
  settings show up by themselves (read from CanBench's ConfigParams.def).
- Tests: the log's `jN.glitch` column (201 pass).

## [0.25.1] - 2026-12-05

### Fixed
- **Play last take said "loading" and nothing else** (Max): the board refused the take once it had
  loaded and only its console said why. With CanBench 0.7.3 the Board row's status ends with the
  player's last word (`<KJR>`'s new last field, `BoardTakes.play_msg`): why a play didn't start,
  the joints it left out (torque off), how it ended. The Play last take tooltip says joints with
  torque off are left out.
- **The Card list was empty until List** (Trevor: "when I click on card it shows nothing"): the
  card is listed on connecting and each time the board writes a take or a log, while every
  joint's torque is off.
- The CanBench help line said every joint goes off after a fault; since 0.7.2 the others hold.
- **Simulated CanBench 0.7.3:** leaves out joints with torque off, refuses at once with none on or
  a fault latched, and sends the player's last word in `<KJR>`.
- Tests: a play with J4-J6 off, the refusal and the messages in `<KJR>`; the card listed without
  List; the status line (201 pass).


### Added
- **Joints tab, Go to Home / 0:** each row has a Home and a 0 button that send that one joint to
  its home angle or to 0 deg, at its own speed and acceleration limits (a target like the
  slider's, so the robot's limiter shapes the move). Only while the joint's torque is on; a home
  or 0 outside the endpoints goes to the nearest endpoint and the note says so (Max's elbow: home
  -0.7, minimum 0). The Home tooltip shows the joint's home angle. Works with CanBench 0.5.0 and
  RX-80B 2.10.0 as they are: no firmware change.

### Changed
- **Joints tab:** the Zero button is now **Set zero**, with a tooltip: it makes the angle now
  0 deg and doesn't move the joint (Trevor took Zero for "go to zero"). CanBench's help line says
  so.
- Tests: `test_joints_page.py` (where Home / 0 send a joint: torque off, inside, clamped, no home;
  198 pass).

## [0.24.1] - 2026-12-05

The bigger limits of CanBench 0.7.1 and droid-libs Sequencer 1.2.0.

### Changed
- **takeproc:** a sequence may have 4096 steps (`MAX_STEPS`, was 256); joined takes share them by
  length as before. `MAX_INI_BYTES` (131072) is CanBench's largest `sequences.ini`. The editors'
  200 poses and 0.1 s shortest move are unchanged, so a Process for Motion Studio still stops
  there.
- **On the board panel:** Upload sequences.ini refuses a file over 128 KB with its size and what
  to do, instead of the board's bare refusal. The Tolerance tooltip says 4096 steps.
- **Simulated CanBench 0.7.1:** uploads up to 128 KB (was 32 KB) and refuses to play from a
  `sequences.ini` over 128 KB, as the board does.
- Tests: a 299-move sequence now writes and one over 4096 steps doesn't; a 98 KB upload is taken
  and one over 128 KB refused; the panel refuses an oversized upload (192 pass).

## [0.24.0] - 2026-12-03

CanBench 0.7.0's takes, sequences and logs on the board, and the PC side that turns takes into
sequences: smooth, simplify to keys, join, edit in Motion Studio, upload, play on the board's
Sequencer. Tested on the simulated board, not yet on the arm.

### Added
- **Board rows on the Joints tab** (`board_panel.py`, shown when the robot answers `<KJR>`):
  Record / Play last take / Log / Stop on the board with its status; the card's takes and logs
  (List, Download to `takes/<robot>/board_REC_NNN.csv` or `takes/<robot>/logs/`, Play on board);
  a sequence from the picked take or several joined (Smooth Hz, Tolerance, Curve, Name, Process →
  `[sequence.NAME]` in `takes/<robot>/sequences.ini` + `NAME.json`), Motion Studio, Import JSON,
  Upload sequences.ini, Play sequence. Card and file jobs run on a thread, one at a time.
- **`takeproc.py`** (no UI; also a command line): `Track` (linear, ease, catmull, pchip, natural:
  the same numbers as CanBench's `KeyTrack` to 1e-5), `Motion` (each joint's own keys on one
  timeline), `smooth` (Gaussian-weighted local line, cutoff in Hz), `trim_still`, `simplify`
  (adds the worst frame's key until every joint is within the tolerance, inside the Sequencer's
  256 steps, the editors' 200 poses and 0.1 s; a joint that never moves is left out; says what
  stopped it short), `retime`, `trim`, `concat` (joined with a gap; a joint a part doesn't move
  holds), `layer` (some joints from another take), `sequence_ini` / `put_sequence` (replace or add
  a `[sequence.NAME]`), `read_sequences` (a sequence as the board builds it), `motion_json` /
  `motion_from_json` (Motion Studio's sequence format).
- `client.card_files()` (`<KFL>`), `client.board_takes()` (`<KJR>`, `models.BoardTakes` with
  `summary()`); `takes.parse_take(text)`; `JointLink.board_takes()`, `card_files()`, `read_card()`,
  `write_card()`.
- `SimCanBench` mirrors CanBench 0.7.0: the recorder (RAM, written after torque off), the player
  (lead-in, follow law, arrive at the end, `sequences.ini` by the board's rules, named joints),
  the logger, `<KJR>`, `<KFL>`, uploads and the listing refused with torque on, mode 6 PLAY,
  the Takes actions; reports 0.7.0.
- Tests: `test_takeproc.py` (23), `test_board_takes.py` (7), `test_board_panel.py` (3).

### Changed
- The Joints tab's own Takes row is labelled **PC takes** (recorded through the PC).
- File error 4 reads "the SD card is busy (no card, MTP mode, a recording running, or CanBench: a
  joint has torque on)".

## [0.23.0] - 2026-12-01

CanBench 0.6.0's coupled joint limits: learn the arm's safe envelope from a recording, check it on
a map, send it as `jointlimits.ini`. Tested on the simulated board, not yet on the arm.

### Added
- **Limits tab** (`limits_page.py`, CanBench profile `JOINT_LIMITS`): pick the lead and follower
  (e.g. shoulder and elbow), Record with torque off (the Joints tab's take recorder) while moving
  the arm through every safe pose, tick the takes, Learn. The map shows the recorded poses, the
  learned band and where the arm is now; the file text can be edited; Send to robot, Read from
  robot, Remove limits; the robot's status (`<KJL>`) every 3 s.
- **`envelope.py`**: `jointlimits.ini` parse / format (exactly as the firmware), `learn()` (5° slices
  of the lead, the follower's highest and lowest angle in each, pulled in by a margin, simplified to
  16 points without ever going outside the learned edge), and `apply()`, the per-tick rule the
  firmware runs (CanBench `src/JointLimits.cpp` is a port: hold, push, outside-the-band, unknown
  angles, a bad file).
- `client.joint_limits()` (`<KJL>`); `JointLink.limits_status()`, `read_limits()`, `write_limits()`.
- `SimCanBench` mirrors 0.6.0: `<KF…>` files (a pretend SD card), `jointlimits.ini` loaded and
  applied every 5 ms step, `<KJL>`, the `limits` action, notes ("held by limit.1", "folded by
  limit.1"), enable refused with a bad file; reports 0.6.0.
- Tests: `test_envelope.py` (20: the file, the band, push / hold / outside / unknown, a 4 s walk
  that never leaves the band, learning), `test_limits_page.py` (2: the tab without a window, learn,
  send, read back, remove), 3 more in `test_canbench.py` (upload and read back, shoulder pushes the
  elbow and the elbow holds, a bad file blocks enabling).

### Changed
- The simulated board steps all joints together (limits first, then each joint) instead of one
  joint at a time.

## [0.22.0] - 2026-11-30

CanBench 0.5.0's joint names, Park, Set home here and soft Disable. Tested on the simulated board,
not yet on the arm.

### Added
- **Joint names:** `client.joint_names()` (`<KJN>`); `JointInfo.name`; the Joints tab shows a named
  joint's name above its label; `/api/state` joints carry `name` ("" = none); take files name the
  columns `J2_shoulder` (`rec.names`). Names are set on the Config tab, page `joint`, as text keys
  (CanBench answers BallBot's `<KX>` set). Only profiles with `JOINT_NAMES = True` ask (CanBench), so
  RX-80B isn't sent `<KJN>`. `bridge.py --save-ini` writes the names and `--sim-ini` reads them.
- **Joints tab buttons** (CanBench profile `JOINT_BUTTONS`): **Park** and **Set home here**; Park on
  the dashboard controls too. Robot mode 5 PARK in the profile, JointLink and the dashboard.
- `SimCanBench` mirrors 0.5.0: names (`<KX>`, `<KXS>`, `<KJN>`, `set_name()`), `park`, `sethome`, the
  soft release on Disable, Enable taking a releasing joint back, mode 5, phase notes; reports 0.5.0.
- Tests: names as text keys and their rules, Set home with torque off, Park then release, Disable's
  soft release and Enable taking it back, names in `/api/state` (5 tests).

### Changed
- `set_text()` shows the robot's reason when it sends one (`<KE##,2,why>`, CanBench), else BallBot's
  rule as before.
- The read-only bridge test waits for the soft release before checking every joint is off.
- Joints tab help: names are on the Config tab; Disable lets go softly, E-STOP drops at once.

## [0.21.0] - 2026-11-29

What the lamp configurator's Play on robot (configurator v29) needs from the web bridge: the robot's
own limiter, a read-only mode for watching a real board, and a simulated board with the real one's
settings. Not yet run against a board with torque on.

### Added
- `/api/state`: each joint has `maxVel` (deg/s) and `maxAcc` (deg/s², 0 = no limit), the robot's
  limiter settings as last read or set (`None` where the profile has no such key). The configurator's
  pre-flight check runs the robot's limiter on the sequence with them. New profile key
  `JOINT_ACC_KEYS` (CanBench: `joint.jN.maxAcc`).
- `/api/state` `bridge` block: `readOnly`, `targetHz`, `targetsSent`, `keepalivesSent`, so a page can
  measure how many targets reached the robot.
- `bridge.py --read-only` (`WebBridge(read_only=True)`): `/api/state`, `/api/disable` and
  `/api/estop` work; `/api/targets`, `/api/enable`, `/api/zero` and `/api/action` get 403. For
  watching a real board (Follow robot) with no way to move it.
- `bridge.py --save-ini FILE`: writes the robot's settings (`key = value`, raw, as on the SD card) and
  each joint's angle (`sim.jN.pos`, tenths of a degree). Reads only.
- `bridge.py --sim canbench --sim-ini FILE` and `SimCanBench.load_ini()`: the simulated board takes a
  CanBench config.ini's settings (endpoints, speed limits, joints on/off) and `sim.jN.pos` start
  angles, e.g. a file written by `--save-ini` from the real board.
- Tests: limiter fields and counters in `/api/state`, the read-only bridge, `--save-ini` then
  `--sim-ini` (3 tests).

### Fixed
- The bridge read a POST's body only after the origin check, so a 403 went out before the body was
  read and Windows could reset the connection before the client read the reply.
  `test_bridge_refuses_other_origins` failed 2 runs in 11 that way. It now reads the body first; 12 runs
  in a row passed.

## [0.20.0] - 2026-11-29

Record a robot's joints while you move it by hand, and play the take back.

### Added
- **Takes on the Joints tab** (`takes.py`): **Record** keeps every joint's angle from telemetry until
  **Stop**. With torque off you move the arm by hand (hold it up: nothing carries its weight).
  - The take is saved as `takes/<robot>/REC_NNN.csv` in Orchestron's take format: `#` key=value
    lines, then `ms,j1,j2,...` in tenths of a degree, with `rec.source=joints`. Orchestron's
    `rec2seq.py` can grow a joint mode on the same file.
  - While recording, telemetry runs at 100 Hz and CanBench's `loop.pollHz` at 100, so joints with
    torque off are read often enough. Both go back afterwards (`JOINT_POLL_KEY` in the profile).
  - A take stops itself after 10 min, or when the robot disconnects, and is saved.
  - **Play** moves the joints with torque on to the take's first pose (20 deg/s, at least 1 s),
    then sends the take as targets at 50 Hz on its own clock. **Speed** plays it at 0.25-1x.
  - Joints with torque off are left alone. Play says which joints the take moves faster than their
    speed limit (they lag).
  - Stop playing, Disable, E-STOP or a fault end it; the joints hold where they got to.
  - Take list (newest first), Refresh, and Folder (opens the takes folder).
- `JointLink`:
  - `add_listener()`: frame callbacks; the recorder uses them.
  - `target_hz`: settable target rate, 25 by default; the player raises it to 50.
  - `stream()`, `note_stream()` and `stream_setting`: the telemetry rate the app last set, so a
    take can put it back.
  - `enabled_mask` and `fw_text`.
- `SimCanBench.hand_move()`: tests move a joint with torque off, as a hand would.
- Tests: `tests/test_takes.py`, 12 tests.

## [0.19.0] - 2026-11-28

The Joints tab for RX-80B (Bob, firmware 2.10.0+), and for any robot that answers `<KJ>`.

### Added
- **RX-80B joints:** the profile has `JOINTS = 10` (head pitch, roll, yaw, three rings, visor, lifter,
  elbow, wrist), the joint telemetry groups (0x10 `p1`-`p10`, 0x20 goals and states), a Dashboard
  layout, and streams on connect. The Joints tab shows a Speed slider per `jog.*` setting and a
  **Calibrate** button (Bob's RC home-switch homing, IDLE only); no CAN id, torque or Zero columns.
- **`sim_rx80b.py`:** a pretend Bob that answers like RX-80B 2.10.0 (modes, the pitch/roll pair,
  calibration gate, host timeout, sweep, E-STOP warning). `py bridge.py --sim rx80b` runs the web
  bridge against it. Tests in `tests/test_rx80b.py`.
- E-STOP shows the robot's warning, if it sends one (RX-80B: the RC mode switch takes Bob back).
  `RobotClient.joint_estop()` and `JointLink.estop()` return it; the bridge's `/api/estop` too.

### Changed
- **The Joints tab follows the robot's profile** (`JOINT_*` in `profiles/base.py`): which setting
  each Speed slider sets, whether there are CAN id, N.m / C and Zero columns, extra buttons
  (CanBench: Scan buses; RX-80B: Calibrate) and the help line. The column "Angle" is now "Now".
- **Any joint count:** JointLink's "all" is the robot's own (`all_mask`, from `<KJ>`), not six.
  Enable all, Disable all, the bridge's `/api/enable` and `/api/disable` without a mask, and the
  test page use it. Mode names come from the profile for robots other than CanBench.
- Joint notes with the same text share one line ("J1, J2, J3: not calibrated...").
- Enable, disable and E-STOP wait up to 3 s: RX-80B changes operating mode on them.

## [0.18.1] - 2026-11-28

Fixes from an independent code review.

### Fixed
- **Home, Zero and actions were undone by the keep-alive:** JointLink resent the last slider pose
  every 0.2 s, so after any slider move a joint went back to it after Home, a sweep started from
  the Actions tab or the web bridge was cancelled, and after Zero the old target (old frame) moved
  the joint. zero() and every action that changes what the joints do now drop the pose.
- **Start sweep could lose joints to a keep-alive already in flight:** the pose is now dropped
  and the action sent under the same lock the keep-alive sends with.
- **Set (CAN id) needs every joint's torque off**, matching CanBench 0.4.0's `setid`;
  SimCanBench too.

## [0.18.0] - 2026-11-28

### Added
- **Sweep test on the Joints tab:** a Sweep tick box per joint picks which joints take part, and
  Start sweep / Stop sweep run it (CanBench's `sweep:MASK` / `stop`). Start refuses, naming the
  joints, while a ticked joint has torque off. `JointLink.sweep(on, mask)` drops the pending and
  last pose first, since the keep-alive would otherwise end the sweep. Moving a joint's slider takes
  only that joint out of the sweep. Mode 4 is shown as SWEEP.
  SimCanBench sweeps like the firmware (mask included); tests for both.

## [0.17.0] - 2026-11-28

The Joints tab after the first bench session with real motors (CanBench 0.2.0).

### Added
- **Speed slider per joint** (`joint.jN.maxVel`, deg/s): sent once it rests 0.3 s, and follows
  changes made on the Config tab.
- **CAN id box and Set button per joint:** runs `setid:N,ID` (RobStride, torque off; the button
  is greyed out otherwise). The box follows the robot's `canId` without overwriting a typed id.
- **Save to SD** button on the Joints tab.
- **Why a joint faulted:** a red line above the table shows each joint's note from `<KJ#>` (the
  fault reason, or its last fault, kept through Clear faults). JointLink fetches the joint table
  as soon as a state changes, so it appears at once.
- `JointLink.param()`, `read_param()`, `set_param()`, `save()`; `JointInfo.note`.
- SimCanBench answers `setid` like the firmware and keeps a fault note; tests for both.

### Changed
- **Target sliders clamp to the joint's endpoints** (`min` / `max` from the config), Ctrl+click
  typing included, and a disabled joint's slider stays inside them while it follows the joint.

## [0.16.0] - 2026-11-28

### Added
- **CanBench** (CAN joints on the T4CONX6, firmware 0.1.0): `profiles/canbench.py`, detected by
  its `joint.*` keys and checked before T4-IMU. Telemetry groups for joint angle, setpoint, speed,
  torque, temperature, state and faults, bus counters and loop diagnostics. Dashboard panels and
  plots. Streams at 20 Hz on connect.
- **Joints tab** (`joints_page.py`) for any robot that answers `<KJ>`. Each joint gets a torque
  switch, a target slider over its endpoints, the measured angle, torque and temperature, and Zero.
  The tab also has Enable all, Disable all, E-STOP, Clear faults, Home and Scan buses. Commands run
  off the render thread, so a robot that doesn't answer can't freeze the window.
- `RobotClient` joint calls: `joints()`, `joint(n)`, `joint_targets()`, `joint_enable()`,
  `joint_disable()`, `joint_estop()`, `joint_zero()`; `models.JointInfo`.
- `joint_link.JointLink`: the connected robot's joints, shared by the Joints tab and the web
  bridge. It keeps state from telemetry and sends targets at most 25 times a second from a worker
  thread (the latest wins). While a joint is enabled it sends the last pose again every 0.2 s:
  the robot holds where it has got to when targets stop for 0.5 s, which would otherwise stop a
  long move partway once the slider stops. Enable drops the old pose, so it can't move a joint
  that was just switched on.
- **Web bridge** (`webbridge.py`; `py app.py --bridge [PORT]`, or headless `bridge.py`). It runs
  on 127.0.0.1:8765 and serves the robot-lamp configurator (or `--page`) at `/` and a test page
  (`web/bridge.html`) at `/test`. The API is `/api/state`, `targets`, `enable`, `disable`, `estop`,
  `zero` and `action`. Requests from other web origins get 403 unless allowed with `--allow-origin`.
- `sim_canbench.SimCanBench`: a pretend CanBench (six simulated joints) that answers the
  firmware's protocol, reading its keys from `../CanBench/src/ConfigParams.def`. `bridge.py --sim`.
- `tests/test_canbench.py`: detection order, the joint table, enable, clamp and move, targets
  ignored while disabled, the reason for a refused enable, zero, telemetry decoding, actions,
  JointLink snapshot, coalescing and keep-alive, and the bridge (state, targets, e-stop, other
  origins refused, the test page).

## [0.15.2] - 2026-11-01

### Fixed
- **`recwav:` rules read** (Orchestron 2.41.0's audio recorder, OR-060): the Events tab took
  `ch21 high = recwav:start` for a problem and `test_shipped_files` refused SDCardTest. `recwav`
  is an action now ("Audio recorder": toggle, start, stop, play), and `rec:` / `recwav:` check
  their word against the firmware's (status too).

### Tests
- `test_recorder_words`: every `rec:` / `recwav:` word the firmware takes, and ones it refuses.

## [0.15.1] - 2026-10-12

### Fixed
- **The Terminal tab shows the boot messages after a Reboot.** It showed nothing: a Teensy hands
  over what it printed while the port was closed the moment the port opens, and pyserial's open
  cleared the receive buffer right then. USB ports now open without that clear (Windows). On
  BallBot the reconnect shows the banner, the config load, Bluetooth and the IMU start; what
  setup prints after that is lost on the board while Windows brings the port back (~2.5 s).
- The Terminal's "opened" line is written only when the port really opened. During a Reboot's
  reconnect the first try usually fails, and it used to say "opened" twice.
- After opening, the app waits 0.1 s for what the robot kept before its first request, so a
  stale reply in it can't be taken for the answer.

## [0.15.0] - 2026-10-12

### Added
- **Terminal tab:** `py app.py --terminal` adds a tab showing what the robot prints on its
  console: boot messages after a Reboot, warnings (amber), errors (red), `[REMOTE]` lines, the
  profiler's reports. While the app holds the COM port no serial monitor can open it, so this
  is the only way to see them while connected. The log runs across reconnects, with a grey line
  where the link closed and opened. It follows the newest line until you scroll up; **Clear**,
  **Copy all**, and **Save** (a text file in `~/.droid_config/terminal/`). Read-only. Over BLE it
  shows only what the robot sends to that port (Orchestron's console is USB). Without the flag
  the app is as before.

### Fixed
- **The app starts again:** 0.14.0's sound-mode tooltip in the rule editor had a line break
  inside its string, so `events_page.py` didn't compile and `py app.py` stopped at a
  SyntaxError.
- **A query reply's echo is no longer taken for a reply.** Orchestron echoes its query replies on the USB
  console (`<QPA1>` when WAV A starts); one arriving while a request waited was returned as its
  answer. Only `<K...>` frames are replies now; the rest is console text.
- A `<` in console text no longer swallows the next frame: a frame ends at a line break or a
  second `<`, so `speed < 5` is text and the frame after it still arrives.

### Tests
- `tests/test_console.py`: text and frames in order, split across reads (a frame, a UTF-8
  character, a frame's `\r` and `\n`); `<` in text; overlong frames; which frames are the
  protocol's; a query echo and console text in the same read as the reply; frames' line breaks
  dropped but the robot's blank lines kept; the line log (partial lines, the app's lines, the
  3000-line cap, Clear, Copy text).

## [0.14.0] - 2026-10-11

### Changed (Orchestron firmware 2.38.0)
- **Random sounds and music are independent.** The firmware now keeps them as two switches, so
  random chatter can run during non-stop music. The rule and activity editors' sound tick-boxes
  gain **norandom** and **nomusic** (while that one is off), next to manual (both off), random and
  music (that one on); the tooltip says so. `audio:norandom` / `audio:nomusic` are new actions
  ("Random sounds off", "Music off"). The action names read "Random sounds / music" and "Random
  sounds / music on / off". `toggleaudio:` is still random or music.

## [0.13.1] - 2026-10-10

### Fixed
- **Enter MTP Mode is hidden while disconnected**, like Reboot and Record. It was only disabled,
  which DearPyGui doesn't grey out, so it looked clickable before there was a robot to send it to.
- **Reboot's tooltip hides with the button.** A hidden button's tooltip attaches to the previous
  visible one, so with MTP hidden too, hovering Connect showed "Restart the robot's board".

## [0.13.0] - 2026-10-09

### Added (Orchestron firmware 2.37.0)
- **Raise or lower a setting:** `set:KEY+=N` and `set:KEY-=N` step a setting by N, and the robot
  stops it at the setting's max or min. The rule and activity editors' "Change a setting" row is
  now the setting, **set to / raise by / lower by**, and the value or step. Rules show it in words
  ("Raise audio.mix.wavB by 5 (stops at its maximum)"). It works anywhere an action does: rules,
  `cycle(...)` items, an activity's `play =`. A step is not a state rule (`set:KEY=VALUE` still
  is): applied again at power-up it would move the setting again.
- **The repeat gesture:** `NAME.repeat` / `pad.N.repeat` fires at the press, then again every
  `button.repeatMs` while the button is held, from `button.longPressMs` after the press (a key's
  auto-repeat). It's in the rule editor's gesture list and reads "press, repeating while held".
  `button.repeatMs` shows on the button config page with the other `button.` keys.

### Changed
- `set:` is checked as the firmware checks it at load: KEY=VALUE, KEY+=N or KEY-=N; VALUE a whole
  number; N a whole number of 1 or more with no sign (`+=0`, `+=x`, `+=-5` are refused). While
  connected, the robot's settings table also checks the setting exists, VALUE is within its
  min..max and N is no more than max - min: a red row, and OK refuses it in the rule and activity
  editors. Offline, the robot does those checks when it loads the file.

### Tests
- `tests/test_eventsini.py`: the volume-button example (`volup.repeat = set:audio.mix.wavB+=5`)
  read, described and written back; relative steps with spaces, in cycles and activities, never
  state rules; the errors (`+=0`, `+=x`, `+=-5`, no `=`, a fraction) and, with a settings table,
  an unknown setting, a step larger than the range, a value out of range, per line in the
  document; `.repeat` on pad and named buttons, `pad.1.repeating` refused. The shipped
  `events.ini` files' `set:` lines are checked against Orchestron's `ConfigParams.def`.

## [0.12.0] - 2026-10-09

### Added (Orchestron firmware 2.36.0)
- **Buttons tab** in the Events tab: the `[buttons]` section, one row per button with its name,
  channel, value as written and a live **DOWN** light. Add, Edit and Delete. A button is a value
  on any channel (`dome = ch3 1900`), so one channel can carry several, like the pad.
- **Capture** in the button editor: hold the transmitter button and press Capture. It takes the
  channel that moved since the editor opened, at its value in us. If nothing has moved yet, it
  waits 4 s for you to hold the button (Learn, for buttons).
- **Named buttons in the rule editor:** "When" offers **Named button**, with the gestures and the
  modifiers as banks (`bank2+happy`). The new **release** gesture is there for pad buttons too.
- **cycle(A, B[, C]):** tick "take turns" under the actions and the 2 or 3 actions become a
  cycle: each time the rule fires it runs the next one. Rules show it in words ("Each time: the
  next of ..."). Test runs the next item each time, as the robot does.
- **The robot's buttons held** (`<KI>`'s new last field) light the Buttons tab and show on the
  Inputs tab. Older firmware doesn't send it: the app then decides from the channel values.
- **Checks as the firmware's:** button names (1-15 letters, digits or `_`, not read as a
  trigger), unique across `[buttons]` and `[modifiers]`, not on the pad's channel, at most 14 a
  channel, 32 in all, on 8 channels. A rule naming a button or modifier the file doesn't define
  is a red row before you save.
- **New actions** in the rule and activity editors: `stopA` / `stopB` stop one player.
  `toggleA:BANK` / `toggleB:BANK` stop that player if it's playing, else play the bank's next
  file (bank 0-10 from a list). `toggleaudio:random` / `toggleaudio:music` turn that sound mode
  on, or back to manual if it's on. `toggleaudio` is not a state rule; `audio:` still is.
- **Rules by sound mode:** the rule editor has a "sound mode" row (manual, random, music) under
  the modes. It writes `when=audio.manual|random`, after the modifiers and `mode.`, as the
  firmware does. Rules show it in words ("when sound mode is music"), as activities do.

### Changed
- The modifier editor refuses a name another modifier or button has, and names over 15
  characters (the firmware's limit).
- An action the firmware would refuse is a red row before you save: an unknown word, a value on
  a word that takes none (`stopA:1`), a bank outside 0-10 (`nextA:11`), an unknown mode or sound
  mode, `toggleaudio:manual`.
- The rule editor says "State rule" only for a channel rule. The firmware re-applies only those
  at power-up and link-up, not a button's `audio:manual`.

### Tests
- `tests/test_eventsini.py`: `[buttons]` read and written, bad and duplicate names, the pad
  channel, the limits, named triggers with gestures and banks, `.release`, `cycle()` and its
  errors, cycles never state rules, a whole file round trip, which buttons are down. The new
  actions (words, descriptions, errors, `toggleaudio:manual` refused, not state rules), rules'
  `when=audio.` with modifiers and modes, and Sparky's music and sounds buttons.
- `tests/test_client_files.py`: `<KI>` with and without the buttons held.

## [0.11.1] - 2026-10-08

### Changed (BallBot firmware 0.7.10)
- **BallBot's default Dashboard buttons include `policy:toggle`**: classic or the learned policy
  drives, the same as a short press on the transmitter's Ch4. Its Actions tab also lists
  `policy:on` / `policy:off` (from the firmware's catalogue). A Dashboard you already customised
  keeps your buttons; right-click an action to pin it.

## [0.11.0] - 2026-10-08

### Added (BallBot firmware 0.7.9)
- **Text keys, with dropdowns.** Settings whose value is a name (`<KX>`): each shows on its page
  and tab as a dropdown of the robot's choices (a text field when it offers none), with what the
  robot did beside it. **Rescan** asks the robot again. BallBot's `ctrl.policy.file` lists `builtin`
  and the learned policies in its SD card's `/policies` folder; a pick loads the file while the
  robot is disarmed (armed: it loads at the disarm) and says so. **Save to SD** keeps it.
  Firmware without `<KX>` shows none. CLI: `texts`, `settext <key> <value>`.
- **Reboot button** in the top bar, for firmware whose action list has `reboot` (BallBot): asks
  first, restarts the board (the robot refuses while armed), then reconnects by itself, over USB
  (once the port is back) or BLE.

### Tests
- `tests/test_client_texts.py`: the text-key commands against a pretend BallBot (choices, rescan,
  load or wait, a missing file, refused values, firmware without them).

## [0.10.0] - 2026-10-07

### Added (Orchestron 2.34.0)
- **Loop profiler on the Dashboard.** A "Loop profiler" section (closed until you open it) shows
  each part of the robot's main loop: calls, average and longest time, its share of the loop,
  how often it runs and its longest gap. Sections whose longest run is 1 ms or more are amber.
  Above the table: the audio interrupt's CPU share and audio memory, now and the max.
  **Profiling on** switches the robot's profiler on or off (it starts off); **Reset** clears the
  statistics. Polled once a second while open (every 3 s over BLE). Hidden on firmware without
  `<KQ>`.

## [0.9.2] - 2026-10-07

### Changed (Orchestron 2.33.0)
- **The events.ini editor takes only events.ini's own forms**, as the firmware now does:
  `buttonN`, `chN.high`, `random:` and `next:` are errors that say what to write instead
  (`pad.N`, `chN high`, `randomA:`, `nextA:`).
- **Modifier names:** only names that read as a trigger are refused (`ch5`, `button3`, `pad`,
  `mode`, `link`); "chin" or "modest" are fine, as on the robot.
- Nothing else needed: the settings pages come from the firmware, so `fx.ring.waveform` 0-3 and
  the retired `rec.switchCh` / `rec.switchMode` follow by themselves, and "audio:random plays
  nothing" arrives in the Events tab's problem list.

## [0.9.1] - 2026-10-06

### Added (BallBot firmware 0.7.2+)
- **T4-IMU Dashboard buttons:** the profile's default Controls are arm / disarm, E-stop, clear
  E-stop, start / stop logging and capture balance offset, from the firmware's `<KA>` catalogue.

## [0.9.0] - 2026-10-06

### Added (Orchestron 2.32.0)
- **Activities tab** in the Events tab: the robot's `[activity.NAME]` sections in words, with
  Add, Edit, Delete and Test now. The editor covers each kind:
  - **an action every so often:** any action, every 20-120 s ...
  - **a playlist:** player, bank, shuffle, the gap between tracks
  - **a pick of sequences:** up to 8, with weights and a no-repeat time
  - **idle motion in AUTO:** servos, rest, swing, duty, intensity, period, pause, slew, how many
    move at once. `sN.*` lines for one servo are kept.
  - **when it runs:** modes, sound mode (manual / random / music) and held modifiers
  - **start at once**, and a seed
  - a preview of the section it writes
- **Move rules up / down** (^ / v on each row). When two rules fire together, the upper one
  runs first.
- **The 2.32 actions in the rule editor:**
  - Change a setting (`set:KEY=VALUE`)
  - Next WAV in a bank
  - Random WAV from a bank *or* a number range (`randomA:2001-2013`)
  - Sound mode music

  Text fields say what they expect. Rules list them in words ("Set audio.mix.master to 50",
  "Random WAV numbered 2001-2013 (A)").
- **`eventsini.py`:** `EventsDoc.activities()` / `set_activity()` / `delete_activity()`,
  `move_entry()`, `Activity` (kind, describe, when parts), `parse_pick()` / `format_pick()`.
  Sequences named by activities count as used.
- **Tests:**
  - activities, moving rules, the new actions
  - comments kept on edit
  - every `events.ini` the Orchestron repository ships (`docs/examples`, `SDCard*`) reads cleanly
    and round-trips byte for byte

### Fixed
- **Editing a preset (and now an activity) dropped the comments at the ends of its lines.** A
  setting that is written again keeps its comment.

---

## [0.8.0] - 2026-10-05

### Added
- **Events tab** (Orchestron 2.31.0+): edit the robot's `events.ini`, what the transmitter's
  switches, sticks and button pad do, without touching the text or the SD card.
  - **Load from robot / Save to robot.** The file goes over `<KF...>` in CRC-checked chunks;
    the robot keeps the old one as `events.ini.bak`, loads the new one at once and reports
    every line it didn't accept. That row turns red, with the reason on hover.
  - **Rules:** every rule in words (*pad button 3 click: Home the servos, in idle / manual*),
    grouped under the file's own comments, with Edit, Test and Delete.
  - **Rule editor:**
    - the trigger (pad button + gesture, channel + position, RC link, mode change)
    - up to three actions, with dropdowns of the card's sequences (`sequences.ini`), WAV files,
      modes and presets
    - modifiers, and the modes it's limited to
    - a preview of the line it writes, and **Test now**
  - **Learn:** move a switch or stick and the editor picks the channel and position (a switch
    end or the middle as low / mid / high, anything else as a value). A live bar shows the
    channel and says when the condition is met.
  - **Fired:** while connected, a row shows *fired* each time its rule runs on the robot
    (`<KV>`).
  - **Modifiers**, **Presets** (as `key = value` lines) and **Settings** (deadband, pad channel)
    tabs; **Inputs** shows all 24 channels live; **Text** shows the whole file.
  - **Open file... / Save file... / New** work offline, for a card in a card reader.
  - A load / edit / save changes only the lines you edited: comments, blank lines and the order
    stay as you wrote them.
- **`eventsini.py`:** the events.ini model, pure and round-trip safe.
- **`events_page.py`:** the tab, kept out of `app.py`.
- **`client.py`:** `inputs()`, `wav_files()`, `read_file()`, `write_file()`, `events_report()`,
  `rule_notices()`, `set_notice_handler()`. `protocol.py` routes `<KV,line>` notices like
  telemetry, so they are never taken for a reply.
- **Tests:** `tests/` (run `py -m unittest discover tests`), standard library only:
  - the events.ini model
  - the file commands against a simulated robot, including the firmware's 63-character frame
    limit and a damaged upload

### Changed
- The Actions tab says `events.ini` (Orchestron 2.30.0 replaced `buttons.ini`).

---

## [0.7.0] - 2026-10-05

### Added
- **Controls panel on the Dashboard:** action buttons above the telemetry.
  - **Starting set:** the profile's `DASHBOARD_CONTROLS`. Orchestron starts with Record, Stop
    everything, Home and the four modes.
  - **Pin:** right-click any button in the Actions tab, or type an action and press **Pin**.
  - **Unpin:** right-click a Dashboard button. **Reset** goes back to the defaults.
  - **Saved** per robot in `~/.droid_config/controls_<robot>.json`.
  - The panel hides while disconnected, and for firmware without `<KA>`.
- **The Record buttons turn red** while a take is running, in the top bar and on the Dashboard.

---

## [0.6.0] - 2026-10-05

### Added
- **Actions tab** (firmware with `<KA>`, Orchestron 2.27.2+):
  - one button per entry in the robot's action list, grouped (Recorder, Robot, Audio, Sequences)
  - a box that runs any action in the robot's `buttons.ini` vocabulary (`seq:wave`, `wavA:2001`,
    `mode:control` ...)
  - the result shows in the confirm line. `client.actions()` / `client.run_action()`; CLI
    `actions` and `action <command>`.
- **Record button** in the top bar when the robot lists `rec:toggle`. It reads **Stop
  recording** during a take, with the take time (`REC 0:42 / 10:00`) or `writing NN%` beside it.
  - The state comes from the new Orchestron `rec` telemetry group while the dashboard streams.
    Otherwise the app polls `rec:status` once a second, so a take started from the transmitter,
    or ended by its time limit, still shows.
- **Orchestron `rec` telemetry group:** `recState`, `recFrames`, `recMs`, `recLimitMs`, `recPct`.

### Changed
- **Telemetry groups can require a firmware version** (profile `TELEMETRY_MIN_FW`). Orchestron
  firmware before 2.27.2 echoed a requested-but-unimplemented group bit without its fields, which
  shifted the rest of the frame. So the app no longer asks those boards for `rec`, and its
  checkbox is greyed out.

---

## [0.5.2] - 2026-10-04

### Changed
- **Orchestron channel telemetry is labelled `ch1`..`ch12`**, as the transmitter numbers them
  (firmware 2.26.0 numbers every channel setting that way; RC PWM IO1 = ch1). It was `ch0`..`ch11`.

---

## [0.5.1] - 2026-10-04

### Changed
- **Orchestron 2.25.0 detection.** The firmware regrouped its keys into ConfigApp pages (`audio`,
  `fx`, `servo`, `react`, `neo`, `rc`, `button`, `rec`, `pin`, `serial`), so the profile also
  recognises the new `fx` and `react` prefixes. `stormtrooper` still detects older firmware.
- Orchestron 2.25.0 sends scale in `<KN>` and descriptions over `<KD>`, so its pages get the scaled
  column and tooltips with no profile table. The fallback `SCALE` table is frozen at the old key
  names; the stale `noise.overSubtraction` entry is gone.

---

## [0.5.0] - 2026-10-01

### Added
- **Parameter descriptions in the row tooltip.** BallBot firmware v0.6.94 answers `<KD##>` with a
  key's one-line description (`client.describe_text()`):
  - **When fetched:** in the background for the page on screen, one key per io job, so an edit
    queued meanwhile isn't held up. Nothing is fetched at connect, so connecting over BLE is as
    fast as before.
  - **Cache:** `~/.droid_config/desc_<profile>_<fw>.json`, fetched once per robot and firmware
    version.
  - **Older firmware:** it answers with an error frame; the app stops after that first request
    and shows key, id and range as before.

### Changed
- **Pages and sub-tabs follow the firmware's key order**, not alphabetical. BallBot v0.6.94 lists
  `ctrl`, `est` and `cal` first. This also changes the page order on RX-80B and Orchestron, to
  their `ConfigParams.def` order.
- The id-0 `none` placeholder is hidden.
- T4-IMU detection also recognises the v0.6.94 key prefixes (`ctrl`, `est`, `drive`, `diag`).
  The `SCALE` fallback table keeps the old key names, since it only serves pre-v0.6.83 firmware.

---

## [0.4.0] - 2026-09-28

### Changed
- **Display scales come from the firmware, not from the app.** `<KN>` descriptors may now carry a
  6th field, the key's display divisor (`<KN##,min,max,val,key,scale>`; BallBot T4-IMU v0.6.83+).
  When present it is authoritative: `ParamInfo.fw_scale`, and `models.FW_SCALE` for the value
  column, both filled by `refresh_params()`. A new scaled key in firmware therefore shows
  correctly with no app change. Firmware that does not send it (Orchestron, RX-80B, BallBot
  before v0.6.83) falls back to the profile `SCALE` table exactly as before.
- T4-IMU profile `SCALE` is now a frozen fallback for pre-v0.6.83 firmware and should not be
  extended (it replaces the per-key additions made in 0.3.2).

## [0.3.2] - 2026-09-28

### Added
- **T4-IMU profile: display scales for the BallBot v0.6.82 LQR keys** - `est.alpha` (x1000),
  the eight `lqr.kx*` / `lqr.ky*` gains (x10) and `lqr.outScale` (x1000). The remaining new keys
  (`control.shadow`, `control.swapMs`, `est.rate100`, `lqr.phiErrMax`, `sysid.mode`,
  `sysid.ditherAmp`) are unscaled integers and need no entry.

## [0.3.1] - 2026-09-15

### Fixed
- **Unplugging the USB cable left the app stuck "Connected", and Disconnect hung it.** Four
  separate faults, all on that one path:
  - **Deadlock (regression, v0.3.0).** `state.lock` is a plain `threading.Lock`, and
    `job_disconnect()` called `_reset_plot_buffers()` - which takes the lock - from inside a
    `with state.lock:` block. The first press of Disconnect blocked the io worker forever, so
    every later job queued behind it and the app appeared frozen. The nesting is gone and the
    lock is now an `RLock`, since a coarse state lock guarded by many `with` blocks makes this
    easy to reintroduce.
  - **A dead link was invisible.** `SerialTransport._read_loop` swallowed the error and let its
    thread die silently, and pyserial's `is_open` stays `True` after the device is gone, so
    nothing could tell "idle" from "unplugged". Transports now mark themselves failed and report
    it through a new `set_on_lost()` callback; `is_open` honours that flag. The app tears the
    connection down by itself and shows `Connection lost - ...`.
  - **Teardown gave up half way.** `job_disconnect()` ran `stream(0)` before `close()`; on a dead
    port that write raises, so `close()` never ran and the state block that clears
    `connected` was skipped - leaving a live Disconnect button that did nothing. Teardown is now
    one shared `_force_disconnect()` with every step independently guarded, so it always
    finishes and always releases the port.
  - **Backlog after the failure.** Queued requests each waited out the full 1.5 s timeout.
    `Protocol.request()` now fails fast on a link known to be down, and all jobs plus
    `flush_dirty()` check the link first (pending edits are dropped, since they can never land).
- **BLE link loss is detected too**, via bleak's `disconnected_callback`, and failed BLE writes
  now surface instead of vanishing into a fire-and-forget future.
- **A failed connect no longer leaks the port.** If `ping`/`refresh_params` failed after the
  transport opened, the transport stayed open and held the COM port against the next attempt.

### Verified
- Development testing used a fake "yankable" transport (nested lock does not deadlock; unplug is
  self-detected and torn down; Disconnect works on a dead link and a healthy one; jobs go inert
  afterwards), since this machine could not reproduce a real Windows unplug.
  **Confirmed on hardware 2026-09-15**: pulling USB mid-session is now detected and recovers.

---

## [0.3.0] - 2026-09-15

### Added
- **Profile-driven Dashboard** - restores the richer layout the per-project tools had, without
  giving up the universal design. A profile may now define `DASHBOARD` with `panels`
  (titled groups of labelled, individually formatted fields), `plots` (rolling line plots) and
  `state_labels`. Profiles without it keep the generic flat grid, verified unchanged for
  Orchestron (32 fields) and RX-80B (17 fields).
- **T4-IMU dashboard**: 8 panels (Attitude, Rates, Velocity command vs actual, Control output,
  Motors, Encoders, Loop health, SBUS) and 3 rolling plots (Attitude; Velocity command vs actual;
  Control output - balance vs velocity). The last two are the pair that matter when tuning stops
  and drift. Plots buffer 400 points per series and use the firmware `ms` field as the time base
  rather than UI wall-clock, so a laggy render loop cannot distort them.
- Panels and plot series whose telemetry group is unchecked are dropped automatically, so the
  spec never has to agree with the group mask.

### Fixed
- **T4-IMU state was mislabelled.** Its telemetry `state` is `BtStateCode()` in the firmware
  (0=SAFE 1=LOOP-ON 2=ARMED 3=E-STOP 4=TILT), not the family's 0..3
  IDLE/MANUAL/CONTROL/AUTO - so the dashboard showed an **emergency stop as "AUTO"**, and a tilt
  trip as "?". Correct labels and colours restored (E-STOP red, TILT orange), carried in the
  profile where the divergence belongs.

---

## [0.2.0] - 2026-09-15

### Added
- **BLE transport restored** (`transport.py` `BleTransport`) - connect wirelessly to HM-10 class
  modules ("DSD TECH"), currently BallBot/T4-IMU's `bt.*` link. Runs a private asyncio loop on
  its own thread behind the same synchronous `Transport` interface, so the protocol/client/GUI
  layers are unchanged. Ported from the retired BallBot-only client (BallBot repo, commit
  `daf6f83`: `T4-IMU/tools/ballbot_gui/transport.py`), where it was hardware-verified over BLE
  including while the robot was actively balancing. Writes are chunked to the HM-10's 20-byte MTU.
- **GUI**: `BLE` checkbox in the connect bar swaps the COM-port picker for a BLE device picker,
  with a `Scan` button. Scanning runs on the io worker (it blocks ~8 s) and preselects the HM-10
  if it advertises its default name.
- **CLI**: `--ble`, `--address <MAC>`, `--name <advertised name>` (default `DSD TECH`), and
  `--scan-ble` to list nearby devices and exit. Without `--address`, connects by name.
- `bleak>=0.22` added to `requirements.txt` (API verified against the installed 3.0.2:
  `find_device_by_address` / `find_device_by_filter` / `write_gatt_char(response=False)` /
  `start_notify` all still present with compatible signatures). A missing bleak is reported as a
  readable message rather than a traceback.

### Fixed
- **T4-IMU profile scale table** (`profiles/t4imu.py`): added three BallBot keys whose firmware
  storage is scaled but were showing raw integers in the scaled-value column:
  `velocity.brake` (x100, 150 = 1.50x — firmware v0.6.77), `velocity.leanMax` (x10, 40 = 4.0 deg
  — firmware v0.6.80), and `turn.slipRatio` (x100, 35 = 0.35 — pre-existing gap). Display-only:
  sliders/inputs still edit and send the raw integer. Found by auditing every firmware
  `ConfigParams.def` entry whose description declares an xN scale against the profile.

## [0.1.0] - 2026-09-06

Initial release. One shared config/telemetry app for the whole
Orchestron/RX-80B/T4-IMU robot family, replacing three near-identical
per-project copies (`orchestron_link`, `rx80b_link`, `ballbot_gui`).

### Added
- `<K...>` protocol client (`framing.py`, `transport.py`, `protocol.py`, `client.py`) - generic across all three robots.
- Dear PyGui desktop app (`app.py`): paginated Config tab (pages derived purely from key-namespace prefixes, no per-project curation), search box, Dashboard tab with live telemetry streaming.
- Headless CLI REPL (`cli.py`) for scripting/smoke tests.
- Robot auto-detection (`profiles/`): after the `<KC>`/`<KN##>` param sweep, matches discovered key prefixes against each robot's signature prefixes (`hero`/`lift` for RX-80B, `stormtrooper` for Orchestron, `balance`/`velocity`/`turn`/`kin`/`phys`/`cal`/`imu`/`move` for T4-IMU) to pick the correct telemetry field layout and scale table - no firmware changes required to identify which robot is connected.
- Explicit send/confirm status feedback: a slider/input edit shows "... sending key = value" immediately, then "\u2713 confirmed key = value" once the board actually replies, or "\u2717 REJECTED" on error.
- Persistent "unsaved changes" banner - config edits are live/RAM-only until "Save to SD" is clicked; the banner clears on Save or Reload.
