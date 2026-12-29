# Architecture

## Overview

A single Python config/telemetry tool that talks to any robot in the
Orchestron/RX-80B/T4-IMU/CanBench family over the shared `<K...>` serial protocol. One
app instead of three near-identical copies - the protocol, config paging, and
GUI are 100% generic; only the telemetry field layout and scale table differ
per robot, and those live in `profiles/`.

## Wire protocol

Angle-bracket framed commands over USB serial (115200 baud), BLE (HM-10 class
module, transparent UART bridge) or Wi-Fi (a TeensyLink module on the robot's USB port, which
serves its USB serial as raw TCP on port 2323), category letter
`'K'` ("keys" - config keys), matching each firmware's `CommandProtocol.hpp`:

```
<KP>          -> <KP,fwIntVersion>          ping / liveness; Orchestron 2.47.0+:
                 <KP,fwIntVersion,format,name,board,features,joints>
<KC>          -> <KC,count>                 number of config keys
<KN##>        -> <KN##,min,max,val,key[,scale]>  descriptor of key id ##; scale = display divisor (optional)
<KD##>        -> <KD##,text>                     one-line description of key id ## (BallBot v0.6.94+;
                                                 older firmware answers <KE##,1> and is not asked again)
<KG##>        -> <KG##,value>               get value of key id ##
<KS##,value>  -> <KS##,value> | <KE##,code> set value (live, RAM only)
<KW>          -> <KW,1|0>                   write config to SD (config.ini)
<KL>          -> <KL,1>                     reload config from SD
<KT>          -> <KT,ms,mode,mask,...>      one telemetry snapshot
<KR##[,mask]> -> <KR##,mask> then <KT,...>  stream at ## Hz (0=stop); mask = the telemetry groups to send
<KM>          -> <KM,1|0>                   is MTP on (the SD card on USB); <KM1> / <KM0> switch it on / off
<KA>          -> <KA,count>                 number of actions (Orchestron 2.27.2+, BallBot, CanBench, RX-80B)
<KA##>        -> <KA##,group,label,command> one of them, for the Actions tab
<KA,command>  -> <KA,1|0,message>           run one, listed or not: rec:toggle, seq:wave, mode:auto, stop ...
<KE##,code[,why]>                           instead of a reply: 1 no such key or message, 2 value refused
```

BallBot 0.7.9+ adds text keys: settings whose value is a name, not a number (`ctrl.policy.file`,
the learned policy to load from the SD card). Their ids are their own, not `<KN##>` ids:

```
<KX>                  -> <KX,count>                               number of text keys
<KX##>                -> <KX##,key,value,choices,status,description>  the robot rescans the choices
<KXO##,i>             -> <KXO##,i,choice>                         choice i (e.g. a policy file)
<KXS##,value>         -> <KXS##,1|0,value,status>                 set (RAM; <KW> saves it); 0 = stored,
                                                                  not applied yet - the status says why
<KE##,2>              the value is not letters, digits, - _ . (at most 31)
```

A text key sits on the page and tab its dotted name gives, after that tab's numbers (where the
robot writes it in `config.ini`): a dropdown of its choices, or a text field when it has none.
Firmware without `<KX>` answers with an error frame and shows no text keys.

**Reboot.** A firmware whose `<KA>` catalogue has a `reboot` action gets the top bar's Reboot
button: `<KA,reboot>`, then the app drops the link, waits for the robot (USB: until its port is
back), and connects again.

**Console text (Terminal tab, `py app.py --terminal`).** On USB the robot's console
(`Serial.print`) shares the port with the replies. `framing.py` returns it in order with the
frames, and `protocol.py` sends to the console handler everything that isn't a `<K...>` frame
(`K` then a capital): the text, and the other sets' frames the firmware echoes there (`<QPA1>`). Those
used to be taken for replies, so a `<QPA1>` arriving during a request was returned as its
answer. A frame never holds a line break or a second `<`, so a `<` in console text comes back
as text; a `<K...>` frame's own `\r\n` is dropped with it.

Boot messages: while no program has the port open, a Teensy keeps its first four chunks of
output (each burst of prints, up to 2 KB) and drops the rest until a host reads. It hands them
over the moment the port opens, which is just before pyserial's open clears the receive buffer,
so `transport.py` opens without that clear (Windows). The console handler is set before the
port opens, and the "opened" line goes in from `set_on_open()`, ahead of that text. Measured on
BallBot after Reboot: Windows lists the port again after 0.3 s but opens it only ~2.5 s after the
reset; the reconnect shows the banner through the IMU's detection, and the rest of setup (printed
while no one could read) is lost. Seeing all of it needs the firmware to wait for the port or keep
a boot log.

Orchestron 2.31.0+ adds, for the Events tab:

```
<KI>                  -> <KI,linkUp,pad,us1..us24[,held]>  inputs now (Learn, live bars; held: 2.36.0+)
<KFL> / <KFL##>       -> <KFL,count> / <KFL##,name>  WAV files
<KFR,name,offset>     -> <KFR,offset,total,hex>      read 96 bytes (total -1 = no file)
<KFO,name,size>       -> <KFO,size>                  start an upload (events.ini, sequences.ini)
<KFW,hex>             -> <KFW,received>              28 bytes a chunk (inbound frames <= 63 chars);
                                                     61 and 127 from 2.47.0 on
<KFC,crc32>           -> <KFC,size>                  CRC matches: written, old file kept as .bak
<KFX>                 -> <KFX>                       drop an unfinished upload
<KU> / <KUR>          -> <KU,rules,problems>         last load's report (<KUR> reloads first)
<KU##>                -> <KU##,line,text>            problem ##
<KV1> / <KV0>         -> <KV1> / <KV0>, then <KV,line> each time a rule fires (routed like telemetry)
<KE0,code>            3 file not allowed, 4 SD busy, 5 upload refused, 6 SD write failed
```

Orchestron 2.34.0+ adds the loop profiler, for the Dashboard's "Loop profiler" table (polled once a
second while it is open, every 3 s over BLE):

```
<KQ>                  -> <KQ,sections,on,auto,cpu,cpuMax,blocks,blocksMax,blocksTotal>
<KQR> / <KQE1> / <KQE0> -> as <KQ>, after a reset / switching it on / off
<KQ##>                -> <KQ##,name,calls,durMin,durAvg,durMax,periodMin,periodAvg,periodMax>  (us)
```

Firmware without it answers `<KQ>` with an error, and the panel stays hidden. The profiler is
the shared `LoopProfiler` library, so RX-80B and T4-IMU get the same panel when they take it.

Orchestron 2.36.0+ adds one last field to `<KI>`: the named buttons held now, a decimal bitmask
(bit i = the i-th `[buttons]` line the robot loaded, in file order). `client.inputs_and_buttons()`
returns it (None from older firmware); `inputs()` is unchanged. The Buttons tab maps the bits to
the lines of the file the robot loaded, leaving out lines it refused; a line edited since, or
older firmware, is decided from the channel values (`eventsini.buttons_down()`, with
`button.deadband` converted to us from the robot's settings).

Line numbers are 1-based file lines. The Events tab keys problems and fired notices to the
line objects of the file the robot loaded, so they stay on the right row while you edit.

CanBench (CAN joints, firmware 0.1.0+) adds joints. Angles are tenths of a joint degree; the
full reference is CanBench `docs/PROTOCOL.md`:

```
<KJ>                  -> <KJ,count,enabledMask,mode>
<KJ#>                 -> <KJ#,label,state,pos,min,max,home,goal,note>   joint # (1-6)
<KJN>                 -> <KJN,n1,...,n6>        names, "" = none (CanBench 0.5.0+; set as text keys, <KXS##,name>)
<KJP,a,b,c,d,e,f>     -> <KJP,mask>             targets; empty field = leave that joint; clamped
<KJE,mask>            -> <KJE,enabledMask,why>  torque on, starting from where each joint is
<KJD,mask>            -> <KJD,enabledMask>      torque off (CanBench 0.5.0+: a soft release first)
<KJL>                 -> <KJL,tables,blocked,status>  jointlimits.ini as loaded (CanBench 0.6.0+)
<KFR/KFO/KFW/KFC/KFX> files on the SD card, as Orchestron (CanBench 0.6.0+: jointlimits.ini)
<KJX>                 -> <KJX,1[,message]>      e-stop (CanBench 0.9.2+: hold with torque on; a press
                                                0.3 s or more later lowers; <KA,clear> ends it)
<KJZ,#>               -> <KJZ,#,zero> | <KE0,2> this angle becomes 0 deg
<KJR>                 -> <KJR,recState,frames,ms,recFile,playState,playName,playMs,playDurMs,playMask,
                          logState,logRows,logFile[,playMsg]>   the board's recorder, player and logger (0.7.0+)
<KJA>                 -> <KJA,state,style,mask,ms,amount,pace,msg>   AUTO on the board (0.9.0+)
```

A robot that answers `<KJ>` gets the Joints tab (`JointLink.attach()` decides on connect).

Key ids are positional indices into the firmware's `ConfigParams.def` -
append-only, never reordered. The app re-learns the full key map every
connection via `<KC>` + a `<KN##>` sweep; nothing is hardcoded client-side.

### Link format 1 (Orchestron 2.47.0+)

The firmware's `docs/UNIFIED_LINK.md` is the reference. What the app does with it:

- **Who**: six fields or more in `<KP>` (`profiles/identity.py`). Format, name and features choose the
  profile and the tabs (`profiles.shows(FEAT_...)`, `app.tabs_shown()`). A higher format or an unknown
  name: settings only, nothing else is asked. One field: older firmware, chosen by its settings as below.
- **Modes**: 1 is TEST, 4 AUTONOMOUS. A profile's `MODE_WORD` is what `mode:` calls mode 1. `compat.py`
  makes `mode:manual` / `mode:test` and `servo.*` / `joint.*` the same: `RobotClient.command_for()` puts
  every action in the robot's words on the way out; pins and files are never rewritten on the PC.
- **TEST** (`TEST_MODE`): the radio can't stop the droid, and it stays in TEST when the link goes. The
  banner's Stop and IDLE run on their own thread (`action_now()`), so a job in the queue doesn't hold them
  up, and they end what was asked for earlier: a queued action or a Pad button's next one carries a
  `wanted()`, asked inside the request lock just before the bytes go out (`Protocol.request()`, `NotSent`).
  A modal window covers the banner, so each has its own Stop. The mode is read before disconnecting; only
  a robot that says it left TEST is let go. No answer from one last heard in TEST: read again, then ask anyway.
- **Status**: telemetry group `0x40000`, always streamed. Firmware up to 2.46.0 keeps the lowest 8 bits of
  a mask, so it is never asked for more.
- **Frame length**: `Protocol.frame_max` (127, or the profile's `FRAME_MAX`, 63 for older Orchestrons; None
  for the others). A longer frame would get no reply, so it is refused before it is sent.
- **events.ini**: `eventsini.MODES` / `MODES_TEST` are the two vocabularies, both always read.
  `EventsDoc.fit()` puts a file in an older robot's words when it is saved to one.

## Orchestron 2.50.0

- **Features** 0x80 (AUTO's list) and 0x200 (takes and logs) are asked with `profiles.has()`: False for firmware that
  doesn't say. `profiles.shows()` is True there, for what older firmware may have too.
- **Card**: `client.takes_and_logs()` = `<KFT>`, then `<KFT##>` each. The robot forgets the list after a minute: it is
  asked again once. Error 4 while a take plays or is recorded. `<KFL>` lists WAV files on Orchestron, takes on CanBench.
- **AUTO**: `client.auto_algorithms()` = `<KJA##>`; empty for CanBench. Its text may hold commas.
- **Joint mask** in `<KJR>` and `<KJA>`: bits 0-7 S1-S8, then `seqfile.JOINTS` in order.
- **After sequences.ini is written** `<KUR>` loads it with events.ini; a sequence that didn't load is a problem on line 0.
- **`auto:on,4`**: the comma is the action's when only a number follows (`eventsini._split_top()`), also in `cycle()`.
- **Joints the droid hasn't got** are left out of a sequence, and one with nothing else is refused. The app goes by
  `joint.*.enabled` and `serial.head.enabled` (`motion_page.absent_joints()`), not by wrong ports or motor ids.
- **`homemotors`** needs `pad.N`, a `[buttons]` button or a channel (`Rule.homing_problem()`, the firmware's
  `MayHomeMotors()`). 2.49.0 and 2.50.0 refuse the `[buttons]` button, 2.50.1 takes it. The app doesn't warn about the
  older two: neither has run on a board.

## Module layout

| File | Responsibility |
|---|---|
| `framing.py` | Byte-level `<...>` frame reader, mirrors the firmware's `SerialPacket.hpp`; returns the console text between frames too |
| `transport.py` | `SerialTransport` (pyserial), `BleTransport` (bleak, HM-10) and `TcpTransport` (Wi-Fi: a TeensyLink module; IPv4 lookup, keepalive, replies up to 4 s late through `reply_timeout`) behind a `Transport` ABC |
| `protocol.py` | Request/reply correlation + telemetry routing on top of a transport; everything not `<K...>` to the console handler. A `<KN##>` / `<KG##>` / `<KS##>` / `<KD##>` reply about another key than the one asked is a late one and is dropped. `request_apart()` (for `<KL>`, which CanBench answers only after its joints let go) waits for its reply by tag without holding up other requests, so an E-STOP goes out meanwhile |
| `console.py` | `ConsoleLog`: the console text as lines (thread-safe, last 3000), with the app's own link lines |
| `terminal_page.py` | The Terminal tab (`--terminal`): the log, following the newest line; Clear, Copy all, Save |
| `client.py` | `RobotClient` - high-level API: settings, telemetry (`snapshot()`: one frame, for the caller only), actions, text keys, card files, joints; `who` = what `<KP>` said |
| `models.py` | `ParamInfo`, `TextInfo`, `TelemetryFrame` - reads scale/telemetry layout from `profiles.active` |
| `pages.py` | Turns the flat param list into nav pages, purely from key-prefix structure |
| `profiles/` | Per-robot telemetry layout + scale table + signature keys + optional Dashboard spec (see below); `identity.py` reads `<KP>`, `orchestron1.py` is Orchestron 2.47.0+ |
| `app.py` | Dear PyGui desktop UI: the window, connecting, the Config, Dashboard and Actions tabs, the TEST banner; the other tabs have a file each |
| `cli.py` | Headless REPL for scripting/smoke tests |
| `eventsini.py` | Orchestron's `events.ini` as an editable, round-trip-safe document (no UI, no I/O): rules (incl. named-button triggers and `cycle()`), buttons, modifiers, presets, activities, and the firmware's checks |
| `events_page.py` | The Events tab: rule / button / modifier / activity editors, Learn and Capture, live inputs and button lights, fired markers, move up/down, robot load/save |
| `motion_page.py` | The Motion tab (Orchestron): takes and logs on the card, recorder, AUTO, `sequences.ini` as text. Its robot jobs run one at a time on a short-lived thread, so a long download doesn't hold up the others; `<KJR>` is polled twice a second (once while another tab is open, every 2 s on BLE) |
| `seqfile.py` | Orchestron's `sequences.ini` (no UI, no I/O): `SeqFile` keeps bytes, line ends and encoding; `check()` finds what the firmware (droid-libs Sequencer 1.3 and `JointNames.cpp`) would refuse; `add_line()`, `set_key()` |
| `joint_link.py` | `JointLink`: the connected robot's joints as plain data (`snapshot()`: also each joint's `maxVel` / `maxAcc` from the profile's `JOINT_SPEED_KEYS` / `JOINT_ACC_KEYS`), state from telemetry; targets coalesced to 25 per second on a worker thread; enable, disable, e-stop, zero, actions. The gravity hold (CanBench 0.10.0+, known by its `arm.hold.maxVel` setting): the `hold` action says which joints (`held_mask`), asked with the table; those take no targets and none is kept for them. With `arm.hold.auto` = 1 (0.12.0+, `auto_hold`) a new target does move a held joint, and its stored target goes once `<KJP>`'s answer leaves the joint out; one not sent for 0.35 s (the robot takes a repeat after 0.5 s for a command) goes out only after asking `hold` |
| `joints_page.py` | The Joints tab: torque switch, target slider, angle, torque / temperature, Go to Home / 0 (`go_to_target`: a target inside the endpoints) and Set zero per joint; PC takes (Record, Play); commands on short-lived threads |
| `pad.py` | The Pad's logic (0.30.0, no UI): `PadButton` (label, actions, gap), `pad.json` per robot (`load_pad` / `save_pad`), `default_pad` from the gestures in `sequences.ini`, `PadRunner` (one button's actions in a row on a thread; after `seq:`/`play:` waits for `<KJR>` playState 0, or the sequence's length without it; a new button or `stop()` ends it); presets (0.31.0): `preset_name` (`pose_` prefix), `pose_from_snapshot` (live angles from `JointLink.snapshot`), `preset_section` (a one-pose `[sequence.pose_NAME]`, held 500 ms), `add_preset_button` |
| `pad_page.py` | The Pad tab: the button grid (click runs, right-click edits, moves, deletes), the editor, Stop (`stop` to the board); actions go through `JointLink.action` on a robot with joints, else `run_action`; Save pose as preset writes the local `sequences.ini` and uploads it when no joint has torque (at once, or at the next park) |
| `board_panel.py` | The Joints tab's Board rows (CanBench 0.7.0+, shown when the robot answers `<KJR>`): record, play and log on the board (status polled twice a second, with the player's last word from CanBench 0.7.3), list (by itself on connecting and after each new take or log, torque off) and download the card (`<KFL>`, `<KFR>`), make a sequence from takes (`takeproc.process`), Import JSON from Motion Studio, upload `sequences.ini`, `seq:NAME`; the gravity hold (`hold:on` / `hold:off`); card and file jobs on a thread, one at a time |
| `takeproc.py` | Takes into sequences, no UI: `Track` (the five curves, the Python twin of CanBench `KeyTrack`), `Motion` (per-joint keys on one timeline), `smooth` (Gaussian-weighted local line, cutoff in Hz), `trim_still`, `simplify` (greedy worst-frame key insertion per joint to a tolerance, within the Sequencer's 4096 steps (256 before 0.24.1) and the editors' 200 poses and 0.1 s; `MAX_INI_BYTES`, CanBench's 128 KB sequences.ini), `retime`, `trim`, `concat`, `layer`; `sequence_ini` / `put_sequence` / `read_sequences` (the board's step rules) and `motion_json` / `motion_from_json` (Motion Studio); `py takeproc.py REC_001.csv ...` from the command line |
| `takes.py` | Takes: `TakeRecorder` keeps p1..pN from every frame (via `JointLink.add_listener`) and saves `takes/<robot>/REC_NNN.csv` in Orchestron's take format (`ms,j1,...`, tenths of a degree); `TakePlayer` sends a take as targets at 50 Hz after a slow move to its first pose |
| `webbridge.py` | `WebBridge`: HTTP on 127.0.0.1 (ThreadingHTTPServer). Serves a page at `/` and `web/bridge.html` at `/test`, and the `/api/*` calls on the shared `JointLink`. Other web origins get 403 unless allowed. `read_only`: only state, disable and e-stop. `/api/state` adds a `bridge` block (version, readOnly, targetHz, targetsSent, keepalivesSent) |
| `bridge.py` | The web bridge without the GUI: `--port COMx`, `--sim`, `--list`, `--http PORT`, `--page`, `--allow-origin`, `--read-only`, `--save-ini FILE` (the robot's settings + `sim.jN.pos`), `--sim-ini FILE` |
| `sim_canbench.py` | `SimCanBench`: a `Transport` that answers like CanBench (six simulated joints), keys read from `../CanBench/src/ConfigParams.def`; `load_ini()` takes a config.ini's settings and start angles; a pretend SD card for `<KF…>` and `jointlimits.ini` (0.23.0); the board's recorder, player (follow law as CanBench 0.9.4, lead-in, arrive at the end, `sequences.ini` by the board's rules), logger, `<KJR>`, `<KFL>` and the torque-on refusals (0.24.0) |
| `drive_page.py` | The Drive tab (CanBench 0.8.0+): bench mode, `drive:vel` at 10 Hz only while a button or key is held, one stop on release |
| `sim_rx80b.py` | `SimRx80b`: the same for RX-80B 2.10.0 (Bob, ten joints), for `bridge.py --sim rx80b` and the tests |
| `web/bridge.html` | The bridge's built-in test page: a slider per joint, E-STOP (also Esc) |
| `version.py` | The app's version, the only place it is written |
| `sim_orchestron.py` | `SimOrchestron("2.46.0")` / `("2.47.0")` / `("2.50.0")`: a `Transport` that answers like that firmware (settings, actions, modes and status, joint names, `events.ini` upload and its check of modes and settings, frame limits); `who=` for another format, name or feature set. Settings from `../Orchestron-unified/src/ConfigParams.def` if it is there |
| `compat.py` | Words that mean the same on older and newer firmware: `mode:manual` / `mode:test`, `servo.*` / `joint.*` |
| `envelope.py` | Coupled limits: `jointlimits.ini` parse / format, `learn()` from recorded poses, `apply()` the per-tick rule (the reference for CanBench `src/JointLimits.cpp`) |
| `limits_page.py` | The Limits tab: record, learn, map, send / read `jointlimits.ini` |
| `tests/` | `py -m unittest discover tests`: the events.ini model, file commands, text keys and the console text against simulated robots; `test_takeproc` (curves, smoothing, simplify, joining, the ini and JSON round trips), `test_board_takes` (record, play, sequences, the log on the simulated board), `test_board_panel` (the Board rows without a window), `test_seqfile` and `test_motion_page` (the Motion tab without a window), `test_orchestron` and `test_orchestron_app` (2.46.0 and 2.47.0, and that the other robots come up as before), `test_canbench` and `test_rx80b` (joints and the web bridge), `test_wifi` (the Wi-Fi link and late replies). The bridge tests use web port 18765, so don't run `test_canbench` twice at the same time |

## Config paging is fully generic

The firmware's parameter table has no notion of sections - just a flat list
of `(id, min, max, value, key)`. Keys are consistently dotted/namespaced, so:

- the page name is the *first* dotted component (`sbus`, `hero`, `m`, `lift`, `balance`, ...)
- a page gets sub-tabs automatically if its params have more than one distinct
  *second* component (e.g. `m.headR.*` vs `m.tRing.*`)

No per-project curation table. A new key prefix appended to any project's
`ConfigParams.def` shows up correctly with zero changes to this app.

## Robot auto-detection (`profiles/`)

Telemetry is the one thing that isn't generic - each firmware's
`EmitTelemetry()` bakes in a fixed field layout per bitmask group, and that
layout differs per robot. `profiles/<robot>.py` defines, per robot:

- `NAME` - display name
- `SIGNATURE_PREFIXES` - key prefixes unique to that robot (e.g. `hero`/`lift`
  for RX-80B, `stormtrooper`/`fx`/`react` for Orchestron, `balance`/`velocity`/... for T4-IMU)
- `SCALE` - display divisor per key (raw wire value / divisor = human value). **Fallback only**: a
  firmware that sends `scale` in `<KN>` (BallBot v0.6.83+) is authoritative, so the table is only
  used for firmware that doesn't yet. Goal: every firmware sends it and these tables go away.
- `TELEMETRY_GROUPS` - `(name, bitmask, [field names])` matching the
  firmware's `kTele*` enum and `EmitTelemetry()` field order
- `TELEMETRY_MASK_IMPLEMENTED` - which groups the firmware actually emits
- `MODE_NAMES` - operating mode code -> name. Per robot, because they differ: RX-80B and Orchestron
  up to 2.46.0 have 0-3 IDLE / MANUAL / CONTROL / AUTO, Orchestron 2.47.0+ has TEST for 1 and
  AUTONOMOUS for 4, T4-IMU has SAFE / LOOP-ON / ARMED / E-STOP / TILT, and CanBench ten of its own
- optional: `DASHBOARD` (panels and plots), `DASHBOARD_CONTROLS` (the first pinned buttons),
  `TELEMETRY_MIN_FW` (groups older firmware doesn't send); `profiles/__init__.py` describes them

After the `<KC>`/`<KN##>` param sweep, `client.py`'s `refresh_params()` calls
`profiles.detect()`. Firmware that says who it is in `<KP>` is chosen by that (link format 1 above;
`profiles/orchestron1.py`). For the rest it matches the sweep's key prefixes against each
profile's `SIGNATURE_PREFIXES` and sets `profiles.active` accordingly - no
firmware change needed to identify which robot is connected. Unknown/no match
falls back to `profiles/base.py` (config editing still works; the Dashboard
tab just has no telemetry fields to show).

The first match in `profiles.ALL` wins, so the order matters: CanBench (`joint`) comes first,
because its `joint` prefix is unique to it, and a later firmware with both `joint.*` and `ctrl.*`
must not be taken for T4-IMU. A profile can also set `AUTO_STREAM = (hz, mask)` to start telemetry
on connect (CanBench: 20 Hz, every group), and `JOINTS` to say it has joints.

## Threading model

All robot I/O (`RobotClient` calls) runs on a single background worker thread
fed by a job queue (`io_q`). The Dear PyGui render loop polls shared state
(`AppState`, guarded by a lock) and only creates/updates widgets from the main
thread - Dear PyGui widget calls aren't thread-safe. Slider/input edits are
debounced (120 ms) before being sent, so dragging a slider doesn't flood the
link with a `<KS...>` command per frame.

Stop and IDLE in the TEST banner don't use that queue: each runs on a short-lived thread, so it goes
out at once, between two pieces of an upload.

The other tabs have threads of their own, all going through the same `RobotClient`, whose requests the
`Protocol` lock serialises:

- `JointLink`'s target sender: slider and bridge targets overwrite one pending set, and the thread
  sends the latest at most 25 times a second (`TARGET_HZ`). While a joint is enabled it sends the last
  pose again every 0.2 s: CanBench holds where it is when targets stop for 0.5 s.
- The Joints and Limits tabs' buttons run each command on a short-lived thread, so a robot that doesn't
  answer can't freeze the render loop. The Board rows and the Pad do the same for their card jobs.
- `PadRunner` runs one Pad button's actions on a thread. The Drive tab has one thread for its commands.
- `WebBridge` serves each HTTP request on its own thread (ThreadingHTTPServer).
- `TakePlayer` plays a take on its own thread. It sets targets through `JointLink`, raising
  `target_hz` to 50 while it plays. `TakeRecorder` runs inside the telemetry callback (a list
  append under its lock). While a take records, it raises the stream to 100 Hz and CanBench's
  `loop.pollHz` to 100, then puts both back.

The GUI and the bridge share one `JointLink`, so both show the same state. On exit the app stops
the bridge and disables the joints. While an Orchestron is in TEST, it asks before closing.
