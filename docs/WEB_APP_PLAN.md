# Droid Config on TeensyLink: plan

| | |
|---|---|
| Status | Draft plan; step 1 (desktop app over Wi-Fi) built in 0.32.0, the rest not started in this repo |
| Date | 2026-12-17, updated 2026-12-24 |
| Author | Claude (TeensyLink session), for Trevor |
| Repos | ConfigApp (this one: the web app), TeensyLink (the module: serving it), BallBot (first user) |

## 1. Goal

Tune a droid from a tablet or phone with no PC and no app to install. The TeensyLink module on the
droid serves Droid Config as a web page; the browser talks to the Teensy's firmware through the
module, with the same `<K...>` frames Droid Config sends over USB.

On the way there, the desktop Droid Config gets a Wi-Fi connection too.

## 2. Where it stands (2026-12-17)

- **Droid Config** (this repo, 0.31.1) is a Python / Dear PyGui desktop app. Its transports are
  USB serial and BLE (`transport.py`). It has **no Wi-Fi connection** (added since, in 0.32.0).
- **TeensyLink** (v0.6.0) puts a Teensy's USB on Wi-Fi. Three ways reach the Teensy's serial:
  - **TCP port 2323, the bridge:** raw bytes both ways, one client at a time (a new one replaces
    the old).
  - **`/api/teensy/query`:** one frame in, the first matching reply out, over HTTP. It takes the
    reply off the serial as it passes, so a bridge client stays connected.
  - **The module's own page:** the module's status, Wi-Fi, flashing and the SD card. It does not
    touch config keys.
- **Config over Wi-Fi today is done by scripts, not Droid Config.** BallBot's `tools/robot_link.py
  ask "<KS59,2>" "<KS59,"` goes through `/api/teensy/query`. The same goes for `<KN##>`,
  `<KXS##,...>` and `<KW>`. `push-policy` uses that path too.
- **The `<K...>` protocol is already generic** (ARCHITECTURE.md):
  - pages come from the key names;
  - scales come from `<KN>`;
  - the robot is recognised from its key prefixes. (Since 2026-12-24, Droid Config 0.33.0: firmware with
    link format 1, Orchestron 2.47.0+, says in `<KP>` who it is and what it has, and that comes first.)

  Only the telemetry layout lives in `profiles/`. So a web version needs no per-robot code beyond
  those profiles.

## 3. Design

```mermaid
flowchart LR
  tab["Tablet / phone browser"] -- "HTTP: /app/ (the web app)" --> mod
  tab -- "WebSocket /ws/serial: K frames both ways" --> mod
  pc["Droid Config desktop"] -- "TCP 2323 (bridge)" --> mod
  scripts["Scripts: robot_link.py, link.py"] -- "HTTP /api/teensy/query" --> mod
  mod["TeensyLink module (ESP32-S3)"] -- "USB serial" --> teensy["Teensy firmware (CommandProtocol)"]
```

**Three decisions shape it:**

1. **The browser gets the serial as a byte stream over a WebSocket, not one HTTP call per frame.**
   This mirrors the desktop app exactly: a transport under `framing` → `protocol` → `client`. So
   the JavaScript is a line-by-line port of those modules. A key sweep (`<KC>`, then `<KN##>` and
   `<KD##>` for ~130 keys) would cost ~260 HTTP round trips through `/api/teensy/query`. Telemetry
   (`<KR##>` → `<KT,...>`) also needs a stream, which a WebSocket gives for free.
2. **TeensyLink stays generic.**
   - The module learns two generic things: a WebSocket serial bridge, and serving a static web app
     that someone uploads.
   - The Droid Config page lives in this repo, is built here, and is uploaded to the module.
   - TeensyLink's public repo never names Droid Config or a droid. Its page shows "Open
     \<name\>" from the uploaded app's manifest.
3. **One web app, built from the Python reference.**
   - `profiles/*.py` are exported to JSON at build time, so the telemetry layouts have one source.
   - When `protocol.py` or `client.py` change, the JavaScript follows.

### 3.1 On the module (TeensyLink)

| Piece | What it does |
|---|---|
| `/ws/serial` | WebSocket. Up to 2 clients. Every byte from the Teensy goes to each client; each message from a client goes to the Teensy in one write, so frames never interleave with each other. A client that falls behind loses bytes, as the TCP bridge does. Refused while a flash runs. Needs `CONFIG_HTTPD_WS_SUPPORT=y`. |
| `www` storage | The uploaded web app: gzipped files plus a manifest (name, version, files, SHA-256). Kept in its own flash partition (see 3.3). |
| `/app/*` | Serves those files with `Content-Encoding: gzip` and the right types. The module's own page links to it as "Open \<name\>". |
| `/api/www` | Upload (POST, the whole bundle; checked against its SHA before it replaces the old one), status (GET) and delete. Same pattern as `/api/ota`. |
| `link.py www` | `push <bundle>`, `status`, `rm`. |
| Sockets | A WebSocket holds an httpd socket, so `max_open_sockets` goes from 4 to 6 and `CONFIG_LWIP_MAX_SOCKETS` from 12 to 16. |
| Origin check | `/ws/serial` takes only its own origin, plus origins named in a setting (for development from the PC). This keeps a random web page from reaching the robot. |

### 3.2 In this repo (Droid Config)

| Piece | What it does |
|---|---|
| `TcpTransport` in `transport.py` | **Built (0.32.0).** The desktop app over Wi-Fi: Wi-Fi in the connect bar, `cli.py --wifi [host[:port]]`. It's a socket instead of a COM port; the rest of the app is unchanged. Reboot opens the link again and asks `<KP>` until the robot answers. |
| `web/app/` | The web app in plain JavaScript (ES modules, no framework, no npm), so the bundle stays small and needs no toolchain: `link.js` (WebSocket transport, reconnects), `framing.js`, `protocol.js`, `client.js`, `pages.js`, `app.js` (UI). |
| `tools/build_web.py` | Exports `profiles/*.py` to `profiles.json`, then gzips the files and writes the bundle and its manifest. |
| `tools/push_web.py` or `link.py www push` | Puts the bundle on a module. |
| `webbridge.py` | Later: serves the same app on the PC and offers `/ws/serial` over a USB, BLE or simulator transport. The web app can then be tested against `sim_canbench.py` / `sim_rx80b.py`, and used on robots without a module. |

**Web app v1, what's in it:**
- **Connect:** `<KP>`, the key sweep (`<KC>`, `<KN##>`, `<KD##>`), text keys (`<KX>`), the actions
  list (`<KA>`), and robot detection as the desktop app does it: by `<KP>` if it says who the robot is
  (`profiles/identity.py`), else by key prefix. A newer link format gets the settings pages only.
- **Settings:** the pages and sub-tabs from the dotted key names. A slider or number field per key,
  with scale and description, sending `<KS>` after a 120 ms debounce. Text keys as dropdowns (for
  example BallBot's `ctrl.policy.file`). Save (`<KW>`) and Reload (`<KL>`).
- **Dashboard:** the profile's telemetry groups at 20 Hz, as numbers and a few small plots.
- **Terminal:** the console text, as `protocol.py` routes it.
- **Reboot** when the robot lists it, then a reconnect.
- **TEST** (Orchestron 2.47.0+): the radio can't stop the droid in this mode, so Stop and IDLE must stay on
  screen, as in the desktop app. A web page can be closed without being asked; what the droid does then is
  still open.
- **A touch-first layout** that works on a phone, a tablet and a PC browser.

**Not in v1:**
- Driving and arming. BallBot arms from the RC; a balancing robot is not driven over Wi-Fi from a
  page.
- The Events, Joints, Pad, Board and Limits tabs.
- Card file editors.

These can follow once the core is solid. The Pad on a tablet is the obvious next one, for robots
that get a module.

### 3.3 Where the web app is stored

The module's flash today (8 MB table):
- OTA slots: 2 × 1.875 MB (the firmware is 0.9 MB).
- Teensy image slots: 2 × 2 MB.
- Free at the end: 128 KB, too little for a comfortable app.

| Option | How | For | Against |
|---|---|---|---|
| **A. A `www` partition (recommended)** | 16 MB flash: append ~1 MB after 8 MB, nothing moves. 8 MB flash: shrink both OTA slots to 1.5 MB and use the ~900 KB freed. | The app updates in seconds with no module reboot. Droid Config releases on its own. No droid bundle in TeensyLink's build. | The partition table changes, which takes **one cable flash per module**. It can't be done safely over the air. |
| B. Embedded in the module firmware | TeensyLink's build embeds a bundle file if one is named in `LinkLocal.h`, else nothing. | No cable: OTA delivers it. | Every app change is a module rebuild, an OTA and a reboot. The module build depends on this repo. |

For development neither matters: the app can run from the PC (any static server) and open
`ws://<module>/ws/serial` once the PC's origin is allowed on the module.

### 3.4 Connecting, step by step

```mermaid
sequenceDiagram
  participant B as Browser
  participant M as Module
  participant T as Teensy
  B->>M: GET /app/ (gzip)
  B->>M: open WebSocket /ws/serial
  B->>T: <KP> (through M)
  T-->>B: <KP,version> (2.47.0+: and format, name, board, features, joints)
  B->>T: <KC>, then <KN##> and <KD##> per key, <KX>, <KA>
  Note over B: pages from the key names, the robot from KP or its key prefixes
  B->>T: <KR20>
  T-->>B: <KT,...> 20 times a second
  B->>T: <KS##,value> on an edit, <KW> on Save
```

On a module's access point (a demo with no network), the tablet's set-up page opens by itself and
links to `/app/`.

## 4. Steps

Each step ends at a check.

| # | Step | Where | Done when | Size (estimate) |
|---|---|---|---|---|
| 0 | **Fix the module's Wi-Fi dropouts first.** On 2026-12-17 the robot's module fell off Wi-Fi during big downloads and stayed off until power-cycled. A tablet app is no better than its link. 2026-12-19: Wi-Fi alone (`link.py speed`) is slow there too, and the router stops answering under load; TeensyLink v0.6.1 rejoins by itself and v0.6.2 reports crashes over Wi-Fi. Channel 11 is shared with a stronger network, and the channel can't be changed. v0.6.3 resumes downloads: a 31 MB log came through two rejoins at 111 KB/s. Telemetry still needs an hour with no drop, and a drop will cut a WebSocket, so the web app must reconnect by itself (BallBot `WIRELESS_LINK_RESEARCH.md` §7). | TeensyLink | A 31 MB card download completes, and an hour of telemetry at 20 Hz runs with no drop, on the robot. | in progress |
| 1 | Desktop Droid Config over Wi-Fi (`TcpTransport`). Built in 0.32.0 (2026-12-20), tested against a stand-in module. | ConfigApp | BallBot's settings load, change and save over Wi-Fi from the desktop app, and Reboot reconnects. | built, check on the robot |
| 2 | `/ws/serial` on the module, with a small serial terminal on the module's own page to test it | TeensyLink | The page's terminal sends `<KP>` and sees the reply. The TCP bridge and `/api/teensy/query` keep working beside it. 50 Hz telemetry runs for 30 min with nothing lost on a good link. | 1 day |
| 3 | `www` storage: partition, upload, `/app/`, `link.py www` | TeensyLink | A test bundle uploads, survives a reboot and is served gzipped. Module OTA still works with the new slots. Each module is cable-flashed once. | 1 day |
| 4 | Web app v1 (3.2) | ConfigApp | On a tablet, every BallBot setting reads, sets and saves as in the desktop app. A dump from each shows the same values. | 3–4 days |
| 5 | Tablet polish: the access-point flow, phone layout, reconnects after Wi-Fi blips, Android without `.local` (show the IP) | both | A demo without a network: join the module's access point, open the app, change and save a setting. | ½–1 day |
| 6 | Later: an optional PIN for writes, the Pad tab, `webbridge.py` hosting, card file editing | both | Each when wanted. | — |

**Testing:**
- The Python tests stay the reference.
- For the JavaScript core, the Python tests can write their frame-and-console transcripts to JSON.
  The JavaScript replays them under Node if it's installed, else on a test page in a browser.
- Each step is checked on the robot, through its module.

## 5. Decisions for Trevor

1. **Storage:** a `www` partition, with one cable flash per module (recommended), or embedded in
   the module firmware (3.3).
2. **Access:** none, like the rest of the module today (anyone on the network can already send any
   frame), or a PIN for writes from v1.
3. **v1 scope:** settings, dashboard and terminal, with no driving or arming (recommended), or more.
4. **Which module flash size:** check the robot module's (8 or 16 MB) when it's cable-flashed in
   step 3. That picks the partition layout.

## 6. Risks

- **Wi-Fi reliability** (step 0). Dropouts and slow spells (50–200 KB/s for minutes have been seen)
  hit a live page harder than a script, which can just retry.
- **Two apps at once.** The desktop on the TCP bridge and a browser on the WebSocket both see all
  replies and can both write. A raw TCP write can land in the middle of a WebSocket frame. The
  rule: tune from one app at a time; the module's page shows who is connected.
- **Captive mini-browsers** (iOS) close when you leave them. The set-up page should say to open
  `/app/` in the real browser.
- **The port drifts from the Python.** Mitigated by the shared transcripts and the exported
  profiles; protocol changes land in both in the same commit.
- **Live edits on a balancing robot.** It's the same as the desktop: the firmware clamps every
  value to its `<KN>` min and max, and nothing is saved without Save.

## 7. References

- `docs/ARCHITECTURE.md` (this repo): the wire protocol, module layout, profiles and threading the
  web app ports.
- TeensyLink `docs/ARCHITECTURE.md`: the HTTP API, the bridge, and the limits.
  https://github.com/grnwaveworkshop/TeensyLink/blob/main/docs/ARCHITECTURE.md
- BallBot `T4-IMU/docs/research/WIRELESS_LINK_RESEARCH.md` §7: where the idea started; and
  `T4-IMU/tools/robot_link.py`: config over Wi-Fi by script today.
- ESP-IDF HTTP server, WebSocket support (`CONFIG_HTTPD_WS_SUPPORT`, `httpd_ws_send_frame_async`):
  https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/protocols/esp_http_server.html
- ESP-IDF partition tables:
  https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-guides/partition-tables.html
