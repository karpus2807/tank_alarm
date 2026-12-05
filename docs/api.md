# Tank and alarm HTTP API

Both boards serve this API on TCP port **5005**. Use `http://`, not `https`. Port 80 is closed.

The address is the one in `GET /api/status` as `ip`. The hotspot stays up as well:

| Device | Hotspot | Hotspot address |
|---|---|---|
| Tank | `tank` | `http://192.168.4.1:5005` |
| Alarm | `alarm` | `http://192.168.5.1:5005` |

The hotspot password is `LINK_PASS` in `firmware/shared/app_config.h`.

When the tank is in LAN mode and the cable has an address, the same API answers on that address, for example `http://10.42.0.244:5005`. Bluetooth advertises the same `ip`.

JSON routes send `Access-Control-Allow-Origin: *`. A bad form POST returns the HTML page with the error text, not a JSON body.

## Tank

### `GET /api/status`

```json
{
  "role": "tank",
  "mode": "lan",
  "ap": "192.168.4.1",
  "ip": "10.42.0.244",
  "cm": 66.0,
  "pct": 64.4,
  "stable": 1,
  "spread": 0.4,
  "share": 0,
  "lvl": 0,
  "link": 0
}
```

| Field | Meaning |
|---|---|
| `mode` | `setup`, `wifi`, `lan`, or `ap` |
| `ap` | Hotspot address, always `192.168.4.1` |
| `ip` | Address to open. Hotspot address when Wi-Fi or LAN has no address yet |
| `cm` | Smoothed distance from the sensor down to the water. `-1` if there is no reading |
| `pct` | Fill percent from empty and full distance. `-1` if `cm` is missing |
| `stable` | `1` when recent ultrasonic readings agree. The percent beeps run only while this is `1` |
| `spread` | Spread of recent readings, centimetres |
| `share` | Always `0`. The hotspot is for setup and does not share internet |
| `lvl` | Level sensor. `1` means full: `pct` is 100 and the alarm sounds continuously until touch mute. `0` leaves `pct` to the ultrasonic reading |
| `fault` | `1` when no valid echo was accepted for 45 s (60 s in the fix3 diagnostic mode). `cm` and `pct` are then `-1`. Optional, fix1 and later |
| `fw` | Firmware version, for example `tank-2026.12.05-fix2`. Optional |
| `near_pct`, `valid_pct` | Percent of pings in the last batch rejected as too near (under 25 cm while the level sensor is dry) and accepted as valid. Optional, fix2 and later |
| `link` | `1` when an alarm packet arrived in the last 20 seconds |
| `heap`, `heap_max` | Free heap and largest free block, bytes. Optional, fix5 and later |
| `min_free`, `up_s`, `slot`, `app`, `selftest`, `selftest_fail` | Lowest free heap since boot; uptime s; running app slot (`app0`/`app1`); `pending` until a new OTA image passed its health check, then `valid`; HTTP self-test passes / failures in a row. Optional, fix6 and later |
| `fix5-safe` note | `/api/diag`, `/api/sweep` and `/api/sweep.csv` exist only in the fix3/fix4 test builds (commit 70f3ef7); fix5-safe does not have them |
| `diag` | Only in the fix3 RMT diagnostic mode. Last ping: `{"mode":"rmt","n":12,"age_ms":800,"us":1298,"cm":22.3,"pulses":1,"rise_us":512}`. `mode` is `pulsein` if the RMT driver failed to start. Optional, fix3 and later |

| `sweep` | Only in the fix4 gap-sweep mode: `{"step":"min","target_ms":0,"cycle":3,"n":4120}`. Optional, fix4 and later |

### `GET /api/sweep` and `GET /api/sweep.csv`

Read-only, fix4 and later (`TANK_RANGE_MODE=2`, console `MODE 2`). The sweep loops forever over trigger-to-trigger gaps: `min` (next trigger as soon as the echo is over: 4 ms quiet after the last edge, max 30 ms, plus 0.5 ms), 25, 30, 40, 50, 60, 80, 100, 150, 200, 500 ms (100 pings each), then `irr80` (250 pings at 80 ms with a board-temperature read and a 5 ms pause every 2 s, like the old firmware).

`/api/sweep`: per step since boot: `n`, `gap_us_min/avg/max`, `rise_us_avg`, `hist` (`lt20`, `20_25`, `25_33`, `33_45`, `45_100`, `ge100`, `none`), `median_cm` (last 101 echoes), `multi` (pings with more than one HIGH pulse), `aborted`, `no_rise`; plus ring size `cap`, `psram`, `newest`/`oldest` seq, `cycle`, `cycle_ms`.

`/api/sweep.csv?from=SEQ&max=N`: stored pings with seq >= SEQ (default all kept, max 3000 per call, up to 20000). Columns:
`seq,t_ms,step,target_ms,gap_us,pre,first_us,cm,pulses,rise_us,fall_us,isr_edges,flags,runs,isr`.
`runs` = RMT level runs like `H1304;L250`; `isr` = interrupt edges like `R12304;F13608` (us after TRIG low).
`flags`: 1 RMT done, 2 RMT aborted at the next trigger, 4 RMT buffer full, 8 irr80 temp read + pause before this ping, 16 `first_us` from interrupt edges, 32 more edges than stored, 64 temp read inside the gap, 128 RMT arm error.

While sweeping, the display uses only pings from steps with a gap of 100 ms or more: median of 3-5 valid pings (near gate applies) from the last 30 s, otherwise `cm` -1; fault after 60 s.

### `GET /api/diag`

Read-only, fix3 and later. Last 24 diagnostic pings, newest first. One trigger (20 us) every 5 s; the RMT peripheral records every ECHO level run (1 us steps) until one level lasts 30 ms.

```json
{"fw":"tank-2026.12.05-fix3-rmt-test","mode":"rmt","gap_ms":5000,"trig_us":20,"idle_ms":30,"tick_us":1,"us_per_cm":58.2,
 "gate":25.0,"lvl":0,"cm":-1,"valid_n":0,"fault":1,"pings":12,"now":61234,
 "last":[{"n":12,"t":60010,"src":"rmt","pre":0,"us":1298,"cm":22.3,"pulses":1,"runs":[[1,1298]],"trunc":0,
          "rise_us":512,"fall_us":1811,"isr_edges":2,"isr":[[1,512],[0,1811]],"lib":0,"lib_mm":222,"trig_call_us":31,"use":"n"}]}
```

| Field | Meaning |
|---|---|
| `mode` | `rmt`, `pulsein` (RMT driver failed, fallback) or `off` (normal mode) |
| `cm`, `valid_n` | Reported distance (median of the last 5 valid pings) and how many valid pings it uses |
| `pre` | ECHO level just before the trigger. `1` = pin already high |
| `us`, `cm` | First HIGH run width and width / 58.2 |
| `pulses` | Number of HIGH runs in the capture |
| `runs` | Every recorded run as `[level, us]` in order (max 24) |
| `trunc` | `1` when the RMT buffer filled up (pin oscillating) |
| `rise_us`, `fall_us` | First ECHO rise and the fall after it, in us after TRIG went low (GPIO interrupt, a few us latency). `null` = none |
| `isr` | Interrupt edges as `[level after edge, us after TRIG low]` (max 12); `isr_edges` counts all |
| `lib`, `lib_mm` | aj_sr04m result: 0 ok, 1 no echo, 2 bad checksum, 3 bad frame, -2 trigger error; its distance in mm |
| `trig_call_us` | Time to arm RMT and send the 20 us trigger |
| `use` | `v` valid sample, `n` rejected as too near (gate), `w` outside the tank window, `-` no usable pulse |

### `GET /`

HTML setup page. Since fix6 it is streamed in 1 KB chunks.

### Echo lab (fix7 and later, tests only)

Off at every boot, nothing is stored. `POST /lab?mode=N[&n=60][&min=15]` starts, `mode=0` stops (also console `LAB N`). Modes: 1 gap sweep (min, 25, 40, 60, 80, 100, 200, 500 ms), 2 board-temperature read policy at 80 ms (none, right before the ping, mid-gap, before + 10 ms pause; plus 200 ms before), 3 first ping after 1 s / 2 s / 5 s of silence. `n` = pings per step (x5 for mode 2), `min` = time limit (max 60). Every ECHO edge is time-stamped by interrupt, so a second pulse shows as `rise2`.

- `GET /api/lab`: state, heap, per-step histograms (lt20, 20_25, 25_33, 33_45, 45_100, ge100, none) and the same for pings less than 100 ms after a temperature read. About 2 KB, streamed.
- `GET /api/lab.csv?from=SEQ`: last 240 pings in fix8 (320 in fix7), streamed. Columns `seq,run,step,gap_us,pre,rise1,fall1,w1,cm1,rise2,fall2,edges,since_temp_us,temp_us,flags` (fix8 adds `read_cm,trig_us,rise3,fall3` at the end; `read_cm` = the reading after capture mode + blanking). Flags: 1 temp read right before, 2 temp read inside the window, 4 first ping after idle, 8 more than 8 edges, 16 ASAP step saw no echo in 30 ms, 32 first edge was a fall, 128 first ping of a step.
- fix8 flag 64: a temperature read ran in the gap before this ping (temp "at offset" mode).
- Auto-stop: heap_max < 40 KB or free < 60 KB, an OTA upload, the time limit, a reboot. While it runs `cm` is -1 and `fault` becomes 1 after 45 s (normal ranging is paused). `/api/status` shows `lab` and `lab_n`.


### Echo lab web page (fix8)

`GET /lab` opens a page (6.2 KB, served from flash) with live knobs; press Apply to (re)start the lab with them. Normal ranging is paused while the lab runs (cm -1, fault after 45 s).

| Arg | Meaning | Bounds |
|---|---|---|
| `gap` | ping gap ms, 0 = next ping 0.5 ms after the echo is over (4 ms quiet) | 0 or 18-2000 |
| `trig` | trigger pulse width us | 10-1000 |
| `win` | listen window us per ping (capped by the gap; pulseIn timeout = min(win, 40000)) | 2000-120000 |
| `blank` | ignore pulses shorter than this many cm (reading = first pulse >= blank) | 0-100 |
| `n` | pings per batch | 1-50 |
| `filt` | batch filter: 0 raw (last), 1 median, 2 mode of a 1 cm histogram | 0-2 |
| `temp` | board-temperature read: 0 off, 1 right before the ping, 2 at `toff` ms after the trigger, 3 before + 10 ms pause | 0-3 |
| `toff` / `tev` | temperature offset ms / at most one read every `tev` ms | 0-1000 / 100-10000 |
| `idle` | silence before each batch ms (manual preset) | 0-10000 |
| `cap` | 0 first pulse only (interrupt stops at its fall), 1 all edges (up to 8 edges, 3 pulses kept), 2 pulseIn (old blocking method) | 0-2 |
| `preset` | 0 manual, 1 gap sweep, 2 temperature policy, 3 first ping after idle (presets override gap/temp/idle) | 0-3 |
| `sp` / `min` | pings per preset step / time limit minutes | 20-500 / 1-120 |

- `POST /lab/apply?<args>`: start with these values (not saved). Out-of-range values are clamped; the reply JSON shows what is used.
- `POST /lab/stop`: back to normal mode.
- `POST /lab/save?<args>&auto=0|1`: store the values in NVS namespace `lab` (never `cfg`). The lab starts after a reboot only when saved with `auto=1`.
- `POST /lab/reset`: clear the `lab` namespace only, defaults back, lab stopped.
- `GET /api/lab/live`: about 1.2-1.8 KB for 1 Hz polling: state, heap, params, pulses-per-ping counts, 5 cm histogram (25 bins, last = no echo), last 10 batch results, last 60 readings, last 8 pings `[seq,cm,pulses,rise1,fall1,rise2,fall2,rise3,fall3,gap_ms,flags]`.
- No sensor power-cycle knob: the JSN-SR04T VCC is wired to the board 5V pin, no GPIO controls it.

### fix9 strategy knobs (same `/lab/apply`, ring is 236 pings in fix9)

| Arg | Meaning | Bounds |
|---|---|---|
| `strat` | stage after each batch: 0 none (fix8), 1 NewPing `ping_median` (median of valid pings), 2 collect until `k` valid then median (fail if fewer), 3 output only when two batches agree within `tol`, 4 median + EMA (`ema` %), 5 jump reject (> `jump` cm needs 3 agreeing batches), 6 1D Kalman | 0-6 |
| `pull` | ECHO input during the lab: 0 plain, 1 pull-up, 2 pull-down (plain INPUT again at stop) | 0-2 |
| `minc` / `maxc` | valid range gate per ping, cm (outside = rejected, counted as `close` / `far`) | 0-250 / 1-250 |
| `k` / `tol` / `ema` / `jump` | strategy parameters | 1-50 / 1-50 / 1-100 / 1-100 |

`/api/lab` and `/api/lab/live` add `"s"`: `pn` pings, `p22` pings 21-24 cm, `p27` pings 26-28 cm, `close`, `far`, `noecho`, `batches`, `out` / `fail` strategy outputs, `o22` / `o27` outputs near 22 / 26-28 cm, `oh` output buckets (same as `hist_names`), `last` 10 outputs. The page has one-click project presets.

### `GET /recovery` (also `GET /update`)

fix6 and later. Tiny static page (from flash, no heap): firmware upload to `POST /update` and a reboot button. Use it when the full page is slow.

### `POST /reboot`

fix6 and later. Restarts the tank node. No setting changes. Reply `rebooting`.

### OTA safety (fix6 and later)

- A new image written by `POST /update` boots as *pending*. It is confirmed after 60 s with the network up, HTTP answering (self-test GET / over 127.0.0.1 every 10 s, or `/api/status` polled) and heap free >= 40 KB with a 20 KB block. Not confirmed within 5 min, or it crashes/reboots before that: the bootloader goes back to the previous image. An upload started through a pending image confirms it.
- Low heap (block < 12 KB or free < 24 KB) for 2 min: clean reboot. loop() stuck 60 s, or 5 failed HTTP self-tests in a row (after one passed): restart.
- During an upload sensor work and Bluetooth updates pause; if the largest heap block is under 24 KB, Bluetooth memory is released first.

### `GET /api/wifi`

Lists Wi-Fi networks. `GET /api/wifi?start=1` starts a scan. Poll `GET /api/wifi` until `scanning` is `0`. A scan can drop a phone off the hotspot for a moment.

```json
{"scanning":0,"networks":[{"ssid":"example","rssi":-46}]}
```

### `POST /save`

`application/x-www-form-urlencoded`. Success reboots into the saved mode.

| Field | Values |
|---|---|
| `mode` | `wifi`, `lan`, or `ap` |
| `ssid` | Home Wi-Fi name. Required for `wifi` |
| `pass` | Password, 8 to 64 characters. Blank keeps the old password when the name did not change |
| `empty` | Sensor distance when the tank is empty, centimetres |
| `full` | Sensor distance when the tank is full, centimetres. Must be at least 2 cm below `empty` |
| `ls` | Kept for old pages. The level-sensor beep is always on when `lvl` is `1` |
| `rb` | Auto-unmute percent. Must be below the mid level |
| `low`, `mid`, `high`, `crit` | Four rising percents |
| `ln` `lo` `li` `lg` `lt` | Low pattern: beep count, on ms, gap ms, group gap ms, times. `lt` `0` means until mute |
| `mn` `mo` `mi` `mg` `mt` | Mid pattern, same order |
| `hn` `ho` `hi` `hg` `ht` | High pattern |
| `cn` `co` `ci` `cg` `ct` | Full pattern |

A missing `mode` returns 400 and does not save.

### `POST /calibrate`

Sensor is on top of the tank, so a higher water level is a shorter distance.

| Field | Meaning |
|---|---|
| `cempty` | Empty distance, centimetres. 90 for this tank (100 cm deep, outlet 10 cm off the bottom) |
| `cfull` | Full distance, centimetres. 20 for this tank (level sensor). This is at the edge of the about 25 cm blind zone, so the level sensor is the real full guard |
| `cnow` | How full the tank looks right now, 0 to 100 |

The board measures for a few seconds. It saves only when the readings stay within 1.5 cm, and only when that distance is within 25 cm of the distance implied by `cnow`. Success returns the page and does not reboot. A jumping sensor returns 400.

### `POST /reset`

Clears saved settings and reboots to the hotspot. There is no body.

### `POST /update`

Multipart upload. The file field name is `firmware`. The body is the tank application `.bin` from `firmware/tank-node/.pio/build/tank-s3/firmware.bin`, not a full flash image with the bootloader. `200` and the text `ok` mean the write finished. The board reboots. `500` means the write failed.

## Alarm

### `GET /api/status`

```json
{
  "role": "alarm",
  "mode": "wifi",
  "ap": "192.168.5.1",
  "ip": "192.168.5.1",
  "link": 1,
  "pct": 64.4,
  "cm": 66.0,
  "lvl": 0,
  "muted": 0
}
```

`link` is `1` when a tank packet arrived in the last 25 seconds. `muted` is the touch mute state. `pct` below `0` means the tank has no level yet.

### `GET /`

HTML setup page. Alarm modes are `lan` and `wifi` only.

### `GET /api/wifi`

Same shape as the tank. Used to pick a network to join.

### `POST /save`

| Field | Values |
|---|---|
| `mode` | `lan` or `wifi` |
| `tankap` | `1` to join the tank hotspot. Fills the tank name and password |
| `ssid` | Wi-Fi name when `tankap` is not set |
| `pass` | Password. Blank keeps the old password when the name did not change |

Success reboots. Alarm cannot be saved as `ap`.

### `POST /update`

Same upload as the tank. The file is the alarm application image `alarm-firmware.bin`, not a full flash dump. `200` and `ok` mean it finished and the board reboots.

### `POST /reset`

Clears saved settings and reboots to the alarm hotspot.

## UDP

Tank and alarm also exchange JSON on UDP port 5005. That is the level link, not this HTTP API. A phone or browser should use the HTTP routes above.
