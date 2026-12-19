# StageMod code audit — 2026-12-08

Audited at firmware 0.17.3 (commit 5f94da7): `src/main.cpp`, `web/index.html`, `web-flasher/`, `scripts/`, `platformio.ini`, README and PRODUCT_SPEC. Nothing was changed.

Line numbers refer to that commit and will drift as the code is edited.

**Verified** = the code behind the finding was re-read and matches. **Reported** = found by a reviewer reading the code, not independently re-checked.

Checked and correct: Art-Net ArtDMX packet layout, sACN E1.31 packet layout, OSC 4-byte padding, all NVS key lengths (longest is 13 chars).

Constraints that still apply to any fix: do not change the partition table; keep `WEBSERVER_MAX_POST_ARGS` at 600; big buffers in loop-reachable code must be `static` (16 KB loop stack).

---

## Status — fixes applied 2026-12-08 (uncommitted, compiled for both envs, NOT hardware-tested)

Fixed, from section 1: #1 (MQTT: exponential backoff 3 s → 60 s and 3 s socket timeout; `connect()` itself still blocks), #2 (HTTP: 1.5 s connect / 2 s read timeout; still synchronous), #3 (probe limited to allowed input pins; Ethernet pins 17–27 still probe-able, output pins not restored), #4, #5, #6, #7, #8, #9, #10, #11.

Fixed, from section 2: daily/weekly triggers accept up to 5 s late; DMX keep-alive continues for non-fading universes during a fade; GPIO trigger cooldown is saved; import applies pin modes and UDP listeners and its message is now accurate; `manifest.json` version set to 0.17.3.

Fixed, from section 3: #12 (move buttons).

Behaviour changes to test: a "Once" trigger whose time has already passed at boot or save never fires (it used to fire late); manual clock is only re-applied when the entered time changes or the clock is not running; a failed OTA restores mDNS, OSC-In and DMX-In instead of leaving them down.

Decided and changed (third round): an output whose selected device is disabled or removed is now muted instead of redirected to the first enabled device, and the UI marks it in the device dropdown; DMX-In range mode clamps out-of-range values to the range ends instead of ignoring them.

Deliberately not changed: import still copies network identity.

Second round, same day (also compiled for both envs, not hardware-tested):

- Firmware: sACN input ignores preview, stream-terminated and non-zero start-code packets; a trigger save no longer clears DMX streams, a running fade, the PWM channel map or pending GPIO pulses; GPIO "Low" mode is normalised to High + Invert on the JSON API, import and legacy form paths; `/api/triggers/reorder` only accepts a permutation of the current order; `jsonEscape` escapes control characters; GPIO test output is fully initialised; captive-portal probe URLs return 404 outside AP mode (no blocking WiFi scan); the large arrays in `parseDmxChannels`, `parseDmxPresetText`, `fillDmxUniverseValues` and `triggerDmxPreset` are static.
- Web UI: requests time out after 15 s; JSON error bodies show their message; toasts are plain text; Enter-key handler bound once; OSC Output Mode, DMX Protocol and DMX Destination re-render the output card; an unlisted timezone is kept as "Custom"; import asks for confirmation, shows version warnings and can re-import the same file; 16 px inputs on narrow screens.

Fourth round (compiled for both envs, not hardware-tested):

- Firmware: saving a trigger from the main UI clears its queued Prewait outputs, re-arms its edge detection and releases GPIO output pins it no longer uses; deleting a trigger clears its queued outputs; a full Prewait queue overwrites that output's newest entry instead of sending out of order; queued outputs for a disabled trigger or removed output are dropped; after every save the firmware checks NVS headroom, logs a warning, and reports `storageFull` / `storageLow` / `storageFree` in `/api/status`.
- Web UI: trigger cards with unsaved edits are marked and keep their edits and open state when the list is rebuilt (add, duplicate, delete, move, device changes, settings save); the Enable toggle sends only that field; device add/remove/rename refreshes the device dropdowns in trigger cards; a banner shows when settings storage is full or nearly full.
- Build: `post_build_copy.py` only updates `web-flasher/` for the `esp32-poe` env.

Still open and worth doing next: per-tab settings save (UI 2); enum/range validation in `applySensorFromJson` and inline validation in the UI; boot-time GPIO output state; interval triggers firing at boot; warn on page unload with unsaved edits; mobile layout; accessibility; README and PRODUCT_SPEC; old firmware bins and `.DS_Store` in git; all feature ideas.

Added 2026-12-12 (flashed to an Olimex ESP32-POE; API and page render checked, light output not visually confirmed by the author of this note):

- Wiring hints and warnings for Active High / Internal Pull-Up on trigger cards.
- DMX fixtures and looks: `DmxFixture` / `DmxLook` in `src/main.cpp` (16 fixtures, 24 looks, stored as blobs in NVS namespace `dmxfx`), output target `OUT_TARGET_DMX_LOOK` (look index in `dmxPreset`), endpoints `/api/dmx`, `/api/dmx/fixtures`, `/api/dmx/look` (save, delete, preview), and a DMX tab in the web UI. Looks reuse the preset fade engine but only move the channels of the fixtures they include. A fader or distance sensor input acts as the look's master intensity.
- Limits found while building it: static RAM (`dram0_0_seg`) has about 6 KB left, so the look table is heap-allocated at boot; the PoE app slot is at 93%.

Added later on 2026-12-12 (flashed; page checked in a browser, toggle checked by capturing sACN on universe 7, hold-and-release not yet tried with a real button):

- Trigger card reads as a sentence: sections "When / Only if / Then", a summary line (`triggerSummary`), actions titled by what they do (`outTitle`), Action dropdown first, prewait under an "Advanced" fold, Off Value hidden unless a release value is sent.
- DMX tab has one Output setting (`dmxLookOut`, key `out` in NVS namespace `dmxfx`, `POST /api/dmx/output`). A look action with `dmxDest` = 2 (`DMX_DEST_DEFAULT`) uses it; 0/1 remain a per-action override.
- A look action's `outMode` is reused as what happens afterwards: 0 stay, 1 go back to the previous channel values on release (`LookHold`, up to 4 at once, heap), 2 toggle between the look and its fixtures at zero.
- DMX fade fields are entered in seconds; the stored value is still `dmxFadeMs`.

Added 2026-12-18 (flashed; tag found, URL written from Settings, from OSC and from a trigger action; the tap trigger itself not yet tried with a phone):

- NFC tag support (Adafruit ST25DV16K over I2C, SDA GPIO13 / SCL GPIO16 on the PoE build, 21/22 on the WiFi build). Hand-written driver in `src/main.cpp` (`tickNfc`, `nfcWriteUrl`, `nfcReadUrl`), no library. Settings `nfcEnabled` / `nfcUrl`; the pins are reserved while enabled.
- Trigger source `SRC_NFC` ("NFC Tap"): on while a phone is on the tag, detected as a field event within the last 600 ms because phones pulse their field. Action `OUT_TARGET_NFC_URL` (URL kept in the output's `httpUrl`). OSC `/stagemod/nfc/url "<url>"` sets the link directly. Links set by actions or OSC are not saved; the Settings link is rewritten at boot.
- `nfc-test/` is the standalone bring-up project used to prove the hardware (uses the STM32duino library).
- PoE flash is now at 94.8%; the Wire library accounts for most of the 19 KB added.

Everything else below is still open.

---

## 1. Bugs — fix first

| # | Where | Problem | What goes wrong | Status |
|---|---|---|---|---|
| 1 | main.cpp:4039–4068, called from loop ~8085 | MQTT reconnect is a blocking `mqttClient.connect()` retried every 3 s | Broker down: loop freezes for 3–15 s per attempt. Inputs missed, DMX keep-alive gaps exceed sACN's 2.5 s timeout, timed triggers miss their second | Verified |
| 2 | main.cpp:4110–4141 | `sendHttpRequest` is synchronous and no timeout is set anywhere in the file | A pot or DMX-In level trigger with an HTTP output to an offline host stalls the loop for seconds on every value change | Verified |
| 3 | main.cpp:7111–7140 | `/api/pin` probe accepts any pin 0–39, no `isReservedPin` check; it is a GET so the origin check is skipped | `?pin=6` (flash pin) crashes the chip; pin 18/23 kills Ethernet until reboot. With no password, any web page can trigger it. GPIO output pins are not restored afterwards | Verified |
| 4 | main.cpp:1872, 1928 | `lastTimeFireEpoch` is RAM-only and reset to 0 by `resetRuntimeState()` | A "Once" time trigger fires again after any reboot or trigger save that happens after its target time | Verified |
| 5 | main.cpp:2988–2992 | Manual time mode calls `settimeofday(manualEpoch)` on every boot and settings save | Clock rolls back to the moment the time was last entered; settings save also re-applies the date/time pre-filled when the page loaded | Verified |
| 6 | main.cpp:2890–2909 | `dmxfd` is only saved for `OUT_TARGET_DMX_PRESET`, not `OUT_TARGET_DMX` | Plain DMX output fade time reverts to the 1000 ms default after reboot; faders driving DMX become laggy | Verified |
| 7 | main.cpp:6565–6576 | OTA start stops mDNS, frees `dmxInData`, stops OSC/Art-Net/sACN sockets; the "active" flags are not cleared | A bad .bin or aborted upload leaves OSC-In, DMX-In and mDNS dead until reboot, because `configureUdpListener()` thinks they are still open | Verified |
| 8 | main.cpp:7668–7678 | With cooldown on, every non-rising loop does `continue` before output dispatch | Release/"off" is never sent: a PIR or button with cooldown latches a relay on and never sends the off message | Verified |
| 9 | main.cpp:5583–5596 | `dev_remove:` uses the request's index unchecked (only `!= 0`) | `action=dev_remove:200` writes `config.oscDevices[200]` — memory corruption. Legacy `/settings` route, auth required | Verified |
| 10 | main.cpp:5747–5756 | Import upload callback has no auth, no origin check, no size cap; `importPayload` not cleared on failure | Anyone on the network can post a large file and exhaust the heap | Verified |
| 11 | main.cpp:6933, 7355, 7686 | `lastFloat` is set to NaN after a cooldown fire and emitted via `serialized(String(x,3))` | `/api/live` returns `"lastFloat":nan`, invalid JSON; the UI's live poll fails until the value is overwritten | Verified |

## 2. Bugs — next tier (all reported)

### Firmware: runtime behaviour
- **main.cpp:5770–5800, 6880–6889 — config import.** Applies hostname, netMode, SSID/pass, static IP and `passwordEnabled` although the page says network settings and passwords are not imported. Cloning unit A onto unit B causes an IP/hostname conflict; a file with `passwordEnabled:false` silently removes auth. Import also skips `resetRuntimeState`, `applySensorPinModes`, `applyGpioOutputsNow` and `configureUdpListener`, so imported pins float and OSC-In/DMX-In stay closed until reboot.
- **main.cpp:1897–1966 (called at 5437) — trigger save wipes live state.** Clears all `dmxStreams` without sending anything (held looks drop; next DMX output rebuilds the universe from zeros), resets toggle state and interval timers, and resets `gpioPwmChannelByPin`/`nextGpioPwmChannel` without `ledcDetachPin`, so two pins can end up sharing PWM channel 0.
- **main.cpp:6970–6983 — SPA trigger save does the opposite.** Skips `resetRuntimeState`, pending-output clearing and `applyGpioOutputsNow`: stale `dmxInGateState`, and a changed GPIO output pin leaves the old pin driven.
- **main.cpp:3812 — fade starves other universes.** `if (dmxFadeState.active) { dmxKeepAliveLastMs = now; return; }` stops keep-alive for all streams, but the fade only transmits its own universes. Static universes time out during long fades.
- **main.cpp:3010–3026 — disabled device redirects.** `getOscTarget()` falls back to the first enabled device, so muting device 3 sends its cues to device 0.
- **main.cpp:1877–1889 — daily/weekly triggers need an exact-second match.** Any loop stall ≥1 s in that second skips the trigger for the day. No catch-up.
- **main.cpp:4039–4047 — MQTT broker defaults to OSC device 0.** `DEFAULT_MQTT_DEVICE = 0` always resolves, so a typed-in `mqttHost`/`mqttPort` is ignored unless the selector is changed; the device connects to the OSC target on port 8000. `handleSendTestMqtt` (6310) has the reverse problem: it rejects the test when `mqttHost` is empty even if the device selector is valid.
- **main.cpp:6789, 4198–4200, 7816–7822 — GPIO "Low" mode acts like "High".** Runtime only special-cases PWM and PULSE. The legacy form maps LOW to HIGH+invert, then overwrites the invert flag (5208–5219).
- **main.cpp:2804 vs 7668 — GPIO trigger cooldown not saved.** `cd_en`/`cd_ms` are only written for button, click-pattern and PIR.
- **main.cpp:4423–4459 — Prewait queue.** With continuous sources, when all 20 slots fill the newest value is sent immediately and older queued values fire after it (fader ends on a stale value). Pending entries are not cleared on trigger save/delete/output remove, so a removed output can still fire.
- **main.cpp:7724–7731, 4385–4398 — encoder button with Prewait** uses the rotary output settings instead of the button ones.
- **main.cpp:7272, 7385 — boot state.** `resetRuntimeState` is only called with `keepOutputState=true` and `applyGpioOutputsNow()` is never called at boot: GPIO level outputs float until first change; a pot sitting at 0 or 1 never sends its initial value.
- **main.cpp:1846–1847 — interval triggers** fire immediately at boot and after every trigger save (`lastIntervalFireMs == 0`); `intervalSeconds * 1000UL` overflows above ~49.7 days.
- **main.cpp:4936–4941 — DMX-In range mode** skips values outside `[lo,hi]` instead of clamping, leaving outputs stuck mid-range.
- **main.cpp:3946–3955 — full stream table.** When all 24 `dmxStreams` are in use the output is sent with the rest of the universe zeroed.
- **main.cpp:3661–3665 — failed preset parse** writes into `dmxFadeState.points` before validating, corrupting a running fade.
- **main.cpp:678–686 — HC-SR04.** `pulseIn(..., 25000)` blocks up to 25 ms per sensor per loop with no minimum ping gap (ghost readings).
- **main.cpp:7229–7231, 7364–7367 — setup page** does a synchronous `WiFi.scanNetworks` (~4 s). It is served for captive-probe URLs in all modes, so on the Ethernet build a request to `/ncsi.txt` powers up the radio and stalls the loop.
- **main.cpp:5185, 5298 — empty OSC address** becomes `"/"`, so the intended default-address fallbacks never run.
- **main.cpp:3033–3053, 3108–3125 — over-long OSC fields** are skipped but the malformed packet is still sent.

### Firmware: protocol input
- **main.cpp:4528–4551 — sACN input** never checks the DMX start code (`data[125]`) or the Preview/Stream-Terminated bits. Start-code 0xDD per-address-priority packets (ETC Eos etc.) are stored as levels; no source or priority handling, so two sources flip-flop.

### Firmware: memory and storage
- **main.cpp:2670–2931 — `saveConfig` never checks `put*` return values.** The PoE env uses the default ~20 KB NVS; a large config can fail silently and reboot with defaults. Fix by detecting and reporting, not repartitioning.
- **main.cpp:3670, 3315, 3226, 3381 — stack.** `triggerDmxPreset` has `uint8_t targeted[40][64]` (2560 B), calling `parseDmxPresetText` (`uint16_t channels[512]`) and `parseDmxChannels` (`bool used[513]`): >4 KB at the bottom of the dispatch chain. Should be static like `sendDmxOutput`.
- **Web handlers on the loop stack:** `handleDmxPresetEditor` (~5 KB of 512-element arrays plus a `SensorConfig`), `handleSaveTriggers` 4996–4997 (two `SensorConfig` copies), `handleSendTestDmx`.
- **main.cpp:663 and send paths 3054–3203, 3940–3969, 4081 — String churn.** Every send builds Strings and pushes to a 120-entry String log ring; each analog input also logs every 500 ms. Fragments the heap and floods the log.
- **main.cpp:955–1133, 5765 — JSON export/import** never checks `doc.overflowed()`; a fragmented heap gives a silently truncated backup.
- **main.cpp:6347–6357 — `handleSendTestGpio`** uses an uninitialised `OutputConfig`; PWM test sends a random duty.

### Firmware: validation and security
- **main.cpp:6740–6800, 1241–1368 — no enum/range validation** in `applySensorFromJson` / `applyConfigFromJson` (`type`, `outMode`, `gpioMode`, `httpMethod`, `timeType`, `conditionOp`, `device`, `delayMs`, time fields). `triggerOrder`/`oscDeviceOrder` may contain duplicates.
- **main.cpp:7020–7034 — reorder API** has no de-duplication: `{"order":[0,0]}` drops triggers from the order while they keep running, and "add" can then overwrite a live trigger.
- **main.cpp:5005+ — `handleSaveTriggers`:** `intervalSeconds = val*3600` can overflow; a negative delay wraps to ~49 days.
- **main.cpp:891–910 — `jsonEscape`** misses control characters below 0x20, producing invalid JSON.
- **main.cpp:1600–1628 — CSRF check** only compares Origin/Referer to Host, so DNS rebinding passes. No password is the default. The fallback soft AP is open and starts whenever the network isn't up within 30 s of boot.
- **main.cpp:6600–6604, 6893, 6911, 7355 —** `/api/config`, `/api/status`, `/api/live`, `/api/vars` send `Access-Control-Allow-Origin: *`; status/live/vars are unauthenticated even with a password set.
- **main.cpp:2166 — `hasPinConflict`** doesn't skip DMX-source triggers.

### Build, flasher, docs
- **`post_build_copy.py` runs for both envs**, so building `esp32dev-wifi` overwrites `web-flasher/firmware.bin` with a no-Ethernet build that also expects a different partition layout than `manifest.json` flashes (0x10000 with a static `partitions.bin`). `bootloader.bin` is never refreshed.
- **`manifest.json:3`** says version `1.0.0`; firmware is `0.17.3` (main.cpp:47). Verified.
- **`build_web.py` runs only in the PoE env** and uses an mtime check; a WiFi-only build or a fresh checkout can compile a stale `web_ui.h`. Hash the content instead. (Header currently matches `web/index.html`.)
- **OTA headroom:** the 1,165,824-byte image fills ~89% of the 1.25 MB app slot.
- **Repo:** six old 1.1 MB firmware bins committed; `.DS_Store` tracked; `.gitignore` typo `.3D_Prints`; flasher loads `esp-web-tools@10` unpinned from unpkg.
- **Docs:** README says "Up to 6 sensors" (`MAX_TRIGGERS` is 20), lists deleted `StageMod-v1.stl/.f3d`, omits MQTT/DMX/OSC-in/PIR. PRODUCT_SPEC §6 claims autosave on checkbox changes; §9 lists shipped features as V2.

## 3. Web UI bugs (web/index.html, all reported unless noted)

1. **834–859 — unsaved edits wiped.** `renderTriggers` rebuilds every card on add (1376), duplicate (1363), delete (1392), move (1408) and drop (1442). Unsaved text edits are lost and all cards collapse.
2. **605–662 — every "Save X" saves all six settings tabs.** The timezone `<select>` (403–419) has no entry for a TZ string not in the list, so the browser shows Eastern and the next save from any tab writes it.
3. **Network save toasts "Settings saved!"** (658) but nothing applies until reboot, and invalid IPs are silently dropped by the firmware (main.cpp:1146–1150).
4. **761–770 — import** discards the firmware's HTML response (including version warnings); the file input is never reset, so re-importing the same file does nothing.
5. **1081/1101, 1130, 1131 — selects without `onchange`.** OSC Output Mode, DMX Protocol and DMX Destination don't re-render, so "String" shows no string fields, "Unicast" shows no device field, and Art-Net→sACN keeps Net/Sub/Uni inputs and sends on an unexpected universe.
6. **251–258, 221 — no fetch timeout** and the busy overlay has no cancel. `pollLive` (1484) uses `setInterval` with no abort, so requests overlap. `/api/live` omits disabled triggers, so their header value goes stale.
7. **669–689 — device add/remove** re-renders only the Devices tab; trigger output dropdowns keep the old list until reload. No warning when removing a device that outputs still point to.
8. **665 — `iv()`** turns empty or garbage input into 0; min/max are never enforced; no duplicate-pin check. The firmware silently replaces invalid pins (main.cpp:6837).
9. **1328–1342 — Enable toggle** posts the in-memory trigger, committing half-finished structural edits.
10. **431 — "Require Password"** can be enabled with an empty password; firmware then requires no auth but the UI shows it on.
11. **1524–1551 — `init()` retry** adds a new `keydown` listener every 2 s on failure, so one Enter fires N saves. Enter in the Test Output fields saves settings instead of sending.
12. **873–874 — verified.** `${isFirst?'disabled':''}title=` renders `disabledtitle=`: move buttons are never disabled and have no tooltip.
13. **Small:** `toast()` (245) uses `innerHTML` with server text; errors toast twice (660/676/687); dead `doOtaUpdate` (772) references a missing `#ota-file`; `onSourceChange` (1193) always resets type to Momentary.
14. **Mobile:** 14 px inputs (17/19) trigger iOS zoom; the fixed footer (110) overflows at 375 px; card-header buttons are ~24 px; HTML5 drag-reorder doesn't work on touch.

## 4. UI improvements (ranked)

1. Track unsaved changes: mark dirty cards/tabs, sticky "Save all / Discard", warn before re-render and on page unload.
2. Per-tab save that sends only its fields. "Save Network" opens "applies after reboot — [Save & Reboot] [Save only]" and reconnects at the new address.
3. Inline validation for IPs, ports, ranges and pins (valid-pin dropdown per board, duplicate-pin check). Show the firmware's corrections instead of silently changing values.
4. Live input monitor per card: level bar for analog/encoder/ultrasonic, state dot for button/PIR/GPIO, flash on fire, cooldown remaining, grey out disabled triggers.
5. Simpler card header: Enable, name, live value, labelled Test; move Duplicate/Move/Delete into an overflow menu. Show outputs as chips ("OSC → QLab /go", "DMX U1 ch5").
6. Dangerous actions: typed confirmation for Factory Reset stating what is lost; reboot countdown with auto-reconnect; warning badge on "Reboot Device" outputs; confirm before Import.
7. Persistent feedback: errors stay until dismissed, `aria-live`, per-card "Saved hh:mm:ss", a "Device offline, retrying…" banner.
8. Group the 10-item output Target dropdown (Network / Lighting / Local / System) with one-line descriptions; make the HTTP target a single mode choice.
9. Move Test Output out of Settings > Devices, or add a per-output "Send test" button.
10. Mobile: 16 px inputs, wrapping footer, stacking headers, 44 px tap targets, touch reorder mode.
11. Accessibility: real `<button>`s with `role=tab`/`aria-expanded`; clickable toggle labels; visible focus ring on toggles; raise `--fg3` contrast (~3.2:1 dark, ~2.8:1 light) and the green toast (~2.4:1).
12. Remember active tab, settings pill and open cards across reloads.
13. Show hostname, IP, firmware version and network mode in the header; per-device accent colour.
14. Context warnings when an output's protocol is disabled or disconnected (Art-Net/sACN off, OSC-In off, MQTT down).
15. Embed OTA upload in System with progress, version compare and a wrong-board check.

## 5. Feature ideas

**Show operation**
- Show lock / arm-disarm mode that blocks editing, Fire buttons and reboot outputs
- Global mute, panic or blackout, from the header and from a physical input
- Live event monitor: inputs received and outputs sent, with wall-clock timestamps (WebSocket/SSE instead of polling)
- Output health: device reachability, MQTT state, Art-Net/sACN packet counters
- Failsafe outputs on boot, on network loss or on lost controller heartbeat
- Named show files stored on the device with quick recall
- Read-only operator login vs admin; change log

**Protocols**
- MQTT subscribe as a trigger source; last-will / availability topic
- OSC remote control (`/stagemod/fire N`, `/stagemod/arm`), status/heartbeat out, multiple arguments, bundles, full pattern matching (`?`, `[]`, `{}`)
- Art-Net ArtPollReply; sACN priority, merge and stream-terminate; universes above 40
- Non-blocking HTTP with configurable timeout, HTTPS and custom headers
- Physical DMX (RS-485) output — none exists in the code today
- MIDI / MSC / timecode triggers
- Configurable DMX refresh rate (keep-alive is 1 Hz) and hold-vs-release on DMX-In loss
- Encoder rotation to DMX, MQTT, HTTP and Set-Variable (OSC only today)

**Configuration**
- Variables panel: view, set and reset from the UI
- Output sequencing: follow/wait chains, loops, per-output conditions
- Interactive pin map with conflict check, served from the device (the current help link needs internet)
- Multi-unit discovery over mDNS and cloning that excludes network identity
- Persist fired state for one-shot time triggers; catch-up for missed times; RTC support
- Remote syslog

## 6. Suggested order

**Small, a few lines each:** #3 pin probe guard, #6 DMX fade save, #9 bounds check, #10 import cap and auth, #11 NaN, the move-button typo (UI 12), `manifest.json` version.

**Medium:** #1 MQTT and #2 HTTP blocking, #4 once triggers, #5 manual clock, #7 OTA recovery, #8 cooldown release, import behaviour, trigger-save state wipe, keep-alive during fades.

**Larger:** UI dirty-state tracking and per-tab saves, validation, mobile layout, then features.
