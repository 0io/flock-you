# Project Plan — 5 GHz Detection on LilyGO T-Display C5

**Target:** add dual-band (2.4 + 5 GHz) Flock Cam detection to the `flock-you` `dev` branch, running on a LilyGO T-Display C5, with manual channel selection via the GPIO0 (BOOT) button.

**Status:** Phases 0–2 implemented and confirmed on real hardware — stats instrumentation, runtime channel-plan table, GPIO0 button, NVS persistence across power cycles. Phase 3's band-switch primitive (`esp_wifi_set_band_mode()`) is also hardware-confirmed: the C5 successfully switches to 5 GHz and back via the button-driven plan table, with zero ring-buffer overruns across the whole walk. Not yet done: Phase 4 (5 GHz IE signature research) and Phase 6 (field validation against a live camera) — both require time outdoors near actual hardware, not a bench test.

---

## 0. Context and rationale

### Why 5 GHz

The current-generation Flock mainboard ("Cassowary CCB", P/N 401-00027-3) carries a **Lite-On WCBN3510A** — an 802.11 a/b/g/n/**ac** 2T2R + BT 4.2 LE combo module, FCC ID `PPQ-WCBN3510A`. The FCC equipment authorization table for that grant:

| Frequency | Rules part | Conducted output | UNII block | Client may probe? |
|---|---|---|---|---|
| 2412–2462 MHz | 15C | 0.375 W (~25.7 dBm) | — | Yes |
| 5180–5240 MHz | 15E | 0.2334 W (~23.7 dBm) | UNII-1 (36–48) | Yes |
| 5260–5320 MHz | 15E | 0.1914 W (~22.8 dBm) | UNII-2A (52–64) | **No — DFS** |
| 5500–5700 MHz | 15E | 0.1734 W (~22.4 dBm) | UNII-2C (100–140) | **No — DFS** |
| 5745–5825 MHz | 15E | 0.4539 W (~26.6 dBm) | UNII-3 (149–165) | Yes |

Three conclusions:

1. The radio is certified across all four UNII blocks, including a dedicated DFS test report. 5 GHz capability is real, not marketing.
2. **UNII-3 has a ~3 dB conducted-power advantage over UNII-1.** Meaningful for detection range.
3. **On DFS channels a client may not transmit probe requests** — it must scan passively and wait for a beacon proving the channel is clear. This is a hard constraint on detection logic, not just a regulatory footnote. See §3.3.

Caveats on the filing: the most recent Class II change documents integration into a Lenovo host, not a Flock one, so treat it as evidence of *module* capability rather than of how Flock configures the radio. The certified band set is what the silicon may legally do; regulatory domain config and camera firmware decide what it actually does.

### Camp, don't hop

Current firmware hops 11/6/1 at 250 ms dwell. That was correct when cameras broadcast a management AP on a fixed channel. Since the AP was deactivated (~Dec 2025) the cameras are STAs that **sweep channels themselves** at ~125 ms intervals, ascending.

When the target is the one sweeping, camping wins:

- **Camped RX, sweeping TX:** target visits your channel once per its cycle. Detection probability ≈ 1.0 per cycle. Latency bounded by one cycle (~2.5–4.5 s).
- **Both sweeping:** overlap on a given channel ≈ (125 + dwell) / sweep_period. At 250 ms dwell over 9 channels, ~17% per camera cycle.

Worse, two deterministic periods of similar magnitude can phase-lock — a 2.25 s receiver sweep against a 4.5 s camera cycle is exactly commensurate, and you can sit in a phase relationship where you are never on the right channel. Crystal drift eventually breaks it, but "eventually" is not a detection strategy.

**Rule: dwell ≥ 3× the camera's full cycle. 12–15 s, not 250 ms.**

Estimated camera cycle: ~20 active-probe channels at 125 ms (~2.5 s) plus ~16 DFS channels at passive-scan dwell (~100–120 ms each, ~1.8 s) ≈ **4.3 s**. Treat as a hypothesis until measured (Phase 4, step 2).

### The IE fingerprint will not port to 5 GHz unmodified

Tier 4 gates on an IE-field signature collected from 2.4 GHz drive testing. A probe request transmitted on a 5 GHz channel carries a structurally different IE set:

- No 802.11b rates in Supported Rates (no 1 / 2 / 5.5 / 11 Mbps)
- DSSS Parameter Set absent or altered
- VHT and/or HE capability IEs likely present

**Expect every 5 GHz hit to land at tier 3 until a separate signature is collected.** This is the expected outcome of Phase 3, not a defect. Phase 4 exists to fix it.

---

## 1. Assumptions

- Board boots; display works; 2.4 GHz detection is at parity with the XIAO ESP32-S3 baseline.
- GPIO0 is the BOOT button — active-low with pullup, and a **strapping pin**: held at reset it enters download mode.
- Board is the dual-band-antenna variant; if there is an onboard-vs-IPEX select jumper it matches where the whip is plugged.
- Goal is to stay upstream-mergeable: additive PlatformIO env, no behavior change to `xiao_esp32s3`.
- ESP32-C5 is **single HP core** (plus LP core). No core-pinning escape hatch for display work.

---

## 2. Phases

### Phase 0 — Baseline and instrumentation

Do this before touching the radio. Without a control you cannot tell what 5 GHz cost you.

1. Run a fixed drive loop on the current build. Record unique MACs, per-tier hit counts, RSSI distribution. Archive `/prev_session.json`. This is the control.
2. Add a 10-second stats line over USB CDC: frames seen, frames dropped by `RSSI_MIN`, callback max execution time, `alertQueue` high-water mark. On a single-core C5 driving a display, **ring-buffer overrun is the silent failure mode** and is currently invisible.
3. Verify the antenna path and any select jumper.

**Accept:** zero ring-buffer overruns across a full drive loop; unique-MAC count within noise of the S3 baseline.

---

### Phase 1 — Runtime channel plans (2.4 GHz only)

Replace compile-time `CHANNEL_MODE` / `CHANNEL_DWELL_MS` with a runtime plan table. Pure refactor — no radio behavior change, verifiable against Phase 0.

```c
typedef enum { BAND_2G4 = 0, BAND_5G = 1 } fy_band_t;

typedef struct {
  const char*    name;
  fy_band_t      band;
  const uint8_t* ch;
  uint8_t        n;
  uint16_t       dwell_ms;   // 0 = camp on ch[0]
} fy_plan_t;

static const uint8_t P_24_HOP[]  = {11, 6, 1};          // upstream default
static const uint8_t P_24_CAMP[] = {1};
static const uint8_t P_5_CAMP[]  = {36, 149};
static const uint8_t P_5_NODFS[] = {36,40,44,48,149,153,157,161,165};
static const uint8_t P_5_DFS[]   = {52,56,60,64,100,104,108,112,116,132,136,140,144};

static const fy_plan_t FY_PLANS[] = {
  {"2G4-HOP",  BAND_2G4, P_24_HOP,   3,   250},  // byte-identical to today
  {"2G4-CAMP", BAND_2G4, P_24_CAMP,  1,     0},
  {"5G-CAMP",  BAND_5G,  P_5_CAMP,   2, 15000},
  {"5G-NODFS", BAND_5G,  P_5_NODFS,  9, 15000},
  {"5G-DFS",   BAND_5G,  P_5_DFS,   13, 15000},  // tiers 1-2 only — see §3.3
};
```

Channel-priority reasoning:

- **ch 36** — ascending sweep means it is the *first* 5 GHz channel the camera touches each cycle. Lowest detection latency.
- **ch 149** — non-DFS and ~3 dB hotter per the FCC grant. Best *range*.
- Prefer 36 for short-dwell stationary work, 149 for drive-bys.

Persist plan index and channel index to NVS beside the existing beep mask: `flockyou/plan`, `flockyou/chidx`. Default plan 0 so a fresh flash behaves exactly like upstream.

**Accept:** plan 0 reproduces Phase 0 numbers on a repeat drive loop. Plan 1 (camp ch 1) produces hits.

---

### Phase 2 — GPIO0 button and display

```c
#define BTN_PIN         0      // BOOT / IO0, INPUT_PULLUP, active low
#define BTN_DEBOUNCE_MS 40
#define BTN_LONG_MS     800
```

Behavior:

- **Short press** — advance to the next channel *within* the current plan and latch `manualHold = true`. Auto-advance suspends; the radio stays put until told otherwise. Cleaner than racing the dwell timer.
- **Long press (≥800 ms)** — advance to the next plan, reset channel index to 0, clear `manualHold`.
- Poll in `loop()` only. Never in the promiscuous callback, never in an ISR.

Display additions:

- Persistent status line: `PLAN | BAND | CH | MANUAL?`
- Detection screen gains band.
- **Per-second heartbeat dot.** At 15 s dwell the channel indicator is otherwise the only evidence the firmware is alive.

Failure modes:

- GPIO0 held during reset drops to download mode. Document it; a stuck button must not read as a boot failure.
- Bouncing press advancing three channels while parked at a pole. Debounce properly.

**Accept:** button walks all channels in all five plans; selection survives a power cycle; no missed detections during a press (verify via the Phase 0 ring-buffer counter).

---

### Phase 3 — 5 GHz enablement

#### 3.1 Band switching

```c
static bool fySetChannel(fy_band_t band, uint8_t ch) {
  if (band != g_band) {
    esp_wifi_set_promiscuous(false);
    if (esp_wifi_set_band_mode(band == BAND_5G ? WIFI_BAND_MODE_5G_ONLY
                                               : WIFI_BAND_MODE_2G_ONLY) != ESP_OK)
      return false;
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);  // C5 defaults to HT40
    esp_wifi_set_promiscuous(true);
    g_band = band;
  }
  return esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE) == ESP_OK;
}

static uint16_t fyFreq(fy_band_t b, uint8_t ch) {
  return (b == BAND_5G) ? (5000 + 5 * ch) : (2407 + 5 * ch);
}
```

**Unverified:** whether the promiscuous teardown is actually required around a band change. Instrument switch latency and frame gap; drop the teardown if unnecessary.

**Check every return code.** A silently failed `set_channel` is indistinguishable from an empty channel.

#### 3.2 Simultaneous dual-band is not available

The ESP32-C5 operates on one band at a time; `esp_wifi_set_band_mode()` selects. Do not design around concurrent 2.4 + 5 GHz reception.

#### 3.3 DFS is a detection-logic constraint

On plan `5G-DFS`, tiers 3 and 4 are **structurally unreachable** — a client may not transmit probe requests there. Only tiers 1–2 can fire, and only from a camera already associated to an AP. `PROCESS_DATA_FRAMES` matters more here than anywhere else.

Surface it: when the active plan is DFS, show `DFS: T1-2 ONLY` on screen so a quiet channel does not read as a negative result.

**Accept:** a 5 GHz AP with a MAC spoofed into the OUI list, emitting wildcard probes on ch 36, trips a tier-3 hit with correct `frequency` and `channel`.

---

### Phase 4 — 5 GHz IE signature (research; open-ended)

The only phase with an unbounded schedule. Must not block shipping a tier-3-capable build.

1. Add a raw-IE dump path: on any tier-3 hit, emit the full tagged-parameter blob as hex over CDC. Gate behind a define — it is noisy.
2. Camp on ch 36 beside a confirmed camera. Collect probe requests for ≥5 minutes. **Extract inter-arrival deltas — that histogram is the camera's real cycle time**, replacing the ~4.3 s estimate in §0.
3. Diff 5 GHz IE ordering, tag set, and lengths against the 2.4 GHz signature.
4. Add `FY_IE_SIG_5G` as a **second accepted variant**. Do *not* loosen the 2.4 GHz signature to cover both — that imports false positives into the tier the whole design rests on.
5. Push the signature upstream to DeFlockJoplin / `nite-oui-collection`. This is the novel contribution in this project.

**Accept:** tier 4 fires on 5 GHz against a confirmed camera, with zero tier-4 hits during a 30-minute stationary run in an area with no known cameras.

---

### Phase 5 — Schema, dashboard, persistence

- `protocol` becomes `wifi_5ghz` when `band == BAND_5G`. Update `api/flockyou.py` to accept it rather than dropping the row. Update the README's "Scope: WiFi only" section, which currently asserts everything is `wifi_2_4ghz`.
- Extend the config event:

```json
{"event":"config","beep_mask":31,"oui_count":32,
 "plan":"5G-CAMP","band":"5g","channel":36,"manual":false,
 "tiers":[{"tier":0,"method":"wifi_ssid","beep":1}]}
```

- Add `POST /api/flock/channel` mirroring the existing beep-mask command pattern — `{"plan":n}` or `{"channel":n}`, device answers with a config line. Same round-trip discipline: the UI follows device state, not the click.
- **Detection table:** `fyDet[200]` is unique-by-MAC, so a camera seen on both bands collapses to one row with a flapping `channel`. Add a per-entry band bitmap and last-channel-per-band. A device confirmed on both bands is a high-value data point — do not lose it.
- Add a `bands_seen` column to CSV and KML export.

---

### Phase 6 — Field validation

1. **A/B:** S3 (2.4, unchanged) and C5 (`5G-CAMP`) over the Phase 0 route, twice.
2. **Within-C5:** same route, plan 0 vs plan 2, comparing unique MACs.
3. **Channel ranking:** stationary 10-minute camps at a known pole on ch 36, 149, and 1. Compare hit rate and RSSI. This decides the default camp channel.
4. **Negative control:** 30 minutes stationary with no cameras in range, all plans.

**Publish the result either way.** A rigorous "no 5 GHz probe activity observed across N cameras in <region>" is a useful contribution — it tells the community whether the band shift is regional or fleet-specific.

---

## 3. Risk register

| Risk | Detection | Mitigation |
|---|---|---|
| Ring-buffer overrun from display contention | Phase 0 high-water counter | Camp mode; redraw only changed regions (already done for the idle screen — see `drawIdleValues()`); cap redraws at 10–20 Hz |
| Band switch drops frames | Instrumented gap in Phase 3 | Long dwells; never switch faster than ~5 s |
| 5 GHz IE signature never found | Phase 4 stalls | Ship at tier 3; band presence is still actionable |
| Silent `set_channel` failure | Return-code logging | Display shows *actual* channel, not requested |
| `RSSI_MIN -95` clipping weak 5 GHz | Log below-threshold near-matches | Temporarily lower to -100 during bring-up |
| Display SPI writes blocking the loop (no LVGL/LovyanGFX available to offload this — see §5) | Phase 0 callback timing | `esp_lcd_panel_io_tx_color` is async DMA, but our `blit()` forces a sync wait per draw call before reusing the line buffer (see `display_c5.cpp`); keep draws small and infrequent rather than trying to make them non-blocking |
| Upstream divergence | — | Keep C5 in its own env + `build_src_filter`, matching the existing `display_c5.cpp`/`display_dongle.cpp` pattern (shared `dongleDisplay*` function names, selected by board via `USE_C5_DISPLAY`) |

---

## 4. Sequencing

- **Phases 0–2** are mechanical and low-risk. One sitting.
- **Phase 3** is where you learn whether any of this matters. If a week of drive testing yields zero 5 GHz frames from OUI-matched devices, **stop and report the negative** rather than proceeding to Phase 4.
- **Phase 4** is open-ended research. Ship without it.
- **Phases 5–6** finish the product.

---

## 4.5 Implementation notes (as built)

- **Phase 0 stats** are unconditional (both boards), not C5-only — cheap enough to leave on always, and the S3 gets the same visibility for free. Emitted as `{"event":"stats","frames_seen":N,"frames_dropped_rssi":N,"cb_max_us":N,"queue_high_water":N}` every 10 s over USB CDC. `cb_max_us` only times the post-RSSI-filter path (the expensive parsing), not the cheap early-return branches — accurate for the current build since `ENABLE_SSID_MATCH` is 0 and there are no other early returns past the RSSI check today; revisit if that changes.
- **Phase 1 plan table** (`FY_PLANS`) lives in `main.cpp`, not a separate header — kept it next to the code that consumes it, consistent with the rest of the file's flat structure. The 5 GHz entries (`P_5_CAMP`/`P_5_NODFS`/`P_5_DFS`) only exist under `#if defined(BOARD_LILYGO_T_DISPLAY_C5)`; on the S3 build, `FY_PLANS` has exactly the two 2.4 GHz entries the plan specified as the byte-identical-to-upstream baseline.
- **Phase 2 button** is entirely gated behind `BOARD_LILYGO_T_DISPLAY_C5` — the XIAO S3 build's `loop()`/`setup()` don't call `buttonTick()` or touch GPIO0 at all, so upstream's hop-only behavior on that board is untouched.
- `fySetChannel()` implements the Phase 3.1 band-switch primitive. **Verified on hardware** (2026-08-22): all five plans walked via the GPIO0 button on a real T-Display C5. `5G-CAMP` correctly switched the radio to 5 GHz and alternated ch 36 ↔ 149 every 15 s; `5G-NODFS` and `5G-DFS` transited cleanly with no hang/crash; the sequence wrapped `5G-DFS` → `2G4-HOP` correctly. `queue_high_water` stayed at 0 throughout, including across every band switch. This is the first confirmation that `esp_wifi_set_band_mode()` actually works on this board/toolchain combo — no longer "unflown." Not yet tested: whether it detects an actual 5 GHz Flock camera (needs Phase 6 field validation).
- `protocol` in the detection JSON now reads `wifi_5ghz` when `g_band == BAND_5G` (Phase 5's schema change, pulled forward early since it was one line and the alternative — shipping Phase 3 with detections mislabeled `wifi_2_4ghz` — is actively wrong). `api/flockyou.py` already passes `protocol` through as an opaque string in every place checked, so no API change was needed there.
- **Build verification:** `lilygo_t_display_c5` builds clean (0 warnings) as of this change. `xiao_esp32s3` could not be rebuilt in this sandbox — its toolchain package (`toolchain-xtensa-esp32s3`) got evicted by an unrelated PlatformIO package-manager conflict between the pioarduino fork (used by the C5 env) and the official `espressif32` platform (used by the S3 env, both installs share package names under `~/.platformio/packages`), and the sandbox's network can't reach the mirror host to refetch it. Confirmed by code inspection instead: every new C5-only symbol (`esp_wifi_set_band_mode`, `WIFI_BAND_MODE_*`, `WIFI_BW_HT20`, the whole button block) sits behind `#if defined(BOARD_LILYGO_T_DISPLAY_C5)`; the shared code paths use only APIs already exercised elsewhere in this file on both boards. **Rebuild `xiao_esp32s3` on a machine with normal network access before trusting this claim in CI.**
- Hardware-in-the-loop items — **done** (2026-08-22): flashed to the C5, Phase 0 stats confirmed zero `queue_high_water` overruns on plan 0, button walked through all five plans including a live 5 GHz band switch, plan/channel selection confirmed to survive a power cycle. Remaining: Phase 4 (5 GHz IE signature research) and Phase 6 (field validation against a real camera, drive-loop A/B against the S3 baseline) — both need time in the field, not just a bench test.

## 5. Repo notes

Not yet forked. When forking `colonelpanichacks/flock-you`:

- Branch from `main` — checked as of this writing, `origin/dev` has zero commits not already in `origin/main`, and `main` is 2 commits *ahead* of `dev`. The earlier "branch from `dev`" advice is stale; `main` already carries the tier system, NVS beep mask, and host command polling.
- Drop this file in at repo root as `PROJECT_PLAN_5GHZ.md`.
- No custom board JSON needed. `Xinyuan-LilyGO/T-Display-C5` doesn't ship a PlatformIO board def (it's Arduino `.ino` examples + a plain `include/board_config.h`, not a PlatformIO project) — confirmed by checking the repo directly. The generic `esp32-c5-devkitc1-n16r4` board from the pioarduino registry is enough; the GPIO map lives in our own code, not a board file.
- New env `lilygo_t_display_c5` in `platformio.ini`; pin a `pioarduino` release shipping Arduino core **3.3.0** / IDF 5.5. Core 3.3.8 has a PSRAM init regression that crashes N8R8-class parts — this board is 8 MB PSRAM. **Unverified but worth checking first:** the 2.4 GHz port (this repo, core 3.3.11 via the current `stable` pioarduino release) logs `E (1149) MSPI Timing: Failed to allocate dummy cacheline for PSRAM memory barrier!` on every boot — same symptom family (PSRAM init trouble), different core version than the one named here. Confirm whether it's the same regression or a separate one before Phase 0 baselining; a flaky PSRAM path could confound the ring-buffer/overrun instrumentation.
- New `partitions_16mb.csv` — upstream is 6 MB app + 1.94 MB SPIFFS + 20 KB NVS, sized for exactly 8 MB flash (verified: app0 0x600000 + spiffs 0x1F0000 + nvs/otadata lands exactly on 0x800000). This board has 16 MB; the 2.4 GHz port currently ships with upstream's unmodified `partitions.csv`, so 8 MB of this board's flash is presently unpartitioned and unused. Give SPIFFS real room, on-device session history is now a headline feature.
- **Correction — no display library works on ESP32-C5 yet.** Neither TFT_eSPI (what `display_dongle.cpp` uses), LovyanGFX, nor LVGL has C5 support as of this writing — confirmed while building the 2.4 GHz port's display. Don't clone `display_dongle.cpp`; instead talk to the ST7789 directly over ESP-IDF's `esp_lcd_panel_io_tx_param`/`tx_color` with hand-written raw commands (see `display_c5.cpp` in the 2.4 GHz port for a working reference — CASET/RASET/RAMWR, MADCTL for BGR order, no vendor `esp_lcd_st7789.h` since that's an out-of-tree IDF component arduino-esp32 doesn't bundle). This also means the "LovyanGFX direct draws" mitigation in the §3 risk register above should read "hand-written `esp_lcd_panel_io` direct draws" — LovyanGFX isn't an option here either.
- **Correction — no PMIC init needed for the backlight.** The dark-screen bug encountered while bringing up the 2.4 GHz port's display was NOT the AXP2602 — it was wrong SPI pins. `examples/lcd/lcd.ino`'s local `#define`s (`LCD_PIN_CS=3`, `LCD_PIN_RST=0`) conflict with the repo's actual `include/board_config.h` (`LCD_CS=26`, `LCD_RST=23`; GPIO3 is really I2C SCL, GPIO0 is the user button). Fixing the pins to match `board_config.h` fixed the black screen with no AXP2602 code involved — backlight is a plain `digitalWrite(LCD_BLK_POWER /* GPIO25 */, HIGH)`. Pull pin numbers from `board_config.h`, not the `.ino` examples, and check that before suspecting the PMIC.
- No buzzer on this board. Tier audio is screen-only unless a piezo is wired to a free GPIO; the tier→tone mapping should stay in the code either way, since the beep mask is part of the host protocol.
- Preserve upstream credits (MIT): @NitekryDPaul / `nite-oui-collection`, DeFlockJoplin, DeFlock, Pintor & Atzori.

---

## 6. Scope boundary

Passive reception only. No transmit, no association, no probing, no deauth. The moment an active method is added the legal posture changes and the "detection-only" claim in the upstream disclaimer no longer holds.
