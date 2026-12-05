// ============================================================================
//  Player Piano - ESP32-S3 self-playing acoustic piano
//  Copyright (c) 2026 Steven Jin <stevenjin20090101@gmail.com>
//  Original author & creator: Steven Jin.
//  Licensed under the MIT License (see LICENSE). This copyright and attribution
//  notice MUST be preserved in all copies or substantial portions of the work.
//  Authorship provenance (Ed25519 fingerprint): eab16a502f679465  - see PROVENANCE.md
// ============================================================================
// LilyGo T4-S3 piano controller firmware
//
// Acts as a BLE MIDI peripheral so apps like Synthesia (iPad) can stream
// MIDI directly to the board. Incoming notes drive a WS2812B strip on
// LED_DATA_PIN and surface on the AMOLED touch UI.
//
// Next milestone (not in this build): forward NoteOn/NoteOff over I2C to
// PCA9685 expanders on each power board to fire solenoids.

#include <Arduino.h>
#include <LilyGo_AMOLED.h>
#include <LV_Helper.h>
#include <FastLED.h>

#include <BLEMIDI_Transport.h>
#include <NimBLEDevice.h>     // for explicit advertising restart on disconnect
#include <hardware/BLEMIDI_ESP32_NimBLE.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp32s3/rom/rtc.h>   // rtc_get_reset_reason(): tells a USB reset apart (diagnostics)

#include "config.h"
#include "ui.h"
#include "power_boards.h"
#include "strike_comp.h"
#include "settings.h"
#include "pedal.h"
#include "fw_info.h"
#include "console_out.h"
#include "ble_console.h"
#include "ble_ota.h"
#include "ble_lock.h"
#include "i2c_wave.h"

// LVGL is not thread-safe. We render in a dedicated task on core 0 (away from
// Arduino's loopTask on core 1) and protect every API call with this mutex.
// Without this split, lv_timer_handler() blocks the loop for tens of ms per
// frame and MIDI events pile up faster than they drain → 1 fps + dropped
// notes during dense passages.
static SemaphoreHandle_t s_ui_mutex = nullptr;
static TaskHandle_t      s_lvgl_task = nullptr;

static inline bool ui_lock(uint32_t timeout_ms = portMAX_DELAY) {
    return s_ui_mutex && xSemaphoreTake(s_ui_mutex,
        timeout_ms == portMAX_DELAY ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}
static inline void ui_unlock() {
    if (s_ui_mutex) xSemaphoreGive(s_ui_mutex);
}

static void lvgl_render_task(void *) {
    while (true) {
        if (ui_lock(50)) {
            lv_timer_handler();
            ui_unlock();
        }
        // 5ms cadence — LVGL only actually flushes every LV_DISP_DEF_REFR_PERIOD
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// The Arduino loop task's stack (core default 8 KB). handleLine()'s frames
// and, from 2.0.0, the Bluetooth update's signature check run on this task;
// `status` prints the high-water mark so the margin is measured, not assumed.
SET_LOOP_TASK_STACK_SIZE(16 * 1024);

LilyGo_Class amoled;
BLEMIDI_CREATE_INSTANCE(BLE_MIDI_DEVICE_NAME, MIDI)

CRGB leds[LED_COUNT];

// --- Authorship watermark -------------------------------------------------
// Compiled into the firmware image (kept by __attribute__((used)) so the
// optimizer can't drop it), so even a stolen, header-stripped BINARY still
// carries its origin.  Reveal with:  strings firmware.bin | grep PPFW
// The cryptographic proof (Ed25519 signature) is in PROVENANCE.md — this
// fingerprint ties this binary to that signature.
__attribute__((used)) static const volatile char kBuildProvenance[] =
    "PPFW-PROVENANCE::author=Steven Jin::"
    "ed25519fp=eab16a502f679465::"
    "id=stevenjin20090101@gmail.com::year=2026::"
    "proof=see-PROVENANCE.md";

AppState appState = {
    .bleConnected = false,
    .peerName = "",
    .notesReceived = 0,
    .lastNote = 0,
    .lastVelocity = 0,
    .ledMode = LED_MODE_NOTE_REACTIVE,
    .ledBrightness = LED_DEFAULT_BRIGHTNESS,
    .screenBrightness = 180,
    .ledStaticColor = 0x0040FF,
    .rainbowSpeed = 1,
    .noteDecayRate = 6,
    .ledCount = DEFAULT_LED_ACTIVE,
    .ledOffset = DEFAULT_LED_OFFSET,
    .ledScalePct = DEFAULT_LED_SCALE_PCT,
    .ledTail = DEFAULT_LED_TAIL,
    .ledReverse = (DEFAULT_LED_REVERSE != 0),
    .ledReactivePalette = DEFAULT_REACT_PALETTE,
    .ledGlow = DEFAULT_LED_GLOW,
    .ledVelBright = (DEFAULT_LED_VELBRIGHT != 0),
    .ledFadeMs = DEFAULT_LED_FADE_MS,
    .ledAmbient = DEFAULT_LED_AMBIENT,
    .inputMode = INPUT_MODE_BLE_ONLY,
    .touchVelocity = 100,
};

// Period of the safety ticks at the top of loop() — tickAutoRelease(),
// tickPendingFires(), tickRestrike() — ~100 Hz. The !repeatms fact is derived
// from it, so the two cannot drift apart.
static const uint32_t kSafetyTickMs = 10;

// Crash-loop safe mode is on for this boot: settings_boot_inc() counted 3 or
// more crash resets in a row and forced Full Power. A firmware update is
// refused for the whole boot (BEGIN gets ERR 10, docs/BLE_OTA.md section 7);
// switching the piano off and on clears it.
bool g_crashSafeMode = false;

// `restart` (docs/SMART_PLUG.md rule 10): the millis() deadline at which
// loop() resets the controller; 0 = none. Until then the passes run as usual
// so the reply goes out, but notes are dropped, the strip stays dark and the
// pedal stays up — the window is as quiet as an update's.
static const uint32_t kRestartDelayMs = 200;
static uint32_t       s_restartAtMs   = 0;

// Idle-dim seconds (0 = never dim). Persisted; tunable via "dimsecs".
uint32_t g_idleDimSecs = DEFAULT_IDLE_DIM_SECS;
// Idle brightness floor. 0 = fully dark (AMOLED burn-in protection).
uint8_t  g_idleDimFloor = IDLE_DIM_FLOOR;

void apply_screen_brightness(uint8_t value) {
    // Only update the TARGET. The idle dimmer in loop() is the single owner
    // of the physical panel level — it ramps smoothly to this within ~0.5 s.
    // (Two writers used to fight: slider set the panel directly while the
    // dimmer held a stale level, causing a visible flicker on wake.)
    appState.screenBrightness = value;
}

static const char *noteNameC(uint8_t note) {
    static const char *names[12] = {"C","C#","D","D#","E","F","F#","G","G#","A","A#","B"};
    static char buf[8];
    snprintf(buf, sizeof(buf), "%s%d", names[note % 12], (note / 12) - 1);
    return buf;
}

// per-LED decay buffers used by note-reactive mode. noteHeat is the fading
// brightness envelope; noteColor is the base colour picked by the palette
// when the note fired (so any palette works, not just hue-by-pitch).
static uint8_t noteHeat[LED_COUNT]  = {0};
static CRGB    noteColor[LED_COUNT];
// Per-LED count of currently-held notes. While > 0 the LED stays lit at full
// (sustain) instead of decaying; it only fades once the key(s) are released.
// A counter (not a bool) because several notes can map to the same LED.
static uint8_t ledHeld[LED_COUNT]   = {0};

static void clearLedReactive() {
    memset(noteHeat, 0, sizeof(noteHeat));
    memset(ledHeld,  0, sizeof(ledHeld));
}
// Set true when a note lights an LED, so the loop pushes a frame within ~12 ms
// instead of waiting for the next 30 fps tick — makes reactions feel instant.
static volatile bool s_ledReactiveDirty = false;

// ---- The colour shown: ledcolor, ledtint, ledfade (2.1.2) -------------------
// Static mode and the Solid palette show one colour: `ledtint` while it is set
// (the app's album-art colour: live only, never saved, gone at a restart), else
// `ledcolor` (appState.ledStaticColor, saved). Whenever that colour changes the
// strip cross-fades to it over `ledfade` ms, starting from whatever it showed at
// that moment, so a change in the middle of a fade carries on without a jump.
// The fade is a function of the clock, worked out only where a frame or a note
// needs it (loop task): no timer, and no cost while the colour is still.
static int32_t  s_ledTint     = -1;      // 0xRRGGBB, or -1: no tint
static uint32_t s_fadeFrom    = 0;       // the colour shown when this fade began
static uint32_t s_fadeTo      = 0;       // the colour it fades to
static uint32_t s_fadeStartMs = 0;
static uint16_t s_fadeLenMs   = 0;       // this fade's length (0: no fade running)
static bool     s_fadeStarted = false;   // first use: show the colour, no fade up from black
// The screen's colour wheel shows its colour at once (led_color_set_now): the
// colour it set, and a flag. Written on the LVGL task, read on the loop task.
static volatile uint32_t s_cutColor   = 0;
static volatile bool     s_cutPending = false;

void led_color_set_now(uint32_t rgb) {
    rgb &= 0xFFFFFF;
    s_cutColor   = rgb;
    s_cutPending = true;
    appState.ledStaticColor = rgb;       // last, so the loop sees the flag with the colour
}

static inline uint32_t ledTargetColor() {
    return (s_ledTint >= 0) ? (uint32_t)s_ledTint : (appState.ledStaticColor & 0xFFFFFF);
}

// a → b by w/255 per channel (0 is a, 255 is b).
static uint32_t mixRgb(uint32_t a, uint32_t b, uint8_t w) {
    uint32_t out = 0;
    for (int sh = 0; sh <= 16; sh += 8) {
        const uint32_t ca = (a >> sh) & 0xFF, cb = (b >> sh) & 0xFF;
        out |= ((ca * (255u - w) + cb * w + 127u) / 255u) << sh;
    }
    return out;
}

static inline uint32_t rgbOf(const CRGB &c) {
    return ((uint32_t)c.r << 16) | ((uint32_t)c.g << 8) | c.b;
}

// Where the running fade is at `now` (eased in and out, so it starts and lands softly).
static uint32_t fadeColorAt(uint32_t now) {
    const uint32_t elapsed = now - s_fadeStartMs;
    if (s_fadeLenMs == 0 || elapsed >= s_fadeLenMs) return s_fadeTo;
    const float t = (float)elapsed / (float)s_fadeLenMs;
    const float e = t * t * (3.0f - 2.0f * t);
    return mixRgb(s_fadeFrom, s_fadeTo, (uint8_t)(e * 255.0f + 0.5f));
}

// The colour on the strip now. *fading (when asked) says a fade is still
// running, so the caller keeps drawing frames until it lands.
static uint32_t ledShownColor(bool *fading = nullptr) {
    const uint32_t now    = millis();
    const uint32_t target = ledTargetColor();
    if (!s_fadeStarted) {
        s_fadeStarted = true;
        s_fadeFrom = s_fadeTo = target;
        s_fadeLenMs = 0;
    }
    if (target != s_fadeTo) {
        const uint32_t from = fadeColorAt(now);      // mid-fade or settled
        const bool cut = (s_cutPending && s_cutColor == target) || appState.ledFadeMs == 0;
        s_cutPending  = false;
        s_fadeFrom    = cut ? target : from;
        s_fadeTo      = target;
        s_fadeStartMs = now;
        s_fadeLenMs   = cut ? 0 : appState.ledFadeMs;
    }
    if (s_fadeLenMs != 0 && now - s_fadeStartMs >= s_fadeLenMs) s_fadeLenMs = 0;   // landed
    if (fading) *fading = (s_fadeLenMs != 0);
    return fadeColorAt(now);
}

// ---- At rest between pieces: ledrest (2.1.3) --------------------------------
// The app sends `ledrest 1` when a piece ends and `ledrest 0` as the next one
// starts. In Reactive mode 1 lifts the colour shown (above) to full along the
// whole keyed strip — Static's look — and 0 lets it down to the glow
// (ledambient) or to dark, eased over `ledfade` from wherever it is, so a change
// in the middle of a fade carries on without a jump. Live only, like ledtint:
// save and the auto-save never see it, 0 at boot. Set over Bluetooth it ends
// with the link that set it (the tablet gone, or guest play on an iPad, shows
// notes as before 2.1.3); set over USB it lasts until a restart. Other modes
// keep it and ignore it. Loop task only: the console and updateLeds().
static bool     s_ledRest       = false;
static bool     s_ledRestBle    = false;   // set over Bluetooth: ends with that link
static uint16_t s_ledRestConn   = 0xFFFF;
static uint16_t s_ledRestGen    = 0;
static uint8_t  s_restFrom      = 0;       // the rest level when this fade began
static uint8_t  s_restTo        = 0;       // 0 or 255
static uint32_t s_restStartMs   = 0;
static uint16_t s_restLenMs     = 0;       // this fade's length (0: no fade running)

static void ledRestSet(bool on, ConsoleSource source) {
    s_ledRest    = on;
    uint16_t conn = 0xFFFF, gen = 0;
    s_ledRestBle = (source == SRC_BLE) && ble_lock_asker(&conn, &gen);
    s_ledRestConn = conn;
    s_ledRestGen  = gen;
}

// The link that set ledrest has gone (or the line came from a writer already
// gone): back to 0, with the fade. Every loop pass that draws, any mode.
static void ledRestCheckLink() {
    if (!s_ledRest || !s_ledRestBle) return;
    if (s_ledRestGen != 0 && ble_lock_conn_gen(s_ledRestConn) == s_ledRestGen) return;
    s_ledRest    = false;
    s_ledRestBle = false;
    Serial.println("[led] ledrest 0: the Bluetooth link that set it has gone");
}

// ---- Playing live: strikebypass (2.1.7) ------------------------------------
// While someone plays the piano live (the tablet's Keys tab, a MIDI keyboard)
// the strike-delay compensation's lag would be felt, so the app sends
// `strikebypass 1`: compensation is not in force (strike_comp.h), and whatever
// waits in the delay line goes at once. `strikecomp` itself is untouched, so
// at 0 compensation resumes for new notes. Live only, like ledrest: never
// saved, 0 at boot; set over Bluetooth it ends with the link that set it, set
// over USB it lasts until a restart or `strikebypass 0`. The last writer owns
// it. The flag itself is g_strikeBypass (strike_comp.cpp). Loop task only.
static bool     s_strikeBypassBle  = false;   // set over Bluetooth: ends with that link
static uint16_t s_strikeBypassConn = 0xFFFF;
static uint16_t s_strikeBypassGen  = 0;

static void strikeBypassSet(bool on, ConsoleSource source) {
    g_strikeBypass = on;
    uint16_t conn = 0xFFFF, gen = 0;
    s_strikeBypassBle  = (source == SRC_BLE) && ble_lock_asker(&conn, &gen);
    s_strikeBypassConn = conn;
    s_strikeBypassGen  = gen;
    if (on) comp_tick(millis());   // what waits goes now, in due order (see comp_tick)
}

// The link that set strikebypass has gone (or the line came from a writer
// already gone): back to 0, compensation for new notes. Every loop pass.
static void strikeBypassCheckLink() {
    if (!g_strikeBypass || !s_strikeBypassBle) return;
    if (s_strikeBypassGen != 0 && ble_lock_conn_gen(s_strikeBypassConn) == s_strikeBypassGen) return;
    g_strikeBypass    = false;
    s_strikeBypassBle = false;
    Serial.println("[comp] strikebypass 0: the Bluetooth link that set it has gone");
}

static uint8_t restLevelAt(uint32_t now) {
    const uint32_t elapsed = now - s_restStartMs;
    if (s_restLenMs == 0 || elapsed >= s_restLenMs) return s_restTo;
    const float t = (float)elapsed / (float)s_restLenMs;
    const float e = t * t * (3.0f - 2.0f * t);
    return (uint8_t)((float)s_restFrom + ((float)s_restTo - (float)s_restFrom) * e + 0.5f);
}

// The rest layer's level now, 0..255. `snap` (a mode switch or a forced
// redraw) lands it on its target at once, as every mode switch does.
static uint8_t ledRestLevel(bool snap, bool *fading) {
    const uint32_t now    = millis();
    const uint8_t  target = s_ledRest ? 255 : 0;
    if (snap) {
        s_restFrom = s_restTo = target;
        s_restLenMs = 0;
    } else if (target != s_restTo) {
        const uint8_t from = restLevelAt(now);       // mid-fade or settled
        s_restFrom    = (appState.ledFadeMs == 0) ? target : from;
        s_restTo      = target;
        s_restStartMs = now;
        s_restLenMs   = appState.ledFadeMs;
    }
    if (s_restLenMs != 0 && now - s_restStartMs >= s_restLenMs) s_restLenMs = 0;   // landed
    if (fading) *fading = (s_restLenMs != 0);
    return restLevelAt(now);
}

// A note over the base layer: the Solid palette's glow (ledambient) and, from
// 2.1.3, the rest layer. `base` is that layer's level. The note rides on top:
// its heat (0..255) spans the levels from `base` up to full (never above), so
// even a soft note shows over it, and as the heat falls the LED eases from the
// note's own colour (for Solid, the colour shown when it was struck) into the
// layer (the colour shown now), landing on it exactly at heat 0. With no base
// it is the note's colour at its heat, exactly as before 2.1.2.
static CRGB noteOverGlow(CRGB note, uint8_t heat, uint8_t base, uint32_t shown) {
    if (base == 0) { note.nscale8(heat); return note; }
    const uint8_t level = (uint8_t)(base + ((uint16_t)heat * (255u - base)) / 255u);
    CRGB c(mixRgb(shown, rgbOf(note), heat));
    c.nscale8_video(level);
    return c;
}

// Exactly six hex digits, any case: the value of `ledcolor` and `ledtint`.
static bool parseRgbHex(const char *s, uint32_t *out) {
    if (strlen(s) != 6) return false;
    uint32_t v = 0;
    for (int i = 0; i < 6; i++) {
        const char c = s[i];
        uint32_t d;
        if (c >= '0' && c <= '9')      d = (uint32_t)(c - '0');
        else if (c >= 'a' && c <= 'f') d = (uint32_t)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') d = (uint32_t)(c - 'A' + 10);
        else return false;
        v = (v << 4) | d;
    }
    *out = v;
    return true;
}

// A whole decimal number in [lo, hi], nothing after it.
static bool parseLongIn(const char *s, long lo, long hi, long *out) {
    char *end = nullptr;
    const long v = strtol(s, &end, 10);
    if (end == s || *end != '\0' || v < lo || v > hi) return false;
    *out = v;
    return true;
}

// Calibration marker: 'ledtest <note>' lights exactly the LED that note maps
// to (bright white) for a few seconds, overriding the current mode, so you can
// see whether that key's LED lines up and trim scale/offset until it does.
static int      s_ledTestIdx     = -1;
static uint32_t s_ledTestUntilMs = 0;

// Number of physical LEDs actually driven (clamped to the array size).
static inline int ledN() {
    int n = appState.ledCount;
    if (n < 1) n = 1;
    if (n > LED_COUNT) n = LED_COUNT;
    return n;
}

// Number of LEDs the playable KEYS map onto = physical count minus the tail
// LEDs that sit past the last solenoid key. Notes only ever light [0..this-1];
// the tail LEDs [this..ledN()-1] are driven but held dark.
static inline int ledUsable() {
    int n = ledN() - (int)appState.ledTail;
    if (n < 1) n = 1;
    return n;
}

// Map a MIDI note to a physical LED index, honouring the runtime strip length,
// SCALE (gain, corrects drift when there are fewer LEDs than keys), direction,
// and OFFSET (fine per-light shift) so the lit LED lines up under the key.
// Anchored at the low end: Offset pins the low key, Scale then stretches the
// spread so the high key lands right — classic two-point calibration.
static int noteToLed(uint8_t note) {
    if (note < MIDI_NOTE_MIN) note = MIDI_NOTE_MIN;
    if (note > MIDI_NOTE_MAX) note = MIDI_NOTE_MAX;
    int n = ledUsable();                           // map only over keyed LEDs
    int span = MIDI_NOTE_MAX - MIDI_NOTE_MIN;      // key range width
    if (span < 1) span = 1;
    // fraction along the keyboard (0..1) × scale gain, spread over the strip
    long scaled = (long)(note - MIDI_NOTE_MIN) * (n - 1) * (long)appState.ledScalePct;
    int idx = (int)(scaled / (100L * span));
    if (appState.ledReverse) idx = (n - 1) - idx;
    idx += appState.ledOffset;
    if (idx < 0) idx = 0;
    if (idx >= n) idx = n - 1;                      // never enters the dark tail
    return idx;
}

// Pick the base colour for a note in note-reactive mode, per the selected
// palette. Pitch-indexed palettes spread colour across the keyboard; the
// velocity palette colours by how hard the key was hit.
static CRGB reactiveColorFor(uint8_t note, uint8_t vel) {
    uint8_t pitchIdx = map(note, MIDI_NOTE_MIN, MIDI_NOTE_MAX, 0, 255);
    switch (appState.ledReactivePalette) {
        case 1: return CRGB(ledShownColor());     // solid: the colour shown at the strike, mid-fade too
        case 2: return CHSV(map(vel, 1, 127, 160, 0), 255, 255);            // velocity: soft blue → hard red
        case 3: return ColorFromPalette(HeatColors_p,   pitchIdx);          // fire
        case 4: return ColorFromPalette(OceanColors_p,  pitchIdx);          // ocean
        case 5: return ColorFromPalette(ForestColors_p, pitchIdx);          // forest
        case 6: return ColorFromPalette(LavaColors_p,   pitchIdx);          // lava
        case 7: return ColorFromPalette(PartyColors_p,  pitchIdx);          // party
        case 0:
        default: return CHSV(map(note, MIDI_NOTE_MIN, MIDI_NOTE_MAX, 0, 240), 255, 255); // pitch rainbow
    }
}

// One-shot bus walk: probe every 7-bit address and log who answers. Useful
// for confirming all 8 PCA9685 boards plus touch + PMU showed up before we
// start dispatching notes.
// Scan the PCA9685 power-board bus (PCA_BUS — Wire on the original board,
// Wire1 on the isolated board). Surfaces the power boards + any bus
// neighbors so you can confirm dipswitch addresses and spot missing boards.
// ---- Strays (2.1.6): chips answering on the power bus that aren't ours -----
// An address that ACKs but is no configured board, not the pedal node and not
// All Call: a board whose switches landed elsewhere (the new piano's C6 at
// 0x4D). The app offers "use it as C6" when a board is MISSING and exactly one
// stray answers. A probe is an address byte and a stop — no register is
// written — and a fresh probe runs only while every coil is verified off,
// so it never shares the bus with a note; otherwise the last list stands.
static uint8_t s_strays[8];
static int     s_nStrays = 0;

static bool isOurs(uint8_t addr) {
    if (addr == 0x70 || addr == PEDAL_PCA_ADDR) return true;
    for (int i = 0; i < kNumPowerBoards; i++) {
        if (powerBoards[i].chip.address() == addr) return true;
    }
    return false;
}

static void noteStrays(const uint8_t *acked, int n) {
    s_nStrays = 0;
    for (int i = 0; i < n; i++) {
        const uint8_t a = acked[i];
        if (a >= 0x40 && a <= 0x7F && !isOurs(a) && s_nStrays < (int)sizeof(s_strays)) s_strays[s_nStrays++] = a;
    }
}

static void refreshStraysIfIdle() {
    if (!coilsVerifiedOff() || ble_ota_session_active() || i2c_wave_active()) return;
    uint8_t acked[16];
    int n = 0;
    {
        WireGuard guard;
        for (uint8_t addr = 0x40; addr <= 0x7F; ++addr) {
            PCA_BUS.beginTransmission(addr);
            if (PCA_BUS.endTransmission() == 0 && n < (int)sizeof(acked)) acked[n++] = addr;
        }
    }
    noteStrays(acked, n);
}

static void straysValue(char *buf, size_t len) {
    refreshStraysIfIdle();
    size_t at = 0;
    buf[0] = 0;
    for (int i = 0; i < s_nStrays && at < len; i++) {
        at += snprintf(buf + at, len - at, "%s%02x", i ? "," : "", s_strays[i]);
    }
}

static void scanI2CBus() {
    Serial.println("[i2c] scanning power-board bus (0x03..0x7F)...");
    uint8_t detected[32];
    int found = 0;
    for (uint8_t addr = 0x03; addr <= 0x7F; ++addr) {
        PCA_BUS.beginTransmission(addr);
        uint8_t err = PCA_BUS.endTransmission();
        if (err == 0) {
            // Print ONLY hits. (The old per-address "probe 0xNN => --" dump
            // was 125 blocking serial lines ≈ ¼ s of boot time for noise.)
            const char *name = "";
            if (addr == 0x70) name = "  (PCA9685 All-Call - any PCA9685 will ACK)";
            else if (addr >= 0x40 && addr <= 0x77) {
                for (int i = 0; i < kNumPowerBoards; i++) {
                    if (powerBoards[i].chip.address() == addr) { name = "  (power board)"; break; }
                }
            }
            if (!*name && addr == PEDAL_PCA_ADDR) name = "  (pedal board)";
            if (!*name && addr >= 0x40 && addr <= 0x6F) name = "  (possible PCA9685 individual: a misset board? see boardaddr)";
            Serial.printf("[i2c]   0x%02X ACK%s\n", addr, name);
            if (found < (int)(sizeof(detected) / sizeof(detected[0]))) {
                detected[found] = addr;
            }
            ++found;
        }
    }
    noteStrays(detected, found < (int)sizeof(detected) ? found : (int)sizeof(detected));
    for (int i = 0; i < s_nStrays; i++) {
        Serial.printf("[i2c] stray 0x%02X: a board set elsewhere? `boardaddr <board> %02x` uses it\n",
                      s_strays[i], s_strays[i]);
    }
    Serial.printf("[i2c] scan complete — %d device(s) on power bus\n", found);
    Serial.print  ("[i2c] addresses: ");
    int max_listed = found;
    if (max_listed > (int)(sizeof(detected) / sizeof(detected[0]))) {
        max_listed = sizeof(detected) / sizeof(detected[0]);
    }
    if (found == 0) {
        Serial.println("(none — check BOARD_REV matches your hardware + power)");
    } else {
        for (int i = 0; i < max_listed; ++i) {
            Serial.printf("0x%02X%s", detected[i], i + 1 < max_listed ? ", " : "\n");
        }
    }
    // Mirror onto the AMOLED so you can read it without a serial monitor.
    ui_set_i2c_info(max_listed, detected);
}

// Single-producer / single-consumer ring buffer. Producer: BLE-MIDI callbacks
// (which may fire from the NimBLE task). Consumer: loop(). Keeps LVGL access
// confined to the main thread.
struct NoteEvent { uint8_t on; uint8_t note; uint8_t velocity; };
static constexpr int EVENT_Q_SIZE = 128;
static volatile NoteEvent eventQ[EVENT_Q_SIZE];
static volatile uint8_t eventHead = 0;
static volatile uint8_t eventTail = 0;

// The queue has TWO producers on TWO cores — BLE MIDI callbacks (NimBLE,
// core 0) and on-screen touch keys (LVGL task, core 1) — plus one consumer
// (loop, core 1). A plain lock-free SPSC ring is unsafe with two producers
// racing on eventHead: a lost NoteOff would strand a note. This cross-core
// spinlock serializes every head/tail mutation. Sections are tiny (a few
// byte writes), never held across I²C, so the overhead is negligible.
static portMUX_TYPE s_qMux = portMUX_INITIALIZER_UNLOCKED;

static void enqueueEvent(uint8_t on, uint8_t note, uint8_t velocity) {
    portENTER_CRITICAL(&s_qMux);
    uint8_t next = (eventHead + 1) % EVENT_Q_SIZE;
    if (next != eventTail) {           // drop if full
        eventQ[eventHead].on = on;
        eventQ[eventHead].note = note;
        eventQ[eventHead].velocity = velocity;
        eventHead = next;
    }
    portEXIT_CRITICAL(&s_qMux);
}

// Pop one event under the lock; dispatch happens OUTSIDE the lock (I²C is
// slow). Returns false if the queue was empty.
static bool dequeueEvent(NoteEvent &out) {
    bool got = false;
    portENTER_CRITICAL(&s_qMux);
    if (eventTail != eventHead) {
        out.on       = eventQ[eventTail].on;
        out.note     = eventQ[eventTail].note;
        out.velocity = eventQ[eventTail].velocity;
        eventTail = (eventTail + 1) % EVENT_Q_SIZE;
        got = true;
    }
    portEXIT_CRITICAL(&s_qMux);
    return got;
}

// Discard all queued events atomically (used by the disconnect stop).
static void flushEventQueue() {
    portENTER_CRITICAL(&s_qMux);
    eventTail = eventHead;
    portEXIT_CRITICAL(&s_qMux);
}

// True only while loop() empties the BLE-MIDI library's byte queue as part of
// the disconnect stop: the notes parsed then were sent before the link dropped
// and must not sound after it. Loop task only (MIDI.read() runs the handlers).
static bool s_discardBleNotes = false;

// Public entry point — both BLE callbacks (NimBLE task) and on-screen
// piano key taps (LVGL task) funnel through here so there's exactly one
// I²C dispatch path. Filters by appState.inputMode so the user's mode
// dropdown actually gates which sources play.
void note_input_enqueue(uint8_t on, uint8_t note, uint8_t velocity, bool from_ble) {
    // A firmware update is running (docs/BLE_OTA.md §7): every note is dropped
    // here, BLE-MIDI and touch keys alike. CC 120/121/123 still reach the
    // all-off path, and the dispatch layer refuses any energize anyway
    // (SAFETY.md rule 9); this keeps refused notes out of the queue.
    if (ble_ota_session_active()) return;
    // A reset is at most 200 ms away (`restart`): a note now would only light
    // the strip and the screen; the dispatch layer refuses the strike anyway.
    if (s_restartAtMs != 0) return;
    // A bench signal test holds the bus (i2c_wave.h): notes are dropped too.
    if (i2c_wave_active()) return;
    // The disconnect stop is discarding what the lost source left behind.
    if (from_ble && s_discardBleNotes) return;
    // The Bluetooth lock (docs/BLE_LOCK.md): on a claimed piano a NoteOn from
    // Bluetooth plays only for a trusted tablet or during guest play. A
    // NoteOff always passes — releasing is never locked. Touch keys are not
    // Bluetooth. (from_ble notes come from MIDI.read(), on the loop task.)
    if (from_ble && on && !ble_lock_notes_allowed()) return;
    if (from_ble && appState.inputMode == INPUT_MODE_TOUCH_ONLY) return;
    if (!from_ble && appState.inputMode == INPUT_MODE_BLE_ONLY) return;
    enqueueEvent(on, note, velocity);
}

// Logging in the MIDI hot path blocks on USB CDC. Under Rush E that meant
// hundreds of synchronous prints per second, starving everything else. Off
// by default; flip this to 1 in a debug build if you need to see events.
#define DEBUG_MIDI_PRINT 0

static void handleNoteOn(byte channel, byte note, byte velocity) {
    if (velocity == 0) {
#if DEBUG_MIDI_PRINT
        Serial.printf("[midi] NoteOff ch=%u note=%u (%s)\n",
                      channel, note, noteNameC(note));
#endif
        note_input_enqueue(0, note, 0, /*from_ble=*/true);
        return;
    }
#if DEBUG_MIDI_PRINT
    Serial.printf("[midi] NoteOn  ch=%u note=%u (%s) vel=%u\n",
                  channel, note, noteNameC(note), velocity);
#endif
    note_input_enqueue(1, note, velocity, /*from_ble=*/true);
}

static void handleNoteOff(byte channel, byte note, byte velocity) {
#if DEBUG_MIDI_PRINT
    Serial.printf("[midi] NoteOff ch=%u note=%u (%s)\n",
                  channel, note, noteNameC(note));
#endif
    note_input_enqueue(0, note, 0, /*from_ble=*/true);
}

// Set by handleControlChange (which MIDI.read() runs on the loop task) when
// the app sends a MIDI panic; serviced at the top of the next loop() pass,
// with the disconnect stop, so the release stays sequential with dispatch.
static volatile bool g_requestAllOff = false;

// --- Sustain-pedal (CC64) state -------------------------------------------
// Written by handleControlChange, read by loop(). (BLE-MIDI's NimBLE callback
// only queues the raw bytes; MIDI.read() parses them and runs the handlers on
// the loop task.) Plain volatiles: each is a single byte/bool, and nothing
// here drives hardware — a torn read at worst logs one stale value.
// g_pedalSeen answers the practical question "does this song/app actually
// send pedal data?" without needing any pedal hardware attached.
static volatile uint8_t g_sustainRaw      = 0;      // last CC64 value, 0..127
static volatile bool    g_sustainDown     = false;  // >=64 = pedal down
static volatile bool    g_pedalEventDirty = false;  // a transition to log
static volatile bool    g_pedalSeen       = false;  // any pedal CC ever seen
static volatile uint32_t g_pedalCcCount   = 0;      // total pedal CCs received

// Every stop that lifts the pedal (disconnect, CC 120/121/123, `off`, `panic`,
// a firmware update) also forgets the last CC64: otherwise pedal_tick() in
// loop() presses the pedal again a few passes after pedal_release() — e.g. an
// app killed with the pedal down would leave the piano ringing. The next CC64
// the source sends sets it again. For CC 120/121/123 it happens as the CC is
// parsed, in order with the source's messages: loop() parses up to 32 a pass,
// so a CC64 sent right after the all-off is parsed before the all-off is
// serviced, and must not be wiped. Loop task (MIDI.read() runs the handlers).
static void forgetSustain() {
    g_sustainRaw  = 0;
    g_sustainDown = false;
}

static void handleControlChange(byte channel, byte cc, byte value) {
#if DEBUG_MIDI_PRINT
    Serial.printf("[midi] CC      ch=%u cc=%u val=%u\n", channel, cc, value);
#endif
    // The Bluetooth lock (docs/BLE_LOCK.md): releasing is never locked — the
    // all-off CCs 120/121/123 and the pedal going up (CC64 below 64) pass for
    // every connection. Everything else (pedal down, CC66/67, …) needs a
    // trusted tablet or guest play on a claimed piano.
    const bool releasing = cc == 120 || cc == 121 || cc == 123 || (cc == 64 && value < 64);
    if (!releasing && !ble_lock_notes_allowed()) return;

    // Honor the standard "stop everything" control changes an app/DAW sends
    // when you hit stop/panic: CC120 All-Sound-Off, CC123 All-Notes-Off,
    // CC121 Reset-All-Controllers. Release immediately instead of waiting
    // for the g_maxHoldMs watchdog on every held note.
    if (cc == 120 || cc == 121 || cc == 123) {
        g_requestAllOff = true;
        forgetSustain();       // the all-off lifts the pedal; a later CC64 still counts
    }

    // --- Piano pedals ------------------------------------------------------
    // CC64 sustain/damper (the "everything rings and blends" pedal), CC66
    // sostenuto, CC67 una corda/soft. Standard MIDI: <64 = up, >=64 = down;
    // the raw 0..127 value also carries HALF-pedalling for actuators that can
    // hold an intermediate position.
    // Captured here as plain volatiles; loop() applies them through
    // pedal_tick(). No actuator is driven from this callback.
    if (cc == 64 || cc == 66 || cc == 67) {
        if (cc == 64) {
            g_sustainRaw = value;
            bool down = (value >= 64);
            if (down != g_sustainDown) {
                g_sustainDown = down;
                g_pedalEventDirty = true;   // loop() logs the transition
            }
        }
        g_pedalSeen = true;                 // proves this source sends pedal data
        g_pedalCcCount++;
    }
}

static void handleProgramChange(byte channel, byte program) {
    if (!ble_lock_notes_allowed()) return;   // the lock: like a NoteOn (it does nothing yet anyway)
#if DEBUG_MIDI_PRINT
    Serial.printf("[midi] PC      ch=%u prog=%u\n", channel, program);
#endif
}

static void handlePitchBend(byte channel, int bend) {
    if (!ble_lock_notes_allowed()) return;   // the lock: like a NoteOn (it does nothing yet anyway)
#if DEBUG_MIDI_PRINT
    Serial.printf("[midi] Bend    ch=%u value=%d\n", channel, bend);
#endif
}

static void handleClock() {
    // Intentionally empty — discard incoming MIDI clock entirely. Some apps
    // pump these every ~21 ms; counting / logging them is pure overhead.
}

bool g_ledsEnabled = (DEFAULT_LEDS_ENABLED != 0);

// Firmware update (docs/BLE_OTA.md §7): the strip is dark for the whole
// session — one black frame, then nothing — and afterwards one full frame is
// forced in the current mode, because STATIC only pushes when its colour or
// brightness changes and would otherwise stay dark.
static bool s_ledsDarkForUpdate = false;   // the black frame of this session is out
static bool s_ledForceFrame     = false;   // next updateLeds(): push the current mode

static void updateLeds() {
    ledRestCheckLink();      // ledrest ends with its link, whatever the strip is doing

    // Master kill-switch: when off, do NO FastLED work at all. This removes
    // the ~9 ms/frame WS2812 output block that competes with note dispatch
    // and the BLE stack during dense passages — the top suspect for
    // "crashes on complex songs".
    if (!g_ledsEnabled) return;

    if (ble_ota_session_active() || s_restartAtMs != 0) {   // dark until the update ends / the reset
        if (!s_ledsDarkForUpdate) {
            s_ledsDarkForUpdate = true;
            fill_solid(leds, LED_COUNT, CRGB::Black);
            FastLED.show();
        }
        return;
    }

    // Calibration override: while a 'ledtest' marker is active, show ONLY that
    // one LED bright white so you can line it up under the played key.
    if (s_ledTestIdx >= 0 && (int32_t)(s_ledTestUntilMs - millis()) > 0) {
        fill_solid(leds, LED_COUNT, CRGB::Black);
        if (s_ledTestIdx < ledN()) leds[s_ledTestIdx] = CRGB::White;
        FastLED.setBrightness(appState.ledBrightness);
        FastLED.show();
        return;
    }
    if (s_ledTestIdx >= 0) {
        s_ledTestIdx = -1;
        clearLedReactive();
        s_ledForceFrame = true;   // the marker overwrote the strip: redraw a still colour or glow too
    }

    // Skip redundant shows: at 300 LEDs each FastLED.show() is ~9 ms of
    // core-1 time. OFF and idle NOTE_REACTIVE frames are identical black
    // frames — pushing them every 33 ms is pure waste, and during heavy
    // MIDI it competes with note dispatch. One trailing frame is always
    // sent after content ends so the strip actually goes dark.
    static bool s_prevHadContent = true;   // true → first frame always shows
    bool hasContent = true;

    // Mode switch: wipe the note-reactive decay buffer so ghosts of the old
    // mode's heat can't reappear when switching back into NOTE_REACTIVE.
    // After a firmware update the current mode is pushed as if just chosen.
    static LedMode s_prevMode = LED_MODE_COUNT;
    bool modeChanged = (appState.ledMode != s_prevMode) || s_ledForceFrame;
    s_ledForceFrame = false;
    if (modeChanged) {
        s_prevMode = appState.ledMode;
        clearLedReactive();                // wipe heat + held state
        s_prevHadContent = true;           // force one frame in the new mode
    }

    switch (appState.ledMode) {
        case LED_MODE_OFF:
            fill_solid(leds, LED_COUNT, CRGB::Black);
            hasContent = false;
            break;
        case LED_MODE_STATIC: {
            // A solid color never changes, so we only need to push it to the
            // strip when the color or brightness actually changes — then it
            // just sits there lit at ZERO ongoing cost (no per-frame 9 ms
            // FastLED.show()). This is why "solid color" is essentially free
            // vs. reactive, which must re-send every frame. While the colour
            // cross-fades (ledfade) it changes every frame, so frames go out at
            // the normal ~30 fps until it lands, then stop again.
            const uint32_t shown = ledShownColor();
            static uint32_t s_lastStatic = 0xFFFFFFFF;
            static uint8_t  s_lastStaticBri = 255;
            if (!modeChanged &&
                shown == s_lastStatic &&
                appState.ledBrightness == s_lastStaticBri) {
                return;                       // unchanged → nothing to do
            }
            s_lastStatic = shown;
            s_lastStaticBri = appState.ledBrightness;
            fill_solid(leds, LED_COUNT, CRGB::Black);
            fill_solid(leds, ledUsable(), CRGB(shown));
            FastLED.setBrightness(appState.ledBrightness);
            FastLED.show();
            return;                           // shown once; skip the tail show
        }
        case LED_MODE_RAINBOW: {
            static uint8_t hue = 0;
            // Per-LED hue math instead of fill_rainbow's uint8 deltaHue:
            // 256 / count truncates to 0 on long strips, which rendered the
            // whole strip a single solid color. This spreads one full wheel
            // across exactly the keyed strip length (tail LEDs stay dark).
            int n = ledUsable();
            for (int i = 0; i < LED_COUNT; ++i) {
                leds[i] = (i < n) ? (CRGB)CHSV(hue + (uint8_t)((i * 256) / n), 255, 255)
                                  : CRGB::Black;
            }
            hue += appState.rainbowSpeed;
            break;
        }
        case LED_MODE_NOTE_REACTIVE: {
            uint8_t decay = appState.noteDecayRate;
            if (decay < 1) decay = 1;
            int n = ledUsable();            // tail LEDs stay dark (no solenoid there)
            // The base layer under the notes: the colour shown, along the whole
            // keyed strip. Its level is the Solid palette's glow (ledambient,
            // 2.1.2; 0 with every other palette, black) lifted toward full by the
            // rest layer (ledrest, 2.1.3): full at rest is Static's look.
            uint8_t amb = (appState.ledReactivePalette == 1) ? appState.ledAmbient : 0;
            if (amb > LED_AMBIENT_MAX) amb = LED_AMBIENT_MAX;
            bool restFading = false;
            const uint8_t rest = ledRestLevel(modeChanged, &restFading);
            const uint8_t base = (uint8_t)(amb + ((uint16_t)rest * (255u - amb)) / 255u);
            bool colourFading = false;
            const uint32_t shown = (base > 0) ? ledShownColor(&colourFading) : 0;
            CRGB glow(shown);
            glow.nscale8_video(base);       // black when base is 0; exactly `shown` at 255
            bool moving = restFading || colourFading;   // the layer itself fades
            for (int i = 0; i < LED_COUNT; ++i) {
                if (i >= n) {
                    leds[i] = CRGB::Black;
                } else if (ledHeld[i] > 0) {
                    // Key still held → keep the LED lit, DON'T fade (sustain).
                    if (noteHeat[i] == 0) noteHeat[i] = 255;   // ensure it's visible
                    moving = true;
                    leds[i] = noteOverGlow(noteColor[i], noteHeat[i], base, shown);
                } else if (noteHeat[i] > 0) {
                    // Released → fade out from wherever it was, down to the glow.
                    moving = true;
                    leds[i] = noteOverGlow(noteColor[i], noteHeat[i], base, shown);
                    noteHeat[i] = (noteHeat[i] > decay) ? noteHeat[i] - decay : 0;
                } else {
                    leds[i] = glow;         // black when there is no glow
                }
            }
            // While anything moves, a frame every pass. A still frame (the glow,
            // or black) goes out once and then nothing until it changes: an idle
            // strip costs no FastLED.show(), with or without the glow.
            static bool     s_stillShown = false;
            static uint32_t s_stillGlow  = 0;
            static int      s_stillN     = -1;
            static uint8_t  s_stillBri   = 0;
            if (moving || modeChanged) {
                s_stillShown = false;
            }
            if (!moving) {
                if (s_stillShown && s_stillGlow == rgbOf(glow) && s_stillN == n &&
                    s_stillBri == appState.ledBrightness) {
                    return;                 // the same still frame is already out
                }
                s_stillShown = true;
                s_stillGlow  = rgbOf(glow);
                s_stillN     = n;
                s_stillBri   = appState.ledBrightness;
            }
            hasContent = true;              // this mode skips its own still frames (above)
            break;
        }
        default:
            break;
    }

    if (!hasContent && !s_prevHadContent) return;   // steady black — skip
    s_prevHadContent = hasContent;

    FastLED.setBrightness(appState.ledBrightness);
    FastLED.show();
}

// Set from BLE callbacks (NimBLE task); consumed by loop() so LVGL is only
// touched from the main thread.
static volatile bool g_status_dirty = false;

// Last "someone is using the piano" timestamp for the idle dimmer. Updated
// by BOTH note paths: queued events (BLE/touch) in loop(), and serial
// console lines (GUI MIDI player streams `note` commands over serial — a
// serial-driven song must keep the screen awake too).
static uint32_t s_lastNoteActivityMs = 0;

// ---- Reactive LEDs, in step with the sound (2.1.7) --------------------------
// One note's reaction on the reactive strip: key down lights the key's LED
// (and its glow) and holds it, key up lets it fade. Nothing in Reactive mode
// off or with the strip off.
static void ledReactTo(bool on, uint8_t note, uint8_t velocity) {
    if (!(g_ledsEnabled && appState.ledMode == LED_MODE_NOTE_REACTIVE)) return;
    int idx = noteToLed(note);
    int n   = ledUsable();          // stay within the keyed LEDs (dark tail)
    int g   = appState.ledGlow;
    if (on) {
        CRGB col = reactiveColorFor(note, velocity);
        // Peak brightness: full, or scaled by velocity if enabled.
        uint8_t peak = appState.ledVelBright
                       ? (uint8_t)map(velocity, 1, 127, 60, 255) : 255;
        for (int d = -g; d <= g; d++) {       // center + glow neighbours
            int j = idx + d;
            if (j < 0 || j >= n) continue;
            // Linear falloff from the center; brighter note wins overlaps.
            uint8_t h = (g == 0) ? peak
                        : (uint8_t)((int)peak * (g + 1 - abs(d)) / (g + 1));
            if (h > noteHeat[j]) { noteHeat[j] = h; noteColor[j] = col; }
            if (ledHeld[j] < 255) ledHeld[j]++;   // key down → sustain
        }
    } else {
        for (int d = -g; d <= g; d++) {       // key up → allow it to fade
            int j = idx + d;
            if (j < 0 || j >= n) continue;
            if (ledHeld[j] > 0) ledHeld[j]--;
        }
    }
    s_ledReactiveDirty = true;    // ask the loop to push a frame ASAP
}

// With strike compensation in force (strike_comp.h) a note sounds the lag L
// after it arrives, so its light waits L too: a FIFO of reactions, each with
// its due time, never earlier than the one before (order kept even if L
// changes). Not in force and nothing waiting: at once, as before 2.1.7. The
// colour is worked out when the reaction is applied. Loop task only.
struct LedReaction { uint32_t due; uint8_t on; uint8_t note; uint8_t velocity; };
static constexpr int kLedDelaySize = 256;
static LedReaction s_ledDelay[kLedDelaySize];
static uint16_t    s_ledDelayHead = 0, s_ledDelayCount = 0;
static uint32_t    s_ledDelayLastDue = 0;

static void ledReactLater(bool on, uint8_t note, uint8_t velocity, uint32_t now) {
    const uint32_t L = comp_lag_in_force();
    if (L == 0 && s_ledDelayCount == 0) { ledReactTo(on, note, velocity); return; }
    if (s_ledDelayCount == kLedDelaySize) {   // full: the oldest goes now (a key-up is never dropped)
        const LedReaction &o = s_ledDelay[s_ledDelayHead];
        ledReactTo(o.on != 0, o.note, o.velocity);
        s_ledDelayHead = (s_ledDelayHead + 1) % kLedDelaySize;
        s_ledDelayCount--;
    }
    uint32_t due = now + L;
    if (s_ledDelayCount > 0 && (int32_t)(due - s_ledDelayLastDue) < 0) due = s_ledDelayLastDue;
    s_ledDelay[(s_ledDelayHead + s_ledDelayCount) % kLedDelaySize] = { due, (uint8_t)on, note, velocity };
    s_ledDelayCount++;
    s_ledDelayLastDue = due;
}

// Every loop pass, right after comp_tick(): the reactions whose time has come.
static void ledDelayTick(uint32_t now) {
    while (s_ledDelayCount > 0 && (int32_t)(now - s_ledDelay[s_ledDelayHead].due) >= 0) {
        const LedReaction &r = s_ledDelay[s_ledDelayHead];
        ledReactTo(r.on != 0, r.note, r.velocity);
        s_ledDelayHead = (s_ledDelayHead + 1) % kLedDelaySize;
        s_ledDelayCount--;
    }
}

// Next to every comp_flush(): the waiting key-ups now, the key-downs dropped,
// so no light is left held.
static void ledDelayFlush() {
    while (s_ledDelayCount > 0) {
        const LedReaction &r = s_ledDelay[s_ledDelayHead];
        if (!r.on) ledReactTo(false, r.note, r.velocity);
        s_ledDelayHead = (s_ledDelayHead + 1) % kLedDelaySize;
        s_ledDelayCount--;
    }
}

// ---- Firmware update: stop and resume (docs/BLE_OTA.md §7) -----------------
// Called by the update session (ble_ota.cpp) on the loop task. On the way in
// the energize inhibit is already set and the note funnel already drops notes;
// the session then waits for coilsVerifiedOff() before it sends READY.
void piano_stop_for_update() {
    if (i2c_wave_active()) i2c_wave_stop(Serial);   // the bus must be up before the stop below
    flushEventQueue();       // queued notes would only be refused now: drop them
    comp_flush(); ledDelayFlush();            // ... and the strike-delay line's (allKeysOff releases the coils)
    allKeysOff();            // release every coil, wipe every deferred strike/release
    clearLedReactive();      // no sustained LEDs
    pedal_release();         // dampers down: the piano stops ringing
    forgetSustain();         // ... and it stays up after the update
    if (g_ledsEnabled) {     // the strip goes dark for the whole session
        fill_solid(leds, LED_COUNT, CRGB::Black);
        FastLED.show();
        s_ledsDarkForUpdate = true;
    }
}

// On the way out the inhibit is already cleared.
void piano_resume_after_update() {
    s_ledsDarkForUpdate = false;
    s_ledForceFrame     = true;   // one full frame in the current mode (STATIC too)
    g_status_dirty      = true;   // the status line back to the BLE state
}

// ---- Serial console -------------------------------------------------------
//
// A tiny non-blocking line reader. Lets you tune PWM and fire test notes
// without re-flashing. Type commands in the Serial Monitor (no autocomplete,
// just commands + Enter):
//
//   help                     show this list
//   status                   show connected boards + current PWM settings
//   off                      panic — release every solenoid
//   sweep                    re-run the test sweep with current settings
//   pwm <0..4095>            set sweep strike PWM, run a one-shot sweep
//   min <0..4095>            set MIN_STRIKE_PWM (velocity=1 maps here)
//   max <0..4095>            set MAX_STRIKE_PWM (velocity=127 maps here)
//   fire <board> <ch> <pwm>  fire one channel directly (board 0..6, ch 0..15)
//   note <midi> <vel>        simulate a MIDI NoteOn (vel 0 = NoteOff)
//
// Examples:
//   pwm 1800          → "what's the lightest sweep that still lifts a key?"
//   fire 2 11 3000    → fire A# on board 2 (the 3rd board) at 73 % duty
//   note 60 64        → middle C, medium velocity
//   note 60 0         → release middle C
//   off               → kill everything
//
// The auto-release watchdog still applies to any channel fired via these
// commands, so a forgotten "fire" releases itself after MAX_HOLD_MS.
//
// The same commands also arrive over Bluetooth (Nordic UART, ble_console.cpp)
// from the Steven Piano app, where only an allow-list of them is accepted.
// Every reply goes through `Console` (console_out.h): always to Serial, and
// for a line that came over Bluetooth also back to the app that sent it.

// The USB serial line being assembled (the Bluetooth console has its own).
static char    s_lineBuf[80];
static uint8_t s_lineLen = 0;

static void printHelp() {
    Console.println(
        "\n  serial console commands:\n"
        "    help                     this list\n"
        "    status                   boards + PWM settings\n"
        "    dump                     every setting as name=value lines, then end\n"
        "    get <name>               one setting or !fact as name=value\n"
        "    off                      release everything (one ALLCALL)\n"
        "    broadcast                ALLCALL FULL_OFF (hits every PCA9685 at once)\n"
        "    panic                    EMERGENCY STOP — 5x ALLCALL + force Full Power on\n"
        "    restart                  release everything, then reset the controller (trusted; not while an update is pending)\n"
        "    snappy                   lowest-latency preset (leds off, no deferral, no humanize) + save\n"
        "    cinematic                soft/expressive preset (velocity dynamics + soft release) + save\n"
        "    save                     persist current settings to flash now\n"
        "    reset                    wipe saved settings; reboot to revert to defaults (keeps the Bluetooth lock)\n"
        "    lock status              Bluetooth lock: open/claimed, pairing window, guest play, connections\n"
        "    lock open                let one more device claim for 5 min (= the screen's Let a new tablet pair)\n"
        "    lock reset               forget every device key: the piano is open (= lock forget)\n"
        "    lock guest <0..240>      let anyone play notes for N minutes (0 ends it)\n"
        "    lock selftest            check the lock's X25519 / SHA-256 / HMAC against fixed vectors\n"
        "    sweep                    re-run the test sweep\n"
        "    i2cwave scl|sda|both <hz> [s]  square wave on the power-board bus lines for the scope (USB only; coils verified off first)\n"
        "    i2cwave bus [s]          real I2C probes to every power board for the scope (clock + ACK; USB only)\n"
        "    i2cwave stop             end the signal test (no seconds given = it runs until stopped)\n"
        "    pwm <0..4095>            set sweep PWM + run a sweep\n"
        "    min <0..4095>            set velocity=1 PWM floor\n"
        "    max <0..4095>            set velocity=127 PWM ceiling\n"
        "    hold <ms>                safety auto-release timeout (default 2000, hard max 4000)\n"
        "    gap <0..300>             min ms between same-key NoteOff and next NoteOn (default 30)\n"
        "    minstrike <0..500>       min ms a solenoid stays energized — fixes \"short notes forgotten\"\n"
        "    isostrike <0..500>       longer min-strike for a LONE short note (after silence) so it sounds\n"
        "    isogap <0..2000>         silence (ms) before a note counts as isolated (0 = boost off)\n"
        "    restrike <0|40..1000>    auto re-hit held notes every N ms (tremolo sustain; 0=off)\n"
        "    keyforce <midi> <mult>   per-key force multiplier (0.0..4.0)\n"
        "    keyforce_all <mult>      set every key to this multiplier\n"
        "    keyforce_white <mult>    set every white key only\n"
        "    keyforce_black <mult>    set every black key only\n"
        "    velmult <0.1..5.0>       multiply incoming MIDI velocity (force boost)\n"
        "    freq <24..1526>          PWM carrier in Hz (1500 = high whine instead of buzz)\n"
        "    fullpower 0|1            1 = no PWM, FULL_ON every note (max force, no hum)\n"
        "    keyviz 0|1               piano keyboard key-highlight on NoteOn/Off\n"
        "    leds 0|1                 WS2812 strip (OFF frees ~9ms/frame under heavy load)\n"
        "    ledmode <0..3>           0 off, 1 static, 2 rainbow, 3 note-reactive\n"
        "    ledbright <0..255>       LED strip brightness\n"
        "    ledcount <1..300>        physical LEDs on the strip (sets note→LED scale)\n"
        "    ledoffset <n>            fine shift the lit LED under the played key (+/-)\n"
        "    ledscale <10..400>       % gain on note→LED spread (fix drift, fewer LEDs than keys)\n"
        "    ledtail <0..255>         keep the last N LEDs dark (past keys with no solenoid)\n"
        "    ledtest <midi>           light that key's LED white for 4s (alignment calibration)\n"
        "    ledreverse 0|1           flip strip direction (high→low notes)\n"
        "    reactcolor <0..7>        reactive palette: rainbow/solid/velocity/fire/ocean/forest/lava/party\n"
        "    ledglow <0..10>          spread each note across ±N neighbour LEDs (fuller look)\n"
        "    velbright 0|1            note brightness follows how hard you play\n"
        "    decay <1..40>            note fade speed (higher = shorter linger)\n"
        "    rainspeed <1..40>        rainbow-mode scroll speed\n"
        "    ledcolor <RRGGBB>        the strip's colour: static mode and the solid palette (saved)\n"
        "    ledtint <RRGGBB|off>     a live colour over ledcolor until off or a restart (never saved)\n"
        "    ledfade <0..5000>        ms the strip cross-fades when its colour or rest changes (0 = cut)\n"
        "    ledambient <0..64>       solid palette: the whole strip glows in the colour, notes on top\n"
        "    ledrest 0|1              reactive: 1 = the colour solid between pieces (live, never saved)\n"
        "    volume <0..100>          MASTER VOLUME - lower = softer whole piano\n"
        "    soft                     one-tap quiet preset (fullpower off + volume) + save\n"
        "    blereset                 clear stored BLE bonds (fixes \"must forget device\")\n"
        "    burstboost <0..100>      % toward max force for fast notes (short-note physics)\n"
        "    burstgap <0..600>        gap under which notes count as a burst\n"
        "    testmin [midi]           play that key at its group FLOOR (default C4)\n"
        "    testmax [midi]           play that key at MAX force\n"
        "    minwhite <0..4095>       strike floor for WHITE keys\n"
        "    minblack <0..4095>       strike floor for BLACK keys (0 = same as white)\n"
        "    ramp <midi> [f] [t] [s]  step one key up in force to FIND its floor by ear\n"
        "    dimfloor <0..255>        idle screen floor; 0 = fully dark (burn-in safe)\n"
        "    velcurve <0.4..3.0>      velocity->force curve; >1 = expressive soft end\n"
        "    velsteps 0|2..8          loudness snaps to N fixed steps (0 = smooth curve)\n"
        "    steptable <n> [p1..pN|clear]  a key's calibrated step PWMs (rising); clear = all\n"
        "    calstrike <n> <pwm>      calibration: one strike at a raw PWM, 100 ms, then off\n"
        "    velsmooth 0|1            1 = loudness slides between a key's steps (no snapping)\n"
        "    strikecomp 0|1           1 = delay each note by lag - its strike delay: all sound on time\n"
        "    stepdelay <n> [d1..dN|clear]  a key's strike delay (ms) per step; clear = all\n"
        "    strikebypass 0|1         1 = no strike delay while playing live (never saved)\n"
        "    holdpwm 0|200..4095      lower a struck coil to this PWM after holdafter ms (0 = off)\n"
        "    holdafter <20..500>      ms after the strike for the holdpwm drop\n"
        "    strikewin 0|40..300      PWM only for the strike, then FULL_ON after N ms (0 = off)\n"
        "    topfull 0|1              1 = the top loudness step strikes at full power\n"
        "    i2cguard 0|1             1 = read back every coil write; scrub boards for stray outputs\n"
        "    boardaddr [<b> <hex>|default]  a board answers at another address (its switch is stuck)\n"
        "    humanvel <0..30>         random velocity scatter (stops machine-identical notes)\n"
        "    humantime <0..40>        random note-on scatter in ms (chord roll)\n"
        "    expressive               anti-robot preset: wide range + curve + humanize + save\n"
        "    pedalon 0|1              sustain-pedal servo (needs pedal board at 0x47)\n"
        "    pedalup <80..600>        servo counts for pedal RELEASED\n"
        "    pedaldown <80..600>      servo counts for pedal PRESSED\n"
        "    pedalhalf 0|1            continuous half-pedalling from the CC64 value\n"
        "    pedaltest <80..600>      drive the servo to a raw count (find endpoints)\n"
        "    dimsecs <0..3600>        screen idle-dim delay in seconds (0 = never dim)\n"
        "    waterfall 0|1            (removed — no-op, retained for back-compat)\n"
        "    fire <board> <ch> <pwm>  fire one channel (board 0..6, ch 0..15)\n"
        "    note <midi> <vel>        simulate MIDI NoteOn (vel 0 = off)\n"
    );
}

static void printStatus() {
    Console.printf("\n  firmware %s  running %s (%s)\n",
                   fw_version_full(), fw_running_slot(), fw_image_state_name());
    Console.printf("  loop task stack: %u B never used (of %u B)\n",
                   (unsigned)uxTaskGetStackHighWaterMark(NULL),
                   (unsigned)getArduinoLoopTaskStackSize());
    ble_console_print_status(Console);
    ble_lock_print_status(Console);
    i2c_wave_print_status(Console);
    Console.printf("  PWM settings: sweep=%u  min=%u  max=%u  hold=%lu ms  velmult=%.2f\n",
                   g_sweepStrikePWM, g_minStrikePWM, g_maxStrikePWM,
                   (unsigned long)g_maxHoldMs, g_velocityMult);
    Console.printf("  isostrike=%lu ms (lone-note boost)  isogap=%lu ms  %s\n",
                   (unsigned long)g_isoStrikeMs, (unsigned long)g_isoGapMs,
                   (g_isoStrikeMs > g_minStrikeMs && g_isoGapMs > 0) ? "[active]" : "[off]");
    {
        uint16_t span = (g_maxStrikePWM > g_minStrikePWM)
                        ? (g_maxStrikePWM - g_minStrikePWM) : 0;
        Console.printf("  floors: white=%u black=%u%s   dimfloor=%u%s\n",
                  g_minStrikePWM, g_minStrikePWMBlack,
                  g_minStrikePWMBlack == 0 ? " (follows white)" : "",
                  g_idleDimFloor, g_idleDimFloor == 0 ? " (fully dark)" : "");
    Console.printf("  burst: boost=%u%% under %lums gap (short notes need more force)\n",
                   g_burstBoostPct, (unsigned long)g_burstGapMs);
    Console.printf("  expression: velcurve=%.2f humanvel=%u humantime=%ums | "
                       "dynamic span=%u/4095 (%u%%)%s\n",
                       g_velCurve, g_humanizeVel, g_humanizeMs, span,
                       (unsigned)((span * 100UL) / 4095),
                       span < 900 ? "  <- TOO NARROW, sounds robotic" : "");
    }
    Console.printf("  volume=%u%%  %s\n", g_masterVolume,
                   g_fullPowerMode ? "(FULL POWER ON - every note max force, volume has no effect)"
                                   : "(velocity dynamics active)");
    if (g_fullPowerMode)       Console.println("  loudness: Full Power (every note the same)");
    else if (g_velSteps >= 2)  Console.printf("  loudness: %u fixed steps, %u keys calibrated (the rest use min..max)\n",
                                              (unsigned)g_velSteps, (unsigned)step_keys_calibrated());
    else                       Console.println("  loudness: the smooth velocity curve (velsteps 0)");
    Console.printf("  pianist (2.1.7): velsmooth=%d  strikecomp=%d%s lag=%lu ms in force (rows give %lu, %u keys)  waiting=%u\n",
                   g_velSmooth ? 1 : 0, g_strikeComp ? 1 : 0, g_strikeBypass ? " (bypassed: playing live)" : "",
                   (unsigned long)comp_lag_in_force(), (unsigned long)strike_lag_ms(),
                   (unsigned)step_delay_keys(), (unsigned)comp_waiting());
    if (g_holdPwm > 0) Console.printf("  hold drop: to %u, %u ms after each strike%s\n", (unsigned)g_holdPwm,
                                      (unsigned)g_holdAfterMs, g_fullPowerMode ? " (not with Full Power)" : "");
    else               Console.println("  hold drop: off (holdpwm 0)");
    Console.printf("  hybrid (2.1.8): strikewin=%u ms%s  topfull=%d  i2cguard=%d  fixed: writes=%lu strays=%lu chips=%lu  readfails=%lu\n",
                   (unsigned)g_strikeWinMs, g_strikeWinMs ? " (holdpwm not used)" : " (off)",
                   g_topFull ? 1 : 0, g_i2cGuard ? 1 : 0, (unsigned long)g_i2cFix,
                   (unsigned long)g_strayFix, (unsigned long)g_chipFix, (unsigned long)g_i2cReadFailCount);
    Console.printf("  freq=%u Hz   fullpower=%s   gap=%lu ms   minstrike=%lu ms\n",
                   g_pwmFreqHz, g_fullPowerMode ? "ON" : "OFF",
                   (unsigned long)g_minRetriggerGapMs,
                   (unsigned long)g_minStrikeMs);
    Console.println("  release: plain cut to 0 (soft release removed in 2.1.4)");
    Console.printf("  restrike=%lu ms (0=off; auto-tremolo for held notes)\n",
                   (unsigned long)g_restrikeMs);
    Console.printf("  leds=%s   dimsecs=%lu s (0=never)\n",
                   g_ledsEnabled ? "ON" : "OFF", (unsigned long)g_idleDimSecs);
    {
        const char *mn[] = {"off","static","rainbow","reactive"};
        const char *pn[] = {"rainbow","solid","velocity","fire","ocean","forest","lava","party"};
        uint8_t md = appState.ledMode < LED_MODE_COUNT ? appState.ledMode : 0;
        uint8_t pl = appState.ledReactivePalette < REACT_PALETTE_COUNT ? appState.ledReactivePalette : 0;
        Console.printf("  led: mode=%s bright=%u/255 count=%u offset=%d scale=%u%% reverse=%s palette=%s\n",
                       mn[md], appState.ledBrightness, appState.ledCount,
                       appState.ledOffset, appState.ledScalePct,
                       appState.ledReverse ? "on" : "off", pn[pl]);
        Console.printf("       glow=%u velbright=%s decay=%u rainspeed=%u tail=%u (keyed LEDs=%d)\n",
                       appState.ledGlow, appState.ledVelBright ? "on" : "off",
                       appState.noteDecayRate, appState.rainbowSpeed,
                       appState.ledTail, ledUsable());
        char tint[8] = "off";
        if (s_ledTint >= 0) snprintf(tint, sizeof(tint), "%06lx", (unsigned long)s_ledTint);
        Console.printf("       colour=%06lx tint=%s fade=%u ms ambient=%u/%u (solid palette) rest=%s\n",
                       (unsigned long)(appState.ledStaticColor & 0xFFFFFF), tint,
                       (unsigned)appState.ledFadeMs, (unsigned)appState.ledAmbient,
                       (unsigned)LED_AMBIENT_MAX,
                       !s_ledRest ? "0" : (s_ledRestBle ? "1 (Bluetooth)" : "1 (USB)"));
    }
    Console.printf("  pedal: %s  sustain=%s (CC64=%u)  pedalCCs=%lu\n",
                   g_pedalSeen ? "source SENDS pedal data"
                               : "no pedal data seen yet from this source",
                   g_sustainDown ? "DOWN" : "up", g_sustainRaw,
                   (unsigned long)g_pedalCcCount);
    pedal_print_status();
    Console.printf("  i2cFails=%lu (rises during PWM-EMI storms; steady 0 is healthy)\n",
                   (unsigned long)g_i2cFailCount);
    Console.println("  boards:");
    for (int i = 0; i < kNumPowerBoards; i++) {
        Console.printf("    [%d] 0x%02X (MIDI %u-%u): %s%s\n",
                       i, powerBoards[i].chip.address(),
                       powerBoards[i].midi_start,
                       powerBoards[i].midi_start + powerBoards[i].key_count - 1,
                       powerBoards[i].connected ? "OK" : "MISSING",
                       g_boardAddr[i] ? " (set on this piano)" : "");
    }
}

// ---- dump / get: the machine-readable settings (docs/BLE_SETTINGS.md §4) --
//
// One table drives both commands, in BLE_SETTINGS.md's order exactly. Each
// row is a name, whether it is a read-only fact (printed with a leading "!"),
// and how to write its value: integers in decimal, decimals with two places,
// switches as 0/1. A tunable's name is the command that sets it, so the app
// can write back `name value`. These are the ONLY lines the firmware prints
// that start at column 0 with `name=`: the app reads every such line as a
// value, so every other reply stays indented or [tagged].

typedef void (*SettingValueFn)(char *buf, size_t len);

struct SettingRow {
    const char     *name;
    bool            fact;
    SettingValueFn  value;
};

// Mean per-key force multiplier over the piano's keys (MIDI 24..107) of one
// colour — the app shows these two; per-key force stays a USB-console job.
static float keyForceMean(bool black) {
    float sum = 0.0f;
    int   n   = 0;
    for (int note = MIDI_NOTE_MIN; note <= MIDI_NOTE_MAX; note++) {
        if (note_is_black((uint8_t)note) != black) continue;
        sum += g_keyForceMult[note];
        n++;
    }
    return n ? sum / n : 1.0f;
}

// "OK,OK,MISSING,..." — one entry per power board, MIDI 24-35 first.
static void boardsValue(char *buf, size_t len) {
    size_t at = 0;
    buf[0] = 0;
    for (int i = 0; i < kNumPowerBoards && at < len; i++) {
        at += snprintf(buf + at, len - at, "%s%s", i ? "," : "",
                       powerBoards[i].connected ? "OK" : "MISSING");
    }
}

// ---- Diagnostics facts (docs/BLE_DIAG.md) -----------------------------------
// For the app's System page: read-only `!` facts in dump/get, each computed
// when asked, in the console handler. Nothing new runs in the dispatch path
// except the two loop counters (countLoopPass: one add and one compare a pass).

static uint8_t s_bootCrashCount = 0;   // crash resets in a row, as counted at this boot

// Why the controller last started, in the words BLE_DIAG.md lists. The IDF
// reports the S3's USB-serial reset (the port being opened on a Mac) as
// UNKNOWN; the ROM's own reason tells it apart from a real cold boot.
static const char *resetWord() {
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON:  return "poweron";
        case ESP_RST_SW:       return "software";
        case ESP_RST_PANIC:    return "panic";
        case ESP_RST_INT_WDT:
        case ESP_RST_TASK_WDT:
        case ESP_RST_WDT:      return "watchdog";
        case ESP_RST_BROWNOUT: return "brownout";
        default:               break;
    }
    const RESET_REASON rom = rtc_get_reset_reason(0);
    if (rom == USB_UART_CHIP_RESET || rom == USB_JTAG_CHIP_RESET) return "usb";
    return "other";
}

// The die temperature now, one decimal; empty if the sensor gives nothing.
static void tempValue(char *buf, size_t len) {
    const float t = temperatureRead();
    if (isnan(t)) { buf[0] = '\0'; return; }
    snprintf(buf, len, "%.1f", (double)t);
}

// loop() passes a second and the longest single pass (entry to entry), each
// for the last whole 5 s window; 0 until the first window has passed.
static const int64_t kLoopWindowUs      = 5000000;
static int64_t       s_loopWindowStartUs = 0;
static int64_t       s_loopPrevEntryUs   = 0;
static uint32_t      s_loopPasses        = 0;
static uint32_t      s_loopLongestUs     = 0;
static uint32_t      s_loopRate          = 0;   // the last window's passes a second
static uint32_t      s_loopLongestMsX10  = 0;   // its longest pass, tenths of a millisecond

static void countLoopPass() {
    const int64_t now = esp_timer_get_time();
    if (s_loopWindowStartUs == 0) {
        s_loopWindowStartUs = now;
        s_loopPrevEntryUs   = now;
        return;
    }
    const uint32_t gap = (uint32_t)(now - s_loopPrevEntryUs);
    s_loopPrevEntryUs = now;
    s_loopPasses++;
    if (gap > s_loopLongestUs) s_loopLongestUs = gap;
    const int64_t span = now - s_loopWindowStartUs;
    if (span >= kLoopWindowUs) {
        s_loopRate          = (uint32_t)(((uint64_t)s_loopPasses * 1000000ULL) / (uint64_t)span);
        s_loopLongestMsX10  = (s_loopLongestUs + 50) / 100;
        s_loopWindowStartUs = now;
        s_loopPasses        = 0;
        s_loopLongestUs     = 0;
    }
}

static void loopMsValue(char *buf, size_t len) {
    snprintf(buf, len, "%lu.%lu", (unsigned long)(s_loopLongestMsX10 / 10),
             (unsigned long)(s_loopLongestMsX10 % 10));
}

// "loop:<bytes>,lvgl:<bytes>": the stack never used by the tasks the firmware
// holds handles for. (xTaskGetHandle, which would name the rest, is not
// compiled into the prebuilt SDK.)
static void taskStackValue(char *buf, size_t len) {
    const unsigned loopFree = (unsigned)uxTaskGetStackHighWaterMark(NULL);
    if (s_lvgl_task != nullptr) {
        snprintf(buf, len, "loop:%u,lvgl:%u", loopFree,
                 (unsigned)uxTaskGetStackHighWaterMark(s_lvgl_task));
    } else {
        snprintf(buf, len, "loop:%u", loopFree);
    }
}

// The link's signal as the piano hears it, dBm, read from the controller when
// asked; empty when no central is connected.
static void rssiValue(char *buf, size_t len) {
    buf[0] = '\0';
    NimBLEServer *srv = NimBLEDevice::getServer();
    if (srv == nullptr || srv->getConnectedCount() == 0) return;
    int8_t rssi = 0;
    if (ble_gap_conn_rssi(srv->getPeerInfo(0).getConnHandle(), &rssi) == 0) {
        snprintf(buf, len, "%d", (int)rssi);
    }
}

// The controller's own clock (millis) at the last `calstrike` that landed, 0
// before any (2.1.7). A listener that hears two strikes can take the time
// between them from this clock, exact to the millisecond, instead of from when
// Bluetooth delivered the replies: that is how strike delays are measured
// without a USB cable. Read with `get calat` after each strike.
static uint32_t s_calStrikeAtMs = 0;

#define FACT_ROW(nm, fmt, expr) \
    { nm, true,  [](char *b, size_t n) { snprintf(b, n, fmt, expr); } }
#define INT_ROW(nm, expr) \
    { nm, false, [](char *b, size_t n) { snprintf(b, n, "%ld", (long)(expr)); } }
#define DEC_ROW(nm, expr) \
    { nm, false, [](char *b, size_t n) { snprintf(b, n, "%.2f", (double)(expr)); } }
#define BOOL_ROW(nm, expr) \
    { nm, false, [](char *b, size_t n) { snprintf(b, n, "%d", (expr) ? 1 : 0); } }

static const SettingRow kSettingRows[] = {
    FACT_ROW("proto",      "%d",  1),
    FACT_ROW("fw",         "%s",  fw_version_full()),
    FACT_ROW("ota",        "%s",  fw_ota_word()),
    FACT_ROW("ble",        "%d",  1),
    { "boards", true, boardsValue },
    FACT_ROW("i2cfails",   "%lu", (unsigned long)g_i2cFailCount),
    FACT_ROW("pedalboard", "%s",  pedal_present() ? "online" : "absent"),
    // 64-bit µs clock: millis() would wrap after 49.7 days on the install.
    FACT_ROW("uptime",     "%lu", (unsigned long)(esp_timer_get_time() / 1000000LL)),
    // The shortest steady same-key repeat the dispatch layer honours with the
    // current settings: the minimum strike, the retrigger gap, and one safety
    // tick of lateness each for the deferred release and the deferred strike.
    FACT_ROW("repeatms",   "%lu", (unsigned long)(g_minStrikeMs + g_minRetriggerGapMs + 2 * kSafetyTickMs)),
    // Diagnostics for the app's System page (docs/BLE_DIAG.md), read when asked.
    { "temp",      true, tempValue },
    FACT_ROW("heap",       "%u",  (unsigned)ESP.getFreeHeap()),
    FACT_ROW("heapmin",    "%u",  (unsigned)ESP.getMinFreeHeap()),
    FACT_ROW("heapblock",  "%u",  (unsigned)ESP.getMaxAllocHeap()),
    FACT_ROW("heapsize",   "%u",  (unsigned)ESP.getHeapSize()),
    FACT_ROW("reset",      "%s",  resetWord()),
    FACT_ROW("crashes",    "%u",  (unsigned)s_bootCrashCount),
    FACT_ROW("tasks",      "%u",  (unsigned)uxTaskGetNumberOfTasks()),
    FACT_ROW("stack",      "%u",  (unsigned)uxTaskGetStackHighWaterMark(NULL)),
    { "taskstack", true, taskStackValue },
    FACT_ROW("looprate",   "%lu", (unsigned long)s_loopRate),
    { "loopms",    true, loopMsValue },
    { "rssi",      true, rssiValue },
    FACT_ROW("active",     "%d",  coilsEnergizedCount()),
    FACT_ROW("trips",      "%lu", (unsigned long)watchdogTrips()),
    // The Bluetooth lock (docs/BLE_LOCK.md, 2.1.0). !auth and !nonce are the
    // asking connection's; over USB !auth=1 and the nonce reads 32 zeros.
    FACT_ROW("lockproto",  "%d",  1),
    FACT_ROW("lock",       "%s",  ble_lock_state_word()),
    FACT_ROW("auth",       "%d",  ble_lock_asker_trusted() ? 1 : 0),
    { "nonce",     true, ble_lock_nonce_hex },
    FACT_ROW("guest",      "%lu", (unsigned long)ble_lock_guest_seconds()),
    // The `restart` console command exists (docs/SMART_PLUG.md, 2.1.1).
    FACT_ROW("restartproto", "%d",  1),
    // ledcolor / ledtint / ledfade / ledambient exist (docs/BLE_SETTINGS.md §4, 2.1.2).
    FACT_ROW("ledcolorproto", "%d", 1),
    // ledrest exists (docs/BLE_SETTINGS.md §4, 2.1.3).
    FACT_ROW("ledrestproto",  "%d", 1),
    // velsteps / steptable / calstrike exist (docs/BLE_SETTINGS.md, 2.1.5), and
    // how many keys hold a calibration row.
    FACT_ROW("stepsproto",    "%d", 1),
    FACT_ROW("stepkeys",      "%u", (unsigned)step_keys_calibrated()),
    // boardaddr exists (docs/BLE_SETTINGS.md, 2.1.6).
    FACT_ROW("boardaddrproto", "%d", 1),
    // Addresses answering on the power bus that are no board, pedal or All Call.
    { "strays",    true, straysValue },
    // velsmooth / strikecomp / stepdelay / strikebypass / holdpwm / holdafter
    // exist (docs/BLE_SETTINGS.md, 2.1.7); the lag in force now (0 when not);
    // how many keys hold a strike-delay row.
    FACT_ROW("compproto",     "%d", 1),
    FACT_ROW("strikelag",     "%lu", (unsigned long)comp_lag_in_force()),
    FACT_ROW("delaykeys",     "%u", (unsigned)step_delay_keys()),
    // The controller's millis() at the last calstrike that landed (0: none yet).
    FACT_ROW("calat",         "%lu", (unsigned long)s_calStrikeAtMs),
    // strikewin / topfull / i2cguard exist (docs/BLE_SETTINGS.md, 2.1.8), and
    // the board guard's counters since boot.
    FACT_ROW("hybridproto",   "%d", 1),
    FACT_ROW("i2cfix",        "%lu", (unsigned long)g_i2cFix),
    FACT_ROW("strayfix",      "%lu", (unsigned long)g_strayFix),
    FACT_ROW("chipfix",       "%lu", (unsigned long)g_chipFix),
    BOOL_ROW("leds",        g_ledsEnabled),
    INT_ROW ("ledmode",     appState.ledMode),
    INT_ROW ("ledbright",   appState.ledBrightness),
    INT_ROW ("ledcount",    appState.ledCount),
    INT_ROW ("ledoffset",   appState.ledOffset),
    INT_ROW ("ledscale",    appState.ledScalePct),
    INT_ROW ("ledtail",     appState.ledTail),
    BOOL_ROW("ledreverse",  appState.ledReverse),
    INT_ROW ("reactcolor",  appState.ledReactivePalette),
    INT_ROW ("ledglow",     appState.ledGlow),
    BOOL_ROW("velbright",   appState.ledVelBright),
    INT_ROW ("decay",       appState.noteDecayRate),
    INT_ROW ("rainspeed",   appState.rainbowSpeed),
    // The colour shown (2.1.2): six lowercase hex digits; the tint reads `off` when unset.
    { "ledcolor",   false, [](char *b, size_t n) {
          snprintf(b, n, "%06lx", (unsigned long)(appState.ledStaticColor & 0xFFFFFF)); } },
    { "ledtint",    false, [](char *b, size_t n) {
          if (s_ledTint < 0) snprintf(b, n, "off");
          else               snprintf(b, n, "%06lx", (unsigned long)s_ledTint); } },
    INT_ROW ("ledfade",     appState.ledFadeMs),
    INT_ROW ("ledambient",  appState.ledAmbient),
    BOOL_ROW("ledrest",     s_ledRest),           // 2.1.3: live only, never saved
    INT_ROW ("dimsecs",     g_idleDimSecs),
    INT_ROW ("dimfloor",    g_idleDimFloor),
    BOOL_ROW("keyviz",      g_keyboardVizEnabled),
    BOOL_ROW("fullpower",   g_fullPowerMode),
    INT_ROW ("volume",      g_masterVolume),
    DEC_ROW ("velcurve",    g_velCurve),
    INT_ROW ("velsteps",    g_velSteps),          // 2.1.5: 0 = smooth, 2..8 fixed steps
    BOOL_ROW("velsmooth",   g_velSmooth),         // 2.1.7
    BOOL_ROW("strikecomp",  g_strikeComp),
    INT_ROW ("holdpwm",     g_holdPwm),
    INT_ROW ("holdafter",   g_holdAfterMs),
    BOOL_ROW("strikebypass", g_strikeBypass),     // 2.1.7: live only, never saved
    INT_ROW ("strikewin",   g_strikeWinMs),       // 2.1.8
    BOOL_ROW("topfull",     g_topFull),
    BOOL_ROW("i2cguard",    g_i2cGuard),
    DEC_ROW ("velmult",     g_velocityMult),
    INT_ROW ("min",         g_minStrikePWM),       // minwhite is the same variable
    INT_ROW ("minblack",    g_minStrikePWMBlack),
    INT_ROW ("max",         g_maxStrikePWM),
    INT_ROW ("humanvel",    g_humanizeVel),
    INT_ROW ("humantime",   g_humanizeMs),
    INT_ROW ("burstgap",    g_burstGapMs),
    INT_ROW ("burstboost",  g_burstBoostPct),
    INT_ROW ("minstrike",   g_minStrikeMs),
    INT_ROW ("isostrike",   g_isoStrikeMs),
    INT_ROW ("isogap",      g_isoGapMs),
    INT_ROW ("gap",         g_minRetriggerGapMs),
    INT_ROW ("hold",        g_maxHoldMs),
    INT_ROW ("restrike",    g_restrikeMs),
    INT_ROW ("freq",        g_pwmFreqHz),
    DEC_ROW ("keyforce_white", keyForceMean(false)),
    DEC_ROW ("keyforce_black", keyForceMean(true)),
    BOOL_ROW("pedalon",     g_pedalEnabled),
    BOOL_ROW("pedalhalf",   g_pedalHalf),
    INT_ROW ("pedalup",     g_pedalUpCounts),
    INT_ROW ("pedaldown",   g_pedalDownCounts),
    // 2.1.6: each board's address in board order, lowercase hex ("40,41,42,43,44,4d,46").
    { "boardaddr", false, [](char *b, size_t n) {
          size_t at = 0; b[0] = 0;
          for (int i = 0; i < kNumPowerBoards && at < n; i++)
              at += snprintf(b + at, n - at, "%s%02x", i ? "," : "", powerBoards[i].chip.address()); } },
};

#undef FACT_ROW
#undef INT_ROW
#undef DEC_ROW
#undef BOOL_ROW

static void printSettingRow(const SettingRow &row) {
    char value[64];
    row.value(value, sizeof(value));
    Console.printf("%s%s=%s\n", row.fact ? "!" : "", row.name, value);
}

// `get <name>`: the name with or without its "!"; nullptr when unknown.
static const SettingRow *findSettingRow(const char *name) {
    if (*name == '!') name++;
    for (size_t i = 0; i < sizeof(kSettingRows) / sizeof(kSettingRows[0]); i++) {
        if (!strcmp(kSettingRows[i].name, name)) return &kSettingRows[i];
    }
    return nullptr;
}

// The console commands that drive a coil or the pedal servo directly, matched
// exactly as their handlers below match them (so no spelling that a handler
// would run slips past): refused while a firmware update runs. `note` only
// with a velocity other than 0 — the handler plays any non-zero velocity.
static bool energizesCoils(const char *line) {
    if (!strcmp(line, "sweep"))                                        return true;
    if (!strncmp(line, "pwm ", 4))                                     return true;   // sets + runs a sweep
    if (!strncmp(line, "testmin", 7) || !strncmp(line, "testmax", 7))  return true;
    if (!strncmp(line, "ramp ", 5))                                    return true;
    if (!strncmp(line, "pedaltest ", 10))                              return true;
    if (!strncmp(line, "fire ", 5))                                    return true;
    if (!strncmp(line, "rawnote ", 8))                                 return true;
    if (!strncmp(line, "calstrike ", 10))                              return true;   // 2.1.5
    if (!strncmp(line, "note ", 5)) {
        int n, v;
        return sscanf(line + 5, "%d %d", &n, &v) == 2 && v != 0;
    }
    return false;
}

// `restart` (docs/SMART_PLUG.md rule 10, 2.1.1): the reset it armed, as a
// Runs one console command. `line` is a NUL-terminated buffer the caller owns
// (its trailing spaces are trimmed in place); `source` says where it came
// from. Every reply goes through Console. For SRC_BLE the caller (the
// Bluetooth console) has checked the allow-list and turned the tee's mirror
// on when the asker listens.
static void handleLine(char *line, ConsoleSource source) {
    // Strip trailing whitespace. The line's own length — never the serial
    // reader's s_lineLen: Bluetooth lines come from a different buffer.
    size_t len = strlen(line);
    while (len > 0 && (line[len-1] == ' ' || line[len-1] == '\r')) {
        line[--len] = 0;
    }
    if (len == 0) return;

    Console.printf("> %s\n", line);

    // ble_console_poll() only passes allow-listed lines; checked again here so
    // no future caller can run a bench command from Bluetooth by mistake.
    if (source == SRC_BLE && !ble_console_allowed(line)) {
        Console.println(BLE_REFUSAL);
        return;
    }
    // The same for the Bluetooth lock: the console checked trust before the
    // call (and set the asker); checked again so no caller can skip it.
    if (source == SRC_BLE && !ble_lock_asker_trusted() && !ble_lock_untrusted_allowed(line)) {
        Console.println(BLE_LOCK_REFUSAL);
        return;
    }

    // A firmware update is running (docs/BLE_OTA.md §7): nothing typed or sent,
    // from any source, may drive a coil. The dispatch layer refuses anyway
    // (SAFETY.md rule 9); this is the polite layer. off, broadcast, panic,
    // status, dump, get, save and the settings keep working.
    if (ble_ota_session_active() && energizesCoils(line)) {
        Console.println("  refused — updating firmware");
        return;
    }
    if (i2c_wave_active() && energizesCoils(line)) {
        Console.println("  refused — signal test running (`i2cwave stop` ends it)");
        return;
    }

    if (!strcmp(line, "help") || !strcmp(line, "?")) {
        printHelp();
    } else if (!strcmp(line, "status")) {
        printStatus();
    } else if (!strcmp(line, "dump")) {
        for (size_t i = 0; i < sizeof(kSettingRows) / sizeof(kSettingRows[0]); i++) {
            printSettingRow(kSettingRows[i]);
        }
        Console.println("end");
    } else if (!strcmp(line, "get") || !strncmp(line, "get ", 4)) {
        const char *name = line + 3;
        while (*name == ' ') name++;
        const SettingRow *row = findSettingRow(name);
        if (row) printSettingRow(*row);
        else     Console.println("  unknown setting");
    } else if (!strcmp(line, "off")) {
        if (i2c_wave_active()) i2c_wave_stop(Console);   // the bus must be up for a release
        comp_flush(); ledDelayFlush();             // nothing waiting in the strike-delay line strikes after the stop
        allKeysOff();
        clearLedReactive();
        pedal_release();          // pedal up → dampers drop → ringing stops
        forgetSustain();          // and stays up
        Console.println("  all keys released (per-board + ALLCALL)");
    } else if (!strcmp(line, "broadcast")) {
        broadcastAllOff();
        Console.println("  ALLCALL FULL_OFF broadcast sent to 0x70");
    } else if (!strcmp(line, "panic")) {
        // Emergency stop. Hammers ALLCALL FULL_OFF five times with delays
        // to defeat bus glitches that single broadcasts might lose. Also
        // forces Full Power mode so any further notes don't use PWM.
        if (i2c_wave_active()) i2c_wave_stop(Console);   // the bus must be up for a release
        for (int i = 0; i < 5; ++i) { broadcastAllOff(); delay(40); }
        comp_flush(); ledDelayFlush();             // nothing waiting in the strike-delay line strikes after the stop
        allKeysOff();
        clearLedReactive();
        pedal_release();          // dampers down — stop the ringing too
        forgetSustain();          // and stays up
        g_fullPowerMode = true;
        Console.println("  PANIC: all solenoids released, Full Power forced ON");
    } else if (!strcmp(line, "restart")) {
        // Reset the controller on request (docs/SMART_PLUG.md rule 10): the
        // piano goes quiescent the way an update makes it, then loop() resets
        // it kRestartDelayMs later. Never during an update, and never while
        // this image is on trial: a reset before it has confirmed itself rolls
        // it back (docs/BLE_OTA.md §9).
        if (ble_ota_session_active()) { Console.println("  refused — updating firmware"); return; }
        if (!strcmp(fw_ota_word(), "pending")) {
            Console.println("  refused — this firmware has not confirmed itself yet");
            return;
        }
        piano_stop_for_update();      // bench test ended, queue flushed, every coil released, pedal up, strip dark
        set_energize_inhibit(true);   // after the stop: ending a bench test clears the inhibit
        // (A software reset is a clean boot for the crash counter — it counts
        // only panic, watchdog and brownout resets — so nothing to clear.)
        Console.println("  restarting");
        if (s_restartAtMs == 0) {     // a repeated `restart` keeps the first deadline
            const uint32_t at = millis() + kRestartDelayMs;
            s_restartAtMs = at ? at : 1;
            Serial.printf("[restart] requested over %s — resetting in %lu ms\n",
                          source == SRC_BLE ? "Bluetooth" : "USB", (unsigned long)kRestartDelayMs);
        }
    } else if (!strcmp(line, "snappy")) {
        // Lowest-latency "like before" preset: no LED blocking, no timing
        // deferral — every NoteOn fires the instant it arrives.
        g_ledsEnabled   = false;    // kill the 9ms/frame FastLED BLE-starve
        g_fullPowerMode = true;     // no PWM
        g_minRetriggerGapMs = 0;    // no retrigger deferral
        g_minStrikeMs   = 20;       // just enough to guarantee a strike
        g_restrikeMs    = 0;        // no auto-tremolo
        g_humanizeMs    = 0;        // no random note-on deferral (arrival → strike is exact)
        g_humanizeVel   = 0;        // no random velocity scatter
        clearLedReactive();
        fill_solid(leds, LED_COUNT, CRGB::Black); FastLED.show();
        s_ledForceFrame = true;     // whenever the strip is on again, draw the mode afresh
        settings_save();
        Console.println("  SNAPPY preset applied + saved: leds off, fullpower, gap 0, "
                        "minstrike 20, restrike off, humantime 0, humanvel 0 "
                        "— lowest latency");
    } else if (!strcmp(line, "cinematic")) {
        // Expressive/soft preset for subtle pieces (Interstellar, Zimmer, etc.):
        // velocity DYNAMICS on (so pp stays soft, ff swells), and short min-strike so quiet
        // notes still sound. Leaves the user's min/max strike RANGE alone (that's
        // the piano-specific soft↔loud calibration) — this flips the enablers.
        g_fullPowerMode = false;    // <-- key: velocity→force dynamics (not max-every-note)
        g_minStrikeMs   = 45;       // soft short notes still strike
        g_minRetriggerGapMs = 22;   // clean fast repeats without machine-gunning
        g_restrikeMs    = 0;        // no tremolo by default (add with 'restrike' if a note must sing)
        g_ledsEnabled   = true;     // lights on
        appState.ledMode = LED_MODE_NOTE_REACTIVE;
        settings_save();
        Console.printf("  CINEMATIC preset applied + saved: velocity dynamics ON, "
                       "minstrike 45, gap 22. Strike range kept (min=%u max=%u).\n"
                       "  For soft pp: lower 'min' until the quietest notes just barely sound.\n"
                       "  For a note that must sustain: 'restrike 120' adds a gentle tremolo.\n",
                       g_minStrikePWM, g_maxStrikePWM);
    } else if (!strcmp(line, "save")) {
        settings_save();
    } else if (!strcmp(line, "reset")) {
        settings_factory();
        ble_lock_after_settings_reset(Console);   // the lock is not a setting: keys written back
        settings_keep_board_addrs();              // nor are the board addresses (2.1.6)
        Console.println("  reboot now to load factory defaults from config.h");
    } else if (!strcmp(line, "lock") || !strncmp(line, "lock ", 5) ||
               !strcmp(line, "claim") || !strncmp(line, "claim ", 6) ||
               !strcmp(line, "auth") || !strncmp(line, "auth ", 5)) {
        // The Bluetooth lock from USB (docs/BLE_LOCK.md): never locked here.
        // Over Bluetooth these words never reach handleLine (ble_console).
        ble_lock_handle_usb(line);
    } else if (!strncmp(line, "i2cwave", 7)) {
        // Bench signal test (include/i2c_wave.h): a square wave on the
        // power-board bus lines for the scope. The bus is down for the whole
        // test, so it runs only with every coil verified off and energize
        // inhibited — the module does that — and never during an update.
        if (ble_ota_session_active()) { Console.println("  refused — updating firmware"); return; }
        char which[8] = "";
        unsigned long hz = 0, secs = 0;                     // 0 = until stopped
        const int got = sscanf(line + 7, "%7s %lu %lu", which, &hz, &secs);
        if (got >= 1 && !strcmp(which, "stop")) {
            if (i2c_wave_active()) { i2c_wave_stop(Console); flushEventQueue(); comp_flush(); ledDelayFlush(); }
            else Console.println("  signal test: not running");
            return;
        }
        if (got >= 1 && !strcmp(which, "bus")) {            // bus [seconds]: no frequency
            secs = (got >= 2) ? hz : 0;
            hz = 0;
        } else if (got < 2) {
            Console.println("  usage: i2cwave scl|sda|both <hz 10..2000000> [seconds]  |  i2cwave bus [seconds]  |  i2cwave stop");
            return;
        }
        flushEventQueue();
        // i2c_wave_start() releases every coil only once its arguments pass,
        // so the strike-delay line's waiting releases go to the dispatcher now
        // rather than being dropped; its waiting strikes are dropped.
        comp_flush_keep_releases(); ledDelayFlush();
        i2c_wave_start(which, (uint32_t)hz, (uint32_t)secs, Console);
    } else if (!strcmp(line, "sweep")) {
        testSweepAllBoards();
    } else if (!strncmp(line, "pwm ", 4)) {
        int v = atoi(line + 4);
        if (v < 0 || v > 4095) { Console.println("  PWM out of range (0..4095)"); return; }
        g_sweepStrikePWM = (uint16_t)v;
        Console.printf("  sweep PWM set to %d, running sweep\n", v);
        testSweepAllBoards();
    } else if (!strncmp(line, "min ", 4)) {
        int v = atoi(line + 4);
        if (v < 0 || v > 4095) { Console.println("  min PWM out of range"); return; }
        g_minStrikePWM = (uint16_t)v;
        Console.printf("  MIN_STRIKE_PWM = %d (velocity 1 now maps here)\n", v);
    } else if (!strncmp(line, "max ", 4)) {
        int v = atoi(line + 4);
        if (v < 0 || v > 4095) { Console.println("  max PWM out of range"); return; }
        g_maxStrikePWM = (uint16_t)v;
        Console.printf("  MAX_STRIKE_PWM = %d (velocity 127 now maps here)\n", v);
    } else if (!strncmp(line, "hold ", 5)) {
        int v = atoi(line + 5);
        set_max_hold_ms((uint32_t)(v < 0 ? 0 : v));   // clamps to thermal-safe ceiling
        Console.printf("  g_maxHoldMs = %lu ms (clamped to <= %d ms for fire safety)\n",
                       (unsigned long)g_maxHoldMs, MAX_HOLD_CEILING_MS);
    } else if (!strncmp(line, "gap ", 4)) {
        int v = atoi(line + 4);
        if (v < 0 || v > 300) { Console.println("  gap out of range (0..300 ms)"); return; }
        g_minRetriggerGapMs = (uint32_t)v;
        Console.printf("  g_minRetriggerGapMs = %d ms — same-key NoteOns within this window are deferred\n", v);
    } else if (!strncmp(line, "minstrike ", 10)) {
        int v = atoi(line + 10);
        if (v < 0 || v > 500) { Console.println("  minstrike out of range (0..500 ms)"); return; }
        g_minStrikeMs = (uint32_t)v;
        Console.printf("  g_minStrikeMs = %d ms — short NoteOffs deferred so the solenoid actually strikes\n", v);
    } else if (!strncmp(line, "isostrike ", 10)) {
        int v = atoi(line + 10);
        if (v < 0 || v > 500) { Console.println("  isostrike out of range (0..500 ms)"); return; }
        g_isoStrikeMs = (uint32_t)v;
        Console.printf("  g_isoStrikeMs = %d ms — a LONE short note (after silence) is stretched to at least this "
                       "(vs %lu ms inside a run). %s\n", v, (unsigned long)g_minStrikeMs,
                       (g_isoStrikeMs > g_minStrikeMs && g_isoGapMs > 0) ? "active" : "(<= minstrike or gap 0 → OFF)");
    } else if (!strncmp(line, "isogap ", 7)) {
        int v = atoi(line + 7);
        if (v < 0 || v > 2000) { Console.println("  isogap out of range (0..2000 ms)"); return; }
        g_isoGapMs = (uint32_t)v;
        Console.printf("  g_isoGapMs = %d ms — a note with more than this much silence before it counts as isolated "
                       "(0 = boost OFF)\n", v);
    } else if (!strncmp(line, "restrike ", 9)) {
        int v = atoi(line + 9);
        if (v != 0 && (v < 40 || v > 1000)) {
            Console.println("  restrike out of range (0 = off, or 40..1000 ms)"); return;
        }
        g_restrikeMs = (uint32_t)v;
        Console.printf("  g_restrikeMs = %d ms — %s\n", v,
                       v ? "held notes auto re-hit at this interval (tremolo sustain)"
                         : "auto re-strike OFF (held notes strike once)");
    } else if (!strncmp(line, "softrelease", 11) || !strncmp(line, "releasepwm", 10) ||
               !strncmp(line, "releasems", 9)) {
        // Removed in 2.1.4: every key-up is a plain cut. "unknown" is the word
        // the app reads as a refusal (docs/BLE_SETTINGS.md §5).
        Console.println("  unknown — soft release was removed in 2.1.4 (every key-up is a plain cut)");
    } else if (!strncmp(line, "keyforce ", 9)) {
        int note; float mult;
        if (sscanf(line + 9, "%d %f", &note, &mult) != 2) {
            Console.println("  usage: keyforce <midi 0..127> <0.0..4.0>"); return;
        }
        if (note < 0 || note > 127) { Console.println("  note out of range"); return; }
        if (mult < 0.0f || mult > 4.0f) { Console.println("  mult out of range (0..4)"); return; }
        g_keyForceMult[note] = mult;
        Console.printf("  g_keyForceMult[%d] = %.2fx\n", note, mult);
    } else if (!strncmp(line, "keyforce_all ", 13) ||
               !strncmp(line, "keyforce_white ", 15) ||
               !strncmp(line, "keyforce_black ", 15)) {
        // Group apply. Sets the multiplier on every key, every white key
        // (no sharps), or every black key (sharps only). Useful for
        // "all blacks are stiffer, bump them" without 36 individual writes.
        const char *arg = strchr(line, ' ') + 1;
        float mult = atof(arg);
        if (mult < 0.0f || mult > 4.0f) { Console.println("  mult out of range (0..4)"); return; }
        // Black key semitones in any octave: 1=C#, 3=D#, 6=F#, 8=G#, 10=A#
        bool wantWhite = strncmp(line, "keyforce_white", 14) == 0;
        bool wantBlack = strncmp(line, "keyforce_black", 14) == 0;
        bool wantAll   = !wantWhite && !wantBlack;
        int hits = 0;
        for (int n = 0; n < 128; n++) {
            int s = n % 12;
            bool isBlack = (s == 1 || s == 3 || s == 6 || s == 8 || s == 10);
            if (wantAll || (wantWhite && !isBlack) || (wantBlack && isBlack)) {
                g_keyForceMult[n] = mult;
                hits++;
            }
        }
        Console.printf("  set %d keys to %.2fx (%s)\n", hits, mult,
                       wantAll ? "all" : (wantWhite ? "white only" : "black only"));
    } else if (!strncmp(line, "velmult ", 8)) {
        float f = atof(line + 8);
        if (f < 0.1f || f > 5.0f) { Console.println("  velmult out of range (0.1..5.0)"); return; }
        g_velocityMult = f;
        Console.printf("  g_velocityMult = %.2f (incoming velocity scaled by this)\n", f);
    } else if (!strncmp(line, "freq ", 5)) {
        int hz = atoi(line + 5);
        if (hz < 24 || hz > 1526) { Console.println("  freq out of range (24..1526 Hz)"); return; }
        setAllBoardsPWMFreq((uint16_t)hz);
        Console.printf("  PWM carrier = %d Hz on all boards (higher = less coil hum)\n", hz);
    } else if (!strncmp(line, "fullpower ", 10)) {
        int v = atoi(line + 10);
        g_fullPowerMode = (v != 0);
        Console.printf("  fullpower = %s — %s\n",
                       g_fullPowerMode ? "ON" : "OFF",
                       g_fullPowerMode
                         ? "every NoteOn drives FULL_ON. Max force, no hum, no velocity."
                         : "velocity-mapped PWM with min/max/velmult.");
    } else if (!strncmp(line, "waterfall ", 10)) {
        int v = atoi(line + 10);
        g_waterfallEnabled = (v != 0);
        Console.println("  waterfall code has been removed — flag retained but unused");
    } else if (!strncmp(line, "keyviz ", 7)) {
        int v = atoi(line + 7);
        g_keyboardVizEnabled = (v != 0);
        Console.printf("  keyboard viz = %s (key highlight on NoteOn/Off)\n",
                       g_keyboardVizEnabled ? "ON" : "OFF");
    } else if (!strncmp(line, "dimsecs ", 8)) {
        int v = atoi(line + 8);
        if (v < 0 || v > 3600) { Console.println("  dimsecs out of range (0..3600, 0=never)"); return; }
        g_idleDimSecs = (uint32_t)v;
        Console.printf("  g_idleDimSecs = %d s — screen fades down after this long idle (0=never)\n", v);
    } else if (!strncmp(line, "leds ", 5)) {
        int v = atoi(line + 5);
        g_ledsEnabled = (v != 0);
        if (!g_ledsEnabled) { clearLedReactive(); fill_solid(leds, LED_COUNT, CRGB::Black); FastLED.show(); }
        else s_ledForceFrame = true;   // back on: a still colour or glow is drawn again, not left dark
        Console.printf("  LEDs = %s%s\n", g_ledsEnabled ? "ON" : "OFF",
                       g_ledsEnabled ? "" : " (no FastLED work — frees ~9ms/frame under load)");
    } else if (!strncmp(line, "ledmode ", 8)) {
        int v = atoi(line + 8);
        if (v < 0 || v >= LED_MODE_COUNT) { Console.println("  ledmode out of range (0=off 1=static 2=rainbow 3=reactive)"); return; }
        appState.ledMode = (LedMode)v;
        const char *nm[] = {"OFF","STATIC","RAINBOW","NOTE-REACTIVE"};
        Console.printf("  LED mode = %s\n", nm[v]);
    } else if (!strncmp(line, "ledbright ", 10)) {
        int v = atoi(line + 10);
        if (v < 0 || v > 255) { Console.println("  ledbright out of range (0..255)"); return; }
        appState.ledBrightness = (uint8_t)v;
        FastLED.setBrightness(appState.ledBrightness);
        Console.printf("  LED brightness = %d/255 (%d%%)\n", v, (v * 100) / 255);
    } else if (!strncmp(line, "ledcount ", 9)) {
        int v = atoi(line + 9);
        if (v < 1 || v > LED_COUNT) { Console.printf("  ledcount out of range (1..%d)\n", LED_COUNT); return; }
        appState.ledCount = (uint16_t)v;
        memset(noteHeat, 0, sizeof(noteHeat));
        Console.printf("  LED count = %d (mapping updates live; reboot to change clock-out length)\n", v);
    } else if (!strncmp(line, "ledoffset ", 10)) {
        int v = atoi(line + 10);
        if (v < -LED_COUNT || v > LED_COUNT) { Console.println("  ledoffset out of range"); return; }
        appState.ledOffset = (int16_t)v;
        Console.printf("  LED offset = %d (shifts the lit LED under the played key)\n", v);
    } else if (!strncmp(line, "ledreverse ", 11)) {
        int v = atoi(line + 11);
        appState.ledReverse = (v != 0);
        Console.printf("  LED reverse = %s (strip runs %s)\n",
                       appState.ledReverse ? "ON" : "OFF",
                       appState.ledReverse ? "high-note → low-note" : "low-note → high-note");
    } else if (!strncmp(line, "reactcolor ", 11)) {
        int v = atoi(line + 11);
        if (v < 0 || v >= REACT_PALETTE_COUNT) { Console.println("  reactcolor out of range (0..7: rainbow/solid/velocity/fire/ocean/forest/lava/party)"); return; }
        appState.ledReactivePalette = (uint8_t)v;
        const char *pn[] = {"pitch-rainbow","solid","velocity","fire","ocean","forest","lava","party"};
        Console.printf("  note-reactive palette = %d (%s)\n", v, pn[v]);
    } else if (!strncmp(line, "ledscale ", 9)) {
        int v = atoi(line + 9);
        if (v < 10 || v > 400) { Console.println("  ledscale out of range (10..400 %)"); return; }
        appState.ledScalePct = (uint16_t)v;
        Console.printf("  LED scale = %d%% (trims the note→LED drift across the keyboard)\n", v);
    } else if (!strncmp(line, "ledtail ", 8)) {
        int v = atoi(line + 8);
        // ledTail is a uint8_t (and dump reports 0..255): 256..299 used to wrap.
        if (v < 0 || v > 255) { Console.println("  ledtail out of range (0..255)"); return; }
        appState.ledTail = (uint8_t)v;
        clearLedReactive();
        Console.printf("  LED tail = %d — the last %d LED(s) (past the solenoid keys) stay dark; "
                       "notes now map across %d LEDs\n", v, v, ledUsable());
    } else if (!strncmp(line, "ledtest ", 8)) {
        int note = atoi(line + 8);
        if (note < 0 || note > 127) { Console.println("  usage: ledtest <midi 0..127>"); return; }
        s_ledTestIdx = noteToLed((uint8_t)note);
        s_ledTestUntilMs = millis() + 4000;    // hold the white marker ~4 s
        s_ledReactiveDirty = true;
        Console.printf("  ledtest: note %d (%s) → LED %d lit white for 4 s — align it under the key\n",
                       note, noteNameC((uint8_t)note), s_ledTestIdx);
    } else if (!strncmp(line, "ledcolor ", 9)) {
        // The strip's own colour (2.1.2): Static mode and the Solid palette.
        // Saved as ledColor, the same value the screen's colour wheel sets.
        uint32_t rgb;
        if (!parseRgbHex(line + 9, &rgb)) { Console.println("  usage: ledcolor RRGGBB (6 hex digits)"); return; }
        appState.ledStaticColor = rgb;
        Console.printf("  LED colour = %06lx (static mode and the solid palette)%s\n",
                       (unsigned long)rgb,
                       s_ledTint >= 0 ? "; a tint shows over it until ledtint off" : "");
    } else if (!strncmp(line, "ledtint ", 8)) {
        // A live colour over ledcolor (2.1.2): the app's album-art colour. Never
        // saved (save and the auto-save do not know it), gone at a restart.
        const char *arg = line + 8;
        uint32_t rgb;
        if (!strcasecmp(arg, "off")) {
            s_ledTint = -1;
            Console.printf("  LED tint off: the strip shows ledcolor %06lx\n",
                           (unsigned long)(appState.ledStaticColor & 0xFFFFFF));
        } else if (parseRgbHex(arg, &rgb)) {
            s_ledTint = (int32_t)rgb;
            Console.printf("  LED tint = %06lx (live only, never saved; ledtint off returns to ledcolor)\n",
                           (unsigned long)rgb);
        } else {
            Console.println("  usage: ledtint RRGGBB|off");
            return;
        }
    } else if (!strncmp(line, "ledfade ", 8)) {
        long v;
        if (!parseLongIn(line + 8, 0, LED_FADE_MAX_MS, &v)) {
            Console.printf("  ledfade out of range (0..%d ms)\n", LED_FADE_MAX_MS);
            return;
        }
        appState.ledFadeMs = (uint16_t)v;
        Console.printf("  LED fade = %ld ms whenever the colour or the rest look changes%s\n", v, v == 0 ? " (0 = cut)" : "");
    } else if (!strncmp(line, "ledambient ", 11)) {
        long v;
        if (!parseLongIn(line + 11, 0, LED_AMBIENT_MAX, &v)) {
            Console.printf("  ledambient out of range (0..%d)\n", LED_AMBIENT_MAX);
            return;
        }
        appState.ledAmbient = (uint8_t)v;
        Console.printf("  LED ambient = %ld/255: with the solid palette the strip glows in its colour, notes on top%s\n",
                       v, v == 0 ? " (0 = no glow)" : "");
    } else if (!strncmp(line, "ledrest ", 8)) {
        // Between pieces (2.1.3): Reactive shows the colour shown solid along
        // the keyed strip, fading to the notes at 0. Never saved; over
        // Bluetooth it ends with the link that set it, over USB at a restart.
        const char *arg = line + 8;
        if (strcmp(arg, "0") != 0 && strcmp(arg, "1") != 0) {
            Console.println("  usage: ledrest 0|1");
            return;
        }
        ledRestSet(arg[0] == '1', source);
        Console.printf("  LED rest = %c (live only, never saved; %s)%s\n", arg[0],
                       s_ledRestBle ? "ends with this Bluetooth link" : "until a restart",
                       appState.ledMode == LED_MODE_NOTE_REACTIVE ? ""
                           : "; it shows in reactive mode only");
    } else if (!strncmp(line, "ledglow ", 8)) {
        int v = atoi(line + 8);
        if (v < 0 || v > 10) { Console.println("  ledglow out of range (0..10)"); return; }
        appState.ledGlow = (uint8_t)v;
        Console.printf("  LED glow = %d (each note lights ±%d neighbours with falloff)\n", v, v);
    } else if (!strncmp(line, "velbright ", 10)) {
        int v = atoi(line + 10);
        appState.ledVelBright = (v != 0);
        Console.printf("  velocity→brightness = %s\n", appState.ledVelBright ? "ON (harder = brighter)" : "OFF (all notes full)");
    } else if (!strncmp(line, "decay ", 6)) {
        int v = atoi(line + 6);
        if (v < 1 || v > 40) { Console.println("  decay out of range (1..40)"); return; }
        appState.noteDecayRate = (uint8_t)v;
        Console.printf("  decay = %d (higher = notes fade faster / linger less)\n", v);
    } else if (!strncmp(line, "rainspeed ", 10)) {
        int v = atoi(line + 10);
        if (v < 1 || v > 40) { Console.println("  rainspeed out of range (1..40)"); return; }
        appState.rainbowSpeed = (uint8_t)v;
        Console.printf("  rainbow speed = %d\n", v);
    } else if (!strncmp(line, "volume ", 7)) {
        int v = atoi(line + 7);
        if (v < 0 || v > 100) { Console.println("  volume out of range (0..100)"); return; }
        set_master_volume((uint8_t)v);
        Console.printf("  volume = %d%% (100 = full range; lower = softer overall)\n", v);
    } else if (!strcmp(line, "soft")) {
        // One-tap quiet preset. Full Power OFF is the big one — it forces every
        // note to maximum force, so nothing else can make the piano soft while
        // it's on. Then drop the volume and the velocity floor.
        g_fullPowerMode = false;
        set_master_volume(55);
        settings_save();
        Console.printf("  SOFT preset: fullpower OFF, volume 55%%.\n"
                       "  Still too loud? 'volume 35'. Notes dropping out? raise 'min' "
                       "(now %u) until the quietest ones sound again.\n", g_minStrikePWM);
    } else if (!strncmp(line, "minwhite ", 9)) {
        int v = atoi(line + 9);
        if (v < 0 || v > 4095) { Console.println("  minwhite out of range (0..4095)"); return; }
        g_minStrikePWM = (uint16_t)v;
        Console.printf("  white-key floor = %d\n", v);
    } else if (!strncmp(line, "minblack ", 9)) {
        int v = atoi(line + 9);
        if (v < 0 || v > 4095) { Console.println("  minblack out of range (0..4095)"); return; }
        g_minStrikePWMBlack = (uint16_t)v;
        Console.printf("  black-key floor = %d%s\n", v,
                       v == 0 ? " (0 = follow the white floor)" : "");
    } else if (!strcmp(line, "blereset")) {
        int n = NimBLEDevice::getNumBonds();
        NimBLEDevice::deleteAllBonds();
        Console.printf("  cleared %d stored BLE bond(s)\n", n);
        Console.println("  bonding is disabled, so none should accumulate. If the iPad still");
        Console.println("  refuses to connect, do 'Forget This Device' there ONCE — the stale");
        Console.println("  key is on its side — then pair again. It should not recur.");
    } else if (!strncmp(line, "burstboost ", 11)) {
        int v = atoi(line + 11);
        if (v < 0 || v > 100) { Console.println("  burstboost out of range (0..100 %)"); return; }
        g_burstBoostPct = (uint8_t)v;
        Console.printf("  burstboost = %d%% — fast notes pushed this far toward max force\n", v);
    } else if (!strncmp(line, "burstgap ", 9)) {
        int v = atoi(line + 9);
        if (v < 0 || v > 600) { Console.println("  burstgap out of range (0..600 ms)"); return; }
        g_burstGapMs = (uint32_t)v;
        Console.printf("  burstgap = %d ms — notes closer than this count as a burst\n", v);
    } else if (!strncmp(line, "testmin", 7) || !strncmp(line, "testmax", 7)) {
        // Fire ONE key at exactly its group's floor (or the ceiling) so you can
        // hear whether that setting is right. The floor is the number that
        // decides how soft the piano can play: too low and the note vanishes,
        // too high and all the quiet dynamics are squashed away.
        bool wantMax = (line[5] == 'a');            // testmAx vs testmIn (index 4 is 'm' in both)
        int note = 60;
        const char *arg = strchr(line, ' ');
        if (arg) note = atoi(arg + 1);
        if (note < 0 || note > 127) { Console.println("  usage: testmin|testmax [midi]"); return; }
        bool black = note_is_black((uint8_t)note);
        uint16_t lo = (black && g_minStrikePWMBlack > 0) ? g_minStrikePWMBlack
                                                         : g_minStrikePWM;
        uint16_t pwm = wantMax ? g_maxStrikePWM : lo;
        Console.printf("  %s on %s (%s key) at pwm=%u  [%s]\n",
                       wantMax ? "MAX" : "MIN", noteNameC((uint8_t)note),
                       black ? "BLACK" : "white", pwm,
                       wantMax ? "should be the loudest this key gets"
                               : "should be the QUIETEST that still reliably sounds");
        if (!manualFireNote((uint8_t)note, pwm)) {
            Console.println("  no board for that note (is the trunk connected?)");
            return;
        }
        delay(150);
        manualFireNote((uint8_t)note, 0);
        if (!wantMax) {
            Console.printf("  silent or weak? raise it:  %s %u\n",
                           black ? "minblack" : "minwhite", (unsigned)(lo + 100));
        }
    } else if (!strncmp(line, "ramp ", 5)) {
        // Threshold finder. Strikes ONE key repeatedly, stepping the force up,
        // printing each level. Listen for the first level that reliably sounds
        // - that is that group's true floor. Sitting far above it is what
        // throws away dynamic range.
        int note, from = 1200, to = 3400, step = 100;
        int got = sscanf(line + 5, "%d %d %d %d", &note, &from, &to, &step);
        if (got < 1 || note < 0 || note > 127) {
            Console.println("  usage: ramp <midi> [from] [to] [step]   e.g. ramp 60");
            return;
        }
        if (step < 10) step = 10;
        Console.printf("  ramping %s (%s key) from %d to %d step %d\n",
                       noteNameC((uint8_t)note),
                       note_is_black((uint8_t)note) ? "BLACK" : "white", from, to, step);
        Console.println("  listen for the FIRST level that reliably sounds:");
        for (int pwm = from; pwm <= to; pwm += step) {
            Console.printf("    %d\n", pwm);
            manualFireNote((uint8_t)note, (uint16_t)pwm);
            delay(140);
            manualFireNote((uint8_t)note, 0);
            delay(360);
            esp_task_wdt_reset();
        }
        Console.printf("  done. Set it with: %s <the level that first sounded>\n",
                       note_is_black((uint8_t)note) ? "minblack" : "minwhite");
    } else if (!strncmp(line, "dimfloor ", 9)) {
        int v = atoi(line + 9);
        if (v < 0 || v > 255) { Console.println("  dimfloor out of range (0..255)"); return; }
        g_idleDimFloor = (uint8_t)v;
        Console.printf("  idle dim floor = %d%s\n", v,
                       v == 0 ? " (screen goes FULLY dark - AMOLED burn-in safe)" : "");
    } else if (!strcmp(line, "boardaddr")) {
        for (int i = 0; i < kNumPowerBoards; i++) {
            char was[40] = " (default)";
            if (g_boardAddr[i]) snprintf(was, sizeof was, " (set on this piano; default 0x%02X)", board_default_addr(i));
            Console.printf("  boardaddr %d = 0x%02X%s (MIDI %u-%u): %s\n", i, powerBoards[i].chip.address(),
                           was,
                           powerBoards[i].midi_start, powerBoards[i].midi_start + powerBoards[i].key_count - 1,
                           powerBoards[i].connected ? "OK" : "MISSING");
        }
    } else if (!strncmp(line, "boardaddr ", 10)) {
        // A board whose address switch can't be set (2.1.6): `boardaddr 5 0x4d`,
        // or `boardaddr 5 default`. Only with every coil verified off; saved at once.
        int board;
        char arg[16], extra;
        if (sscanf(line + 10, "%d %15s %c", &board, arg, &extra) != 2 || board < 0 || board >= kNumPowerBoards) {
            Console.printf("  usage: boardaddr [<board 0..%d> <hex 40..77>|default]\n", kNumPowerBoards - 1);
            return;
        }
        uint8_t addr;
        if (!strcasecmp(arg, "default")) {
            addr = board_default_addr(board);
        } else {
            const char *h = (arg[0] == '0' && (arg[1] == 'x' || arg[1] == 'X')) ? arg + 2 : arg;
            char *end = nullptr;
            const long v = strtol(h, &end, 16);
            if (end == h || *end != '\0' || v < 0 || v > 0x7F) {
                Console.printf("  usage: boardaddr [<board 0..%d> <hex 40..77>|default]\n", kNumPowerBoards - 1);
                return;
            }
            addr = (uint8_t)v;
        }
        if (ble_ota_session_active() || i2c_wave_active()) {
            Console.println("  boardaddr refused: the bus is busy (an update or a wave test)");
            return;
        }
        const char *why = nullptr;
        if (!board_set_address(board, addr, &why)) {
            Console.printf("  boardaddr refused: %s\n", why ? why : "not allowed");
            return;
        }
        settings_save();
        g_status_dirty = true;
        refreshStraysIfIdle();                    // the stray it took is ours now
        Console.printf("  boardaddr %d = 0x%02X%s: %s\n", board, addr,
                       addr == board_default_addr(board) ? " (default)" : "",
                       powerBoards[board].connected ? "OK (it answers)" : "MISSING (nothing answers there)");
    } else if (!strncmp(line, "velsteps ", 9)) {
        long v;
        if (!parseLongIn(line + 9, 0, VEL_STEPS_MAX, &v) || v == 1) {
            Console.printf("  velsteps out of range (0 or 2..%d)\n", VEL_STEPS_MAX);
            return;
        }
        g_velSteps = (uint8_t)v;
        if (v == 0) Console.println("  velsteps = 0: the smooth velocity curve");
        else Console.printf("  velsteps = %ld: every note snaps to one of %ld fixed loudness steps%s\n", v, v,
                            g_fullPowerMode ? " (shows once fullpower is 0)" : "");
    } else if (!strcmp(line, "steptable clear")) {
        memset(g_stepTable, 0, sizeof(g_stepTable));
        g_stepTableGen++;
        step_delay_clear_all();                   // a delay row belongs to its steptable row (2.1.7)
        Console.println("  steptable cleared: every key spreads its steps over min..max");
    } else if (!strncmp(line, "steptable ", 10)) {
        // steptable <note>                 print the row
        // steptable <note> clear           forget it
        // steptable <note> <p1> .. <pN>    2..8 rising PWMs, 1..4095
        char buf[96];
        snprintf(buf, sizeof buf, "%s", line + 10);
        char *save = nullptr;
        char *tok = strtok_r(buf, " ", &save);
        long note;
        if (!tok || !parseLongIn(tok, 0, 127, &note)) {
            Console.println("  usage: steptable <note> [p1..pN rising 1..4095 | clear] | steptable clear");
            return;
        }
        StepRow &r = g_stepTable[note];
        tok = strtok_r(nullptr, " ", &save);
        if (!tok) {
            if (r.n < 2) { Console.printf("  steptable %ld: not calibrated\n", note); return; }
            Console.printf("  steptable %ld:", note);
            for (uint8_t i = 0; i < r.n; i++) Console.printf(" %u", (unsigned)r.pwm[i]);
            Console.println();
            return;
        }
        if (!strcmp(tok, "clear")) {
            memset(&r, 0, sizeof(r));
            g_stepTableGen++;
            step_delay_clear_key((uint8_t)note);  // 2.1.7: its delays go with it
            Console.printf("  steptable %ld cleared\n", note);
            return;
        }
        StepRow nr = {};
        while (tok) {
            long pwm;
            if (nr.n >= VEL_STEPS_MAX || !parseLongIn(tok, 1, 4095, &pwm) ||
                (nr.n > 0 && pwm <= nr.pwm[nr.n - 1])) {
                Console.println("  usage: steptable <note> [p1..pN rising 1..4095 | clear] | steptable clear");
                return;
            }
            nr.pwm[nr.n++] = (uint16_t)pwm;
            tok = strtok_r(nullptr, " ", &save);
        }
        if (nr.n < 2) {
            Console.println("  usage: steptable <note> [p1..pN rising 1..4095 | clear] | steptable clear");
            return;
        }
        r = nr;
        g_stepTableGen++;
        step_delay_clear_key((uint8_t)note);      // 2.1.7: new steps, delays to measure again
        Console.printf("  steptable %ld = %u steps (saved by save or the auto-save)\n", note, (unsigned)nr.n);
    } else if (!strncmp(line, "velsmooth ", 10)) {
        // 2.1.7: loudness slides along a key's measured steps instead of snapping.
        long v;
        if (!parseLongIn(line + 10, 0, 1, &v)) { Console.println("  velsmooth out of range (0 or 1)"); return; }
        g_velSmooth = (v != 0);
        Console.printf("  velsmooth = %ld: %s%s\n", v,
                       v ? "loudness slides between a key's steps" : "every note snaps to a step",
                       (g_fullPowerMode || g_velSteps < 2) ? " (shows with fullpower 0 and velsteps 2..8)" : "");
    } else if (!strncmp(line, "strikecomp ", 11)) {
        // 2.1.7: the strike-delay line (strike_comp.h). Off: what waits goes now.
        long v;
        if (!parseLongIn(line + 11, 0, 1, &v)) { Console.println("  strikecomp out of range (0 or 1)"); return; }
        g_strikeComp = (v != 0);
        if (!g_strikeComp) comp_tick(millis());
        if (!g_strikeComp)          Console.println("  strikecomp = 0: every note goes at once");
        else if (comp_in_force())   Console.printf("  strikecomp = 1: every note waits %lu ms less its strike delay\n",
                                                   (unsigned long)comp_lag_in_force());
        else Console.printf("  strikecomp = 1 (not in force: needs fullpower 0, velsteps 2..8 and a stepdelay row%s)\n",
                            g_strikeBypass ? "; strikebypass is 1" : "");
    } else if (!strcmp(line, "stepdelay clear")) {
        step_delay_clear_all();
        Console.println("  stepdelay cleared: no key has strike delays");
    } else if (!strncmp(line, "stepdelay ", 10)) {
        // stepdelay <note>                 print the row
        // stepdelay <note> clear           forget it
        // stepdelay <note> <d1> .. <dN>    one delay (0..250 ms) per steptable step
        static const char *kUsage = "  usage: stepdelay <note> [d1..dN 0..250, one per step | clear] | stepdelay clear";
        char buf[96];
        snprintf(buf, sizeof buf, "%s", line + 10);
        char *save = nullptr;
        char *tok = strtok_r(buf, " ", &save);
        long note;
        if (!tok || !parseLongIn(tok, 0, 127, &note)) { Console.println(kUsage); return; }
        tok = strtok_r(nullptr, " ", &save);
        if (!tok) {
            if (!step_delay_valid((uint8_t)note)) { Console.printf("  stepdelay %ld: none\n", note); return; }
            Console.printf("  stepdelay %ld:", note);
            for (uint8_t i = 0; i < g_stepDelay[note].n; i++) Console.printf(" %u", (unsigned)g_stepDelay[note].ms[i]);
            Console.println();
            return;
        }
        if (!strcmp(tok, "clear")) {
            if (strtok_r(nullptr, " ", &save)) { Console.println(kUsage); return; }
            step_delay_clear_key((uint8_t)note);
            Console.printf("  stepdelay %ld cleared\n", note);
            return;
        }
        StepDelayRow nd = {};
        while (tok) {
            long d;
            if (nd.n >= VEL_STEPS_MAX || !parseLongIn(tok, 0, STEP_DELAY_MAX_MS, &d)) { Console.println(kUsage); return; }
            nd.ms[nd.n++] = (uint8_t)d;
            tok = strtok_r(nullptr, " ", &save);
        }
        const StepRow &r = g_stepTable[note];
        if (r.n < 2 || r.n > VEL_STEPS_MAX || nd.n != r.n) {
            Console.printf("  stepdelay refused: key %ld has no steptable row of that length\n", note);
            return;
        }
        g_stepDelay[note] = nd;
        g_stepDelayGen++;
        Console.printf("  stepdelay %ld = %u delays (saved by save or the auto-save)\n", note, (unsigned)nd.n);
    } else if (!strncmp(line, "strikebypass ", 13)) {
        // 2.1.7: playing live, no strike delay. Never saved; over Bluetooth it
        // ends with the link that set it, over USB at a restart.
        const char *arg = line + 13;
        if (strcmp(arg, "0") != 0 && strcmp(arg, "1") != 0) {
            Console.println("  usage: strikebypass 0|1");
            return;
        }
        strikeBypassSet(arg[0] == '1', source);
        Console.printf("  strike bypass = %c (live only, never saved; %s)\n", arg[0],
                       s_strikeBypassBle ? "ends with this Bluetooth link" : "until a restart");
    } else if (!strncmp(line, "holdpwm ", 8)) {
        // 2.1.7: a struck coil drops to this PWM holdafter ms after its strike.
        long v;
        if (!parseLongIn(line + 8, 0, 4095, &v) || (v != 0 && v < HOLD_PWM_MIN)) {
            Console.println("  holdpwm out of range (0 or 200..4095)");
            return;
        }
        g_holdPwm = (uint16_t)v;
        if (v == 0) Console.println("  holdpwm = 0: a struck key stays at its strike level");
        else Console.printf("  holdpwm = %ld: a key struck harder drops to it %u ms after the strike%s\n", v,
                            (unsigned)g_holdAfterMs, g_fullPowerMode ? " (shows once fullpower is 0)" : "");
    } else if (!strncmp(line, "holdafter ", 10)) {
        long v;
        if (!parseLongIn(line + 10, HOLD_AFTER_MIN_MS, HOLD_AFTER_MAX_MS, &v)) {
            Console.println("  holdafter out of range (20..500 ms)");
            return;
        }
        g_holdAfterMs = (uint16_t)v;
        Console.printf("  holdafter = %ld ms%s\n", v, g_holdPwm ? "" : " (holdpwm is 0: no drop)");
    } else if (!strncmp(line, "strikewin ", 10)) {
        // 2.1.8: PWM only while the hammer is thrown, then FULL_ON (power_boards.h).
        long v;
        if (!parseLongIn(line + 10, 0, STRIKE_WIN_MAX_MS, &v) || (v != 0 && v < STRIKE_WIN_MIN_MS)) {
            Console.println("  strikewin out of range (0 or 40..300 ms)");
            return;
        }
        g_strikeWinMs = (uint16_t)v;
        if (v == 0) Console.println("  strikewin = 0: a key is held at its strike level");
        else Console.printf("  strikewin = %ld ms: a soft key goes to full power %ld ms after its strike%s%s\n", v, v,
                            g_holdPwm ? " (holdpwm not used while this is on)" : "",
                            g_fullPowerMode ? " (shows once fullpower is 0)" : "");
    } else if (!strncmp(line, "topfull ", 8)) {
        long v;
        if (!parseLongIn(line + 8, 0, 1, &v)) { Console.println("  topfull out of range (0 or 1)"); return; }
        g_topFull = (v != 0);
        Console.printf("  topfull = %ld: %s%s\n", v,
                       v ? "the top loudness step strikes at full power" : "the top step strikes at its own PWM",
                       (v && (g_fullPowerMode || g_velSteps < 2)) ? " (shows with fullpower 0 and velsteps 2..8)" : "");
    } else if (!strncmp(line, "i2cguard ", 9)) {
        long v;
        if (!parseLongIn(line + 9, 0, 1, &v)) { Console.println("  i2cguard out of range (0 or 1)"); return; }
        g_i2cGuard = (v != 0);
        Console.printf("  i2cguard = %ld: %s\n", v,
                       v ? "every coil write is read back, and the boards are scrubbed for stray outputs"
                         : "writes as before, no read-back");
    } else if (!strncmp(line, "calstrike ", 10)) {
        // The app's listening calibration (2.1.5): one strike at a raw PWM for
        // CAL_STRIKE_MS, then the verified OFF; one at a time, CAL_STRIKE_GAP_MS apart.
        static uint32_t s_lastCalMs = 0;
        int note, pwm;
        char extra;
        if (sscanf(line + 10, "%d %d %c", &note, &pwm, &extra) != 2 ||
            note < 0 || note > 127 || pwm < 1 || pwm > 4096) {
            Console.println("  usage: calstrike <note 0..127> <pwm 1..4096>");
            return;
        }
        const uint32_t now = millis();
        if (s_lastCalMs != 0 && now - s_lastCalMs < CAL_STRIKE_GAP_MS) {
            Console.printf("  calstrike refused: too soon (one every %d ms)\n", CAL_STRIKE_GAP_MS);
            return;
        }
        const uint32_t struckAt = millis();        // the coil is written inside calStrike, well within this ms
        if (!calStrike((uint8_t)note, (uint16_t)pwm, CAL_STRIKE_MS)) {
            Console.println("  calstrike refused: that key is busy or has no board");
            return;
        }
        s_lastCalMs = now ? now : 1;
        s_calStrikeAtMs = struckAt ? struckAt : 1;
        s_lastNoteActivityMs = now;
        Console.printf("  calstrike %d at %d: struck for %d ms\n", note, pwm, CAL_STRIKE_MS);
    } else if (!strncmp(line, "velcurve ", 9)) {
        float f = atof(line + 9);
        if (f < 0.4f || f > 3.0f) { Console.println("  velcurve out of range (0.4..3.0)"); return; }
        g_velCurve = f;
        Console.printf("  velcurve = %.2f  (%s)\n", f,
                       f > 1.05f ? "soft end expanded - more expressive"
                     : f < 0.95f ? "soft end compressed - louder quiet notes"
                                 : "linear");
    } else if (!strncmp(line, "humanvel ", 9)) {
        int v = atoi(line + 9);
        if (v < 0 || v > 30) { Console.println("  humanvel out of range (0..30)"); return; }
        g_humanizeVel = (uint8_t)v;
        Console.printf("  humanvel = %d (+/- velocity scatter; 0 = machine-exact)\n", v);
    } else if (!strncmp(line, "humantime ", 10)) {
        int v = atoi(line + 10);
        if (v < 0 || v > 40) { Console.println("  humantime out of range (0..40 ms)"); return; }
        g_humanizeMs = (uint8_t)v;
        Console.printf("  humantime = %d ms (chord roll / breath; 0 = perfectly simultaneous)\n", v);
    } else if (!strcmp(line, "expressive")) {
        // The "stop sounding like a robot" preset. The big one is the strike
        // RANGE: a high min floor squashes every note into the top of the
        // force range, so no dynamics survive no matter what the MIDI says.
        g_fullPowerMode = false;
        g_minStrikePWM  = 2400;
        g_maxStrikePWM  = 4095;
        g_velCurve      = 1.7f;
        g_humanizeVel   = 6;
        g_humanizeMs    = 12;
        set_master_volume(100);
        settings_save();
        Console.println("  EXPRESSIVE preset + saved:");
        Console.println("    min 2400 / max 4095  <- widened from a squashed range");
        Console.println("    velcurve 1.7, humanvel 6, humantime 12 ms");
        Console.println("  Tune from here: if quiet notes DROP OUT, raise 'min' by 100 at a");
        Console.println("  time until every key sounds. If it's too loud, lower 'max'.");
    } else if (!strncmp(line, "pedalon ", 8)) {
        int v = atoi(line + 8);
        if (v != 0) {
            g_pedalEnabled = true;
            pedal_init();
        } else {
            // Lift the servo FIRST: pedal_release() does nothing once the
            // pedal is disabled, and a pedal left down keeps the piano ringing.
            pedal_release();
            g_pedalEnabled = false;
        }
        Console.printf("  sustain pedal = %s\n", g_pedalEnabled ? "ENABLED" : "disabled");
    } else if (!strncmp(line, "pedalup ", 8)) {
        int v = atoi(line + 8);
        if (v < 80 || v > 600) { Console.println("  pedalup out of range (80..600 counts)"); return; }
        g_pedalUpCounts = (uint16_t)v;
        pedal_release();                    // move to the new UP position now
        Console.printf("  pedal UP = %d counts (~%.2f ms pulse)\n", v, v * 20.0 / 4096.0);
    } else if (!strncmp(line, "pedaldown ", 10)) {
        int v = atoi(line + 10);
        if (v < 80 || v > 600) { Console.println("  pedaldown out of range (80..600 counts)"); return; }
        g_pedalDownCounts = (uint16_t)v;
        Console.printf("  pedal DOWN = %d counts (~%.2f ms pulse)\n", v, v * 20.0 / 4096.0);
    } else if (!strncmp(line, "pedalhalf ", 10)) {
        int v = atoi(line + 10);
        g_pedalHalf = (v != 0);
        Console.printf("  half-pedalling = %s\n", g_pedalHalf
                       ? "ON (CC64 value maps continuously)"
                       : "off (CC64 <64 = up, >=64 = down)");
    } else if (!strncmp(line, "pedaltest ", 10)) {
        // Drive the servo to a raw count so you can find the endpoints safely.
        int v = atoi(line + 10);
        if (v < 80 || v > 600) { Console.println("  pedaltest out of range (80..600)"); return; }
        if (!g_pedalEnabled) { Console.println("  enable it first: pedalon 1"); return; }
        pedal_test_counts((uint16_t)v);
        Console.printf("  pedal servo -> %d counts (~%.2f ms). Creep up on the limits — "
                       "a stalled servo cooks itself.\n", v, v * 20.0 / 4096.0);
    } else if (!strncmp(line, "fire ", 5)) {
        int b, c, p;
        if (sscanf(line + 5, "%d %d %d", &b, &c, &p) != 3) {
            Console.println("  usage: fire <board> <channel> <pwm>"); return;
        }
        bool ok = manualFire((uint8_t)b, (uint8_t)c, (uint16_t)p);
        Console.printf("  fire board=%d ch=%d pwm=%d → %s\n",
                       b, c, p, ok ? "OK" : "FAIL");
    } else if (!strncmp(line, "note ", 5)) {
        int n, v;
        if (sscanf(line + 5, "%d %d", &n, &v) != 2) {
            Console.println("  usage: note <midi> <velocity>"); return;
        }
        // Through the strike-delay line (2.1.7), as the queue's notes are.
        comp_submit(v != 0, (uint8_t)n, (uint8_t)v, millis());
    } else if (!strncmp(line, "rawnote ", 8)) {
        // Strike tester: fire a MIDI note at a RAW pwm (0..4096), bypassing
        // the velocity curve / min-strike. Lets you sweep
        // FORCE independently; the GUI handles the release timing (DURATION).
        int n, pwm;
        if (sscanf(line + 8, "%d %d", &n, &pwm) != 2) {
            Console.println("  usage: rawnote <midi> <pwm 0..4096>"); return;
        }
        if (pwm < 0) pwm = 0; if (pwm > 4096) pwm = 4096;
        bool ok = manualFireNote((uint8_t)n, (uint16_t)pwm);
        Console.printf("  rawnote %d pwm=%d → %s\n", n, pwm, ok ? "OK" : "no board for note");
    } else {
        Console.printf("  unknown command — type 'help'\n");
    }
}

static void pollSerial() {
    // Cap commands handled per loop iteration. The GUI MIDI player streams
    // `note` lines in bursts (10-note chords); without a cap a burst would
    // dispatch unbounded inline I²C writes here, bypassing the event-drain
    // budget and delaying the safety ticks. Leftover bytes stay in the RX
    // buffer and are handled next iteration (loop runs ~1 kHz idle).
    int linesHandled = 0;
    while (Serial.available() && linesHandled < 8) {
        int c = Serial.read();
        if (c < 0) break;
        if (c == '\n' || c == '\r') {
            if (s_lineLen > 0) {
                s_lineBuf[s_lineLen] = 0;
                handleLine(s_lineBuf, SRC_USB);
                s_lineLen = 0;
                linesHandled++;
            }
        } else if (s_lineLen < sizeof(s_lineBuf) - 1) {
            s_lineBuf[s_lineLen++] = (char)c;
        }
    }
    // Serial activity (GUI MIDI player / console) counts as piano activity
    // for the idle dimmer — a serial-driven song must not dim mid-piece.
    if (linesHandled > 0) s_lastNoteActivityMs = millis();
}

static void onBleConnected() {
    appState.bleConnected = true;
    appState.peerName = "MIDI client";
    Serial.println("[BLE] central connected");
    g_status_dirty = true;
}

// Set by onBleDisconnected (NimBLE task, core 0); serviced by loop() on
// core 1. We do NOT call allKeysOff() from the BLE callback: that runs on a
// different core than the dispatch pipeline, so it would race with a
// concurrent fireNoteOnNow / tickPendingFires and could leave a solenoid
// energized AFTER the stop (queued NoteOns firing post-disconnect). Handling
// it on core 1 makes the stop + eventQ flush + dispatch strictly sequential.
static volatile bool g_requestStopFromDisconnect = false;

static void onBleDisconnected() {
    appState.bleConnected = false;
    appState.peerName = "";
    Serial.println("[BLE] central disconnected — restarting advertising");
    g_status_dirty = true;

    // Defer the actual solenoid stop to loop() (core 1) — see the flag's
    // comment above. Keep this callback short.
    g_requestStopFromDisconnect = true;

    // Explicit re-advertise. lathoub's BLE-MIDI library should restart
    // advertising automatically on disconnect, but on some NimBLE versions
    // / iOS combos it's flaky — call it ourselves to be sure. NimBLE
    // start() is idempotent; if advertising is already running, no-op.
    NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
    if (adv) adv->start();
}

// Print why the chip just rebooted. Crucial for diagnosing recurring
// crashes — PANIC means software bug, INT_WDT/TASK_WDT means hang,
// BROWNOUT means power supply sagged (24V load too high or rail noise
// coupling into 5V), DEEPSLEEP/POWERON/EXT are normal.
static void logResetReason() {
    const char *name = "UNKNOWN";
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON:    name = "POWERON (cold boot)"; break;
        case ESP_RST_EXT:        name = "EXT (reset button)"; break;
        case ESP_RST_SW:         name = "SW (esp_restart called)"; break;
        case ESP_RST_PANIC:      name = "*** PANIC (software crash / Guru Meditation) ***"; break;
        case ESP_RST_INT_WDT:    name = "*** INT_WDT (interrupt watchdog) ***"; break;
        case ESP_RST_TASK_WDT:   name = "*** TASK_WDT (task watchdog) ***"; break;
        case ESP_RST_WDT:        name = "*** WDT (other watchdog) ***"; break;
        case ESP_RST_DEEPSLEEP:  name = "DEEPSLEEP (woke from sleep)"; break;
        case ESP_RST_BROWNOUT:   name = "*** BROWNOUT (power supply sagged) ***"; break;
        case ESP_RST_SDIO:       name = "SDIO"; break;
        default: break;
    }
    Serial.printf("[boot] reset reason: %s\n", name);
}

void setup() {
    // Larger RX buffer for MIDI-player bursts over serial: a 10-note chord
    // is ~130 bytes of `note` lines arriving back-to-back; combined with the
    // 8-line pollSerial budget this rides out multi-chord bursts without
    // overflow. Must be set before begin().
    Serial.setRxBufferSize(1024);
    // No Serial write may block the loop. The USB-Serial-JTAG CDC has a 0 ms
    // TX timeout until a host first reads, then 100 ms per write for the rest
    // of the boot — also after the cable is pulled, or with a host attached
    // that is not reading. A long reply (`help`, `status`, `dump` asked over
    // Bluetooth) could then stall loop() for seconds: no NoteOff handling, no
    // release watchdog. So: an 8 KB TX buffer (a whole `help` fits) and a
    // zero timeout, set explicitly so the core never raises it — a full
    // buffer drops bytes instead of waiting.
    Serial.setTxBufferSize(8192);
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0);
    delay(200);
    Serial.println("\n[piano] boot");
    logResetReason();
    Serial.printf("[fw] %s  running %s  state %s\n",
                  fw_version_full(), fw_running_slot(), fw_image_state_name());
    // Did a Bluetooth update roll back? One [ota] line, and the status line
    // says so for a minute (docs/BLE_OTA.md §9).
    ble_ota_boot_report();

    // Keep the authorship watermark in the flashed image. A volatile read
    // makes kBuildProvenance a live reference so the linker's --gc-sections
    // can't drop the string — it then appears in `strings firmware.bin`.
    { volatile char _kp = kBuildProvenance[0]; (void)_kp; }
    // The same for the version tag a Bluetooth update is checked against
    // (fw_info.h; docs/BLE_LOCK.md "Updates never go backwards").
    { volatile char _vt = g_fw_version_tag[0]; (void)_vt; }

    // Hardware watchdog. If the main loop hangs for more than 8 s (BLE host
    // task crash, Wire bus lockup, or any freeze), the ESP32 self-reboots.
    // After reboot, broadcastAllOff() below silences any solenoid still
    // energized from before the crash. Without this, a hung firmware leaves
    // coils energized indefinitely — the "screen dark + stuck note" mode.
    // 8 s timeout — fastest practical recovery. Stuck solenoid
    // heats ~5°C in 8 s vs the 80°C-in-5-min thermal envelope; this keeps
    // worst-case stuck-on heating bounded even across multiple crash loops.
    // Loop iteration is microseconds normally; only manual sweep is long
    // and feeds the watchdog internally.
    esp_task_wdt_init(8, true);    // panic on timeout
    esp_task_wdt_add(NULL);        // supervise the loopTask (current task)

    // Pull saved tunables from NVS BEFORE anything reads them. After this,
    // appState fields and the g_* globals reflect either user-saved values
    // or the config.h factory defaults.
    settings_load();

    // Crash-loop guard. If we got here 3+ times without a healthy uptime
    // in between, settings_boot_inc() forces Full Power on regardless of
    // saved settings. settings_boot_reset() in loop() clears the counter
    // once we've been running stably for 30 s. The count is kept for this
    // boot: in safe mode a firmware update is refused (ERR 10).
    s_bootCrashCount = settings_boot_inc();
    g_crashSafeMode  = (s_bootCrashCount >= 3);   // `!crashes` reports the count

    // *** EARLIEST fire-safety release ***
    // The PCA9685s hold their last PWM state across an ESP reset — a coil that
    // was energized when we crashed/rebooted is STILL DRIVING right now. On the
    // isolated board the PCA bus (Wire1) is independent of the display, so bring
    // it up and broadcast FULL_OFF *before* amoled.begin(), which is slow and —
    // on a flaky panel or a post-brownout boot — can hang in the infinite loop
    // below WITHOUT ever releasing the coils. This guarantees solenoids are cut
    // within ~150 ms of every boot even if the display never comes up.
#if PCA_USES_WIRE1
    Wire1.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_FREQ_HZ);
    PCA_BUS.setTimeOut(5);
    wire_lock_init();                         // mutex must exist before broadcastAllOff
    for (int i = 0; i < 3; ++i) { broadcastAllOff(); delay(50); }
    Serial.println("[boot] early ALLCALL FULL_OFF sent (pre-display safety)");
#endif

    if (!amoled.begin()) {
        Serial.println("[piano] amoled.begin() failed — check board variant");
        // Coils are already released above (isolated board). Keep re-releasing
        // while halted so nothing can creep back on, and feed the watchdog so
        // this stays a defined, SAFE halt rather than a WDT reboot loop.
        while (true) {
            esp_task_wdt_reset();
#if PCA_USES_WIRE1
            broadcastAllOff();
#endif
            delay(500);
        }
    }
    amoled.setRotation(1);
    amoled.setBrightness(appState.screenBrightness);
    beginLvglHelper(amoled);

    // Slow the shared I²C bus to a margin-safe rate. Touch + PMU + 8 PCA9685
    // chips + Cat7 trunk to power boards is a lot of capacitance; 100 kHz
    // gives a comfortable floor and we can bump to 400 kHz later once we've
    // verified clean transactions in scope.
#if PCA_USES_WIRE1
    // Isolated board: the DEDICATED PCA9685 bus (Wire1), its timeout, the wire
    // mutex, and the emergency all-off were ALL brought up early (before the
    // display) for fire safety. Re-broadcast FULL_OFF now that every rail is
    // definitely up — belt-and-suspenders in case the early one raced a rail.
    for (int i = 0; i < 3; ++i) {
        broadcastAllOff();
        delay(50);
    }
#else
    // Original board: PCAs share the touch/PMU bus that amoled.begin()
    // already initialized. Just bump the clock — do NOT call Wire.begin()
    // again, that would clobber the touch driver's config.
    Wire.setClock(I2C_FREQ_HZ);
    // CRITICAL for PWM-mode responsiveness: the ESP32 Arduino default I²C
    // timeout is 50 ms PER FAILED TRANSACTION. 20 ms keeps margin for the
    // touch controller's clock stretching while cutting worst-case stall 2.5×.
    PCA_BUS.setTimeOut(20);
    // Mutex must exist BEFORE any of our code touches the PCA bus.
    wire_lock_init();
    // Emergency release — the PCAs kept their last PWM state across the reset.
    for (int i = 0; i < 3; ++i) {
        broadcastAllOff();
        delay(50);
    }
#endif

    initPowerBoards();
    pedal_init();          // optional sustain-pedal servo (its own PCA9685)
    // Scan runs after ui_init() below so the result can also be mirrored on
    // the AMOLED via the I2C status label.

#if RUN_TEST_SWEEP_ON_BOOT
    // Click every wired channel in sequence — verifies the I²C → PCA9685 →
    // MOSFET → solenoid chain on each connected board before BLE comes up.
    // Disable in config.h once everything is validated.
    testSweepAllBoards();
#endif

    // Register only the physically-installed LEDs (from NVS, default 73) so
    // each show() clocks out just the real strip — ~4× faster than clocking
    // the full 300-LED array and lighter on core-1 during dense passages.
    // (Changing the count at runtime saves to NVS and takes effect on reboot;
    //  offset/reverse/palette/brightness all apply live with no reboot.)
    FastLED.addLeds<WS2812B, LED_DATA_PIN, GRB>(leds, ledN());
    FastLED.setBrightness(appState.ledBrightness);
    // Power budget for the strip's dedicated 5 V supply. FastLED scales down
    // any frame that would exceed it, so effects can't brown the rail out.
    FastLED.setMaxPowerInVoltsAndMilliamps(5, LED_MAX_MILLIAMPS);
    fill_solid(leds, LED_COUNT, CRGB::Black);
    FastLED.show();

    // Bluetooth: our own services FIRST, on the one shared server, THEN
    // BLE-MIDI. MIDI.begin() ends with advertising->start(), which runs the
    // single GATT server start; a service created after that triggers a GATT
    // reset that registers it twice, the first time with no characteristics.
    // MIDI.begin()'s own init() is then a no-op, createServer() returns this
    // same server, and it installs its server callbacks as before. Never call
    // srv->setCallbacks() here (one slot; the disconnect all-off needs it), and
    // the advertisement stays MIDI-only (the app finds NUS by discovery).
    NimBLEDevice::init(BLE_MIDI_DEVICE_NAME);
    NimBLEDevice::setMTU(255);
    NimBLEServer *srv = NimBLEDevice::createServer();
    ble_lock_init();            // the lock's keys + connection tracking, before anyone can connect
    ble_console_setup(srv);     // Nordic UART console (docs/BLE_SETTINGS.md)
    ble_ota_setup(srv);         // Device Information + firmware update (docs/BLE_OTA.md §3)

    // Fast advertising for quick auto-reconnect. Intervals are in 0.625 ms
    // units, so 32..64 = 20..40 ms — the BLE "fast connect" window Apple
    // devices scan for. The default is several times slower, which is what
    // makes a re-pair feel like it hangs. Cheap: we only advertise while
    // disconnected, so there's no ongoing cost once the iPad is on. Set
    // BEFORE MIDI.begin(): its advertising start is the one that runs, and
    // start() on an advertiser already running returns at once — set after
    // it, the fast intervals only took effect after the first disconnect.
    {
        NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
        if (adv) {
            adv->setMinInterval(32);   // 20 ms
            adv->setMaxInterval(64);   // 40 ms
        }
    }

    MIDI.begin(MIDI_CHANNEL_OMNI);
    MIDI.setHandleNoteOn(handleNoteOn);
    MIDI.setHandleNoteOff(handleNoteOff);
    MIDI.setHandleControlChange(handleControlChange);
    MIDI.setHandleProgramChange(handleProgramChange);
    MIDI.setHandlePitchBend(handlePitchBend);
    MIDI.setHandleClock(handleClock);

    BLEMIDI.setHandleConnected(onBleConnected);
    BLEMIDI.setHandleDisconnected(onBleDisconnected);

    // BLE MIDI does NOT need bonding, and bonding is precisely what causes the
    // "have to Forget This Device on the iPad before it will reconnect" fault:
    // the stored pairing keys on the two sides drift out of sync (a re-flash, a
    // full bond table, an NVS wipe) and iOS then refuses to reconnect using
    // keys the peripheral no longer honours. Standard BLE MIDI interfaces
    // connect unauthenticated, so turn bonding off entirely — with no keys
    // stored there is nothing left to go stale, and the iPad can reconnect
    // freely the way it does with any other MIDI interface.
    NimBLEDevice::setSecurityAuth(false, false, false);   // no bond, no MITM, no SC
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
    {
        int stale = NimBLEDevice::getNumBonds();
        if (stale > 0) {
            // Bonds left over from before bonding was disabled can still make
            // iOS attempt an encrypted reconnect that now cannot succeed.
            NimBLEDevice::deleteAllBonds();
            Serial.printf("[BLE] cleared %d stale bond(s) from a previous build\n", stale);
        }
    }

    // Advertising runs from MIDI.begin(); a no-op then, kept so it is certain.
    {
        NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
        if (adv) adv->start();
    }

    // MIDI.begin() started the GATT server: the console's and the update's
    // characteristics must now have real attribute handles. One [ble] line
    // each, either way.
    ble_console_check();
    ble_ota_check();

    ui_init();
    ui_refresh_status();
    scanI2CBus();   // populates the I2C label on the AMOLED + Serial summary
    Serial.printf("[piano] BLE MIDI advertising as \"%s\"\n", BLE_MIDI_DEVICE_NAME);
    Serial.println("[piano] serial console ready — type 'help' for commands");

    s_ui_mutex = xSemaphoreCreateMutex();
    // Pin LVGL to core 1 — SAME core as the Arduino loop. Both tasks share
    // Wire (LVGL's touch driver polls CST226SE at 0x5A; dispatch writes to
    // PCA9685s at 0x40..0x46). ESP32's Wire library is not multi-core safe,
    // so running LVGL on core 0 used to let touch polls interleave with
    // dispatch writes mid-transaction — the smoking gun for "screen dark +
    // stuck note + PWM hum" crashes during heavy passages. On the same
    // core, FreeRTOS serializes them and the race vanishes.
    xTaskCreatePinnedToCore(
        lvgl_render_task,   // function
        "lvgl",             // name
        8192,               // stack words
        nullptr,            // params
        1,                  // priority (below NimBLE host)
        &s_lvgl_task,
        1                   // core 1 — same as Arduino loop, serializes Wire access
    );
}

void loop() {
    esp_task_wdt_reset();   // feed the hardware watchdog — see setup()
    countLoopPass();        // !looprate / !loopms (docs/BLE_DIAG.md)

    // --- Safety FIRST, every iteration, before any note dispatch ---
    // Run the release watchdog + deferred-timer drain at the very top so a
    // flood of incoming notes can never delay the stuck-coil safety net.
    // These are cheap (a few hundred cmp ops) and touch only the PCA bus.
    static uint32_t lastSafetyTick = 0;
    uint32_t nowTop = millis();
    if (i2c_wave_active()) {
        // Bench signal test (i2c_wave.h): it holds the bus, every coil was
        // verified off before it began and nothing can energize until it
        // ends, so the safety ticks have nothing to do and no bus to do it on.
        i2c_wave_tick();
    } else if (nowTop - lastSafetyTick >= kSafetyTickMs) {   // ~100 Hz
        lastSafetyTick = nowTop;
        tickAutoRelease();
        tickPendingFires();
        tickRestrike();     // auto-tremolo for held notes (no-op when off)
    }

    // Service a BLE-disconnect stop request on THIS core (core 1). Doing it
    // here — not in the NimBLE callback (core 0) — keeps the flush +
    // allKeysOff sequential with dispatch, so no queued/deferred NoteOn can
    // re-energize a solenoid after the stop. settings_save() is intentionally
    // NOT called here (blocking NVS write in the hot path); the 30 s auto-save
    // and explicit "save" cover persistence.
    if (g_requestStopFromDisconnect) {
        g_requestStopFromDisconnect = false;
        // Whatever the source sent just before the link dropped may still sit
        // unparsed in the BLE-MIDI library's 64-byte queue. Parse it now with
        // its notes discarded, or the read below would strike them AFTER this
        // stop, with no NoteOff ever coming (the hold watchdog would have to
        // end them). 64 reads empty the queue: each consumes at least a byte.
        // A CC64 in there is forgotten below; a CC 120/121/123 just asks for
        // the all-off this block does anyway.
        s_discardBleNotes = true;
        for (int i = 0; i < 64 && MIDI.read(); i++) {}
        s_discardBleNotes = false;
        flushEventQueue();       // discard any MIDI events queued before the drop
        comp_flush(); ledDelayFlush();            // ... and those waiting in the strike-delay line
        allKeysOff();            // release outputs + clear every deferred timer
        clearLedReactive();      // and drop any sustained LEDs
        pedal_release();         // lift the pedal or the piano rings on
        forgetSustain();         // ... and keep it lifted until a source sends CC64 again
        Serial.println("[BLE] disconnect stop serviced on core 1");
    }

    // Service a MIDI All-Notes-Off / panic (CC 120/121/123) the same way.
    // Log sustain-pedal transitions from core 1 (never from the BLE callback).
    // This is the "do my MIDI files have pedal?" probe: play a song and watch
    // for these lines. Guarded print so a headless install can't block here.
    if (g_pedalEventDirty) {
        g_pedalEventDirty = false;
        if (Serial.availableForWrite() >= 64) {
            Serial.printf("[pedal] sustain %s (CC64=%u)\n",
                          g_sustainDown ? "DOWN" : "up", g_sustainRaw);
        }
    }

    if (g_requestAllOff) {
        g_requestAllOff = false;
        comp_flush(); ledDelayFlush();            // nothing waiting in the strike-delay line strikes after it
        allKeysOff();
        clearLedReactive();      // held LEDs release on all-notes-off too
        pedal_release();         // CC120/121/123 releases the pedal as well (the
                                 // stored CC64 was forgotten as the CC was parsed)
        Serial.println("[midi] all-notes-off serviced");
    }

    // `restart` (handleLine), once its deadline has passed. Every coil was
    // released and energizing inhibited when the command ran, and the passes
    // since ran as usual, so the Bluetooth console has flushed the reply. One
    // more ALLCALL all-off, then the reset; boot sends its own before anything.
    if (s_restartAtMs != 0 && (int32_t)(millis() - s_restartAtMs) >= 0) {
        // Drop the centrals first, so the tablet sees the link go at once
        // instead of waiting out its supervision timeout (the update's own
        // restart does the same); every coil is off and inhibited by now.
        NimBLEServer *srv = NimBLEDevice::getServer();
        if (srv != nullptr) {
            for (uint16_t h : srv->getPeerDevices()) srv->disconnect(h);
        }
        delay(100);
        broadcastAllOff();
        ESP.restart();
    }

    // Firmware update over Bluetooth (docs/BLE_OTA.md): the session's tick, at
    // most one Control frame and 4,096 bytes of image a pass, the self-test that
    // confirms a new image. After the safety ticks and the all-off services
    // above, so they always come first; before MIDI.read(), which keeps running
    // every pass during an update (notes are dropped at the funnel).
    ble_ota_tick();

    // The Bluetooth lock (docs/BLE_LOCK.md): the pairing window and guest play
    // end on time, a connection with five failed auths is dropped, closed
    // connections are forgotten. The screen's "Let a new tablet pair" lands
    // here (the LVGL callback only raises a flag). Before MIDI.read(), so an
    // ended guest play stops notes in this very pass.
    if (ui_take_pair_request()) ble_lock_open_window();
    ble_lock_tick();

    // Read every MIDI message waiting, up to 32 a pass (each read() parses one
    // and runs our handleNoteOn/Off/CC callbacks, which fill eventQ). One read
    // a pass spread a chord sent in one BLE packet over one pass per note, and
    // the library's 64-byte queue (about 21 messages) blocks the NimBLE task
    // when it is full: a chord now reaches dispatch in one pass. The event
    // drain below keeps its own cap of 24, and delay(1) at the end stays.
    //
    // The read stops at a stop: once a CC 120/121/123 has been parsed, or the
    // link has dropped, nothing more is read in this pass. The stop is serviced
    // at the top of the next pass and the rest is read after it — so a note
    // the source sent AFTER its all-off is not cut by that all-off (reading
    // one message a pass used to keep that order by itself), and bytes left
    // by a lost source go to the disconnect stop, which discards their notes.
    for (int i = 0; i < 32 && !g_requestAllOff && !g_requestStopFromDisconnect && MIDI.read(); i++) {}

    // Drain events for solenoid dispatch. CAP per iteration so a burst can't
    // monopolize the core with back-to-back blocking I²C writes and starve
    // the safety ticks / LVGL. Leftover events stay queued (128-deep) and
    // drain over the next iterations — loop runs fast enough (<1 ms idle)
    // that the cap doesn't add audible latency, but it guarantees the
    // watchdog above keeps its ~100 Hz cadence even under a note flood.
    static const int kMaxDrainPerLoop = 24;
    // The strike-delay line (2.1.7, strike_comp.h) first: what is due goes to
    // the dispatcher every pass, so its timing is to the pass, not the 10 ms
    // tick. After the safety ticks and the stops above (rule 6), like the drain.
    strikeBypassCheckLink();
    comp_tick(millis());
    ledDelayTick(millis());   // the lights whose sound has landed
    NoteEvent staged[kMaxDrainPerLoop];
    int staged_count = 0;
    NoteEvent e;
    while (staged_count < kMaxDrainPerLoop && dequeueEvent(e)) {
        // Fire / release the solenoid via the PCA9685 chain (outside the
        // queue lock — I²C is slow).
        // Through the strike-delay line (2.1.7): not in force, it dispatches
        // at once, exactly as before.
        comp_submit(e.on != 0, e.note, e.velocity, millis());

        // Light the note's LED RIGHT HERE — the same place, same instant the
        // solenoid fires — so the strip is perfectly in sync and never dropped
        // by LVGL lock contention (the old bug: reactions lived inside the
        // ui_lock block and vanished when the screen was busy). With strike
        // compensation in force the solenoid fires later, so the light waits
        // the same lag (ledReactLater).
        ledReactLater(e.on != 0, e.note, e.velocity, millis());

        staged[staged_count++] = e;
    }

    static uint32_t lastUiTick = 0;
    if (ui_lock(5)) {
        if (staged_count > 0) s_lastNoteActivityMs = millis();

        for (int i = 0; i < staged_count; i++) {
            const NoteEvent& e = staged[i];
            if (e.on) {
                appState.notesReceived++;
                appState.lastNote = e.note;
                appState.lastVelocity = e.velocity;
                // (LED reaction now fires in the dispatch loop above, in sync
                //  with the solenoid — not here, so it's never lost when the
                //  screen is busy.)
                ui_set_key(e.note, true);
                ui_refresh_note(e.note, e.velocity);
            } else {
                ui_set_key(e.note, false);
            }
        }

        // The status line: the BLE state, or `Restarting...` until a `restart`
        // resets the controller, else the firmware update's text while one
        // runs and for a minute after one (docs/BLE_OTA.md §7, §9), else the
        // bench signal test's, else the Bluetooth lock's pairing window or
        // guest play (docs/BLE_LOCK.md). Set only when it changes; the BLE
        // line goes back when the text ends.
        {
            static char s_otaShown[48] = "";
            char     ota[48];
            uint32_t otaRgb = 0;
            bool     awake  = true;    // an update, its outcome or the bench test keeps the screen on
            if (s_restartAtMs != 0) {
                snprintf(ota, sizeof ota, "Restarting...");   // ASCII: the status font has no "…"
                otaRgb = 0x60C0FF;                            // the update's blue
            } else if (!ble_ota_status_text(ota, sizeof ota, &otaRgb)) {
                if (i2c_wave_status_text(ota, sizeof ota)) otaRgb = 0x60C0FF;   // the bench test, in the update's blue
                else if (!ble_lock_status_text(ota, sizeof ota, &otaRgb, &awake)) ota[0] = '\0';
            }
            if (g_status_dirty || strcmp(ota, s_otaShown) != 0) {
                g_status_dirty = false;
                ui_refresh_status();                       // BLE state + peer line
                if (ota[0]) ui_set_status_text(ota, otaRgb);
                snprintf(s_otaShown, sizeof s_otaShown, "%s", ota);
            }
            // Guest play can run for hours: it does not hold the AMOLED bright.
            if (ota[0] && awake) s_lastNoteActivityMs = millis();
        }

        uint32_t now_locked = millis();
        if (now_locked - lastUiTick >= 40) {  // ~25 fps UI tick
            lastUiTick = now_locked;
            ui_tick();

            // --- Gradual idle dimming (runs at the same 25 Hz cadence,
            //     inside the LVGL lock since brightness shares the panel).
            // Idle = time since the MOST RECENT of {last note, last touch}.
            // lv_disp_get_inactive_time covers touch; s_lastNoteActivityMs
            // covers played notes. User's set level (appState.screen-
            // Brightness) is the wake target and is never modified here.
            static uint8_t s_curBright = 0;      // actual level on the panel
            static bool    s_dimInit = false;
            if (!s_dimInit) { s_curBright = appState.screenBrightness; s_dimInit = true; }

            uint32_t idleNoteMs  = now_locked - s_lastNoteActivityMs;
            if (s_lastNoteActivityMs == 0) idleNoteMs = UINT32_MAX;  // no notes yet
            uint32_t idleTouchMs = lv_disp_get_inactive_time(NULL);
            uint32_t idleMs = (idleNoteMs < idleTouchMs) ? idleNoteMs : idleTouchMs;

            uint8_t userLevel = appState.screenBrightness;
            uint8_t floorLevel = (userLevel < g_idleDimFloor) ? userLevel : g_idleDimFloor;
            uint8_t target = (g_idleDimSecs != 0 && idleMs >= g_idleDimSecs * 1000UL)
                             ? floorLevel : userLevel;

            if (s_curBright != target) {
                bool idleFade = (target < userLevel);   // going down BECAUSE idle
                if (s_curBright > target) {
                    if (idleFade) {
                        // Idle fade DOWN: slow + cinematic, 1 step / 40 ms
                        // ≈ 7 s from 180 → 10.
                        s_curBright--;
                    } else {
                        // User lowered the slider while awake — track it
                        // fast (16 steps / 40 ms ≈ 0.5 s), not at idle-fade
                        // speed (which lagged the slider by many seconds).
                        int16_t dn = (int16_t)s_curBright - 16;
                        s_curBright = (dn < target) ? target : (uint8_t)dn;
                    }
                } else {
                    // Ramp UP fast on activity: 16 steps / 40 ms ≈ 0.5 s.
                    uint16_t up = s_curBright + 16;
                    s_curBright = (up > target) ? target : (uint8_t)up;
                }
                amoled.setBrightness(s_curBright);
            }
        }
        ui_unlock();
    }
    // If we couldn't get the lock: the SOLENOIDS already fired (dispatch runs
    // before this block) — only this iteration's screen updates (key
    // highlights, note counter) are skipped. Worst case a key highlight
    // lags/misses one frame under heavy LVGL contention; audio is unaffected.

    static uint32_t lastFrame = 0;
    uint32_t now = millis();
    // Normally cap LED output at ~30 fps (each show() clocks the strip out and
    // competes with note dispatch). But when a note JUST lit an LED, push the
    // frame as soon as ~12 ms have passed so the reaction feels instant instead
    // of waiting up to 33 ms. A chord sets the flag once and one frame renders
    // every lit note, so this can't storm show() during dense passages.
    uint32_t frameGap = s_ledReactiveDirty ? 12 : 33;
    if (now - lastFrame >= frameGap) {
        lastFrame = now;
        s_ledReactiveDirty = false;
        updateLeds();
    }

    // Sustain pedal: apply the latest CC64 here on the dispatch core (never
    // from the BLE callback). Change-gated + rate-limited inside, and a no-op
    // when no pedal board is installed. Held up (0 is UP in both pedal modes,
    // and retries a failed lift) while a firmware update runs.
    pedal_tick((ble_ota_session_active() || i2c_wave_active() || s_restartAtMs != 0) ? 0 : g_sustainRaw);
    // (auto-release + pending-fire ticks now run at the TOP of loop() so a
    // note flood can never delay the safety net — see lastSafetyTick above.)

    // Board health: every 5 s, check the online PCA9685s still ACK (re-init
    // a glitched one, mark a vanished one offline); every 1 s, re-probe the
    // offline ones and bring back any that answer — the smart plug switches
    // their 24 V rail off whenever nothing plays. Cheap (an I²C address probe
    // per board) and self-healing if EMI from heavy PWM activity ever browns
    // a chip out.
    if (!i2c_wave_active()) tickChipHealth();   // not while the signal test holds the bus
    if (!i2c_wave_active()) tickBoardScrub(millis());   // 2.1.8: nothing with i2cguard 0

    // Drain anything typed in the serial console (PWM tuning commands).
    pollSerial();

    // Console lines that came over Bluetooth (the app's settings channel):
    // up to 4 per pass, allow-listed, run here on core 1 like serial lines.
    // They count as piano activity for the idle dimmer, as serial lines do.
    if (ble_console_poll(handleLine) > 0) s_lastNoteActivityMs = millis();

    // Persist tunables every 30 s. Cheap when nothing changed (NVS
    // internally dedupes writes against current flash contents).
    settings_tick();

    // Single diagnostic heartbeat every 30 s. Guarded by availableForWrite()
    // so a full/unread USB-CDC buffer (e.g. no monitor attached on the
    // permanent install) can never block the loop on a Serial write.
    static uint32_t lastHb = 0;
    if (now - lastHb >= 30000) {
        lastHb = now;
        if (Serial.availableForWrite() >= 128) {
            Serial.printf("[hb] up=%lus  freeHeap=%u  minHeap=%u  ble=%s  i2cFails=%lu\n",
                          (unsigned long)(now / 1000),
                          (unsigned)ESP.getFreeHeap(),
                          (unsigned)ESP.getMinFreeHeap(),
                          appState.bleConnected ? "yes" : "no",
                          (unsigned long)g_i2cFailCount);
        }
    }

    // After 30 s of healthy uptime the firmware is clearly not crash-looping
    // — clear the boot counter so next normal reboot starts fresh.
    static bool s_bootCounterCleared = false;
    if (!s_bootCounterCleared && now > 30000) {
        s_bootCounterCleared = true;
        settings_boot_reset();
    }

    // BLE re-advertise watchdog. If we've been disconnected for more than
    // 5 s and aren't advertising, force it. Catches edge cases where the
    // disconnect callback's start() didn't take effect (rare iOS/NimBLE
    // bug). Calling start() when already advertising is a safe no-op.
    static uint32_t lastAdvKick = 0;
    if (!appState.bleConnected && now - lastAdvKick >= 5000) {
        lastAdvKick = now;
        NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
        if (adv) {
            adv->start();
            // Guarded like the heartbeat: on the headless install nothing
            // drains USB-CDC, and an unguarded println here would block the
            // loop every 5 s while disconnected.
            if (Serial.availableForWrite() >= 64) {
                Serial.println("[BLE] advertising kicked (auto-reconnect)");
            }
        }
    }

    // Send this pass's queued Bluetooth console replies (at most 8
    // notifications; the rest go next pass). Always here, once per pass.
    ble_console_flush();

    delay(1);
}
