// ============================================================================
//  Player Piano - ESP32-S3 self-playing acoustic piano
//  Copyright (c) 2026 Steven Jin <stevenjin20090101@gmail.com>
//  Original author & creator: Steven Jin.
//  Licensed under the MIT License (see LICENSE). This copyright and attribution
//  notice MUST be preserved in all copies or substantial portions of the work.
//  Authorship provenance (Ed25519 fingerprint): eab16a502f679465  - see PROVENANCE.md
// ============================================================================
#include "power_boards.h"
#include "config.h"
#include <esp_task_wdt.h>

// Runtime PWM + timing tuning. All initialized from config.h defaults but
// mutable at runtime via the serial console.
uint16_t g_sweepStrikePWM = SWEEP_STRIKE_PWM;
uint16_t g_minStrikePWM   = MIN_STRIKE_PWM;
uint16_t g_minStrikePWMBlack = DEFAULT_MIN_PWM_BLACK;

bool note_is_black(uint8_t midi_note) {
    uint8_t s = midi_note % 12;
    return (s == 1 || s == 3 || s == 6 || s == 8 || s == 10);
}
uint16_t g_maxStrikePWM   = MAX_STRIKE_PWM;
uint32_t g_maxHoldMs      = DEFAULT_MAX_HOLD_MS;
float    g_velocityMult   = 1.0f;
bool     g_fullPowerMode  = DEFAULT_FULL_POWER_MODE != 0;
uint16_t g_pwmFreqHz      = DEFAULT_PWM_FREQ_HZ;

// Per-key force multiplier. Default 1.0 = neutral. Settings module loads
// overrides from NVS at boot.
float g_keyForceMult[128] = {
    1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
    1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
    1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
    1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
};

// Maps MIDI chromatic offset (0=C ... 11=B) → PCA9685 LED channel that
// drives that key's solenoid. From 吟晚风's ESP32S3_Schematic (U1, PCA9685):
//   White keys C..B are on LED0..LED6   (channels 0,1,2,3,4,5,6)
//   Black keys A#,G#,F#,D#,C# are on LED11..LED15 (channels 11,12,13,14,15)
//   LED7..LED10 are not wired (X marks on the schematic)
// Note the black-key channels are in REVERSE chromatic order on the chip.
static const uint8_t kKeyToChannel[12] = {
    0,    // 0: C   → LED0
    15,   // 1: C#  → LED15
    1,    // 2: D   → LED1
    14,   // 3: D#  → LED14
    2,    // 4: E   → LED2
    3,    // 5: F   → LED3
    13,   // 6: F#  → LED13
    4,    // 7: G   → LED4
    12,   // 8: G#  → LED12
    5,    // 9: A   → LED5
    11,   // 10: A# → LED11
    6,    // 11: B  → LED6
};

// 7-board coverage: 84 keys, C1 – B7 (MIDI 24..107). Each board owns one
// chromatic octave aligned to C. Bottom 3 piano keys (A0/A#0/B0) and top
// key (C8) are not in range — extend by adding more boards later if needed.
PowerBoard powerBoards[] = {
    {PCA9685(0x40),  24, 12, false},   // C1 – B1
    {PCA9685(0x41),  36, 12, false},   // C2 – B2
    {PCA9685(0x42),  48, 12, false},   // C3 – B3
    {PCA9685(0x43),  60, 12, false},   // C4 – B4 (middle C octave)
    {PCA9685(0x44),  72, 12, false},   // C5 – B5
    {PCA9685(0x45),  84, 12, false},   // C6 – B6
    {PCA9685(0x46),  96, 12, false},   // C7 – B7
};
const int kNumPowerBoards = sizeof(powerBoards) / sizeof(powerBoards[0]);
uint8_t g_boardAddr[8] = {0};   // 0 = default 0x40 + board (2.1.6; power_boards.h)

// millis() timestamp when each (board, semitone) was set ON. 0 means the
// channel is believed OFF. tickAutoRelease() force-releases any channel whose
// age exceeds g_maxHoldMs. CRITICAL INVARIANT: s_onAt is only cleared to 0
// after a CONFIRMED-SUCCESSFUL I²C OFF write — never on a write we didn't
// verify landed. Otherwise a failed OFF (bus glitch from solenoid EMI) would
// leave the coil energized while the watchdog thinks it's off → stuck-on fire.
//
// ANCHORING RULE: the stamp is taken when a channel goes from believed-OFF to
// ON and is NOT refreshed while the channel is still believed ON. Re-writing
// an energized coil (repeated NoteOn, a strike landing on a
// failed-OFF retry) therefore never slides the thermal deadline: the hold
// ceiling is always measured from the first energize after the last VERIFIED
// OFF, whatever the MIDI held/released bookkeeping says. Energize paths go
// through armOnAt() — never assign s_onAt = now directly.
static uint32_t s_onAt[8][12] = {{0}};   // [board_idx][semitone]

// millis() of the most recent armOnAt() call — every energize attempt, whether
// or not it moved the anchor. 0 = nothing energized since boot. Read through
// lastEnergizeMs() by the firmware update's quiet rule (BLE_OTA.md §7).
static uint32_t s_lastEnergizeMs = 0;

// How many times the hold watchdog (tickAutoRelease, rule 3) has had to let a
// key go since boot. Counted once per trip: a release that fails retries
// through s_needOff, not through the ceiling test. Diagnostics only
// (docs/BLE_DIAG.md `!trips`).
static uint32_t s_watchdogTrips = 0;

static inline void armOnAt(int board_idx, uint8_t semitone, uint32_t now) {
    uint32_t stamp = millis();
    s_lastEnergizeMs = stamp ? stamp : 1;   // 0 means "never" — not a real energize
    if (now == 0) now = 1;   // 0 is the "believed OFF" sentinel — never store it for an ON
    if (s_onAt[board_idx][semitone] == 0) s_onAt[board_idx][semitone] = now;
}

// Energize inhibit (SAFETY.md rule 9), set for the whole life of a firmware
// update session. While true, every place that drives a coil refuses: the
// strike in fireNoteOnNow, manualFire/manualFireNote with pwm != 0, and the
// sweep; dispatchNoteOn returns before it touches any timer.
// Releases are never inhibited. Loop task only, like the rest of this state.
static bool s_energizeInhibit = false;

// Set when an OFF write for a channel FAILED. tickAutoRelease retries every
// tick until it succeeds, independent of the g_maxHoldMs timeout — so a
// glitched OFF is re-hammered within ~10 ms, not left for up to g_maxHoldMs.
static bool s_needOff[8][12] = {{false}};

// Hold drop (2.1.7, power_boards.h): the pending rewrite of a struck coil down
// to g_holdPwm. s_holdAt = when (0 = none); s_holdAnchor = s_onAt when it was
// scheduled, so a drop never lands on a coil that has been verified off and
// energized again since; s_holdFrom = the strike PWM (the drop only ever
// lowers the current); s_holdTries = failed writes so far (three at most).
// Scheduled only by fireNoteOnNow; cancelled by every OFF attempt
// (tryChannelOff), a manual strike, a new strike and allKeysOff().
static uint32_t s_holdAt[8][12]     = {{0}};
static uint32_t s_holdAnchor[8][12] = {{0}};
static uint16_t s_holdFrom[8][12]   = {{0}};
static uint16_t s_holdTo[8][12]     = {{0}};   // 2.1.8: g_holdPwm, or 4096 (FULL_ON) for the strike window
static uint8_t  s_holdTries[8][12]  = {{0}};
static const uint8_t kHoldDropTries = 3;

static inline void cancelHoldDrop(int board_idx, uint8_t semitone) {
    s_holdAt[board_idx][semitone]    = 0;
    s_holdTries[board_idx][semitone] = 0;
}

// ---- Checked channel writes (2.1.8, the board guard) -------------------------
// Every channel write the dispatch layer makes goes through here. Guard off:
// exactly the single write it always was. Guard on: write, read the four
// registers back, compare (the unused top bits of ON_H/OFF_H masked); on a
// mismatch write and read again, kCheckedTries attempts in all. A write the
// chip did not acknowledge fails at once, as before (an OFF stays owed through
// s_needOff, a strike reports not written). Acknowledged but the read-back
// itself failed: the acknowledgement stands, as before the guard. Never
// matched: a failure. Each write that read back wrong at least once counts in
// g_i2cFix.
static const uint8_t kCheckedTries = 3;

static bool regsMatch(const uint8_t got[4], const uint8_t want[4]) {
    return got[0] == want[0] && (got[1] & 0x1F) == (want[1] & 0x1F) &&
           got[2] == want[2] && (got[3] & 0x1F) == (want[3] & 0x1F);
}

static bool writeChecked(PowerBoard &b, uint8_t channel, uint16_t value) {
    if (!g_i2cGuard) return b.chip.setPWM(channel, value);
    uint8_t want[4];
    PCA9685::encodePWM(value, want);
    bool garbled = false;
    for (uint8_t attempt = 0; attempt < kCheckedTries; attempt++) {
        if (!b.chip.setPWM(channel, value)) return false;     // not acknowledged: as before
        uint8_t got[4];
        if (!b.chip.readChannel(channel, got)) return true;   // acknowledged, read failed: as before
        if (regsMatch(got, want)) {
            if (garbled) g_i2cFix++;
            return true;
        }
        garbled = true;                                       // landed wrong: write it again
    }
    g_i2cFix++;
    return false;
}

// Consecutive tickAutoRelease passes that still had un-cleared OFF failures.
// After a few, escalate to a bus-wide ALLCALL FULL_OFF as a last resort.
static uint8_t s_offFailStreak = 0;

// Per-MIDI-note timing state for the rapid-retrigger deferral feature.
// Indexed by MIDI note (0..127). Holds:
//   lastOffMs        when this note was last released (used for gap check)
//   pendingFireMs    if non-zero, fire the NoteOn at this millis() target
//   pendingReleaseMs if non-zero, fire the NoteOff at this millis() target
//                    (set when the source's NoteOff arrived BEFORE the
//                    deferred fire executed, or before the note's minimum
//                    strike window elapsed)
//   pendingVelocity  velocity to use when the deferred fire runs
//   fireAfterRelease the queued fire must wait until pendingReleaseMs has
//                    EXECUTED — the previous note on this key is still
//                    energized inside its min-strike window (rapid repeat)
//   offAfterFire     the source already released that queued note: schedule
//                    its release DEFERRED_STRIKE_MIN_MS after it really fires
struct KeyTiming {
    uint32_t lastOffMs;
    uint32_t onAtMs;          // millis() when this note's last NoteOn fired
    uint32_t effMinStrikeMs;  // min-strike chosen for THIS note (isolated → longer)
    uint32_t pendingFireMs;
    uint32_t pendingReleaseMs;
    uint8_t  pendingVelocity;
    bool     fireAfterRelease; // see above: strike queued BEHIND a pending release
    bool     offAfterFire;     // see above: auto-release that queued strike
    // --- auto re-strike (tremolo sustain) ---
    bool     held;            // source has this note pressed (NoteOn, no NoteOff yet)
    uint8_t  heldVel;         // velocity to re-strike with
    uint32_t heldSinceMs;     // when the source pressed it (NOT reset per re-strike)
    uint32_t reStrikeAtMs;    // next re-strike action time
    bool     reStrikeLifting; // true = currently in the brief key-lift gap
};
static KeyTiming s_keyTiming[128] = {};

uint32_t g_minRetriggerGapMs = DEFAULT_MIN_RETRIGGER_GAP_MS;
uint32_t g_minStrikeMs       = DEFAULT_MIN_STRIKE_MS;
uint8_t  g_masterVolume      = DEFAULT_MASTER_VOLUME;
uint32_t g_isoStrikeMs       = DEFAULT_ISO_STRIKE_MS;
uint32_t g_isoGapMs          = DEFAULT_ISO_GAP_MS;
float    g_velCurve          = DEFAULT_VEL_CURVE;
uint8_t  g_humanizeVel       = DEFAULT_HUMANIZE_VEL;
uint8_t  g_humanizeMs        = DEFAULT_HUMANIZE_MS;
uint32_t g_burstGapMs        = DEFAULT_BURST_GAP_MS;
uint8_t  g_burstBoostPct     = DEFAULT_BURST_BOOST;
// millis() of the last actual strike on ANY key — the density gauge used to
// tell an isolated staccato note (long gap since this) from one inside a run.
static uint32_t s_lastFireMs = 0;

// Auto re-strike: while a note is held, re-hit it every g_restrikeMs so
// long/sustained notes stay audible instead of striking once and decaying.
// 0 = off. The key-lift gap (g_restrikeLiftMs) is how long the solenoid
// releases so the hammer/jack can reset before the next strike.
uint32_t g_restrikeMs     = DEFAULT_RESTRIKE_MS;
uint32_t g_restrikeLiftMs = DEFAULT_RESTRIKE_LIFT_MS;

// Single choke point for the hold timeout — clamps to the thermal-safe
// ceiling so no path (serial, web UI, NVS) can extend the stuck-on window
// past what's safe. See MAX_HOLD_CEILING_MS.
void set_max_hold_ms(uint32_t ms) {
    if (ms < 50)                    ms = 50;
    if (ms > MAX_HOLD_CEILING_MS)   ms = MAX_HOLD_CEILING_MS;
    g_maxHoldMs = ms;
}

void initPowerBoards() {
    // Saved address overrides first (2.1.6), so no begin() ever goes to the
    // wrong chip. One that is no longer allowed (it would clash) is dropped.
    for (int i = 0; i < kNumPowerBoards; i++) {
        const uint8_t want = g_boardAddr[i];
        if (want == 0 || want == board_default_addr(i)) { g_boardAddr[i] = 0; continue; }
        const char *why = nullptr;
        if (board_addr_allowed(i, want, &why)) {
            powerBoards[i].chip.setAddress(want);
        } else {
            Serial.printf("[piano] board %d: saved address 0x%02X dropped (%s)\n", i, want, why ? why : "not allowed");
            g_boardAddr[i] = 0;
        }
    }
    for (int i = 0; i < kNumPowerBoards; i++) {
        auto& b = powerBoards[i];
        b.connected = b.chip.begin();
        Serial.printf("[piano] board %d @ 0x%02X (MIDI %u-%u): %s\n",
                      i, b.chip.address(),
                      b.midi_start, b.midi_start + b.key_count - 1,
                      b.connected ? "OK" : "MISSING");
    }
    // Move every chip to the configured PWM frequency (default 1500 Hz)
    // so we're not buzzing at the factory 200 Hz default.
    setAllBoardsPWMFreq(g_pwmFreqHz);
    Serial.printf("[piano] PWM carrier set to %u Hz on all boards\n", g_pwmFreqHz);
}

// Where a board may answer: a PCA9685 individual address (0x40..0x77) that is
// not reserved and not another board's. No pass for the board's own default:
// if another board sits there now, two boards would share one chip.
bool board_addr_allowed(int board, uint8_t addr, const char **why) {
    static char reason[48];
    const char *r = nullptr;
    if (board < 0 || board >= kNumPowerBoards) r = "no such board";
    else if (addr < 0x40 || addr > 0x7F)       r = "a power board answers at 0x40..0x77 only";
    else if (addr >= 0x78)                      r = "0x78..0x7F are reserved on the I2C bus";
    else if (addr == 0x70)                      r = "0x70 is All Call (every board answers it)";
    else if (addr == 0x71 || addr == 0x72 || addr == 0x74) r = "0x71, 0x72 and 0x74 are the boards' group addresses";
    else if (addr == PEDAL_PCA_ADDR)            r = "that is the pedal board's address";
    else {
        for (int j = 0; j < kNumPowerBoards; j++) {
            if (j != board && powerBoards[j].chip.address() == addr) {
                snprintf(reason, sizeof reason, "board %d already answers at 0x%02X", j, addr);
                r = reason;
                break;
            }
        }
    }
    if (r) { if (why) *why = r; return false; }
    return true;
}

bool board_set_address(int board, uint8_t addr, const char **why) {
    if (board < 0 || board >= kNumPowerBoards) { if (why) *why = "no such board"; return false; }
    if (s_energizeInhibit)  { if (why) *why = "updating firmware"; return false; }
    if (!coilsVerifiedOff()) { if (why) *why = "a coil is on or a note is queued: stop playing first"; return false; }
    if (!board_addr_allowed(board, addr, why)) return false;
    auto &b = powerBoards[board];
    b.chip.setAddress(addr);
    g_boardAddr[board] = (addr == board_default_addr(board)) ? 0 : addr;
    b.connected = b.chip.begin();                  // all OFF at its new address
    if (b.connected) b.chip.setPWMFrequency(g_pwmFreqHz);
    Serial.printf("[piano] board %d now at 0x%02X: %s\n", board, addr, b.connected ? "OK" : "MISSING");
    return true;
}

// Push a new PWM frequency to every connected board. Persists in
// g_pwmFreqHz so subsequent calls (e.g. via "freq" serial command)
// use the new value.
// Master volume, 0..100. Anything below 100 needs the velocity/PWM path, so
// this turns Full Power OFF — "every note at max force" and "play softer" are
// mutually exclusive. Going back to 100 does NOT re-enable Full Power; that
// stays the user's explicit choice.
void set_master_volume(uint8_t vol) {
    if (vol > 100) vol = 100;
    g_masterVolume = vol;
    if (vol < 100 && g_fullPowerMode) {
        g_fullPowerMode = false;
        Serial.println("[vol] Full Power turned OFF — required for soft playing "
                       "(it forces every note to max force)");
    }
}

void setAllBoardsPWMFreq(uint16_t hz) {
    if (hz < 24)   hz = 24;
    if (hz > 1526) hz = 1526;
    g_pwmFreqHz = hz;
    for (int i = 0; i < kNumPowerBoards; i++) {
        if (powerBoards[i].connected) {
            powerBoards[i].chip.setPWMFrequency(hz);
        }
    }
}

// Linear scan is fine: 8 boards, runs once per note.
static int boardForNote(uint8_t midi_note) {
    for (int i = 0; i < kNumPowerBoards; i++) {
        auto& b = powerBoards[i];
        if (midi_note >= b.midi_start &&
            midi_note <  b.midi_start + b.key_count) return i;
    }
    return -1;
}

// ---- Distinct loudness steps (2.1.5; power_boards.h) -----------------------
uint8_t  g_velSteps     = DEFAULT_VEL_STEPS;
StepRow  g_stepTable[128] = {};
uint32_t g_stepTableGen = 0;

uint8_t step_keys_calibrated() {
    uint8_t k = 0;
    for (int n = 0; n < 128; n++) {
        if (g_stepTable[n].n >= 2 && g_stepTable[n].n <= VEL_STEPS_MAX) k++;
    }
    return k;
}

// ---- Playing like a pianist (2.1.7; power_boards.h), all off by default ------
bool     g_velSmooth   = false;
uint16_t g_holdPwm     = 0;
uint16_t g_holdAfterMs = DEFAULT_HOLD_AFTER_MS;
// The hybrid (2.1.8; power_boards.h), all off by default.
uint16_t g_strikeWinMs = 0;
bool     g_topFull     = false;
bool     g_i2cGuard    = false;
uint32_t g_i2cFix = 0, g_strayFix = 0, g_chipFix = 0;

// A note's place on its key's loudness row, before any flurry lift. The band is
// 2.1.5's: velocity, velmult and the master volume cut into N equal bands (no
// humanize). `pos` is where the strike lands on the row: the band mapped onto a
// calibrated row (rounding to the nearest, as 2.1.5), or the band itself on a
// key with no row; with velsmooth, the continuous position instead. One place
// for both the strike (stepPwmFor) and the strike-delay compensation.
struct StepPos {
    uint8_t N;            // velsteps, 2..8
    uint8_t n;            // points on this key's row: its calibration, else N
    bool    calibrated;   // the key has a steptable row
    int     band;         // 0..N-1
    float   pos;          // 0..n-1
};

// A band (0..N-1) onto a row of n points, rounding to the nearest (2.1.5).
static uint32_t bandToIndex(int band, uint8_t N, uint8_t n) {
    const uint32_t i = ((uint32_t)band * 2u * (n - 1u) + (N - 1u)) / (2u * (N - 1u));
    return i < n ? i : n - 1u;
}

static void stepPosition(uint8_t midi_note, uint8_t velocity, StepPos &p) {
    const uint8_t N = (g_velSteps > VEL_STEPS_MAX) ? VEL_STEPS_MAX : g_velSteps;   // >= 2 here
    float v = (float)velocity * g_velocityMult;
    if (g_masterVolume < 100) v = v * (float)g_masterVolume / 100.0f;
    if (v > 127.0f) v = 127.0f;
    if (v < 1.0f)   v = 1.0f;
    int band = (int)((v - 1.0f) * (float)N / 127.0f);
    if (band < 0) band = 0;
    if (band > N - 1) band = N - 1;
    p.N = N;
    p.band = band;
    p.calibrated = false;
    p.n = N;
    if (midi_note < 128) {
        const StepRow &r = g_stepTable[midi_note];
        if (r.n >= 2 && r.n <= VEL_STEPS_MAX) { p.calibrated = true; p.n = r.n; }
    }
    if (g_velSmooth) p.pos = (v - 1.0f) / 126.0f * (float)(p.n - 1);
    else             p.pos = p.calibrated ? (float)bandToIndex(band, N, p.n) : (float)band;
}

float step_row_position(uint8_t midi_note, uint8_t velocity) {
    if (g_velSteps < 2) return 0.0f;
    StepPos p;
    stepPosition(midi_note, velocity, p);
    return p.pos;
}

// The strike PWM for this note in step mode. A note inside a tight flurry
// (under half the burst gap since the last strike) goes up one band at most
// (velsmooth: one step's worth along the row). A calibrated key strikes on its
// own row; any other key spreads the steps over its floor..max with the
// velocity curve. *calibrated says which.
static uint32_t stepPwmFor(uint8_t midi_note, uint8_t velocity, bool *calibrated) {
    StepPos p;
    stepPosition(midi_note, velocity, p);
    const uint8_t N = p.N;
    const bool flurry = g_burstBoostPct > 0 && g_burstGapMs > 0 && s_lastFireMs != 0 &&
                        millis() - s_lastFireMs < g_burstGapMs / 2;
    *calibrated = p.calibrated;
    const StepRow *r = p.calibrated ? &g_stepTable[midi_note] : nullptr;
    float t;   // 0..1 along min..max, for a key with no row
    if (!g_velSmooth) {
        // Snapping (2.1.5): the lift is a band, then the band is mapped.
        int band = p.band;
        if (flurry && band < N - 1) band++;        // a flurry: one step, never more
        if (r) {
            const uint32_t i = bandToIndex(band, N, r->n);
            if (g_topFull && i == r->n - 1u) return 4095;   // 2.1.8: the top step at full
            return r->pwm[i];
        }
        if (g_topFull && band == N - 1) return 4095;
        t = (float)band / (float)(N - 1);
    } else {
        // Smooth (2.1.7): the straight line between the two neighbouring points.
        float x = p.pos;
        const float last = (float)(p.n - 1);
        if (flurry) x += last / (float)(N - 1);
        if (x > last) x = last;
        if (x < 0.0f) x = 0.0f;
        if (g_topFull && x > last - 0.5f) return 4095;      // 2.1.8: within half a step of the top
        if (r) {
            const int i = (int)x;
            if (i >= r->n - 1) return r->pwm[r->n - 1];
            const float a = (float)r->pwm[i], b = (float)r->pwm[i + 1];
            return (uint32_t)(a + (b - a) * (x - (float)i) + 0.5f);
        }
        t = x / last;
    }
    uint16_t lo = g_minStrikePWM;
    if (g_minStrikePWMBlack > 0 && note_is_black(midi_note)) lo = g_minStrikePWMBlack;
    uint16_t hi = g_maxStrikePWM;
    if (hi < lo) hi = lo;
    if (g_velCurve != 1.0f) t = powf(t, g_velCurve);
    uint32_t pwm = lo + (uint32_t)((float)(hi - lo) * t + 0.5f);
    return pwm > hi ? hi : pwm;
}

// Internal — actually writes to the PCA9685. NO gap checking, NO deferral.
// Called both by the public dispatchNoteOn (immediate path) and the tick
// function (when a deferred fire reaches its scheduled time).
static bool fireNoteOnNow(uint8_t midi_note, uint8_t velocity) {
    // Firmware update in progress (rule 9): no strike — no write, no state
    // change. Covers the immediate NoteOn, the deferred fire and the re-strike.
    if (s_energizeInhibit) {
#if DEBUG_DISPATCH
        Serial.printf("[disp] note=%u REFUSED — energize inhibited\n", midi_note);
#endif
        return false;
    }
    int idx = boardForNote(midi_note);
    if (idx < 0) {
#if DEBUG_DISPATCH
        Serial.printf("[disp] note=%u OUT_OF_RANGE\n", midi_note);
#endif
        return false;
    }
    auto& b = powerBoards[idx];
    if (!b.connected) {
#if DEBUG_DISPATCH
        Serial.printf("[disp] note=%u board=%d (0x%02X) MISSING — skipped\n",
                      midi_note, idx, b.chip.address());
#endif
        return false;
    }

    uint8_t semitone = midi_note - b.midi_start;
    if (semitone >= 12) return false;
    uint8_t channel  = kKeyToChannel[semitone];

    uint32_t pwm;
    bool calibrated = false;   // a steptable row set this PWM: no per-key force on top
    bool stepped    = false;   // step mode: the volume already chose the band
    if (g_fullPowerMode) {
        // FULL_ON path — output stays HIGH for the entire cycle, no PWM
        // modulation. Maximum strike force, zero coil hum, no velocity
        // dynamics. setPWM() interprets >= 4095 as FULL_ON via the
        // ON_H[4] bit.
        pwm = 4096;
    } else if (g_velSteps >= 2) {
        pwm = stepPwmFor(midi_note, velocity, &calibrated);   // distinct steps (2.1.5)
        stepped = true;
    } else {
        // Velocity-mapped PWM. Apply multiplier (clamped to 1..127), then
        // map to the tunable PWM floor/ceiling. Solenoids have a hard
        // minimum-pull threshold, so the floor must be high enough that
        // even velocity = 1 still actuates.
        float vBoosted = (float)velocity * g_velocityMult;
        // Humanize velocity: a real player never strikes the same note twice
        // with identical force. A few units of scatter stops repeated notes
        // and sustained chords sounding machine-stamped.
        if (g_humanizeVel > 0) {
            vBoosted += (float)random(-(int)g_humanizeVel, (int)g_humanizeVel + 1);
        }
        if (vBoosted > 127.0f) vBoosted = 127.0f;
        if (vBoosted < 1.0f)   vBoosted = 1.0f;
        // Per-group floor: black keys need more force than white ones. Using
        // the right floor per group is what lets the softer group keep its
        // dynamic range instead of being dragged up to the stiffer group's
        // threshold.
        uint16_t lo = g_minStrikePWM;
        if (g_minStrikePWMBlack > 0 && note_is_black(midi_note)) {
            lo = g_minStrikePWMBlack;
        }
        uint16_t hi = g_maxStrikePWM;
        if (hi < lo) hi = lo;
        // Perceptual velocity curve. A straight MIDI->force line is the single
        // biggest reason solenoid pianos sound robotic: loudness is not linear
        // in hammer force, and the musical detail lives at the soft end where
        // a linear map squashes it flat.
        //   curve > 1  expands the soft end -> expressive pp, wider dynamics
        //   curve = 1  linear (previous behaviour)
        float t = (vBoosted - 1.0f) / 126.0f;
        if (t < 0.0f) t = 0.0f;
        if (t > 1.0f) t = 1.0f;
        if (g_velCurve != 1.0f) t = powf(t, g_velCurve);
        pwm = lo + (uint32_t)((float)(hi - lo) * t + 0.5f);
        if (pwm > hi) pwm = hi;

        // Burst force boost. In a fast passage each note has very little time,
        // and hammer travel goes as F*t^2 - so a soft strike physically cannot
        // reach the string before the note is over. Push toward max when notes
        // are arriving rapidly. Boost scales with how tight the burst is, so a
        // moderately quick line is nudged and a real flurry goes near full power.
        if (g_burstBoostPct > 0 && g_burstGapMs > 0 && s_lastFireMs != 0) {
            uint32_t gap = millis() - s_lastFireMs;
            if (gap < g_burstGapMs) {
                uint32_t tightness = g_burstGapMs - gap;          // 0..gapMs
                uint32_t pct = ((uint32_t)g_burstBoostPct * tightness) / g_burstGapMs;
                if (pwm < hi) pwm += ((uint32_t)(hi - pwm) * pct) / 100;
                if (pwm > hi) pwm = hi;
            }
        }
    }

    // Per-key force multiplier — final tweak after velocity mapping. A
    // calibrated step already is this key's own measured force.
    if (midi_note < 128 && !calibrated) {
        float m = g_keyForceMult[midi_note];
        if (m < 0.0f) m = 0.0f;
        if (m > 4.0f) m = 4.0f;
        uint32_t scaled = (uint32_t)((float)pwm * m + 0.5f);
        if (g_fullPowerMode) {
            // Full-power mode already uses the 4096 FULL_ON sentinel; keep it.
            pwm = 4096;
        } else {
            // Variable-PWM mode: NEVER emit 4096 (that switches the channel to
            // constant DC and defeats the anti-EMI reason PWM mode exists). A
            // keyforce>1.0 must stay clamped to the 4095 PWM ceiling.
            pwm = (scaled > 4095) ? 4095 : scaled;
        }
    }

    // --- Master volume ------------------------------------------------------
    // One knob for "play the whole piano softer". Scales the strike force DOWN
    // toward the audibility floor, so quieter never means silent: a solenoid
    // has a hard minimum pull below which the hammer never reaches the string.
    //
    // Volume is meaningless in Full-Power mode (that IS maximum force by
    // definition), so set_master_volume() turns Full Power off when you go
    // below 100 — the two are physically contradictory.
    if (g_masterVolume < 100 && !g_fullPowerMode && !stepped) {
        uint32_t floorPwm = g_minStrikePWM;
        // Keep a little headroom under the floor so 0% is quiet but still
        // strikes; going fully to 0 would just produce silent, dead keys.
        uint32_t softFloor = (floorPwm * 82) / 100;
        if (pwm > softFloor) {
            pwm = softFloor + ((pwm - softFloor) * g_masterVolume) / 100;
        }
    }

    uint32_t now = millis();
    bool wrote = writeChecked(b, channel, (uint16_t)pwm);   // 2.1.8: read back with the guard on
    armOnAt(idx, semitone, now);        // arm auto-release watchdog — keeps the
                                        // older anchor if the coil is already ON
                                        // (see the s_onAt anchoring rule)
    // The after-strike rewrite. Strike window (2.1.8): a landed strike below
    // full goes to FULL_ON once, strikewin ms from now; while the window is on
    // the hold drop is not scheduled. Hold drop (2.1.7): a landed strike above
    // holdpwm is lowered to it once, holdafter ms from now. A new strike always
    // replaces the previous plan (a fast repeat gets a fresh one); a failed
    // write, Full Power, or a strike with nothing to change leaves none.
    uint16_t rewriteTo = 0;
    uint32_t rewriteAfter = 0;
    if (wrote && !g_fullPowerMode) {
        if (g_strikeWinMs > 0) {
            if (pwm < 4095) { rewriteTo = 4096; rewriteAfter = g_strikeWinMs; }
        } else if (g_holdPwm > 0 && pwm > g_holdPwm) {
            rewriteTo = g_holdPwm; rewriteAfter = g_holdAfterMs;
        }
    }
    if (rewriteTo != 0) {
        uint32_t at = now + rewriteAfter;
        s_holdAt[idx][semitone]     = at ? at : 1;
        s_holdAnchor[idx][semitone] = s_onAt[idx][semitone];
        s_holdFrom[idx][semitone]   = (uint16_t)pwm;
        s_holdTo[idx][semitone]     = rewriteTo;
        s_holdTries[idx][semitone]  = 0;
    } else {
        cancelHoldDrop(idx, semitone);
    }
    if (wrote) {
        s_needOff[idx][semitone] = false;   // fresh strike supersedes a prior failed-OFF
                                            // retry — otherwise the watchdog would
                                            // cut this note ~10 ms after attack.
                                            // Only a strike that actually LANDED may
                                            // do this: if the write failed, the coil
                                            // is still whatever it was, so keep the
                                            // outstanding OFF retrying.
    }
    if (midi_note < 128) {
        s_keyTiming[midi_note].onAtMs = now;       // for minStrike
        // Pick this note's minimum strike duration NOW, from how long it's been
        // since the last strike on any key. A lone note after silence gets the
        // longer isolated minimum so it's audible; a note inside a run keeps the
        // short one so fast passages stay fast. Decided at attack (we can only
        // see the past), then honored by the deferred-release logic below.
        bool isolated = (s_lastFireMs == 0) || (now - s_lastFireMs > g_isoGapMs);
        uint32_t eff = g_minStrikeMs;
        if (isolated && g_isoGapMs > 0 && g_isoStrikeMs > g_minStrikeMs) {
            eff = g_isoStrikeMs;
        }
        s_keyTiming[midi_note].effMinStrikeMs = eff;
    }
    s_lastFireMs = now;                            // update the density gauge
#if DEBUG_DISPATCH
    Serial.printf("[disp] NoteOn  note=%u v=%u → board %d (0x%02X) ch=%u pwm=%u\n",
                  midi_note, velocity, idx, b.chip.address(), channel, pwm);
#endif
    return true;
}

// Attempt to drive one channel to 0. Returns true only if the I²C OFF write
// is confirmed. On success: disarm the watchdog slot + clear any retry flag.
// On failure: KEEP the watchdog armed and set s_needOff so tickAutoRelease
// keeps re-hammering the OFF until it lands. This is the heart of the
// fire-safety fix — a coil is only considered "off" after a verified write.
static bool tryChannelOff(int board_idx, uint8_t semitone) {
    if (board_idx < 0 || board_idx >= kNumPowerBoards) return false;
    auto& b = powerBoards[board_idx];
    if (!b.connected) return false;
    cancelHoldDrop(board_idx, semitone);   // 2.1.7: an OFF attempt ends any hold drop
    bool ok = writeChecked(b, kKeyToChannel[semitone], 0);   // 2.1.8: with the guard, verified by read-back
    if (ok) {
        s_onAt[board_idx][semitone]   = 0;
        s_needOff[board_idx][semitone] = false;
    } else {
        // Leave s_onAt armed; flag for fast retry next tick.
        s_needOff[board_idx][semitone] = true;
    }
    return ok;
}

// Cut a channel to 0. The TRUE "off": every release, and anywhere we need a
// guaranteed off. Retry-on-failure is handled by tryChannelOff + the watchdog.
static void hardOffNow(uint8_t midi_note) {
    int idx = boardForNote(midi_note);
    if (idx < 0) return;
    auto& b = powerBoards[idx];
    if (!b.connected) return;
    uint8_t semitone = midi_note - b.midi_start;
    if (semitone >= 12) return;
    tryChannelOff(idx, semitone);            // clears s_onAt only on success
}

// Internal release: straight to 0 through the verified-OFF path (retrying).
// The soft-release cushion (a weak current held ~22 ms after NoteOff) was
// removed in 2.1.4: every key-up is a plain cut, with no extra I2C write.
static bool fireNoteOffNow(uint8_t midi_note) {
    int idx = boardForNote(midi_note);
    if (idx < 0) return false;
    auto& b = powerBoards[idx];
    if (!b.connected) return false;
    uint8_t semitone = midi_note - b.midi_start;
    if (semitone >= 12) return false;

    // Channel already off → nothing to release. A duplicate NoteOff (common in
    // real MIDI files, and guaranteed by octave-folding collisions) writes
    // nothing. A failed OFF keeps s_onAt set, so a later NoteOff still retries.
    if (s_onAt[idx][semitone] == 0) return true;

    hardOffNow(midi_note);                           // straight to 0 (retrying)
#if DEBUG_DISPATCH
    Serial.printf("[disp] NoteOff note=%u → off (board %d ch=%u)\n",
                  midi_note, idx, (unsigned)kKeyToChannel[semitone]);
#endif
    return true;
}

// ---- Public dispatch with gap-aware deferral ------------------------------
//
// dispatchNoteOn checks how long ago this same MIDI note was released. If
// the gap is shorter than g_minRetriggerGapMs, the new NoteOn is queued
// (s_keyTiming[note].pendingFireMs) and will be executed by tickPendingFires
// once enough time has elapsed. Otherwise it fires immediately.
//
// dispatchNoteOff updates lastOffMs and either fires off immediately (normal
// case) or — if a NoteOn is still queued for this key — schedules a brief
// release after the deferred fire so the note has a minimum audible duration.

bool dispatchNoteOn(uint8_t midi_note, uint8_t velocity) {
    // Firmware update in progress (rule 9): refuse BEFORE touching any timer
    // or the held flag, so nothing is queued to strike later either.
    if (s_energizeInhibit) return false;

    // Mark the note held for auto re-strike (tremolo sustain). Applies to
    // both the immediate and deferred paths — the note is "held" the moment
    // the source presses it. heldSinceMs is the orphan-safety anchor and is
    // NOT reset by re-strikes.
    if (midi_note < 128) {
        uint32_t now = millis();
        KeyTiming &kt = s_keyTiming[midi_note];
        // Anchor the thermal/orphan timer to the FIRST press only. A stream
        // of NoteOns for an already-held key (sustain re-articulation, buggy
        // source) must NOT slide the safety cutoff forward — otherwise the
        // coil could be driven indefinitely. (The continuous-energize bound
        // does not depend on this flag at all: s_onAt is anchored to the last
        // VERIFIED OFF — see armOnAt — so a NoteOff that never lifted the coil
        // cannot restart the hold ceiling by clearing `held`.)
        if (!kt.held) kt.heldSinceMs = now;
        kt.held            = true;
        kt.heldVel         = velocity;
        kt.reStrikeAtMs    = now + g_restrikeMs;   // first re-strike after one interval
        kt.reStrikeLifting = false;
    }

    // Repeat of a key whose previous note is STILL ENERGIZED with its release
    // pending: the NoteOff arrived inside the min-strike window, so the OFF
    // was deferred to onAtMs + effMinStrikeMs and has not executed yet.
    // Striking now would only re-write an already-on coil — no lift, the two
    // notes merge — and (before this guard) it also cancelled the pending
    // release, so a fast same-key pattern could keep the coil energized
    // indefinitely. NEVER cancel a pending release. Queue this strike BEHIND
    // it instead: the release executes on schedule through the verified-OFF
    // path, then the strike fires one retrigger gap after the REAL lift
    // (tickPendingFires re-times it from the actual release). A further
    // NoteOn while still waiting just refreshes the queued velocity. This
    // does not depend on g_minRetriggerGapMs: with gap 0 the strike lands on
    // the tick after the lift.
    if (midi_note < 128) {
        KeyTiming &rt = s_keyTiming[midi_note];
        if (rt.pendingReleaseMs != 0 && (rt.pendingFireMs == 0 || rt.fireAfterRelease)) {
            rt.fireAfterRelease = true;
            rt.offAfterFire     = false;   // the source is pressing it again
            rt.pendingFireMs    = rt.pendingReleaseMs + g_minRetriggerGapMs;
            rt.pendingVelocity  = velocity;
#if DEBUG_DISPATCH
            Serial.printf("[disp] note=%u repeat while release pending → queued behind release (+%lu ms gap)\n",
                          midi_note, (unsigned long)g_minRetriggerGapMs);
#endif
            return true;
        }
    }
    if (g_minRetriggerGapMs > 0 && midi_note < 128) {
        uint32_t now = millis();
        KeyTiming &rt = s_keyTiming[midi_note];

        // Normal retrigger gap, measured from the last release so the plunger has time to reset between strikes.
        uint32_t lastOff = rt.lastOffMs;
        if (lastOff > 0) {
            uint32_t elapsed = now - lastOff;
            if (elapsed < g_minRetriggerGapMs) {
                rt.pendingFireMs    = lastOff + g_minRetriggerGapMs;
                rt.pendingVelocity  = velocity;
                rt.pendingReleaseMs = 0;  // unscheduled until NoteOff (only a
                                          // not-yet-fired note's own release can
                                          // be here — an energized note's pending
                                          // release was handled above)
                rt.offAfterFire     = false;
#if DEBUG_DISPATCH
                Serial.printf("[disp] note=%u deferred by %lu ms (gap=%lu)\n",
                              midi_note,
                              (unsigned long)(g_minRetriggerGapMs - elapsed),
                              (unsigned long)g_minRetriggerGapMs);
#endif
                return true;
            }
        }
    }
    // Humanize timing. Real hands are never sample-exact: a chord rolls by a
    // few ms and a line breathes. Perfectly simultaneous note-ons are the
    // giveaway that a machine is playing. Reuses the existing deferred-fire
    // path, so the strike still goes through fireNoteOnNow and stays covered
    // by the release watchdog.
    if (g_humanizeMs > 0 && midi_note < 128 &&
        s_keyTiming[midi_note].pendingFireMs == 0) {
        uint32_t jitter = (uint32_t)random(0, (int)g_humanizeMs + 1);
        if (jitter > 0) {
            s_keyTiming[midi_note].pendingFireMs    = millis() + jitter;
            s_keyTiming[midi_note].pendingVelocity  = velocity;
            s_keyTiming[midi_note].pendingReleaseMs = 0;
            s_keyTiming[midi_note].fireAfterRelease = false;
            s_keyTiming[midi_note].offAfterFire     = false;
            return true;
        }
    }

    // Fire immediately. An immediate NoteOn supersedes ALL pending timers
    // for this note — clear the queued fire AND any scheduled release, or a
    // stale pendingReleaseMs from a prior deferred-off would later cut this
    // freshly-struck note short (dropped held note). The only pendingReleaseMs that can still be set
    // here belongs to a NOT-YET-FIRED queued note (nothing is energized); a
    // pending release for an energized note never reaches this point — it is
    // queued behind, above.
    if (midi_note < 128) {
        s_keyTiming[midi_note].pendingFireMs    = 0;
        s_keyTiming[midi_note].pendingReleaseMs = 0;
        s_keyTiming[midi_note].fireAfterRelease = false;
        s_keyTiming[midi_note].offAfterFire     = false;
    }
    return fireNoteOnNow(midi_note, velocity);
}

bool dispatchNoteOff(uint8_t midi_note) {
    if (midi_note < 128) {
        // Source released the key → stop any auto re-strike immediately.
        s_keyTiming[midi_note].held = false;
        s_keyTiming[midi_note].reStrikeLifting = false;
    }
    if (midi_note < 128) {
        uint32_t now = millis();

        // Case 1: a fire is queued but hasn't run yet. Source already
        // wants the note off — schedule a brief audible release after
        // the deferred fire so the note actually plays for ~50 ms.
        if (s_keyTiming[midi_note].pendingFireMs != 0) {
            if (s_keyTiming[midi_note].fireAfterRelease &&
                s_keyTiming[midi_note].pendingReleaseMs != 0) {
                // The queued fire is waiting BEHIND the previous note's pending
                // release, which owns pendingReleaseMs. That release is what
                // lifts the energized coil and must run exactly when scheduled,
                // so leave it alone: flag the queued note to auto-release
                // DEFERRED_STRIKE_MIN_MS after it actually fires.
                s_keyTiming[midi_note].offAfterFire = true;
                return true;
            }
            s_keyTiming[midi_note].lastOffMs = now;
            s_keyTiming[midi_note].pendingReleaseMs =
                s_keyTiming[midi_note].pendingFireMs + DEFERRED_STRIKE_MIN_MS;
            return true;
        }

        // Case 2: note is currently held. Has it been held long enough?
        // If MIDI sent a very short note, the solenoid hasn't had time to fully
        // strike. Defer the release until this note's own minimum-strike window
        // elapses — which is the LONGER isolated value for a lone staccato note
        // and the shorter one for a note inside a run (chosen at attack).
        uint32_t eff = s_keyTiming[midi_note].effMinStrikeMs;
        if (eff == 0) eff = g_minStrikeMs;   // notes struck before this feature existed
        if (eff > 0 && s_keyTiming[midi_note].onAtMs > 0) {
            uint32_t held = now - s_keyTiming[midi_note].onAtMs;
            if (held < eff) {
                s_keyTiming[midi_note].pendingReleaseMs =
                    s_keyTiming[midi_note].onAtMs + eff;
                // lastOffMs will be set when the deferred release actually
                // runs (in tickPendingFires), so retrigger-gap is measured
                // from the *real* release time, not the MIDI off time.
#if DEBUG_DISPATCH
                Serial.printf("[disp] noteOff %u deferred: held %lu ms < eff minStrike %lu\n",
                              midi_note, (unsigned long)held, (unsigned long)eff);
#endif
                return true;
            }
        }

        s_keyTiming[midi_note].lastOffMs = now;
    }
    return fireNoteOffNow(midi_note);
}

// Watches the power boards on two cadences. A board that is OFF the bus is
// re-probed every second: the boards are powered from the 24 V rail, which
// sits on a smart plug that is off whenever nothing plays (docs/SMART_PLUG.md),
// so all seven vanish and come back routinely, and the app waits for every
// one of them before its first note — this re-probe is that wait. A board ON
// the bus is checked every 5 s: PWM switching of high-current solenoid coils
// can inject enough noise on the shared I²C bus / 5V rail to glitch a chip's
// state machine. Without recovery, you'd notice notes silently dropping
// from one board until you reboot.
void tickChipHealth() {
    static uint32_t s_lastReprobeMs     = 0;
    static uint32_t s_lastOnlineCheckMs = 0;
    constexpr uint32_t kReprobeMs     = 1000;   // boards off the bus
    constexpr uint32_t kOnlineCheckMs = 5000;   // boards on the bus
    uint32_t now = millis();
    const bool reprobeDue     = (now - s_lastReprobeMs >= kReprobeMs);
    const bool onlineCheckDue = (now - s_lastOnlineCheckMs >= kOnlineCheckMs);
    if (!reprobeDue && !onlineCheckDue) return;
    if (reprobeDue)     s_lastReprobeMs     = now;
    if (onlineCheckDue) s_lastOnlineCheckMs = now;

    for (int i = 0; i < kNumPowerBoards; i++) {
        auto& b = powerBoards[i];

        if (!b.connected) {
            if (!reprobeDue) continue;
            // OFFLINE BOARD WITH A BELIEVED-ON COIL: the chip dropped off
            // the bus while (we think) driving a solenoid. It's outside
            // every normal release mechanism (per-channel retries need an
            // ACKing chip), so this 1 s re-probe is its only software bound —
            // keep hammering: force a bus recovery, try a per-chip verified
            // all-off, and fire the ALLCALL as a broadside. Only a VERIFIED
            // per-chip all-off (or the begin() below) clears its model.
            bool believedOn = false;
            for (uint8_t s = 0; s < 12; s++) {
                if (s_onAt[i][s] != 0 || s_needOff[i][s]) { believedOn = true; break; }
            }
            if (believedOn) {
                i2cForceRecovery();
                if (b.chip.allOff()) {   // verified per-chip release
                    for (uint8_t s = 0; s < 12; s++) { s_onAt[i][s] = 0; s_needOff[i][s] = false; }
                    Serial.printf("[health] offline board %d (0x%02X): verified all-off landed\n",
                                  i, b.chip.address());
                } else {
                    broadcastAllOff();   // best-effort broadside; model stays armed
                }
            }

            // HOT-RECONNECT: re-probe boards that were missing at boot or
            // dropped later. One cheap address ACK every second; if the chip
            // is back, run the full init (begin() = VERIFIED all channels
            // OFF), sync the RAM model, and rejoin the active set. A board
            // plugged in after power-up, or a rail the smart plug has just
            // switched on, "just starts working" within about a second.
            if (b.chip.isConnected() && b.chip.begin()) {
                b.chip.setPWMFrequency(g_pwmFreqHz);
                for (uint8_t s = 0; s < 12; s++) { s_onAt[i][s] = 0; s_needOff[i][s] = false; }
                b.connected = true;
                Serial.printf("[health] board %d (0x%02X) DETECTED — online\n",
                              i, b.chip.address());
            }
            continue;
        }

        if (!onlineCheckDue) continue;
        if (b.chip.isConnected()) continue;  // still ACKing — good

        // One missed ACK proves little; ask again at once.
        if (!b.chip.isConnected()) {
            // GONE, not glitched: most often its 24 V rail is simply off (the
            // smart plug). Mark it offline now, with no begin(): a chip with
            // no power cannot be re-inited, and begin()'s failed writes would
            // count in g_i2cFailCount, which must keep meaning bus trouble,
            // not a rail that is off. Its believed-on channels are physically
            // indeterminate — flag them, as a failed re-init does below, so
            // the 1 s re-probe keeps hammering a verified OFF and only a
            // verified all-off or begin() clears them.
            for (uint8_t s = 0; s < 12; s++) {
                if (s_onAt[i][s] != 0) s_needOff[i][s] = true;
            }
            b.connected = false;
            Serial.printf("[health] board %d (0x%02X) off the bus — marked offline, re-probing every 1 s\n",
                          i, b.chip.address());
            continue;
        }

        // It answered the second probe: a glitched chip, not a missing one —
        // re-init it in place.
        Serial.printf("[health] board %d (0x%02X) NOT RESPONDING — re-initing\n",
                      i, b.chip.address());
        if (b.chip.begin()) {
            b.chip.setPWMFrequency(g_pwmFreqHz);
            // begin() reset the chip → all channels physically OFF. Sync the
            // RAM model so we don't keep tracking channels as energized (or
            // as needing an OFF) that the fresh chip already has low.
            for (uint8_t s = 0; s < 12; s++) { s_onAt[i][s] = 0; s_needOff[i][s] = false; }
            Serial.printf("[health] board %d (0x%02X) recovered\n",
                          i, b.chip.address());
        } else {
            // PERFORMANCE + CORRECTNESS: take the dead board OUT of the
            // active set. Leaving it "connected" made every dispatched note
            // to it burn a full I²C timeout (stall under load) and left its
            // RAM state stale. Its believed-on channels are physically
            // indeterminate — flag them so the watchdog keeps retrying OFFs
            // the moment the chip returns (the hot-reconnect path above also
            // force-clears via begin()). Notes to this board are skipped
            // cleanly by dispatch until it comes back.
            for (uint8_t s = 0; s < 12; s++) {
                if (s_onAt[i][s] != 0) s_needOff[i][s] = true;
            }
            b.connected = false;
            Serial.printf("[health] board %d (0x%02X) recovery FAILED — marked offline, will re-probe\n",
                          i, b.chip.address());
        }
    }
}

// The after-strike rewrite: the hold drop (2.1.7, to g_holdPwm) or the strike
// window (2.1.8, to FULL_ON), once. Only onto a coil
// still believed ON from the same energize (same s_onAt anchor), with no OFF
// owed, on a board that answers, outside a firmware update, with Full Power
// off and holdpwm still below the strike — anything else cancels the drop. The
// write never touches s_onAt (the hold watchdog's anchor) and arms nothing. A
// failed write is retried on the next ticks, kHoldDropTries in all.
static void tickHoldDrop(uint32_t now) {
    for (int i = 0; i < kNumPowerBoards; i++) {
        auto& b = powerBoards[i];
        for (uint8_t s = 0; s < 12; s++) {
            if (s_holdAt[i][s] == 0 || (int32_t)(now - s_holdAt[i][s]) < 0) continue;
            // Still wanted: the strike window still on (to FULL_ON), or the
            // hold drop still on and still below the strike (to holdpwm).
            const bool window = (s_holdTo[i][s] == 4096);
            const uint16_t to = window ? 4096 : g_holdPwm;    // the hold drop: holdpwm as it is now (2.1.7)
            const bool wanted = window ? (g_strikeWinMs > 0)
                                       : (g_holdPwm > 0 && g_holdPwm < s_holdFrom[i][s]);
            const bool ok = wanted && b.connected && !s_energizeInhibit && !g_fullPowerMode &&
                            s_onAt[i][s] != 0 && s_onAt[i][s] == s_holdAnchor[i][s] &&
                            !s_needOff[i][s];
            if (!ok) { cancelHoldDrop(i, (uint8_t)s); continue; }
            if (writeChecked(b, kKeyToChannel[s], to)) {
                cancelHoldDrop(i, (uint8_t)s);                       // done: once per strike
            } else if (++s_holdTries[i][s] >= kHoldDropTries) {
                cancelHoldDrop(i, (uint8_t)s);                       // the coil stays at its strike level
            }
        }
    }
}

// ---- The board scrub (2.1.8, the board guard) ---------------------------------
// A PCA9685 that takes a garbled message can switch on outputs nobody asked
// for, or change its own mode, and it keeps answering: tickChipHealth() never
// notices. With the guard on, every kScrubPeriodMs this reads one online board
// (round robin, ~0.7 s a turn for seven) and:
//   - switches OFF, through the checked path, any wired channel believed OFF
//     (no s_onAt, no s_needOff, no pending rewrite) whose registers are not
//     FULL_OFF, and any unwired channel that is not FULL_OFF. One bad read is
//     enough: the only action is an OFF.
//   - re-initialises a board whose MODE1 (RESTART ignored), MODE2 or prescale
//     is not what begin()/setPWMFrequency() set, on the SECOND turn in a row it
//     reads wrong — never on one read alone, mid-song. As tickChipHealth does
//     for a board that comes back: begin(), the frequency, and only after
//     begin() succeeded that board's s_onAt/s_needOff/rewrites cleared.
//   - does nothing when a read fails (the health check owns boards that stop
//     answering).
// It never energizes anything, so it runs during an update too.
static const uint32_t kScrubPeriodMs = 100;
static uint8_t s_scrubBadMode[8] = {0};   // turns in a row this board's mode read wrong

static int semitoneForChannel(uint8_t ch) {
    for (uint8_t s = 0; s < 12; s++) if (kKeyToChannel[s] == ch) return s;
    return -1;   // unwired (7..10)
}

void tickBoardScrub(uint32_t now) {
    static uint32_t s_lastScrubMs = 0;
    static int      s_next = 0;
    if (!g_i2cGuard) { memset(s_scrubBadMode, 0, sizeof(s_scrubBadMode)); return; }
    if (now - s_lastScrubMs < kScrubPeriodMs) return;
    s_lastScrubMs = now;
    int i = -1;
    for (int k = 0; k < kNumPowerBoards; k++) {
        const int j = (s_next + k) % kNumPowerBoards;
        if (powerBoards[j].connected) { i = j; break; }
    }
    if (i < 0) return;
    s_next = (i + 1) % kNumPowerBoards;
    auto &b = powerBoards[i];

    uint8_t mode[2], leds[64];
    if (!b.chip.readAll(mode, leds)) return;

    // Outputs that should not be on.
    for (uint8_t ch = 0; ch < 16; ch++) {
        if (leds[4 * ch + 3] & PCA9685Reg::FULL_OFF) continue;    // FULL_OFF wins over everything
        const int st = semitoneForChannel(ch);
        if (st >= 0 && (s_onAt[i][st] != 0 || s_needOff[i][st] || s_holdAt[i][st] != 0)) continue;
        if (st >= 0) tryChannelOff(i, (uint8_t)st);   // a failed OFF stays owed (s_needOff)
        else         writeChecked(b, ch, 0);
        g_strayFix++;
        Serial.printf("[guard] board %d (0x%02X) ch %u was on behind the firmware's back: switched off\n",
                      i, b.chip.address(), (unsigned)ch);
    }

    // The chip's own configuration.
    uint8_t ps = 0;
    if (!b.chip.readPrescale(&ps)) return;
    const bool modeOk = (uint8_t)(mode[0] & ~PCA9685Reg::MODE1_RESTART) ==
                            (PCA9685Reg::MODE1_AI | PCA9685Reg::MODE1_ALLCALL) &&
                        mode[1] == 0x04 && ps == PCA9685::prescaleFor(g_pwmFreqHz);
    if (modeOk) { s_scrubBadMode[i] = 0; return; }
    if (++s_scrubBadMode[i] < 2) {
        Serial.printf("[guard] board %d (0x%02X) mode reads wrong (MODE1=%02X MODE2=%02X PRE_SCALE=%u): checking again next turn\n",
                      i, b.chip.address(), mode[0], mode[1], (unsigned)ps);
        return;
    }
    if (b.chip.begin()) {
        b.chip.setPWMFrequency(g_pwmFreqHz);
        for (uint8_t s = 0; s < 12; s++) { s_onAt[i][s] = 0; s_needOff[i][s] = false; cancelHoldDrop(i, s); }
        s_scrubBadMode[i] = 0;
        g_chipFix++;
        Serial.printf("[guard] board %d (0x%02X) mode wrong two turns in a row: re-initialised (all off)\n",
                      i, b.chip.address());
    } else {
        s_scrubBadMode[i] = 1;   // the model stays armed; tried again on its next wrong turn
        Serial.printf("[guard] board %d (0x%02X) re-init FAILED: its coils stay owed\n", i, b.chip.address());
    }
}

// Drain deferred fires + their post-fire releases. Cheap — 128 cmp ops per
// call. Designed to be called at the same cadence as tickAutoRelease (~100 Hz).
void tickPendingFires() {
    uint32_t now = millis();
    for (int n = 0; n < 128; n++) {
        KeyTiming &kt = s_keyTiming[n];
        // A strike queued BEHIND a still-pending release (rapid same-key
        // repeat — see dispatchNoteOn) must not run until that release has
        // actually executed: never strike over a coil we haven't lifted. The
        // release is handled below in this same pass; the strike then lands
        // on a later tick, re-timed from the real lift.
        bool waitingForRelease = kt.fireAfterRelease && kt.pendingReleaseMs != 0;
        if (kt.pendingFireMs != 0 && now >= kt.pendingFireMs && !waitingForRelease) {
            fireNoteOnNow((uint8_t)n, kt.pendingVelocity);
            kt.pendingFireMs    = 0;
            kt.fireAfterRelease = false;
            if (kt.offAfterFire) {
                // The source released this note while it was still queued
                // behind the previous release: give it its minimum audible
                // time from the moment it ACTUALLY struck, then let it go.
                kt.offAfterFire     = false;
                kt.pendingReleaseMs = now + DEFERRED_STRIKE_MIN_MS;
            } else if (kt.pendingReleaseMs != 0 && kt.pendingReleaseMs <= now) {
                // If the source's NoteOff already scheduled a release that is
                // due this same tick (tick ran late, or DEFERRED_STRIKE_MIN_MS
                // < tick period), push it out so the just-struck note gets its
                // minimum audible time instead of firing and instantly
                // releasing.
                kt.pendingReleaseMs = now + DEFERRED_STRIKE_MIN_MS;
            }
        }
        if (kt.pendingReleaseMs != 0 && now >= kt.pendingReleaseMs) {
            if (kt.fireAfterRelease) {
                // A repeat of this key is queued right behind this release.
                // Cut straight to 0 through the verified-OFF path, then space
                // the queued strike
                // a full retrigger gap from this REAL lift, not the scheduled
                // one (the tick may have run late).
                hardOffNow((uint8_t)n);        // verified OFF or s_needOff retry
                kt.fireAfterRelease = false;
                if (kt.pendingFireMs != 0) kt.pendingFireMs = now + g_minRetriggerGapMs;
#if DEBUG_DISPATCH
                Serial.printf("[disp] note=%u pending release executed, queued repeat fires in %lu ms\n",
                              (unsigned)n, (unsigned long)g_minRetriggerGapMs);
#endif
            } else {
                fireNoteOffNow((uint8_t)n);   // verified OFF (retrying)
            }
            kt.lastOffMs = now;
            kt.pendingReleaseMs = 0;
        }
    }
    tickHoldDrop(now);   // 2.1.7: after this tick's releases, which cancel theirs
}

// Auto re-strike (tremolo sustain). While a note is held, re-hit it every
// g_restrikeMs so long notes stay audible. Each re-strike is a brief
// key-lift (channel off for g_restrikeLiftMs so the hammer resets) followed
// by a fresh strike. Bypasses gap/minstrike (direct fire/off) so it can't
// fight those.
//
// THERMAL SAFETY: each re-strike lifts the key through a VERIFIED OFF (which
// clears s_onAt) and then re-arms it, so the per-energize tickAutoRelease
// g_maxHoldMs watchdog restarts on every hit and would NEVER trip for a
// tremoloing note. So tickRestrike enforces the SAME thermal budget itself, measured
// from heldSinceMs (the first press, never reset by re-strikes) and capped
// at the runtime-clamped g_maxHoldMs. A held/orphaned note therefore can
// never drive its coil longer than g_maxHoldMs total — identical to a
// non-re-striking held note. No separate (larger) constant.
void tickRestrike() {
    // NOTE: intentionally NOT gated by "g_restrikeMs == 0" at the top — a
    // note could be mid-lift (channel off, waiting to strike back) when the
    // feature is turned off, and we must still complete that strike or the
    // note is stranded silent. We also always enforce the thermal bound on
    // held notes here regardless.
    uint32_t now = millis();
    for (int n = 0; n < 128; n++) {
        KeyTiming &kt = s_keyTiming[n];
        if (!kt.held) continue;

        // Drop notes that don't map to a real connected channel (out of
        // range / missing board): they were never energized.
        int idx = boardForNote((uint8_t)n);
        if (idx < 0) { kt.held = false; kt.reStrikeLifting = false; continue; }
        uint8_t st = (uint8_t)n - powerBoards[idx].midi_start;
        if (st >= 12) { kt.held = false; kt.reStrikeLifting = false; continue; }

        // Thermal / orphan bound from the FIRST press (never reset per
        // re-strike), inheriting the runtime-clamped g_maxHoldMs. This is
        // what stops re-strike from defeating the fire-safety watchdog.
        // Unsigned subtraction = millis()-rollover safe.
        if ((uint32_t)(now - kt.heldSinceMs) >= g_maxHoldMs) {
            hardOffNow((uint8_t)n);
            kt.held = false;
            kt.reStrikeLifting = false;
            continue;
        }

        // ALWAYS finish an in-progress lift (strike back on) so turning the
        // feature off mid-cycle can't leave the note silently off.
        if (kt.reStrikeLifting) {
            if ((int32_t)(now - kt.reStrikeAtMs) < 0) continue;   // gap not done
            fireNoteOnNow((uint8_t)n, kt.heldVel);
            kt.reStrikeLifting = false;
            kt.reStrikeAtMs = now + g_restrikeMs;
            continue;
        }

        // Beyond here we only START new re-strike cycles — skip if disabled.
        if (g_restrikeMs == 0) continue;

        // Don't interfere with a note mid-transition in the normal dispatch
        // path (deferred gap fire, deferred/min-strike release).
        if (kt.pendingFireMs || kt.pendingReleaseMs) continue;

        if ((int32_t)(now - kt.reStrikeAtMs) < 0) continue;       // interval not up
        if (s_onAt[idx][st] == 0) continue;                       // not on → don't lift

        // Lift the key briefly so the hammer/jack resets before the next hit.
        hardOffNow((uint8_t)n);
        kt.reStrikeLifting = true;
        kt.reStrikeAtMs = now + g_restrikeLiftMs;
    }
}

// Auto-release watchdog. Walk every armed channel; if any has been held
// longer than g_maxHoldMs, force-release it. SAFETY NET ONLY — primary
// release path is NoteOff, this only catches orphans (dropped BLE packets,
// firmware bugs). With g_maxHoldMs = 2 s default (hard ceiling 4 s, see
// MAX_HOLD_CEILING_MS), ordinary playing is never cut short — a piano hammer
// strikes and rebounds rather than holding — while a stuck coil is released
// long before it can get hot. The age is measured from the first energize
// after the last VERIFIED OFF (see armOnAt), so nothing that re-writes an
// already-energized channel can push the deadline out.
void tickAutoRelease() {
    uint32_t now = millis();
    bool anyPending = false;
    for (int i = 0; i < kNumPowerBoards; i++) {
        auto& b = powerBoards[i];
        if (!b.connected) continue;
        for (uint8_t s = 0; s < 12; s++) {
            // (a) A previous OFF write failed — retry it EVERY tick (fast),
            //     independent of the hold timeout. This is what stops a
            //     glitched OFF from stranding an energized coil.
            if (s_needOff[i][s]) {
                if (!tryChannelOff(i, s)) anyPending = true;
                continue;
            }
            // (b) Held longer than the safety timeout — force release.
            uint32_t t = s_onAt[i][s];
            if (t != 0 && (now - t) >= g_maxHoldMs) {
                s_watchdogTrips++;
                if (!tryChannelOff(i, s)) anyPending = true;
#if DEBUG_DISPATCH
                else Serial.printf("[auto-release] board %d ch=%u after %lu ms\n",
                                   i, kKeyToChannel[s], (unsigned long)(now - t));
#endif
            }
        }
    }

    // Escalation: if any OFF write is still failing after several ticks, the
    // per-channel writes aren't getting through — hit the whole bus with an
    // ALLCALL FULL_OFF as a last resort.
    //
    // The RAM model (s_onAt/s_needOff) is cleared ONLY on a VERIFIED
    // broadcast. A verified clear is what stops the anti-spin problem (a
    // present-but-data-NACKing chip still ACKs the 0x70 broadcast, so the
    // flags clear and we stop re-broadcasting). An UNVERIFIED broadcast —
    // hung bus, nothing ACKs — must NOT clear anything: the coils may still
    // be energized, so we force a bus-recovery dance (bypassing its rate
    // limit) and keep every flag armed so the retry/escalation cycle
    // continues until a confirmed release lands.
    if (anyPending) {
        if (++s_offFailStreak >= 4) {
            Serial.println("[auto-release] OFF writes failing — ALLCALL FULL_OFF escalation");
            if (broadcastAllOff()) {
                s_offFailStreak = 0;
                // ALLCALL "verified" is bus-level (any chip's ACK) — it says
                // nothing about a chip that's OFF the bus. Only clear the
                // model for boards that are actually reachable; offline
                // boards stay armed for the health tick to keep working.
                for (int i = 0; i < kNumPowerBoards; i++) {
                    if (!powerBoards[i].connected) continue;
                    for (uint8_t s = 0; s < 12; s++) { s_onAt[i][s] = 0; s_needOff[i][s] = false; }
                }
            } else {
                // Broadcast didn't get through either — bus is hard-stuck.
                // Free it by force and re-escalate on the next failing pass.
                Serial.println("[auto-release] ALLCALL failed — forcing bus recovery");
                i2cForceRecovery();
                s_offFailStreak = 3;   // re-escalate after one more failing pass
            }
        }
    } else {
        s_offFailStreak = 0;
    }
}

void allKeysOff() {
    // First the per-board allOff (catches each chip individually with its
    // own primary address), then the ALLCALL broadcast (catches anything
    // the per-board write might have missed due to bus glitches).
    for (int i = 0; i < kNumPowerBoards; i++) {
        if (!powerBoards[i].connected) {
            // Board is offline — but it may have dropped off the bus WHILE
            // driving a coil (boards can go offline after being energized,
            // via tickChipHealth). We cannot verify a release on a chip
            // that isn't ACKing, so keep its believed-on channels flagged;
            // the health tick keeps hammering it and only a VERIFIED
            // all-off/begin() clears the model.
            for (uint8_t s = 0; s < 12; s++) {
                if (s_onAt[i][s] != 0) s_needOff[i][s] = true;
            }
            continue;
        }
        if (powerBoards[i].chip.allOff()) {
            // Confirmed released — safe to clear this board's model.
            for (uint8_t s = 0; s < 12; s++) { s_onAt[i][s] = 0; s_needOff[i][s] = false; }
        } else {
            // Unconfirmed — coils may still be driven. Flag every channel we
            // believe is on for fast watchdog retry instead of forgetting it.
            for (uint8_t s = 0; s < 12; s++) {
                if (s_onAt[i][s] != 0) s_needOff[i][s] = true;
            }
        }
    }
    // Clearing deferred timers is ALWAYS safe (they only ever energize):
    // without this, a queued pendingFire could re-energize a
    // solenoid moments after a panic/emergency-stop.
    for (int i = 0; i < kNumPowerBoards; i++) {      // 2.1.7: no hold drop survives a stop
        for (uint8_t s = 0; s < 12; s++) cancelHoldDrop(i, s);
    }
    for (int n = 0; n < 128; n++) {
        s_keyTiming[n].pendingFireMs    = 0;
        s_keyTiming[n].pendingReleaseMs = 0;
        s_keyTiming[n].held             = false;   // stop any auto re-strike
        s_keyTiming[n].reStrikeLifting  = false;
        s_keyTiming[n].fireAfterRelease = false;
        s_keyTiming[n].offAfterFire     = false;
    }
    s_offFailStreak = 0;
    // Final belt-and-suspenders sweep. Verified success → whole model clear.
    if (broadcastAllOff()) {
        // Same rule as the escalation clear: a bus-level ACK proves nothing
        // for a chip that's off the bus — only clear reachable boards.
        for (int i = 0; i < kNumPowerBoards; i++) {
            if (!powerBoards[i].connected) continue;
            for (uint8_t s = 0; s < 12; s++) { s_onAt[i][s] = 0; s_needOff[i][s] = false; }
        }
    }
}

// ---- Firmware-update hooks (docs/BLE_OTA.md §7, SAFETY.md rule 9) ---------
// The update session sets the inhibit, runs allKeysOff(), then polls
// coilsVerifiedOff() across loop passes while the normal safety ticks do the
// releasing — these hooks add no release logic of their own.

void set_energize_inhibit(bool on) { s_energizeInhibit = on; }
bool energize_inhibited()          { return s_energizeInhibit; }

// READ-ONLY: clears nothing (rule 1). Walks EVERY board, online or offline —
// an offline board's believed-on coil keeps this false (rule 5) — then every
// key's deferred state: a queued strike, release or held note means
// the coil picture is about to change, so it is not "verified off" yet.
bool coilsVerifiedOff() {
    for (int i = 0; i < kNumPowerBoards; i++) {
        for (uint8_t s = 0; s < 12; s++) {
            if (s_onAt[i][s] != 0 || s_needOff[i][s] || s_holdAt[i][s] != 0) return false;
        }
    }
    for (int n = 0; n < 128; n++) {
        const KeyTiming &kt = s_keyTiming[n];
        if (kt.pendingFireMs != 0 || kt.pendingReleaseMs != 0 ||
            kt.held || kt.fireAfterRelease || kt.offAfterFire) {
            return false;
        }
    }
    return true;
}

uint32_t lastEnergizeMs() { return s_lastEnergizeMs; }

// ---- Diagnostics (docs/BLE_DIAG.md), read-only ---------------------------------
// Channels believed energized now (armed in the RAM model), and the hold
// watchdog's releases since boot. Neither clears or changes anything.
int coilsEnergizedCount() {
    int n = 0;
    for (int i = 0; i < kNumPowerBoards; i++) {
        for (uint8_t s = 0; s < 12; s++) {
            if (s_onAt[i][s] != 0) n++;
        }
    }
    return n;
}

uint32_t watchdogTrips() { return s_watchdogTrips; }

// Force every PCA9685 channel on every chip to FULL_OFF in one I²C
// transaction via the ALLCALL address. Works even if a chip's primary
// address dipswitch is misset — every PCA9685 also listens to 0x70 by
// default.
//
// Reaches the chips directly, bypassing the PCA9685 class so it works
// even if AI was somehow disabled in a chip's MODE1. We re-enable AI
// here as part of the broadcast.
bool broadcastAllOff() {
    bool ok1, ok2;
    // 1. Wake + enable AI on every chip via ALLCALL.
    {
        WireGuard guard;
        PCA_BUS.beginTransmission(0x70);
        PCA_BUS.write(0x00);   // MODE1
        PCA_BUS.write(0x21);   // AI=1, SLEEP=0, ALLCALL=1
        ok1 = (PCA_BUS.endTransmission() == 0);
    }
    delayMicroseconds(600);   // oscillator startup, in case some chip slept

    // 2. Burst write to ALL_LED_ON_L..ALL_LED_OFF_H with FULL_OFF set.
    //    This sets every channel of every PCA9685 on the bus to FULL_OFF
    //    simultaneously.
    {
        WireGuard guard;
        PCA_BUS.beginTransmission(0x70);
        PCA_BUS.write(0xFA);   // ALL_LED_ON_L (AI walks to OFF_H)
        PCA_BUS.write(0x00);   // ALL_LED_ON_L
        PCA_BUS.write(0x00);   // ALL_LED_ON_H
        PCA_BUS.write(0x00);   // ALL_LED_OFF_L
        PCA_BUS.write(0x10);   // ALL_LED_OFF_H — FULL_OFF bit set
        ok2 = (PCA_BUS.endTransmission() == 0);
    }
    if (!(ok1 && ok2)) g_i2cFailCount++;
    return ok1 && ok2;
}

// Fire one specific board+channel at the given raw PWM. Bypasses MIDI
// dispatch but arms the auto-release watchdog at the corresponding semitone
// slot — so a stuck "fire" command still releases after g_maxHoldMs.
//
// SAFETY: the auto-release watchdog can only cover channels that map to a
// semitone in kKeyToChannel[] (0-6 and 11-15). Channels 7-10 are unwired
// on the PCB and have NO watchdog slot — energizing one would leave it on
// forever (fire hazard). So we REFUSE to energize any unmapped channel.
// Turning a channel OFF (pwm==0) is always allowed.
bool manualFire(uint8_t board_idx, uint8_t channel, uint16_t pwm) {
    // Firmware update in progress (rule 9): refuse every energize. A release
    // (pwm == 0) still goes through below.
    if (pwm != 0 && s_energizeInhibit) {
        Serial.println("[fire] REFUSED — energize inhibited (firmware update)");
        return false;
    }
    if (board_idx >= kNumPowerBoards) return false;
    auto& b = powerBoards[board_idx];
    if (!b.connected) return false;
    if (channel >= 16) return false;

    // Map channel → semitone slot.
    int semitone = -1;
    for (uint8_t s = 0; s < 12; s++) {
        if (kKeyToChannel[s] == channel) { semitone = s; break; }
    }

    if (semitone < 0) {
        // Unmapped channel (7-10): never leave it energized. Force off and
        // reject any attempt to drive it.
        writeChecked(b, channel, 0);
        if (pwm != 0) {
            Serial.printf("[fire] REFUSED ch %u (unwired, no watchdog slot)\n", channel);
            return false;
        }
        return true;
    }

    if (pwm == 0) {
        // Route OFF through the confirmed-success path so a failed manual OFF
        // re-arms s_needOff for the watchdog to retry — same invariant as
        // every other release. (Was: unconditional s_onAt=0, which stranded a
        // coil if the OFF write glitched.)
        tryChannelOff(board_idx, semitone);
        return true;
    }
    cancelHoldDrop(board_idx, (uint8_t)semitone);      // 2.1.7: no hold drop on a manual strike
    bool wrote = writeChecked(b, channel, pwm);
    armOnAt(board_idx, (uint8_t)semitone, millis());   // arm watchdog (anchor kept if already ON)
    if (wrote) s_needOff[board_idx][semitone] = false; // a LANDED energize supersedes any
                                                       // pending-off; a failed one must not
    return true;
}

// Fire a MIDI note at a raw PWM, bypassing the whole velocity
// dispatch. Maps note → board + channel, then reuses manualFire's safe path.
bool manualFireNote(uint8_t midi_note, uint16_t pwm) {
    // Refuse an inhibited energize BEFORE the timer clear below: a refused
    // test strike must not cancel this key's pending release.
    if (pwm != 0 && s_energizeInhibit) {
        Serial.println("[fire] REFUSED — energize inhibited (firmware update)");
        return false;
    }
    int idx = boardForNote(midi_note);
    if (idx < 0) return false;
    auto& b = powerBoards[idx];
    uint8_t semitone = midi_note - b.midi_start;
    if (semitone >= 12) return false;
    // Also clear any dispatch timing state so the normal path doesn't fight
    // the test (e.g. a pending fire on this note).
    if (midi_note < 128) {
        s_keyTiming[midi_note].pendingFireMs    = 0;
        s_keyTiming[midi_note].pendingReleaseMs = 0;
        s_keyTiming[midi_note].fireAfterRelease = false;
        s_keyTiming[midi_note].offAfterFire     = false;
    }
    return manualFire((uint8_t)idx, kKeyToChannel[semitone], pwm);
}

bool calStrike(uint8_t midi_note, uint16_t pwm, uint32_t ms) {
    if (midi_note >= 128 || pwm == 0 || pwm > 4096) return false;
    if (s_energizeInhibit) return false;
    int idx = boardForNote(midi_note);
    if (idx < 0 || !powerBoards[idx].connected) return false;
    const uint8_t semitone = midi_note - powerBoards[idx].midi_start;
    if (semitone >= 12) return false;
    const KeyTiming &kt = s_keyTiming[midi_note];
    // Never over a sounding key, and never cancel its queued work (rule 8).
    if (s_onAt[idx][semitone] != 0 || s_needOff[idx][semitone] ||
        kt.pendingFireMs != 0 || kt.pendingReleaseMs != 0 || kt.held ||
        kt.fireAfterRelease || kt.offAfterFire) {
        return false;
    }
    if (!manualFireNote(midi_note, pwm)) return false;
    uint32_t at = millis() + (ms ? ms : 1);
    s_keyTiming[midi_note].pendingReleaseMs = at ? at : 1;   // tickPendingFires: verified OFF
    return true;
}

// SAFE sweep: one solenoid at a time, sequentially across boards. Peak
// current draw is just one solenoid (~0.5 A from 24 V), nowhere near the
// supply limit even if something's wired wrong. Lets you hear and confirm
// each individual key works.
//
// Order: board 0 plays C → C# → D → … → B, then board 1 plays C → … → B,
// etc. Each strike uses PWM ≈ 2500 / 4095 ≈ 60 % duty for 150 ms (plenty
// to actuate but not full power), then releases for 80 ms before the next.
//
// Total time ≈ N_boards × 12 × 230 ms (≈ 19 s for 7 boards). Set
// RUN_TEST_SWEEP_ON_BOOT 0 in config.h to skip.
//
// SAFETY (SAFETY.md rules 1 and 3): each strike arms the hold watchdog through
// armOnAt(), and each release goes through tryChannelOff(), so a coil is "off"
// only after a confirmed write and a failed OFF stays flagged (s_needOff). The
// sweep blocks loop() for its whole length, so it runs the release watchdog
// itself between keys: a flagged OFF is retried every 230 ms, and anything
// held past g_maxHoldMs (a note that was sounding when `sweep` was typed) is
// released, instead of both waiting ~19 s for the sweep to end.
// tools/dispatch-sim scenario `sweep`.
void testSweepAllBoards() {
    static const char *kNoteNames[12] = {
        "C","C#","D","D#","E","F","F#","G","G#","A","A#","B"
    };
    // Firmware update in progress (rule 9): the sweep is nothing but energizes.
    if (s_energizeInhibit) {
        Serial.println("[test] sweep REFUSED — energize inhibited (firmware update)");
        return;
    }
    Serial.println("[test] sweep start — ONE solenoid at a time (~0.5 A peak)");

    for (int i = 0; i < kNumPowerBoards; i++) {
        auto& b = powerBoards[i];
        if (!b.connected) {
            Serial.printf("[test]   board %d (0x%02X): skipped (missing)\n",
                          i, b.chip.address());
            continue;
        }
        Serial.printf("[test]   board %d (0x%02X) — strikes C1+offset..B:\n",
                      i, b.chip.address());
        for (uint8_t semitone = 0; semitone < 12; semitone++) {
            uint8_t ch = kKeyToChannel[semitone];
            Serial.printf("[test]     %-2s → PCA9685 ch %2u\n",
                          kNoteNames[semitone], ch);
            writeChecked(b, ch, g_sweepStrikePWM);
            armOnAt(i, semitone, millis());   // arm the hold watchdog (rule 3), landed or not
            delay(SWEEP_STRIKE_MS);
            // Redundant release: FULL_OFF twice with a small gap, each through
            // the verified-OFF path. Defends against Wire bus contention with
            // the touch driver — a single corrupted transaction can't leave a
            // channel stuck if we always send the release twice — and a write
            // that is not ACKed leaves the channel flagged for the retry below.
            tryChannelOff(i, semitone);
            delayMicroseconds(200);
            tryChannelOff(i, semitone);
            delay(SWEEP_RELEASE_MS);
            // The release watchdog, which loop() cannot run while the sweep
            // holds it: retries any flagged OFF, enforces g_maxHoldMs.
            tickAutoRelease();
            // Sweep run can total ~19 s; feed the watchdog so we don't
            // false-trigger a reboot mid-sweep.
            esp_task_wdt_reset();
        }
        // After each board, also force its own allOff() — third release
        // attempt with a different code path (ALL_LED registers vs per-
        // channel).
        b.chip.allOff();
    }
    // Final triple-safety net: ALLCALL FULL_OFF to every PCA9685 on the
    // bus. If anything is somehow still latched HIGH from a glitched
    // earlier write, this catches it.
    broadcastAllOff();
    allKeysOff();
    Serial.println("[test] sweep complete — all solenoids released (triple-checked)");
}
