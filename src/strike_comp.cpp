// ============================================================================
//  Player Piano - ESP32-S3 self-playing acoustic piano
//  Copyright (c) 2026 Steven Jin <stevenjin20090101@gmail.com>
//  Original author & creator: Steven Jin.
//  Licensed under the MIT License (see LICENSE). This copyright and attribution
//  notice MUST be preserved in all copies or substantial portions of the work.
//  Authorship provenance (Ed25519 fingerprint): eab16a502f679465  - see PROVENANCE.md
// ============================================================================
// Strike-delay compensation (2.1.7): a delay line in front of the dispatcher.
// See include/strike_comp.h. It drives nothing itself: every event it holds
// reaches dispatchNoteOn / dispatchNoteOff unchanged, so the hold watchdog,
// the verified OFF, the energize inhibit and every timing rule apply as to a
// note that arrived late. Host-buildable (tools/dispatch-sim): no Arduino here.
#include "strike_comp.h"
#include <string.h>

bool         g_strikeComp    = false;
bool         g_strikeBypass  = false;
StepDelayRow g_stepDelay[128] = {};
uint32_t     g_stepDelayGen  = 0;

// ---- The delay rows ----------------------------------------------------------

bool step_delay_valid(uint8_t note) {
    if (note >= 128) return false;
    const StepDelayRow &d = g_stepDelay[note];
    return d.n >= 2 && d.n <= VEL_STEPS_MAX && d.n == g_stepTable[note].n;
}

uint8_t step_delay_keys() {
    uint8_t k = 0;
    for (int n = 0; n < 128; n++) if (step_delay_valid((uint8_t)n)) k++;
    return k;
}

void step_delay_clear_key(uint8_t note) {
    if (note >= 128) return;
    memset(&g_stepDelay[note], 0, sizeof(g_stepDelay[note]));
    g_stepDelayGen++;
}

void step_delay_clear_all() {
    memset(g_stepDelay, 0, sizeof(g_stepDelay));
    g_stepDelayGen++;
}

void step_delay_validate() {
    for (int n = 0; n < 128; n++) {
        StepDelayRow &d = g_stepDelay[n];
        bool ok = step_delay_valid((uint8_t)n);
        for (uint8_t i = 0; ok && i < d.n; i++) if (d.ms[i] > STEP_DELAY_MAX_MS) ok = false;
        if (!ok) memset(&d, 0, sizeof(d));
    }
}

// L: the largest delay in any valid row, capped. Cached until a steptable or
// stepdelay row changes (both bump their generation counters).
uint32_t strike_lag_ms() {
    static bool     s_valid = false;
    static uint32_t s_stepGen = 0, s_delayGen = 0, s_lag = 0;
    if (s_valid && s_stepGen == g_stepTableGen && s_delayGen == g_stepDelayGen) return s_lag;
    uint32_t lag = 0;
    for (int n = 0; n < 128; n++) {
        if (!step_delay_valid((uint8_t)n)) continue;
        for (uint8_t i = 0; i < g_stepDelay[n].n; i++) {
            if (g_stepDelay[n].ms[i] > lag) lag = g_stepDelay[n].ms[i];
        }
    }
    if (lag > STRIKE_LAG_CAP_MS) lag = STRIKE_LAG_CAP_MS;
    s_lag = lag; s_stepGen = g_stepTableGen; s_delayGen = g_stepDelayGen; s_valid = true;
    return lag;
}

bool comp_in_force() {
    return g_strikeComp && !g_strikeBypass && !g_fullPowerMode && g_velSteps >= 2 &&
           strike_lag_ms() > 0;
}

uint32_t comp_lag_in_force() { return comp_in_force() ? strike_lag_ms() : 0; }

// L - D for this note at this velocity: D is the key's delay at the row position
// the strike will use (the snapped step, or between two steps with velsmooth),
// before any flurry lift. A key with no delay row waits L / 2.
uint32_t comp_defer_ms(uint8_t note, uint8_t velocity) {
    const uint32_t L = strike_lag_ms();
    if (!step_delay_valid(note)) return L / 2;
    const StepDelayRow &d = g_stepDelay[note];
    float x = step_row_position(note, velocity);
    const float last = (float)(d.n - 1);
    if (x < 0.0f) x = 0.0f;
    if (x > last) x = last;
    const int i = (int)x;
    float D;
    if (i >= d.n - 1) D = (float)d.ms[d.n - 1];
    else D = (float)d.ms[i] + ((float)d.ms[i + 1] - (float)d.ms[i]) * (x - (float)i);
    const uint32_t Dms = (uint32_t)(D + 0.5f);
    return Dms >= L ? 0 : L - Dms;
}

// ---- The pool ---------------------------------------------------------------
// Fixed slots, each an event with its due time and arrival number. Dispatched
// in due order, ties in arrival order. Per key: how many events wait, the last
// due time given (only meaningful while one waits), and the defer its last
// NoteOn got (its NoteOff gets the same, so the note keeps its length).
struct CompEvent {
    uint32_t due;
    uint32_t seq;
    uint8_t  note;
    uint8_t  velocity;
    bool     on;
    bool     used;
};
static CompEvent s_pool[COMP_POOL_SIZE];
static uint16_t  s_count = 0;
static uint32_t  s_seq   = 0;
static uint8_t   s_keyWaiting[128] = {};
static uint32_t  s_keyLastDue[128] = {};
static uint8_t   s_keyDefer[128]   = {};

uint16_t comp_waiting() { return s_count; }

static void dispatchEvent(bool on, uint8_t note, uint8_t velocity) {
    if (on) dispatchNoteOn(note, velocity);
    else    dispatchNoteOff(note);
}

static void release(int slot) {
    CompEvent &e = s_pool[slot];
    if (e.note < 128 && s_keyWaiting[e.note] > 0) s_keyWaiting[e.note]--;
    e.used = false;
    s_count--;
}

// The waiting event that goes next: smallest due, then smallest arrival number.
// `onlyDueBy`: only events due by `now`. `key`: only that key's (-1 = any).
// `offsOnly`: only NoteOffs. -1 when none.
static int nextSlot(bool onlyDueBy, uint32_t now, int key, bool offsOnly) {
    int best = -1;
    for (int i = 0; i < COMP_POOL_SIZE; i++) {
        const CompEvent &e = s_pool[i];
        if (!e.used) continue;
        if (key >= 0 && e.note != key) continue;
        if (offsOnly && e.on) continue;
        if (onlyDueBy && (int32_t)(now - e.due) < 0) continue;
        if (best < 0) { best = i; continue; }
        const CompEvent &b = s_pool[best];
        const int32_t d = (int32_t)(e.due - b.due);
        if (d < 0 || (d == 0 && (int32_t)(e.seq - b.seq) < 0)) best = i;
    }
    return best;
}

void comp_submit(bool on, uint8_t note, uint8_t velocity, uint32_t nowMs) {
    const bool force = comp_in_force();
    if (!force && s_count == 0) {
        // Not in force and nothing waiting: straight through, exactly as 2.1.6.
        if (note < 128) s_keyDefer[note] = 0;
        dispatchEvent(on, note, velocity);
        return;
    }
    // In force, or not in force while the pool still drains (then defer 0, and
    // the event queues behind what waits so no key's order can change).
    uint32_t defer = 0;
    if (force && note < 128) {
        if (on) { defer = comp_defer_ms(note, velocity); s_keyDefer[note] = (uint8_t)defer; }
        else    defer = s_keyDefer[note];
    } else if (note < 128 && on) {
        s_keyDefer[note] = 0;
    }
    uint32_t due = nowMs + defer;
    if (note < 128 && s_keyWaiting[note] > 0 && (int32_t)(due - (s_keyLastDue[note] + 1)) < 0) {
        due = s_keyLastDue[note] + 1;           // never before this key's last event
    }

    // Due now, nothing of this key waiting and nothing else due before it (the
    // pass's comp_tick has run): no reason to wait a pass. The softest notes
    // (defer 0) then go exactly when they arrive, and the D-apart spacing holds
    // to the millisecond.
    if (force && (note >= 128 || s_keyWaiting[note] == 0) && (int32_t)(nowMs - due) >= 0 &&
        nextSlot(true, nowMs, -1, false) < 0) {
        dispatchEvent(on, note, velocity);
        return;
    }

    if (s_count >= COMP_POOL_SIZE) {
        // Pool full: this event goes at once. This key's own waiting events
        // go first, in order, so its off still follows its on and a release is
        // never held back.
        if (note < 128) {
            int slot;
            while ((slot = nextSlot(false, 0, note, false)) >= 0) {
                const CompEvent e = s_pool[slot];
                release(slot);
                dispatchEvent(e.on, e.note, e.velocity);
            }
        }
        dispatchEvent(on, note, velocity);
        return;
    }
    for (int i = 0; i < COMP_POOL_SIZE; i++) {
        if (s_pool[i].used) continue;
        s_pool[i] = { due, s_seq++, note, velocity, on, true };
        s_count++;
        if (note < 128) { s_keyWaiting[note]++; s_keyLastDue[note] = due; }
        return;
    }
}

void comp_tick(uint32_t nowMs) {
    if (s_count == 0) return;
    // Out of force (strikecomp 0, strikebypass 1, fullpower 1, ...): everything
    // waiting goes now, in due order — no event is left to wait out a lag that
    // no longer applies, and nothing new overtakes it (comp_submit queues
    // behind it until the pool is empty).
    const bool force = comp_in_force();
    for (int n = 0; n < COMP_MAX_PER_PASS; n++) {
        const int slot = nextSlot(force, nowMs, -1, false);
        if (slot < 0) return;
        const CompEvent e = s_pool[slot];
        release(slot);
        dispatchEvent(e.on, e.note, e.velocity);
    }
}

void comp_flush() {
    for (int i = 0; i < COMP_POOL_SIZE; i++) s_pool[i].used = false;
    s_count = 0;
    memset(s_keyWaiting, 0, sizeof(s_keyWaiting));
}

void comp_flush_keep_releases() {
    int slot;
    while ((slot = nextSlot(false, 0, -1, true)) >= 0) {
        const CompEvent e = s_pool[slot];
        release(slot);
        dispatchEvent(false, e.note, 0);
    }
    comp_flush();   // the NoteOns: dropped
}
