// ============================================================================
//  Player Piano - ESP32-S3 self-playing acoustic piano
//  Copyright (c) 2026 Steven Jin <stevenjin20090101@gmail.com>
//  Original author & creator: Steven Jin.
//  Licensed under the MIT License (see LICENSE). This copyright and attribution
//  notice MUST be preserved in all copies or substantial portions of the work.
//  Authorship provenance (Ed25519 fingerprint): eab16a502f679465  - see PROVENANCE.md
// ============================================================================
// Strike-delay compensation (2.1.7, `strikecomp`, off by default): every note
// sounds on time.
//
// A soft strike moves the hammer slower, so it sounds later than a loud one.
// Real reproducing pianos fix it the same way: delay every note by one fixed
// lag L, minus that note's own strike delay D, so soft and loud notes sent
// together reach the strings together. D comes from the key's measured delays
// (`stepdelay`, one per `steptable` step, from the solenoid bench).
//
// It is a delay line IN FRONT of the dispatcher, not inside it:
// dispatchNoteOn / dispatchNoteOff and all their timing and safety rules see
// ordinary events, only later. Every NoteOn/NoteOff that would be dispatched
// (loop()'s queue drain, the console `note` command) goes to comp_submit().
// Not in force: it dispatches at once, exactly as before 2.1.7. In force
// (strikecomp 1, fullpower 0, velsteps >= 2, L > 0, no strikebypass): a NoteOn
// waits L - D (a key with no delay row: L / 2), its NoteOff the same defer, so
// note lengths are kept; per key, due times never go backwards, so an off
// always reaches the dispatcher before the next on of the same key.
//
// Releases are never held back by a full pool (the event, and that key's own
// waiting events before it, go at once), and every stop drops what is waiting
// (comp_flush) next to the allKeysOff() that releases the coils. Loop task only.
#pragma once
#include <stdint.h>
#include "power_boards.h"   // VEL_STEPS_MAX, StepRow

#define STEP_DELAY_MAX_MS   250   // one measured delay, ms
#define STRIKE_LAG_CAP_MS   150   // L never exceeds this
#define COMP_POOL_SIZE      192   // events waiting at once
#define COMP_MAX_PER_PASS   24    // dispatches per comp_tick(), like loop()'s drain cap

// A key's strike delays, one per steptable step (n equals that key's row).
struct StepDelayRow {
    uint8_t ms[VEL_STEPS_MAX];   // 0..STEP_DELAY_MAX_MS
    uint8_t n;                   // 0 = none, else the key's steptable row length
};
extern bool         g_strikeComp;          // `strikecomp`, saved, default 0
extern bool         g_strikeBypass;        // `strikebypass`, live only: playing live
extern StepDelayRow g_stepDelay[128];      // NVS blob "stepDly"
extern uint32_t     g_stepDelayGen;        // bumped on every change (auto-save sees it)

// True when this key's delay row matches its steptable row.
bool     step_delay_valid(uint8_t note);
uint8_t  step_delay_keys();                // keys with a valid delay row
void     step_delay_clear_key(uint8_t note);
void     step_delay_clear_all();
void     step_delay_validate();            // drop rows that no longer match (after an NVS load)

uint32_t strike_lag_ms();                  // L from the rows (capped), in force or not
bool     comp_in_force();
uint32_t comp_lag_in_force();              // L while in force, else 0 (!strikelag)
uint32_t comp_defer_ms(uint8_t note, uint8_t velocity);   // L - D for a NoteOn now
uint16_t comp_waiting();                   // events in the pool

void comp_submit(bool on, uint8_t note, uint8_t velocity, uint32_t nowMs);
void comp_tick(uint32_t nowMs);            // every loop() pass, before the queue drain
void comp_flush();                         // a stop: drop everything waiting
// A stop that may not release the coils itself: the waiting NoteOffs go to the
// dispatcher now (in due order), the waiting NoteOns are dropped.
void comp_flush_keep_releases();
