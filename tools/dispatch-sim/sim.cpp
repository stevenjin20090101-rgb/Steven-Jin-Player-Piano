// ============================================================================
//  Player Piano - ESP32-S3 self-playing acoustic piano
//  Copyright (c) 2026 Steven Jin <stevenjin20090101@gmail.com>
//  Original author & creator: Steven Jin.
//  Licensed under the MIT License (see LICENSE). This copyright and attribution
//  notice MUST be preserved in all copies or substantial portions of the work.
//  Authorship provenance (Ed25519 fingerprint): eab16a502f679465  - see PROVENANCE.md
// ============================================================================
// Host-side simulator for the solenoid dispatch state machine.
//
// Compiles the REAL src/power_boards.cpp against stub Arduino/Wire/FreeRTOS
// headers, replaces the PCA9685 driver with simulated chips, and drives the
// dispatch functions with a fake clock at the same ~100 Hz safety-tick cadence
// as loop(). Each scenario reports how long the coil stayed energized without
// a verified OFF landing (the fire-safety number), plus strike/lift counts.
// The firmware-update scenarios (inhibit, verified_off, verified_off_pending)
// check SAFETY.md rule 9's hooks instead: no energize gets through the inhibit,
// and coilsVerifiedOff() is true only when nothing is on or about to be. The
// sweep scenario checks the bring-up sweep against rule 3: armed strikes,
// verified releases, failed OFFs retried. health_reprobe checks the health tick
// against rule 5 with a chip that stops answering (docs/SMART_PLUG.md).
// 2.1.7: smooth (velsmooth), comp (the strike-delay line, src/strike_comp.cpp,
// ticked every simulated ms as loop() does) and holddrop (holdpwm/holdafter).
//
//   make check          run every scenario, fail on any ceiling violation
//   SIM_VERBOSE=1 ./sim grace     print the event/coil timeline of one scenario
//
// See docs/SAFETY.md. Add a scenario whenever you touch the dispatch path.
#include "power_boards.h"
#include "strike_comp.h"
#include "config.h"
#include <vector>
#include <string>
#include <algorithm>

static uint32_t       g_now = 0;
static const uint32_t T0    = 1000;   // scenario clock offset (hardware never strikes at millis()==0)
static bool           g_verbose = getenv("SIM_VERBOSE") != nullptr;
static void           checkVerifiedOffClaim();   // below, with the chip model

uint32_t millis() { return g_now; }
// Only the bring-up sweep calls delay(). It blocks loop() on the device, so no
// safety tick runs meanwhile; the clock steps 1 ms at a time so the "verified
// off" claim is still checked on every simulated ms inside the sweep.
void delay(uint32_t ms) { while (ms--) { g_now++; checkVerifiedOffClaim(); } }
void delayMicroseconds(uint32_t) {}
long random(long lo, long) { return lo; }          // deterministic: no humanize scatter
SimSerial Serial;
int  SimSerial::printf(const char* fmt, ...) { if (!g_verbose) return 0; va_list ap; va_start(ap, fmt); int r = vprintf(fmt, ap); va_end(ap); return r; }
void SimSerial::println(const char* s) { if (g_verbose) puts(s); }
void SimSerial::println() { if (g_verbose) puts(""); }
int  SimSerial::availableForWrite() { return 128; }

SemaphoreHandle_t g_wireMutex = nullptr;
uint32_t g_i2cFailCount = 0;
uint32_t g_i2cReadFailCount = 0;   // 2.1.8: the board guard's reads
void i2cForceRecovery() {}
TwoWire Wire, Wire1;

// ---- simulated PCA9685 chips ----------------------------------------------
struct SimChip { uint8_t addr; uint16_t ch[16]; uint32_t onSince[16]; uint32_t maxOn[16]; int lifts[16]; int strikes[16]; uint32_t offAt[16];
                 uint8_t mode1, mode2, prescale; int readAlls; };   // 2.1.8: the registers the guard reads
static SimChip g_chips[8]; static int g_nChips = 0;
static SimChip* chipFor(uint8_t a) { for (int i = 0; i < g_nChips; i++) if (g_chips[i].addr == a) return &g_chips[i]; return nullptr; }
// Fault injection: every OFF write (value 0, allOff, ALLCALL) fails while now is in [from, to),
// or in the second window (the sweep scenario needs two: the sweep runs in one call).
static uint32_t g_failOffFrom = 1, g_failOffTo = 0;
static uint32_t g_failOff2From = 1, g_failOff2To = 0;
// 2.1.7: a window in which every NON-zero write fails (the hold drop's retries).
static uint32_t g_failOnFrom = 1, g_failOnTo = 0;
static bool offWriteFails() {
    return (g_now >= g_failOffFrom && g_now < g_failOffTo) || (g_now >= g_failOff2From && g_now < g_failOff2To);
}
// A chip that stops answering (its 24 V rail off on the smart plug, docs/SMART_PLUG.md):
// it NACKs everything, an address probe included. As in the real driver, each failed
// write counts in g_i2cFailCount and a probe counts nothing. Its outputs are left as
// they were, the conservative reading (a powered chip on a broken trunk keeps driving).
static uint8_t g_deadAddr = 0;      // 0 = every chip answers
static int     g_deadAllOffs = 0;   // per-chip all-offs it NACKed
static bool deadChip(uint8_t a) { return a == g_deadAddr; }
// Every setPWM() asked to drive a non-zero value, landed or not — an energize attempt.
static int g_nonZeroWrites = 0;
static void setChannel(SimChip& c, int ch, uint16_t v) {
    bool was = c.ch[ch] != 0, is = v != 0;
    if (!was && is) { c.onSince[ch] = g_now; c.strikes[ch]++; }
    if (was && !is) { uint32_t d = g_now - c.onSince[ch]; if (d > c.maxOn[ch]) c.maxOn[ch] = d; c.lifts[ch]++; c.offAt[ch] = g_now; }
    if (was != is && g_verbose) printf("  [sim] t=%6u  chip 0x%02X ch%-2d -> %s\n", g_now, c.addr, ch, is ? (v >= 4095 ? "ON (full)" : "ON") : "OFF");
    c.ch[ch] = v;
}
static uint8_t s_txAddr = 0; static std::vector<uint8_t> s_txBuf;
void    TwoWire::beginTransmission(uint8_t a) { s_txAddr = a; s_txBuf.clear(); }
size_t  TwoWire::write(uint8_t b) { s_txBuf.push_back(b); return 1; }
uint8_t TwoWire::endTransmission() {
    if (s_txAddr == 0x70 && !s_txBuf.empty() && s_txBuf[0] == 0xFA) {      // ALLCALL FULL_OFF burst
        if (offWriteFails()) return 4;
        for (int i = 0; i < g_nChips; i++) if (!deadChip(g_chips[i].addr)) for (int ch = 0; ch < 16; ch++) setChannel(g_chips[i], ch, 0);
    }
    return 0;
}
// 2.1.8 (the board guard): every setPWM() call and every read is counted, and
// faults can be injected — the next writes to one channel landing a wrong
// value (an OFF lands as PWM 2048, anything else at half) or on the next
// channel instead, and a window in which every read fails. Outputs switched on
// behind the firmware's back and a corrupted MODE1/MODE2/prescale are set
// directly on the SimChip by the scenario.
static int      g_writes = 0, g_reads = 0;
static uint8_t  g_garbleAddr = 0; static int g_garbleCh = -1, g_garbleLeft = 0, g_garbleKind = 0;   // 0 wrong value, 1 next channel
static uint32_t g_failReadFrom = 1, g_failReadTo = 0;
static bool readFails(uint8_t a) {
    g_reads++;
    if (deadChip(a) || (g_now >= g_failReadFrom && g_now < g_failReadTo)) { g_i2cReadFailCount++; return true; }
    return false;
}
bool PCA9685::begin() {
    SimChip* c = chipFor(_addr);
    if (!c) { c = &g_chips[g_nChips++]; memset(c, 0, sizeof(*c)); c->addr = _addr; }
    if (deadChip(_addr)) { g_i2cFailCount++; return false; }   // its first write NACKed
    for (int ch = 0; ch < 16; ch++) setChannel(*c, ch, 0);
    c->mode1 = 0x21; c->mode2 = 0x04;                          // AI | ALLCALL, awake; OUTDRV
    return true;
}
bool PCA9685::readChannel(uint8_t channel, uint8_t out[4]) {
    SimChip* c = chipFor(_addr); if (!c || channel >= 16 || readFails(_addr)) return false;
    encodePWM(c->ch[channel], out);
    return true;
}
bool PCA9685::readAll(uint8_t mode[2], uint8_t leds[64]) {
    SimChip* c = chipFor(_addr); if (!c || readFails(_addr)) return false;
    c->readAlls++;
    mode[0] = c->mode1; mode[1] = c->mode2;
    for (int ch = 0; ch < 16; ch++) encodePWM(c->ch[ch], &leds[4 * ch]);
    return true;
}
bool PCA9685::readPrescale(uint8_t *ps) {
    SimChip* c = chipFor(_addr); if (!c || readFails(_addr)) return false;
    *ps = c->prescale;
    return true;
}
bool PCA9685::isConnected() { return !deadChip(_addr); }
bool PCA9685::setPWM(uint8_t channel, uint16_t value) {
    g_writes++;
    if (value != 0) g_nonZeroWrites++;
    if (value != 0 && g_now >= g_failOnFrom && g_now < g_failOnTo) { g_i2cFailCount++; return false; }
    SimChip* c = chipFor(_addr); if (!c || channel >= 16) return false;
    if (deadChip(_addr)) { g_i2cFailCount++; return false; }
    if (value == 0 && offWriteFails()) { g_i2cFailCount++; return false; }   // failed OFF: coil stays as it was
    if (g_garbleLeft > 0 && _addr == g_garbleAddr && channel == g_garbleCh) {   // acknowledged, landed wrong
        g_garbleLeft--;
        if (g_garbleKind == 0) setChannel(*c, channel, value == 0 ? 2048 : (value >= 4095 ? 2048 : value / 2));
        else                   setChannel(*c, (channel + 1) % 16, value >= 4095 ? 4096 : value);
        return true;
    }
    setChannel(*c, channel, value >= 4095 ? 4096 : value);
    return true;
}
bool PCA9685::allOff() { SimChip* c = chipFor(_addr); if (!c) return false; if (deadChip(_addr)) { g_deadAllOffs++; g_i2cFailCount++; return false; } if (offWriteFails()) return false; for (int ch = 0; ch < 16; ch++) setChannel(*c, ch, 0); return true; }
bool PCA9685::setPWMFrequency(uint16_t hz) {
    SimChip* c = chipFor(_addr); if (!c) return false;
    c->prescale = prescaleFor(hz); c->mode1 = 0xA1;            // RESTART set, as the driver leaves it
    return true;
}
bool PCA9685::writeReg(uint8_t, uint8_t) { return true; }
bool PCA9685::writeBurst(uint8_t, const uint8_t*, uint8_t) { return true; }

// ---- scenario driver -------------------------------------------------------
// coilsVerifiedOff() may claim "all off" only while every simulated channel
// really is off. Asked every simulated ms in EVERY scenario (it is read-only,
// so asking changes nothing); a false claim fails the scenario.
static int g_falseOffClaims = 0;
static bool anyChannelOn() {
    for (int i = 0; i < g_nChips; i++) for (int ch = 0; ch < 16; ch++) if (g_chips[i].ch[ch]) return true;
    return false;
}
// 2.1.8: while a scenario has deliberately switched an output on behind the
// firmware's back (the guard's stray test), the firmware cannot know of it, so
// the claim is not checked until the scrub has switched it off.
static bool g_strayPlanted = false;
static void checkVerifiedOffClaim() { if (!g_strayPlanted && coilsVerifiedOff() && anyChannelOn()) g_falseOffClaims++; }
static void ticks() { tickAutoRelease(); tickPendingFires(); tickRestrike(); }   // same order as loop()
static void advanceTo(uint32_t t) {
    while (g_now < t) {
        g_now++;
        if (g_now % 10 == 0) ticks();
        comp_tick(g_now);          // every loop() pass, after the safety ticks (2.1.7; no-op when empty)
        tickBoardScrub(g_now);     // next to tickChipHealth() in loop() (2.1.8; nothing with the guard off)
        checkVerifiedOffClaim();
    }
}
struct Ev { uint32_t t; int kind; uint8_t note; uint8_t vel; };   // kind: 0 NoteOff, 1 NoteOn, 2 serial "fire" (board 3 ch 0)
static void runEvents(std::vector<Ev> evs, uint32_t settleUntil) {
    std::stable_sort(evs.begin(), evs.end(), [](const Ev& a, const Ev& b) { return a.t < b.t; });
    for (auto& e : evs) e.t += T0;
    settleUntil += T0;
    for (auto& e : evs) {
        advanceTo(e.t);
        if (g_verbose) printf("  [src] t=%6u  %s note %u\n", g_now, e.kind == 1 ? "NoteOn " : e.kind == 0 ? "NoteOff" : "fire   ", e.note);
        if (e.kind == 1) dispatchNoteOn(e.note, e.vel);
        else if (e.kind == 0) dispatchNoteOff(e.note);
        else manualFire(3, 0, 4096);
    }
    advanceTo(settleUntil);
}
// Note 60 (C4) lives on board 3 (0x43), PCA channel 0.
static int report(const char* name, int minStrikes, int maxStrikes) {
    SimChip* c = chipFor(0x43);
    uint32_t maxOn = c->maxOn[0];
    bool stillOn = c->ch[0] != 0;
    if (stillOn) maxOn = std::max(maxOn, g_now - c->onSince[0]);
    bool ceilingOk = !stillOn && maxOn <= g_maxHoldMs + 20;   // 20 ms slack: one 10 ms tick + write
    bool strikesOk = c->strikes[0] >= minStrikes && c->strikes[0] <= maxStrikes;
    printf("%-16s strikes=%-4d lifts=%-4d longest_energized=%6u ms  final=%s  ceiling(%u ms)=%s  strikes(%d..%d)=%s\n",
           name, c->strikes[0], c->lifts[0], maxOn, stillOn ? "ON " : "off", g_maxHoldMs,
           ceilingOk ? "OK" : "VIOLATED", minStrikes, maxStrikes, strikesOk ? "OK" : "FAIL");
    if (g_falseOffClaims) printf("  FAIL: coilsVerifiedOff() claimed all off while a coil was ON (%d ms)\n", g_falseOffClaims);
    return (ceilingOk && strikesOk && !g_falseOffClaims) ? 0 : 1;
}

// ---- firmware-update hooks (SAFETY.md rule 9, BLE_OTA.md §7) ---------------
// Board 3 (0x43) holds C4..B4; note 60 + semitone s drives PCA channel kKeyToChannel[s]:
// 60 → ch 0, 62 → ch 1, 64 → ch 2, 65 → ch 3, 67 → ch 4.
static int g_hookFails = 0;
static void expect(bool ok, const char* what) {
    if (!ok) { g_hookFails++; printf("  FAIL at t=+%u ms: %s\n", g_now - T0, what); }
}
static void at(uint32_t rel) { advanceTo(T0 + rel); }
static bool chOn(int ch) { return chipFor(0x43)->ch[ch] != 0; }
static uint32_t offAtRel(int ch) { uint32_t t = chipFor(0x43)->offAt[ch]; return t ? t - T0 : 0; }
static int allStrikes() { int n = 0; for (int i = 0; i < g_nChips; i++) for (int ch = 0; ch < 16; ch++) n += g_chips[i].strikes[ch]; return n; }
static int hookResult(const char* name, const char* summary) {
    if (g_falseOffClaims) expect(false, "coilsVerifiedOff() claimed all off while a coil was ON");
    printf("%-16s %s  %s\n", name, summary, g_hookFails ? "FAIL" : "OK");
    return g_hookFails ? 1 : 0;
}

// One energize attempt per call, cycling through every entry point a session
// must refuse: NoteOn on a held key and on a released one, serial "fire" (also
// on unwired channels) and "rawnote", on every board.
static bool energizeAttempt(uint32_t k) {
    uint8_t key = (uint8_t)(24 + (k * 5) % 84);
    switch (k % 7) {
        case 0:  return dispatchNoteOn(60, 127);                                      // A's key
        case 1:  return dispatchNoteOn(62, 100);                                      // B's key, still held
        case 2:  return manualFire(3, 0, 4096);                                       // "fire" on A
        case 3:  return manualFireNote(64, 3000);                                     // "rawnote" on C
        case 4:  return dispatchNoteOn(key, 90);
        case 5:  return manualFire((uint8_t)((k / 7) % 7), (uint8_t)(k % 16), 2000);  // unwired chs too
        default: return manualFireNote(key, 4096);
    }
}

// Five coils on board 3 are energized, then the inhibit goes on and a storm of
// energize attempts runs for 2.5 s. Not one non-zero write may follow, and each
// coil must still be released by the path that owns it.
static int scenarioInhibit() {
    g_restrikeMs = 300;                                   // held-note re-strike ticks run
    g_failOffFrom = T0 + 1995; g_failOffTo = T0 + 2045;   // the watchdog's first OFFs glitch
    at(0);
    manualFire(3, 0, 4096);          // A: serial "fire", not held — the hold watchdog's to release
    dispatchNoteOn(62, 100);         // B: held, re-struck every 300 ms — the lift releases it
    dispatchNoteOn(65, 100);         // D: NoteOff while inhibited — straight to the verified OFF
    at(90);  dispatchNoteOn(67, 100);         // E: NoteOff deferred by min-strike, runs inhibited
    at(95);  manualFireNote(64, 3000);        // C: allKeysOff()'s to release
    at(100);
    expect(!energize_inhibited(), "inhibit is off until set");
    set_energize_inhibit(true);
    expect(energize_inhibited(), "inhibit reads back");
    expect(chOn(0) && chOn(1) && chOn(2) && chOn(3) && chOn(4), "setting the inhibit releases nothing by itself");
    const int writes0 = g_nonZeroWrites, strikes0 = allStrikes();
    const uint32_t last0 = lastEnergizeMs();
    expect(last0 == T0 + 95, "lastEnergizeMs() = the last energize before the inhibit");

    int attempts = 0, refused = 0, sweeps = 0, lateFalse = 0;
    uint32_t k = 0;
    for (uint32_t t = 101; t <= 2600; t++) {
        at(t);
        if (t == 110)  dispatchNoteOff(67);   // E: held 20 ms < min-strike → release deferred to +150
        if (t == 120) {                       // "rawnote" on E: refused BEFORE it can cancel that release
            attempts++;
            if (!manualFireNote(67, 4096)) refused++;
        }
        if (t == 150)  dispatchNoteOff(65);   // D: released while inhibited
        if (t == 2081) expect(!coilsVerifiedOff(), "false while C is still energized");
        if (t == 2082) allKeysOff();          // C: the stop
        if ((t - 101) % 7 == 0) {
            attempts++;
            if (!energizeAttempt(k)) refused++;
            uint8_t off = (uint8_t)(24 + (k * 3) % 84);
            if (off >= 60 && off < 72) off += 12;     // releases elsewhere; board 3's coils keep their owners
            dispatchNoteOff(off);
            if (k % 100 == 50) {
                uint32_t before = g_now;
                testSweepAllBoards();
                sweeps++;
                expect(g_now == before, "the sweep returns at once");
            }
            k++;
        }
        if (t >= 2082 && !coilsVerifiedOff()) lateFalse++;
    }
    at(4000);
    expect(refused == attempts, "every energize attempt refused");
    expect(g_nonZeroWrites == writes0, "zero non-zero PWM writes after the inhibit");
    expect(allStrikes() == strikes0, "no coil went from off to on after the inhibit");
    expect(offAtRel(0) == 2050, "A: released by the hold watchdog once its glitched OFF retried through");
    expect(offAtRel(1) == 300 && chipFor(0x43)->strikes[1] == 1, "B: lifted by the re-strike tick, the re-strike refused");
    expect(offAtRel(2) == 2082, "C: released by allKeysOff()");
    expect(offAtRel(3) == 150 && offAtRel(4) == 150, "D, E: straight to the verified OFF");
    expect(lateFalse == 0, "true from the stop on, refused NoteOns queue nothing");
    expect(lastEnergizeMs() == last0, "refused energizes leave lastEnergizeMs() alone");
    expect(!anyChannelOn() && coilsVerifiedOff() && energize_inhibited(), "all off, verified, still inhibited");
    char s[200];
    snprintf(s, sizeof s, "refused=%d/%d sweeps_refused=%d energize_writes_after=%d  A_off=+%u(watchdog) B_off=+%u(lift) C_off=+%u(allKeysOff) D,E_off=+%u(verified OFF)",
             refused, attempts, sweeps, g_nonZeroWrites - writes0, offAtRel(0), offAtRel(1), offAtRel(2), offAtRel(3));
    return hookResult("inhibit", s);
}

// Strike, then allKeysOff() while every OFF write fails: the coil is still ON,
// so coilsVerifiedOff() must stay false until the watchdog's retry lands.
static int scenarioVerifiedOff() {
    at(0);
    expect(coilsVerifiedOff(), "true at boot: every chip began with a verified all-off");
    expect(lastEnergizeMs() == 0, "lastEnergizeMs() is 0 before any energize");
    dispatchNoteOn(60, 100);
    expect(lastEnergizeMs() == T0, "lastEnergizeMs() = the strike");
    g_failOffFrom = T0 + 100; g_failOffTo = T0 + 400;
    at(150);
    allKeysOff();
    expect(!coilsVerifiedOff(), "false right after a stop whose OFF writes failed");
    uint32_t firstTrue = 0;
    int relapses = 0;
    for (uint32_t t = 151; t <= 1000; t++) {
        at(t);
        bool v = coilsVerifiedOff();
        if (v && !firstTrue) firstTrue = t;
        if (!v && firstTrue) relapses++;
        if (t == 399) expect(chOn(0) && !v, "the coil is still ON and it says so");
    }
    expect(firstTrue == 400 && offAtRel(0) == 400 && relapses == 0, "true exactly when the verified OFF lands");
    expect(lastEnergizeMs() == T0, "the stop and the retries are not energizes");
    const uint32_t lastPhase1 = lastEnergizeMs();

    // An OFFLINE board's believed-on coil (rule 5): the stop's ALLCALL ACK proves
    // nothing for a chip off the bus, so only the health tick's verified per-chip
    // all-off may clear it.
    at(1100); dispatchNoteOn(72, 100);        // C5: board 4 (0x44), ch 0
    at(1150);
    powerBoards[4].connected = false;         // as tickChipHealth leaves a board whose re-init failed
    allKeysOff();
    expect(!coilsVerifiedOff(), "an offline board's believed-on coil keeps it false after the stop");
    at(3990); expect(!coilsVerifiedOff(), "still false: nothing verified that chip");
    at(4000); tickChipHealth();               // its re-probe slot: verified per-chip all-off, then rejoin
    expect(powerBoards[4].connected && coilsVerifiedOff(), "true once that chip's all-off is verified");

    char s[200];
    snprintf(s, sizeof s, "strike=+0 lastEnergizeMs=+%u  allKeysOff=+150, OFF writes fail until +400  coil_off=+%u verified_off_from=+%u  offline_board: false until its verified all-off",
             lastPhase1 - T0, offAtRel(0), firstTrue);
    return hookResult("verified_off", s);
}

// Every coil verified off, yet something is still queued or owed: a deferred
// strike, an OFF write that failed, a held note between re-strikes. Each keeps
// coilsVerifiedOff() false until it is cleared. (2.1.4: a release writes no
// current — the soft-release cushion is gone — so it stamps nothing.)
static int scenarioVerifiedOffPending() {
    at(0);    dispatchNoteOn(60, 100);
    at(200);  dispatchNoteOff(60);            // plain cut at +200
    at(210);  dispatchNoteOn(60, 100);        // repeat inside the gap: strike deferred to +230
    at(215);  dispatchNoteOff(60);            // its release queued behind the deferred strike
    at(216);  expect(!chOn(0) && !coilsVerifiedOff(), "deferred strike pending, every coil off: false");
    at(220);  allKeysOff();
    expect(coilsVerifiedOff(), "the stop cleared the deferred strike: true");
    at(400);  expect(chipFor(0x43)->strikes[0] == 1, "the cleared strike never fired");

    at(500);  dispatchNoteOn(60, 100);        // hold deadline +2500
    const int writesBeforeOff = g_nonZeroWrites;
    g_failOffFrom = T0 + 1485; g_failOffTo = T0 + 1495;   // the release's OFF write glitches
    at(1490); dispatchNoteOff(60);
    expect(g_nonZeroWrites == writesBeforeOff, "a release writes no current (no cushion)");
    expect(lastEnergizeMs() == T0 + 500, "a release stamps nothing: lastEnergizeMs() stays at the strike");
    at(1491); expect(chOn(0) && !coilsVerifiedOff(), "the OFF write failed, still owed (s_needOff): false");
    at(1600); expect(!chOn(0) && coilsVerifiedOff(), "its retry landed after the glitch: true");

    at(2600); g_restrikeMs = 300;
    at(3000); dispatchNoteOn(60, 100);        // held; lifted at +3300, re-struck at +3340
    at(3310); expect(!chOn(0) && !coilsVerifiedOff(), "held note in its re-strike lift: false");
    at(3400); dispatchNoteOff(60);
    at(3480); expect(coilsVerifiedOff(), "released: true");
    at(4000); expect(!anyChannelOn(), "all off");
    return hookResult("verified_off_pending", "deferred strike: false until the stop  release writes no current  owed OFF retry: false until it lands  held in lift gap: false");
}

// The bring-up sweep (SAFETY.md rule 3): every strike arms the hold watchdog
// through armOnAt() and every release goes through the verified OFF, so an OFF
// that fails stays flagged and is retried like any other. Two bus faults:
// OFF writes fail across two of board 2's releases in mid-sweep (the retry
// between keys releases both once the bus is back), and across the last two
// releases and the sweep's closing all-offs until 300 ms after it returns
// (the loop's 10 ms retry releases them). The sweep blocks loop(), so no
// safety tick runs inside it; delay() still checks coilsVerifiedOff() on every
// simulated ms. Before 2.0.0 the sweep armed nothing and wrote its OFFs
// unchecked: coilsVerifiedOff() said "all off" under every strike, and the
// last two coils stayed on for good.
static int scenarioSweep() {
    static const uint8_t kCh[12] = {0, 15, 1, 14, 2, 3, 13, 4, 12, 5, 11, 6};   // kKeyToChannel
    const uint32_t step = SWEEP_STRIKE_MS + SWEEP_RELEASE_MS;                      // 230 ms per key
    auto strikeAt  = [&](int k) { return T0 + (uint32_t)k * step; };              // key k = 12 * board + semitone
    auto releaseAt = [&](int k) { return strikeAt(k) + SWEEP_STRIKE_MS; };
    auto chip      = [&](int k) { return chipFor((uint8_t)(0x40 + k / 12)); };
    auto offAt     = [&](int k) { return chip(k)->offAt[kCh[k % 12]]; };
    const int      nKeys    = 7 * 12;
    const uint32_t sweepEnd = strikeAt(nKeys);
    // D3, D#3 (keys 26, 27): their OFFs and the retry after D3 fail; the retry after D#3 lands.
    g_failOffFrom  = releaseAt(26) - 5; g_failOffTo  = releaseAt(27) + 5;
    // A#7, B7 (keys 82, 83): every OFF fails until 300 ms after the sweep has returned.
    g_failOff2From = releaseAt(82) - 5; g_failOff2To = sweepEnd + 300;

    at(0);
    expect(coilsVerifiedOff() && !anyChannelOn(), "all off before the sweep");
    const int writes0 = g_nonZeroWrites;
    testSweepAllBoards();
    expect(g_now == sweepEnd, "the sweep keeps its timing: 84 keys x (150 + 80) ms");
    expect(g_nonZeroWrites - writes0 == nKeys, "one strike per key");
    expect(lastEnergizeMs() == strikeAt(nKeys - 1), "every strike stamps lastEnergizeMs() (armOnAt)");
    expect(chip(82)->ch[kCh[10]] && chip(83)->ch[kCh[11]], "A#7 and B7 still on: their OFFs failed");
    expect(!coilsVerifiedOff(), "false while A#7 and B7 are on");

    bool lateTrue = false;
    for (uint32_t t = sweepEnd + 1; t <= sweepEnd + 1000; t++) {
        advanceTo(t);
        if (t < g_failOff2To && coilsVerifiedOff()) lateTrue = true;
    }
    expect(!lateTrue, "false until the loop's retry lands");
    expect(coilsVerifiedOff() && !anyChannelOn(), "every coil released and verified");
    expect(offAt(26) == strikeAt(28) && offAt(27) == strikeAt(28), "D3, D#3: released by the retry between keys once the bus was back");
    expect(offAt(82) == g_failOff2To && offAt(83) == g_failOff2To, "A#7, B7: released by the loop's retry once the bus was back");

    uint32_t longest = 0;
    int struck = 0, strayStrikes = 0;
    for (int b = 0; b < 7; b++) {
        SimChip *c = chipFor((uint8_t)(0x40 + b));
        for (int ch = 0; ch < 16; ch++) {
            bool wired = false;
            for (int s = 0; s < 12; s++) if (kCh[s] == ch) wired = true;
            if (wired) { struck += c->strikes[ch] == 1 ? 1 : 0; longest = std::max(longest, c->maxOn[ch]); }
            else strayStrikes += c->strikes[ch];
        }
    }
    expect(struck == nKeys && strayStrikes == 0, "every wired channel struck exactly once, unwired ones never");
    expect(longest <= g_maxHoldMs, "no coil past the hold ceiling");

    auto rel = [&](uint32_t t) { return t ? std::to_string(t - T0) : std::string("never"); };
    char s[240];
    snprintf(s, sizeof s, "strikes=%d sweep=%u ms  D3,D#3 OFF failed: off=+%s (retry between keys)  A#7,B7 OFF failed past the end: off=+%s (loop retry)  longest_energized=%u ms",
             struck, sweepEnd - T0, rel(offAt(26)).c_str(), rel(offAt(82)).c_str(), longest);
    return hookResult("sweep", s);
}

// The 24 V rail on the smart plug (SAFETY.md rule 5, docs/SMART_PLUG.md): board 3's chip
// stops answering with a coil believed on. The 5 s check must mark it offline at once,
// the coil still owed a verified OFF, without a begin() on a chip that has no power
// (g_i2cFailCount keeps meaning bus trouble); the 1 s re-probe hammers it and brings it
// back, verified all off, within about a second of it answering. tickChipHealth() runs
// every simulated ms, as on every loop() pass.
static int scenarioHealthReprobe() {
    uint32_t markedAt = 0, backAt = 0, markFails = 0;
    bool owed = true;
    for (uint32_t t = 0; t <= 12000; t++) {
        at(t);
        if (t == 8500)  manualFire(3, 0, 4096);   // C4's coil believed on (hold deadline +10500)
        if (t == 8800)  g_deadAddr = 0x43;        // the rail drops
        if (t == 10001) g_deadAddr = 0;           // back, 1 ms after a re-probe slot
        const uint32_t fails0 = g_i2cFailCount;
        tickChipHealth();
        if (!markedAt && !powerBoards[3].connected) { markedAt = t; markFails = g_i2cFailCount - fails0; }
        if (markedAt && !backAt && powerBoards[3].connected) backAt = t;
        if (markedAt && !backAt && (coilsVerifiedOff() || coilsEnergizedCount() != 1)) owed = false;
    }
    expect(markedAt == 9000, "marked offline by the first 5 s check after the chip went quiet");
    expect(markFails == 0, "marking it offline counted no I2C failure: no begin() on a chip without power");
    expect(owed, "while offline its coil stays believed on, owed a verified OFF");
    expect(g_deadAllOffs == 1, "the 1 s re-probe tried its verified all-off while it was gone");
    expect(backAt && backAt - 10001 <= 1100, "online within 1.1 s of the chip answering again");
    expect(coilsVerifiedOff() && coilsEnergizedCount() == 0 && !anyChannelOn(), "back with its channel model clear");
    char s[200];
    snprintf(s, sizeof s, "chip quiet +8800, coil on: offline +%u (i2cfails +%u)  answering +10001: online +%u (%u ms)  all-offs NACKed=%d",
             markedAt, markFails, backAt, backAt ? backAt - 10001 : 0, g_deadAllOffs);
    return hookResult("health_reprobe", s);
}

// Distinct loudness steps (2.1.5): with Full Power off and velsteps N, a
// NoteOn snaps to one of N fixed PWMs. Note 60 = board 0x43 ch 0. Each probe
// strikes, reads the written PWM, then releases, 500 ms apart (no gap, no burst).
static uint16_t probe(uint32_t &t, uint8_t vel) {
    at(t); dispatchNoteOn(60, vel);
    at(t + 1); uint16_t v = chipFor(0x43)->ch[0];
    at(t + 100); dispatchNoteOff(60);
    t += 500;
    return v;
}
static int scenarioSteps() {
    g_fullPowerMode = false; g_velSteps = 5; g_velCurve = 1.0f;
    g_minStrikePWM = 1000; g_maxStrikePWM = 3000; g_minStrikePWMBlack = 0;
    g_humanizeVel = 20;                  // must be ignored in step mode
    g_burstBoostPct = 0; g_masterVolume = 100; g_velocityMult = 1.0f;
    uint32_t t = 0;
    // Uncalibrated: N steps spread over min..max (curve 1.0 -> even).
    const uint8_t  vels[5] = {1, 30, 64, 100, 127};
    const uint16_t want[5] = {1000, 1500, 2000, 2500, 3000};
    for (int i = 0; i < 5; i++) {
        uint16_t v = probe(t, vels[i]);
        if (v != want[i]) { char m[80]; snprintf(m, sizeof m, "uncalibrated vel %u -> %u, want %u", vels[i], v, want[i]); expect(false, m); }
    }
    bool same = true;
    for (int i = 0; i < 10; i++) same &= probe(t, 64) == 2000;
    expect(same, "no random scatter: vel 64 strikes 2000 ten times out of ten (humanvel 20 ignored)");
    g_keyForceMult[60] = 1.5f;
    expect(probe(t, 1) == 1500, "an uncalibrated key keeps its per-key force (1000 x 1.5)");
    // Calibrated row: 3 measured PWMs; 5 bands map onto them, per-key force not applied.
    g_stepTable[60].n = 3; g_stepTable[60].pwm[0] = 1200; g_stepTable[60].pwm[1] = 1700; g_stepTable[60].pwm[2] = 2600;
    const uint16_t wantCal[5] = {1200, 1700, 1700, 2600, 2600};
    for (int i = 0; i < 5; i++) {
        uint16_t v = probe(t, vels[i]);
        if (v != wantCal[i]) { char m[80]; snprintf(m, sizeof m, "calibrated vel %u -> %u, want %u", vels[i], v, wantCal[i]); expect(false, m); }
    }
    g_masterVolume = 50;
    expect(probe(t, 127) == 1700, "volume 50 moves vel 127 down a band, onto a calibrated step");
    expect(probe(t, 1) == 1200, "volume never goes below the lowest step");
    g_masterVolume = 100;
    // A flurry: under half the burst gap since the last strike lifts a note one step, never more.
    g_burstBoostPct = 60; g_burstGapMs = 110;
    at(t); dispatchNoteOn(62, 100);
    at(t + 20); dispatchNoteOn(60, 1);
    at(t + 21); uint16_t b = chipFor(0x43)->ch[0];
    at(t + 120); dispatchNoteOff(60); dispatchNoteOff(62);
    t += 500;
    expect(b == 1700, "a soft note in a flurry goes up exactly one step (1200 -> 1700)");
    expect(probe(t, 1) == 1200, "the same soft note alone stays on the lowest step");
    // An overshoot clamps to the top; velsteps 0 is the smooth curve again.
    g_stepTable[60].n = 0; g_keyForceMult[60] = 4.0f;
    expect(probe(t, 127) == 4096, "a per-key force overshoot clamps to the top (4095, which the driver sends as FULL_ON)");
    g_keyForceMult[60] = 1.0f; g_velSteps = 0; g_humanizeVel = 0;
    expect(probe(t, 64) == 1000 + (uint16_t)(2000.0f * 63.0f / 126.0f + 0.5f), "velsteps 0: the smooth curve as before");
    at(t + 1000);
    expect(!anyChannelOn() && coilsVerifiedOff(), "all off, verified");
    return hookResult("steps", "5 bands over min..max  no scatter  calibrated row 3 steps, no per-key force  volume lowers the band  flurry +1 step  overshoot clamps to the top  velsteps 0 smooth");
}

// The app's calibration strike (2.1.5): raw PWM for 100 ms, then the verified
// OFF; refused over a busy key, with no board, or while the update inhibit holds.
static int scenarioCalstrike() {
    at(0);
    expect(calStrike(60, 2400, 100), "a calibration strike on an idle key");
    at(1);  expect(chipFor(0x43)->ch[0] == 2400, "struck at the raw PWM asked");
    at(50); expect(!calStrike(60, 1000, 100), "refused while that key is still struck");
    at(99); expect(chOn(0) && !coilsVerifiedOff(), "on for its 100 ms; not verified off meanwhile");
    at(115); expect(!chOn(0) && offAtRel(0) >= 100 && offAtRel(0) <= 110, "released by the verified OFF at +100..110");
    at(116); expect(coilsVerifiedOff(), "verified off once released");
    at(200); dispatchNoteOn(60, 100);
    at(210); expect(!calStrike(60, 2400, 100), "refused over a key a song is holding");
    at(220); dispatchNoteOff(60);           // inside min-strike: release deferred
    at(221); expect(!calStrike(60, 2400, 100), "refused while that key's release is pending (never cancels it)");
    at(600); expect(calStrike(60, 4096, 100), "a full-power calibration strike");
    at(601); expect(chipFor(0x43)->ch[0] == 4096, "4096 = FULL_ON");
    at(800); expect(!chOn(0), "released");
    expect(!calStrike(10, 2400, 100), "no board for note 10: refused");
    g_failOffFrom = T0 + 995; g_failOffTo = T0 + 1015;   // its OFF write glitches
    at(900); expect(calStrike(60, 3000, 100), "strike whose OFF will glitch");
    at(1005); expect(chOn(0) && !coilsVerifiedOff(), "OFF failed: still owed, not verified off");
    at(1100); expect(!chOn(0) && coilsVerifiedOff(), "the OFF retry landed");
    set_energize_inhibit(true);
    at(1200); expect(!calStrike(60, 2400, 100), "refused during a firmware update");
    expect(!anyChannelOn() && coilsVerifiedOff(), "all off, verified");
    return hookResult("calstrike", "raw PWM for 100 ms then verified OFF  busy/held/pending/no-board/inhibited refused  FULL_ON ok  glitched OFF retried");
}

// Board address override (2.1.6): the new piano's C6 board (board 5, MIDI
// 84-95) answers at 0x4D. Moved only while every coil is verified off; the
// notes follow it; clashing and reserved addresses are refused.
static int scenarioBoardAddr() {
    const char *why = nullptr;
    at(0);   dispatchNoteOn(84, 100);
    at(10);  expect(!board_set_address(5, 0x4D, &why), "refused while a coil is on");
    at(200); dispatchNoteOff(84);
    at(400); expect(coilsVerifiedOff(), "idle");
    expect(board_set_address(5, 0x4D, &why), "board 5 moves to 0x4D when idle");
    expect(powerBoards[5].chip.address() == 0x4D && powerBoards[5].connected, "board 5 answers at 0x4D");
    expect(g_boardAddr[5] == 0x4D, "the override is kept for saving");
    const int strikes45 = chipFor(0x45) ? chipFor(0x45)->strikes[0] : 0;
    at(500); dispatchNoteOn(84, 100);
    at(501); expect(chipFor(0x4D) && chipFor(0x4D)->ch[0] != 0, "C6 now strikes the chip at 0x4D");
    expect((chipFor(0x45) ? chipFor(0x45)->strikes[0] : 0) == strikes45, "nothing goes to 0x45 any more");
    at(700); dispatchNoteOff(84);
    at(900);
    const uint8_t bad[] = {0x44, 0x46, 0x47, 0x70, 0x71, 0x72, 0x74, 0x78, 0x7F, 0x3F, 0x00};
    for (uint8_t a : bad) {
        why = nullptr;
        if (board_set_address(5, a, &why)) { char m[64]; snprintf(m, sizeof m, "0x%02X should be refused", a); expect(false, m); }
        else if (!why) { char m[64]; snprintf(m, sizeof m, "0x%02X refused without a reason", a); expect(false, m); }
    }
    expect(powerBoards[5].chip.address() == 0x4D, "a refused move leaves the board where it was");
    expect(board_set_address(5, 0x45, &why) && g_boardAddr[5] == 0, "back to its default 0x45 (override cleared)");
    set_energize_inhibit(true);
    expect(!board_set_address(5, 0x4D, &why), "refused during a firmware update");
    expect(!anyChannelOn() && coilsVerifiedOff(), "all off, verified");
    return hookResult("boardaddr", "moved only when idle  notes follow to 0x4D  clashes + reserved refused with a reason  default clears  refused during update");
}

// ---- 2.1.7: playing like a pianist ------------------------------------------
// The 2.1.6 step strike, written out again here, for a note with no flurry: the
// proof that velsmooth 0 is unchanged.
static uint16_t ref216(uint8_t note, uint8_t vel) {
    const uint8_t N = g_velSteps;
    float v = (float)vel * g_velocityMult;
    if (g_masterVolume < 100) v = v * (float)g_masterVolume / 100.0f;
    if (v > 127.0f) v = 127.0f;
    if (v < 1.0f) v = 1.0f;
    int band = (int)((v - 1.0f) * (float)N / 127.0f);
    if (band < 0) band = 0;
    if (band > N - 1) band = N - 1;
    uint32_t pwm;
    const StepRow &r = g_stepTable[note];
    if (r.n >= 2) {
        const uint32_t i = ((uint32_t)band * 2u * (r.n - 1u) + (N - 1u)) / (2u * (N - 1u));
        pwm = r.pwm[i < r.n ? i : r.n - 1u];
    } else {
        uint16_t lo = g_minStrikePWM;
        if (g_minStrikePWMBlack > 0 && note_is_black(note)) lo = g_minStrikePWMBlack;
        uint16_t hi = g_maxStrikePWM; if (hi < lo) hi = lo;
        float t = (float)band / (float)(N - 1);
        if (g_velCurve != 1.0f) t = powf(t, g_velCurve);
        pwm = lo + (uint32_t)((float)(hi - lo) * t + 0.5f);
        if (pwm > hi) pwm = hi;
        uint32_t scaled = (uint32_t)((float)pwm * g_keyForceMult[note] + 0.5f);
        pwm = scaled > 4095 ? 4095 : scaled;
    }
    return pwm >= 4095 ? 4096 : (uint16_t)pwm;
}
// Strike, read, release: 200 ms apart (no gap, no flurry with burstboost 0).
static uint16_t probeKey(uint32_t &t, uint8_t note, uint8_t vel) {
    const int ch = (note == 61) ? 15 : (note == 62) ? 1 : 0;   // 60 -> ch 0, 61 (C#4) -> ch 15, 62 (D4) -> ch 1
    at(t); dispatchNoteOn(note, vel);
    at(t + 1); uint16_t v = chipFor(0x43)->ch[ch];
    at(t + 100); dispatchNoteOff(note);
    t += 200;
    return v;
}
static void setupSteps(uint8_t N) {
    g_fullPowerMode = false; g_velSteps = N; g_velCurve = 1.0f;
    g_minStrikePWM = 1000; g_maxStrikePWM = 3000; g_minStrikePWMBlack = 0;
    g_humanizeVel = 0; g_humanizeMs = 0; g_burstBoostPct = 0; g_masterVolume = 100; g_velocityMult = 1.0f;
}

// velsmooth: endpoints, monotonic, per-key force, uncalibrated key, flurry, and
// velsmooth 0 equal to the 2.1.6 strike for every velocity in four set-ups.
static int scenarioSmooth() {
    setupSteps(5);
    uint32_t t = 0;
    int diffs = 0;
    auto same216 = [&](uint8_t note) {
        for (int v = 1; v <= 127; v++) if (probeKey(t, note, (uint8_t)v) != ref216(note, (uint8_t)v)) diffs++;
    };
    g_velCurve = 1.6f;                     same216(60);   // no row, the stock curve
    g_keyForceMult[60] = 1.2f;             same216(60);   // per-key force
    g_keyForceMult[60] = 1.0f;
    g_masterVolume = 60; g_velocityMult = 1.3f; g_minStrikePWMBlack = 1400;
    same216(61);                                          // a black key, volume, velmult
    g_masterVolume = 100; g_velocityMult = 1.0f; g_minStrikePWMBlack = 0;
    g_stepTable[60].n = 3; g_stepTable[60].pwm[0] = 1200; g_stepTable[60].pwm[1] = 1700; g_stepTable[60].pwm[2] = 2600;
    same216(60);                                          // a calibrated row
    expect(diffs == 0, "velsmooth 0: every velocity strikes exactly as 2.1.6 (4 set-ups x 127)");

    g_velSmooth = true; g_velCurve = 1.0f;
    expect(probeKey(t, 60, 1) == 1200,   "smooth, calibrated: velocity 1 = the row's first point");
    expect(probeKey(t, 60, 127) == 2600, "smooth, calibrated: velocity 127 = the row's last point");
    expect(probeKey(t, 60, 64) == 1700,  "smooth, calibrated: velocity 64 = the middle point (x = 1.0)");
    expect(probeKey(t, 60, 32) == (uint16_t)(1200 + 500 * (31.0f / 126.0f * 2.0f) + 0.5f), "smooth, calibrated: between two points on the line");
    uint16_t prev = 0; bool mono = true; int distinct = 0;
    for (int v = 1; v <= 127; v++) {
        const uint16_t p = probeKey(t, 60, (uint8_t)v);
        if (p < prev) mono = false;
        if (p != prev) distinct++;
        prev = p;
    }
    expect(mono, "smooth, calibrated: monotonic over 1..127");
    expect(distinct > 50, "smooth, calibrated: no longer three steps");
    g_keyForceMult[60] = 1.5f;
    expect(probeKey(t, 60, 64) == 1700, "smooth, calibrated: per-key force not applied");
    g_keyForceMult[60] = 1.0f;
    g_humanizeVel = 20;
    bool sameEach = true;
    for (int i = 0; i < 5; i++) sameEach &= probeKey(t, 60, 90) == probeKey(t, 60, 90);
    expect(sameEach, "smooth: humanvel still ignored");
    g_humanizeVel = 0;
    // A flurry adds one step's worth: (n - 1) / (N - 1) = 0.5 along a 3-point row.
    g_burstBoostPct = 60; g_burstGapMs = 110;
    at(t); dispatchNoteOn(62, 100);
    at(t + 20); dispatchNoteOn(60, 1);
    at(t + 21); const uint16_t fl = chipFor(0x43)->ch[0];
    at(t + 120); dispatchNoteOff(60); dispatchNoteOff(62);
    t += 300;
    expect(fl == 1450, "smooth, calibrated: a flurry lifts velocity 1 by half a point (1200 -> 1450)");
    g_burstBoostPct = 0;
    // No row: the smooth curve over min..max with velcurve, then per-key force.
    g_stepTable[60].n = 0;
    expect(probeKey(t, 60, 1) == 1000 && probeKey(t, 60, 127) == 3000 && probeKey(t, 60, 64) == 2000,
           "smooth, no row: 1000 / 2000 / 3000 at velocity 1 / 64 / 127 (curve 1.0)");
    g_velCurve = 2.0f;
    expect(probeKey(t, 60, 64) == 1500, "smooth, no row: velcurve 2.0 bends velocity 64 to a quarter");
    g_velCurve = 1.0f; g_keyForceMult[60] = 1.5f;
    expect(probeKey(t, 60, 1) == 1500, "smooth, no row: per-key force applied (1000 x 1.5)");
    g_keyForceMult[60] = 1.0f;
    // Back to 0: the 2.1.6 strike again.
    g_velSmooth = false;
    g_stepTable[60].n = 3;
    diffs = 0; same216(60);
    expect(diffs == 0, "velsmooth back to 0: 2.1.6 again");
    at(t + 500);
    expect(!anyChannelOn() && coilsVerifiedOff(), "all off, verified");
    return hookResult("smooth", "velsmooth 0 = 2.1.6 (508 strikes)  row endpoints 1200/2600  monotonic  no per-key force on a row  flurry +0.5 point  no-row curve + per-key force");
}

// The strike-delay line (src/strike_comp.cpp). Note 60 = board 3 ch 0, 62 = ch 1.
static uint32_t onAtRel(int ch) { return chipFor(0x43)->onSince[ch] - T0; }
static int scenarioComp() {
    setupSteps(4);
    g_isoGapMs = DEFAULT_ISO_GAP_MS; g_minStrikeMs = DEFAULT_MIN_STRIKE_MS;
    const uint16_t row[4] = {1000, 1500, 2000, 2500};
    const uint8_t d60[4] = {62, 48, 39, 31}, d62[4] = {60, 45, 35, 30};
    for (int i = 0; i < 4; i++) {
        g_stepTable[60].pwm[i] = row[i]; g_stepTable[62].pwm[i] = row[i];
        g_stepDelay[60].ms[i] = d60[i]; g_stepDelay[62].ms[i] = d62[i];
    }
    g_stepTable[60].n = g_stepTable[62].n = 4; g_stepTableGen++;
    g_stepDelay[60].n = g_stepDelay[62].n = 4; g_stepDelayGen++;
    auto sub = [](bool on, uint8_t note, uint8_t vel) { comp_submit(on, note, vel, g_now); };
    g_strikeComp = true;
    expect(comp_in_force() && comp_lag_in_force() == 62, "in force, L = 62 (the largest delay)");
    expect(comp_defer_ms(60, 1) == 0 && comp_defer_ms(62, 127) == 32 && comp_defer_ms(64, 100) == 31,
           "defer = L - D: soft C4 0, loud D4 32, a key with no delays L/2 = 31");

    // (a) A soft and a loud note sent together: struck D apart, released the same amount later.
    at(0);   sub(true, 60, 1); sub(true, 62, 127);
    at(100); const uint32_t on60 = onAtRel(0), on62 = onAtRel(1);
    at(300); sub(false, 60, 0); sub(false, 62, 0);
    at(500);
    const uint32_t len60 = offAtRel(0) - on60, len62 = offAtRel(1) - on62;
    expect(on60 == 0 && on62 - on60 == 32, "soft and loud sent together strike D apart (62 - 30 = 32 ms); the soft one at once");
    expect(len60 == 300 && len62 == 300, "both released the same lag later: lengths kept (300 ms)");

    // (b) Same-key fast repeats, both orders: the off always reaches the dispatcher before the next on.
    int s0 = chipFor(0x43)->strikes[0];
    at(1000); sub(true, 60, 127);       // defer 31
    at(1020); sub(false, 60, 0);        // defer 31 -> due 1051
    at(1040); sub(true, 60, 1);         // defer 0 -> due 1040, held behind 1051
    at(1060); sub(false, 60, 0);
    at(1600);
    expect(chipFor(0x43)->strikes[0] - s0 == 2 && !chOn(0), "loud-then-soft fast repeat: two strikes, off before on");
    s0 = chipFor(0x43)->strikes[0];
    at(2000); sub(true, 60, 1);
    at(2020); sub(false, 60, 0);
    at(2040); sub(true, 60, 127);
    at(2060); sub(false, 60, 0);
    at(2600);
    expect(chipFor(0x43)->strikes[0] - s0 == 2 && !chOn(0), "soft-then-loud fast repeat: two strikes, off before on");

    // (c) Straight pass-through: strikecomp 0, no rows, strikebypass 1.
    g_strikeComp = false;
    at(3000); sub(true, 62, 127);
    expect(chOn(1) && comp_waiting() == 0 && comp_lag_in_force() == 0, "strikecomp 0: dispatched at once");
    at(3200); sub(false, 62, 0);
    g_strikeComp = true;
    StepDelayRow keep60 = g_stepDelay[60], keep62 = g_stepDelay[62];
    step_delay_clear_all();
    at(3400); sub(true, 62, 127);
    expect(chOn(1) && comp_waiting() == 0 && !comp_in_force(), "no delay rows (L = 0): dispatched at once");
    at(3600); sub(false, 62, 0);
    g_stepDelay[60] = keep60; g_stepDelay[62] = keep62; g_stepDelayGen++;
    g_strikeBypass = true;
    at(3800); sub(true, 62, 127);
    expect(chOn(1) && comp_waiting() == 0 && comp_lag_in_force() == 0, "strikebypass 1 (rows, strikecomp 1): dispatched at once, !strikelag 0");
    at(3900); sub(false, 62, 0);
    g_strikeBypass = false;
    at(4100); sub(true, 62, 127);
    expect(!chOn(1) && comp_waiting() == 1 && comp_lag_in_force() == 62, "strikebypass back to 0: the next note waits again");
    at(4133); expect(chOn(1) && onAtRel(1) == 4132, "... and strikes 32 ms later");
    at(4300); sub(false, 62, 0);

    // (d) A full pool dispatches at once (a NoteOn, and a NoteOff with that key's own events first).
    at(5000);
    for (int k = 24; k <= 107; k++) { if (k == 60) continue; sub(true, (uint8_t)k, 127); sub(false, (uint8_t)k, 0); }
    for (int k = 24; k <= 36; k++) { sub(true, (uint8_t)k, 127); sub(false, (uint8_t)k, 0); }
    expect(comp_waiting() == COMP_POOL_SIZE, "192 events waiting: the pool is full");
    sub(true, 60, 127);
    expect(chOn(0) && comp_waiting() == COMP_POOL_SIZE, "full: a NoteOn goes at once");
    const int s40 = chipFor(0x41)->strikes[2];          // key 40 = E2: board 1, ch 2
    sub(false, 40, 0);
    expect(comp_waiting() == COMP_POOL_SIZE - 2 && chipFor(0x41)->strikes[2] - s40 == 1,
           "full: a NoteOff goes at once, after its key's own waiting on and off");
    at(5300); sub(false, 60, 0);
    at(6000);
    expect(comp_waiting() == 0 && !anyChannelOn() && coilsVerifiedOff(), "the pool drained, every coil off, verified");

    // (e) A stop: flush, then allKeysOff, with a struck note's off and another note's on waiting.
    const int s62 = chipFor(0x43)->strikes[1];
    at(7000); sub(true, 60, 127);       // strikes at +31
    at(7035); sub(false, 60, 0); sub(true, 62, 127);
    at(7040);
    expect(chOn(0) && comp_waiting() == 2, "a struck note's release and a strike waiting");
    comp_flush(); allKeysOff();
    expect(comp_waiting() == 0 && !anyChannelOn() && coilsVerifiedOff(), "flush + allKeysOff: every coil verified off");
    at(7600);
    expect(!anyChannelOn() && chipFor(0x43)->strikes[1] == s62, "nothing struck after the stop");

    // (f) strikecomp off mid-flight: what waits goes at once, in due order; new notes pass straight through.
    const int s1 = chipFor(0x43)->strikes[1];
    at(8000); sub(true, 62, 127);       // due 8032
    at(8010); sub(false, 62, 0);        // due 8042
    at(8015); g_strikeComp = false;
    at(8016);
    expect(comp_waiting() == 0 && chOn(1), "turned off: both dispatched on the next pass, on before off");
    at(8300);
    expect(!chOn(1) && chipFor(0x43)->strikes[1] - s1 == 1, "struck once and released");
    sub(true, 60, 127);
    expect(chOn(0) && comp_waiting() == 0, "then straight through");
    at(8500); sub(false, 60, 0);

    // velsmooth: D between two measured delays.
    g_strikeComp = true;
    expect(comp_defer_ms(60, 64) == 14, "snapped: velocity 64 -> step 1, D 48, defer 14");
    g_velSmooth = true;
    expect(comp_defer_ms(60, 64) == 18, "velsmooth: x = 1.5, D = 43.5 -> 44, defer 18");
    g_velSmooth = false;
    at(9000);
    expect(!anyChannelOn() && coilsVerifiedOff() && comp_waiting() == 0, "all off, verified, nothing waiting");
    char s[220];
    snprintf(s, sizeof s, "L=62  together: soft +%u loud +%u (%u apart), lengths %u/%u  repeats keep off-before-on  pass-through x3  full pool at once  flush+allKeysOff verified  off mid-flight",
             on60, on62, on62 - on60, len60, len62);
    return hookResult("comp", s);
}

// holdpwm / holdafter: one rewrite down to holdpwm, holdafter ms after the strike.
static int scenarioHoldDrop() {
    setupSteps(5);
    g_minStrikeMs = 40; g_isoGapMs = 0;                     // releases at once, for the "after release" case
    g_holdPwm = 800; g_holdAfterMs = 80;
    auto ch0 = []() { return chipFor(0x43)->ch[0]; };
    int w;
    // (a) The drop.
    at(0); w = g_nonZeroWrites; dispatchNoteOn(60, 127);
    at(79);  expect(ch0() == 3000, "struck at 3000");
    at(80);  expect(ch0() == 800, "+80: rewritten to holdpwm");
    at(400); expect(ch0() == 800 && g_nonZeroWrites - w == 2, "once: two writes in all");
    at(500); dispatchNoteOff(60);
    at(510); expect(!chOn(0), "released");
    // (b) After release: none.
    at(1000); w = g_nonZeroWrites; dispatchNoteOn(60, 127);
    at(1050); dispatchNoteOff(60);
    at(1200); expect(!chOn(0) && g_nonZeroWrites - w == 1, "released at +50: no drop");
    // (c) Full Power: none.
    g_fullPowerMode = true;
    at(2000); w = g_nonZeroWrites; dispatchNoteOn(60, 127);
    at(2100); expect(ch0() == 4096 && g_nonZeroWrites - w == 1, "Full Power: no drop");
    at(2200); dispatchNoteOff(60);
    g_fullPowerMode = false;
    // (d) A strike at or below holdpwm: none.
    g_holdPwm = 1000;
    at(3000); w = g_nonZeroWrites; dispatchNoteOn(60, 1);
    at(3100); expect(ch0() == 1000 && g_nonZeroWrites - w == 1, "strike at holdpwm: no drop");
    at(3200); dispatchNoteOff(60);
    g_holdPwm = 800;
    // (e) Inhibited: none.
    at(4000); w = g_nonZeroWrites; dispatchNoteOn(60, 127);
    at(4040); set_energize_inhibit(true);
    at(4100); expect(ch0() == 3000 && g_nonZeroWrites - w == 1, "energize inhibited: no drop");
    at(4150); dispatchNoteOff(60);
    at(4160); expect(!chOn(0), "released while inhibited");
    set_energize_inhibit(false);
    // (f) A failed write: retried, three tries at most.
    g_failOnFrom = T0 + 5075; g_failOnTo = T0 + 5200;
    at(5000); w = g_nonZeroWrites; dispatchNoteOn(60, 127);
    at(5300); expect(ch0() == 3000 && g_nonZeroWrites - w == 4, "every try fails: three tries, then it stays at 3000");
    at(5400); dispatchNoteOff(60);
    g_failOnFrom = T0 + 6075; g_failOnTo = T0 + 6085;
    at(6000); w = g_nonZeroWrites; dispatchNoteOn(60, 127);
    at(6095); expect(ch0() == 800 && g_nonZeroWrites - w == 3, "the first try fails, the second lands at +90");
    at(6200); dispatchNoteOff(60);
    // (g) The watchdog still cuts at the ceiling from the original anchor (a re-strike in between).
    at(7000); dispatchNoteOn(60, 127);
    at(7100); expect(ch0() == 800, "held: dropped");
    at(8000); dispatchNoteOn(60, 127);   // NoteOn again, no NoteOff: re-written at 3000, a new drop
    at(8100); expect(ch0() == 800, "the re-strike got its own drop");
    at(9100); expect(!chOn(0) && offAtRel(0) == 9000, "cut at +2000 from the FIRST strike (hold ceiling)");
    at(9500); dispatchNoteOff(60);
    // (h) A fast repeat gets a fresh drop.
    at(10000); dispatchNoteOn(60, 127);
    at(10100); dispatchNoteOff(60);
    at(10140); w = g_nonZeroWrites; dispatchNoteOn(60, 127);
    at(10219); expect(ch0() == 3000, "repeat struck at 3000");
    at(10220); expect(ch0() == 800 && g_nonZeroWrites - w == 2, "the repeat's own drop at +80");
    at(10300); dispatchNoteOff(60);
    at(11000);
    expect(!anyChannelOn() && coilsVerifiedOff(), "all off, verified");
    const SimChip *c = chipFor(0x43);
    expect(c->maxOn[0] <= g_maxHoldMs, "no coil past the hold ceiling");
    return hookResult("holddrop", "one rewrite to 800 at +80  none: release / Full Power / at holdpwm / inhibited  3 tries max  watchdog at +2000 from first strike  fresh drop on repeat");
}

// ---- 2.1.8: the hybrid -------------------------------------------------------
// strikewin: PWM only for the strike, then FULL_ON once, W ms after it.
static int scenarioStrikeWin() {
    setupSteps(5);                                          // vel 64 -> 2000, vel 127 -> 3000
    g_minStrikeMs = 40; g_isoGapMs = 0;
    auto ch0 = []() { return chipFor(0x43)->ch[0]; };
    int w;
    // strikewin 0: as 2.1.7, no rewrite of any kind.
    at(0); w = g_nonZeroWrites; dispatchNoteOn(60, 64);
    at(400); expect(ch0() == 2000 && g_nonZeroWrites - w == 1, "strikewin 0: no rewrite (2.1.7)");
    at(450); dispatchNoteOff(60);
    g_strikeWinMs = 100;
    // (a) The window.
    at(1000); w = g_nonZeroWrites; dispatchNoteOn(60, 64);
    at(1099); expect(ch0() == 2000, "struck on PWM 2000");
    at(1100); expect(ch0() == 4096, "+100: rewritten to FULL_ON");
    at(1400); expect(ch0() == 4096 && g_nonZeroWrites - w == 2, "once: two writes in all");
    at(1450); dispatchNoteOff(60);
    at(1460); expect(!chOn(0), "released");
    // (b) A strike already at full: none.
    g_maxStrikePWM = 4095;
    at(2000); w = g_nonZeroWrites; dispatchNoteOn(60, 127);
    at(2300); expect(ch0() == 4096 && g_nonZeroWrites - w == 1, "a strike at full: no rewrite");
    at(2350); dispatchNoteOff(60);
    g_maxStrikePWM = 3000;
    // (c) After a release: none.
    at(3000); w = g_nonZeroWrites; dispatchNoteOn(60, 64);
    at(3050); dispatchNoteOff(60);
    at(3300); expect(!chOn(0) && g_nonZeroWrites - w == 1, "released at +50: no rewrite");
    // (d) Full Power: none.
    g_fullPowerMode = true;
    at(4000); w = g_nonZeroWrites; dispatchNoteOn(60, 64);
    at(4300); expect(ch0() == 4096 && g_nonZeroWrites - w == 1, "Full Power: no rewrite");
    at(4350); dispatchNoteOff(60);
    g_fullPowerMode = false;
    // (e) Inhibited: none.
    at(5000); w = g_nonZeroWrites; dispatchNoteOn(60, 64);
    at(5050); set_energize_inhibit(true);
    at(5300); expect(ch0() == 2000 && g_nonZeroWrites - w == 1, "energize inhibited: no rewrite");
    at(5350); dispatchNoteOff(60);
    at(5360); expect(!chOn(0), "released while inhibited");
    set_energize_inhibit(false);
    // (f) Three tries at most.
    g_failOnFrom = T0 + 6095; g_failOnTo = T0 + 6200;
    at(6000); w = g_nonZeroWrites; dispatchNoteOn(60, 64);
    at(6300); expect(ch0() == 2000 && g_nonZeroWrites - w == 4, "every try fails: three tries, then it stays on PWM");
    at(6350); dispatchNoteOff(60);
    // (g) holdpwm ignored while the window is on.
    g_holdPwm = 800; g_holdAfterMs = 50;
    at(7000); w = g_nonZeroWrites; dispatchNoteOn(60, 64);
    at(7060); expect(ch0() == 2000, "no hold drop at +50");
    at(7100); expect(ch0() == 4096, "the window at +100 instead");
    at(7300); expect(g_nonZeroWrites - w == 2, "two writes in all");
    at(7350); dispatchNoteOff(60);
    g_holdPwm = 0; g_holdAfterMs = 80;
    // (h) The watchdog still cuts at the ceiling from the first strike.
    at(8000); dispatchNoteOn(60, 64);
    at(8100); expect(ch0() == 4096, "held: at full after the window");
    at(9000); dispatchNoteOn(60, 64);               // NoteOn again, no NoteOff: PWM again, a new window
    at(9050); expect(ch0() == 2000, "re-struck on PWM");
    at(9100); expect(ch0() == 4096, "its own window");
    at(10100); expect(!chOn(0) && offAtRel(0) == 10000, "cut at +2000 from the FIRST strike (hold ceiling)");
    at(10500); dispatchNoteOff(60);
    // (i) A fast repeat gets a fresh window.
    at(11000); dispatchNoteOn(60, 64);
    at(11200); dispatchNoteOff(60);
    at(11240); w = g_nonZeroWrites; dispatchNoteOn(60, 64);
    at(11339); expect(ch0() == 2000, "repeat struck on PWM");
    at(11340); expect(ch0() == 4096 && g_nonZeroWrites - w == 2, "the repeat's own window at +100");
    at(11400); dispatchNoteOff(60);
    at(12000);
    expect(!anyChannelOn() && coilsVerifiedOff(), "all off, verified");
    expect(chipFor(0x43)->maxOn[0] <= g_maxHoldMs, "no coil past the hold ceiling");
    return hookResult("strikewin", "strikewin 0 = 2.1.7  FULL_ON at +100  none: at full / release / Full Power / inhibited  3 tries max  holdpwm ignored  watchdog at +2000 from first strike  fresh window on repeat");
}

// topfull: the top step strikes at 4095 (FULL_ON); everything below unchanged.
static int scenarioTopFull() {
    setupSteps(4);
    const uint16_t row[4] = {1000, 1500, 2000, 2500};
    for (int i = 0; i < 4; i++) g_stepTable[60].pwm[i] = row[i];
    g_stepTable[60].n = 4; g_stepTableGen++;
    uint32_t t = 0;
    int diffs = 0;
    for (int v = 1; v <= 127; v++) if (probeKey(t, 60, (uint8_t)v) != ref216(60, (uint8_t)v)) diffs++;
    expect(diffs == 0, "topfull 0: every velocity as 2.1.7 (a row)");
    g_topFull = true;
    int top = 0, below = 0, wrong = 0;
    for (int v = 1; v <= 127; v++) {
        const uint16_t p = probeKey(t, 60, (uint8_t)v), r = ref216(60, (uint8_t)v);
        if (r == 2500) { top++; if (p != 4096) wrong++; }
        else           { below++; if (p != r) wrong++; }
    }
    expect(wrong == 0 && top > 0 && below > 0, "snapped, a row: the top step at 4095 (FULL_ON), every other step unchanged");
    expect(probeKey(t, 62, 127) == 4096 && probeKey(t, 62, 90) == ref216(62, 90), "snapped, no row: the top band at full, below unchanged");
    // After the flurry lift: band 2 lifted to the top step strikes full.
    g_burstBoostPct = 60; g_burstGapMs = 110;
    at(t); dispatchNoteOn(62, 100);
    at(t + 20); dispatchNoteOn(60, 90);
    at(t + 21); const uint16_t fl = chipFor(0x43)->ch[0];
    at(t + 120); dispatchNoteOff(60); dispatchNoteOff(62);
    t += 300;
    g_burstBoostPct = 0;
    expect(fl == 4096, "a flurry lifts velocity 90 onto the top step: full");
    // Smooth: within half a step of the top (x > 2.5, velocity 107 and up).
    g_velSmooth = true;
    expect(probeKey(t, 60, 107) == 4096 && probeKey(t, 60, 127) == 4096, "smooth, a row: velocity 107..127 at full");
    expect(probeKey(t, 60, 106) == 2250, "smooth, a row: velocity 106 (x = 2.5) on the line, 2250");
    g_topFull = false;
    int smoothDiffs = 0;
    for (int v = 1; v <= 106; v++) { g_topFull = false; uint16_t a = probeKey(t, 60, (uint8_t)v); g_topFull = true; if (probeKey(t, 60, (uint8_t)v) != a) smoothDiffs++; }
    expect(smoothDiffs == 0, "smooth, a row: below the top unchanged");
    expect(probeKey(t, 62, 107) == 4096 && probeKey(t, 62, 64) == 2000, "smooth, no row: the top at full, velocity 64 on the curve");
    g_velSmooth = false; g_topFull = false;
    at(t + 500);
    expect(!anyChannelOn() && coilsVerifiedOff(), "all off, verified");
    return hookResult("topfull", "off = 2.1.7 (127 velocities)  snapped top step / no-row top band at FULL_ON  flurry lift onto the top  smooth x > last - 0.5  below unchanged");
}

// i2cguard: checked writes and the scrub.
static int scenarioGuard() {
    setupSteps(5);
    g_minStrikeMs = 40; g_isoGapMs = 0;
    SimChip *c3 = chipFor(0x43);
    // (1) Guard off: exactly 2.1.7's writes and no reads. Guard on, no faults: one read per write.
    int w0 = g_writes, r0 = g_reads;
    for (int k = 0; k < 10; k++) { at(k * 300); dispatchNoteOn((uint8_t)(48 + k), 64); at(k * 300 + 200); dispatchNoteOff((uint8_t)(48 + k)); }
    at(3200);
    const int offWrites = g_writes - w0, offReads = g_reads - r0;
    expect(offWrites == 20 && offReads == 0, "guard off: 20 writes for 10 notes (a strike and an OFF each), no reads");
    g_i2cGuard = true;
    w0 = g_writes; r0 = g_reads;
    const int scrub0 = c3->readAlls;
    for (int k = 0; k < 10; k++) { at(4000 + k * 300); dispatchNoteOn((uint8_t)(48 + k), 64); at(4000 + k * 300 + 200); dispatchNoteOff((uint8_t)(48 + k)); }
    at(7200);
    expect(g_writes - w0 == 20 && g_i2cFix == 0 && g_strayFix == 0 && g_chipFix == 0, "guard on, no faults: the same 20 writes, nothing corrected");
    expect(c3->readAlls > scrub0, "the scrub reads board 3 in its turn");
    // (2) A garbled strike: corrected and counted.
    g_garbleAddr = 0x43; g_garbleCh = 0; g_garbleLeft = 1; g_garbleKind = 0;
    at(8000); w0 = g_writes; dispatchNoteOn(60, 64);
    expect(c3->ch[0] == 2000 && g_writes - w0 == 2 && g_i2cFix == 1, "a strike landing at 1000 is rewritten: 2000, counted");
    // (3) A garbled OFF: corrected.
    g_garbleLeft = 1;
    at(8200); dispatchNoteOff(60);
    expect(!chOn(0) && coilsVerifiedOff() && g_i2cFix == 2, "an OFF landing as PWM is rewritten: off and verified, counted");
    // ... and one that never verifies stays owed and is retried.
    at(8500); dispatchNoteOn(60, 64);
    g_garbleLeft = 10;
    at(8700); dispatchNoteOff(60);
    expect(chOn(0) && !coilsVerifiedOff(), "never matched: the OFF stays owed (the coil is on at PWM 2048)");
    uint32_t offAt = 0;
    for (uint32_t t = 8701; t <= 9000; t++) { at(t); if (!offAt && !chOn(0)) offAt = t; }
    expect(offAt > 8700 && offAt <= 8740 && coilsVerifiedOff() && g_garbleLeft == 0, "retried by the watchdog's 10 ms OFF retry until it verifies");
    // (4) A write landing on another channel: corrected; the stray it left is the scrub's.
    g_garbleKind = 1; g_garbleLeft = 1;
    g_strayPlanted = true;
    const uint32_t stray0 = g_strayFix;
    at(9500); dispatchNoteOn(60, 64);
    expect(c3->ch[0] == 2000 && c3->ch[1] == 2000, "the strike rewritten to its channel; ch 1 (D4) left on behind the firmware's back");
    uint32_t strayOff = 0;
    for (uint32_t t = 9501; t <= 10300; t++) { at(t); if (!strayOff && c3->ch[1] == 0) strayOff = t; }
    expect(strayOff && strayOff - 9500 <= 700 && g_strayFix == stray0 + 1 && c3->ch[0] == 2000, "switched off within one scrub turn, counted; the real note untouched");
    at(10350); dispatchNoteOff(60);
    g_garbleKind = 0;
    g_strayPlanted = false;
    // (5) Outputs switched on behind the firmware's back: a wired channel and an unwired one.
    SimChip *c4 = chipFor(0x44), *c5 = chipFor(0x45);
    at(11000); setChannel(*c4, 3, 4096); setChannel(*c5, 8, 1500); g_strayPlanted = true;
    uint32_t off4 = 0, off5 = 0;
    for (uint32_t t = 11001; t <= 11800; t++) { at(t); if (!off4 && !c4->ch[3]) off4 = t; if (!off5 && !c5->ch[8]) off5 = t; }
    g_strayPlanted = false;
    expect(off4 && off5 && off4 - 11000 <= 700 && off5 - 11000 <= 700 && g_strayFix == stray0 + 3, "a stray on a wired and an unwired channel: off within one turn, counted");
    // (6) A corrupted mode: re-initialised on the second turn, not the first; its coil cleared only then.
    at(12000); manualFireNote(64, 3000);             // board 3 ch 2, believed on
    c3->mode1 = 0x01;                                // AI lost
    const int reads0 = c3->readAlls; const uint32_t fix0 = g_chipFix;
    while (c3->readAlls == reads0) at(g_now - T0 + 1);
    expect(g_chipFix == fix0 && chOn(2) && coilsEnergizedCount() == 1, "first wrong read: nothing re-initialised, the coil still believed on");
    while (c3->readAlls == reads0 + 1) at(g_now - T0 + 1);
    expect(g_chipFix == fix0 + 1 && c3->mode1 == 0xA1 && !chOn(2) && coilsEnergizedCount() == 0 && coilsVerifiedOff(),
           "second wrong read: re-initialised (mode back, every channel off), its coil cleared");
    // Once wrong, then right: no re-init.
    SimChip *c2 = chipFor(0x42);
    c2->prescale = 30;
    const int r2 = c2->readAlls;
    while (c2->readAlls == r2) at(g_now - T0 + 1);
    c2->prescale = PCA9685::prescaleFor(g_pwmFreqHz);
    while (c2->readAlls < r2 + 3) at(g_now - T0 + 1);
    expect(g_chipFix == fix0 + 1, "a prescale wrong once, then right: never re-initialised");
    // (7) Failing reads change nothing; checked writes fall back to the acknowledgement.
    const uint32_t rd0 = g_i2cReadFailCount, i2cfix0 = g_i2cFix, sf0 = g_strayFix, cf0 = g_chipFix;
    g_failReadFrom = g_now; g_failReadTo = g_now + 1500;
    const uint32_t tFail = g_now - T0;
    setChannel(*c4, 4, 4096); g_strayPlanted = true;
    chipFor(0x41)->mode1 = 0x31;
    at(tFail + 100); dispatchNoteOn(60, 64);
    expect(c3->ch[0] == 2000 && chOn(0), "a strike whose read-back fails stands on its acknowledgement");
    at(tFail + 300); dispatchNoteOff(60);
    at(tFail + 310); expect(!chOn(0) && coilsVerifiedOff(), "an OFF whose read-back fails stands on its acknowledgement");
    at(tFail + 1490);
    expect(c4->ch[4] != 0 && g_strayFix == sf0 && g_chipFix == cf0 && g_i2cFix == i2cfix0 && g_i2cReadFailCount > rd0,
           "while every read fails: no stray switched off, no re-init, nothing counted but the failed reads");
    at(tFail + 3500);
    expect(c4->ch[4] == 0 && g_chipFix == cf0 + 1, "reads back: the stray off and board 1 re-initialised (two wrong turns)");
    g_strayPlanted = false;
    // Off again: no reads at all.
    g_i2cGuard = false;
    const int rOff = g_reads;
    at(tFail + 4000); dispatchNoteOn(60, 64); at(tFail + 4200); dispatchNoteOff(60);
    at(tFail + 5000);
    expect(g_reads == rOff, "guard off: no reads");
    expect(!anyChannelOn() && coilsVerifiedOff(), "all off, verified");
    char s[240];
    snprintf(s, sizeof s, "off: %d writes/%d reads for 10 notes  i2cfix=%u strayfix=%u chipfix=%u  owed OFF off at +%u  stray off in %u ms  mode re-init on 2nd turn  failing reads: nothing",
             offWrites, offReads, g_i2cFix, g_strayFix, g_chipFix, offAt - 8700, strayOff - 9500);
    return hookResult("guard", s);
}

int main(int argc, char** argv) {
    std::string sc = argc > 1 ? argv[1] : "rapid";
    initPowerBoards();
    std::vector<Ev> ev;
    if (sc == "rapid") {                 // same key: onsets every 40 ms, notes 20 ms long, for 10 s
        for (uint32_t t = 0; t < 10000; t += 40) { ev.push_back({t, 1, 60, 100}); ev.push_back({t + 20, 0, 60, 0}); }
        runEvents(ev, 13000); return report(sc.c_str(), 100, 250);
    } else if (sc == "rapid_snappy") {   // "snappy" preset (gap 0, minstrike 20): onsets 15 ms, notes 5 ms
        g_minRetriggerGapMs = 0; g_minStrikeMs = 20;
        for (uint32_t t = 0; t < 5000; t += 15) { ev.push_back({t, 1, 60, 100}); ev.push_back({t + 5, 0, 60, 0}); }
        runEvents(ev, 8000); return report(sc.c_str(), 100, 340);
    } else if (sc == "rapid_failoff") {  // rapid pattern, and the first lift's OFF write glitches for 20 ms
        g_failOffFrom = T0 + 95; g_failOffTo = T0 + 115;
        for (uint32_t t = 0; t < 2000; t += 40) { ev.push_back({t, 1, 60, 100}); ev.push_back({t + 20, 0, 60, 0}); }
        runEvents(ev, 5000); return report(sc.c_str(), 20, 50);
    } else if (sc == "grace") {          // grace note then a long note on the same key: both must sound
        ev = {{0, 1, 60, 100}, {20, 0, 60, 0}, {40, 1, 60, 100}, {1500, 0, 60, 0}};
        runEvents(ev, 3000); return report(sc.c_str(), 2, 2);
    } else if (sc == "short_repeat") {   // two short notes back to back: both must sound
        ev = {{0, 1, 60, 100}, {20, 0, 60, 0}, {40, 1, 60, 100}, {60, 0, 60, 0}};
        runEvents(ev, 1000); return report(sc.c_str(), 2, 2);
    } else if (sc == "case1_gap") {      // existing deferral: retrigger inside the gap + NoteOff before the deferred fire
        ev = {{0, 1, 60, 100}, {100, 0, 60, 0}, {110, 1, 60, 100}, {115, 0, 60, 0}};
        runEvents(ev, 1000); return report(sc.c_str(), 2, 2);
    } else if (sc == "manual_refire") {  // serial "fire" re-issued every 500 ms with no OFF: ceiling must still trip
        for (uint32_t t = 0; t <= 5000; t += 500) ev.push_back({t, 2, 60, 0});
        runEvents(ev, 8000); return report(sc.c_str(), 3, 3);
    } else if (sc == "rearticulate") {   // NoteOn repeated without NoteOff (buggy source), held
        ev = {{0, 1, 60, 100}, {1000, 1, 60, 100}, {1900, 1, 60, 100}, {2800, 1, 60, 100}};
        runEvents(ev, 6000); return report(sc.c_str(), 2, 2);
    } else if (sc == "long_note") {      // ordinary 1.5 s note
        ev = {{0, 1, 60, 100}, {1500, 0, 60, 0}};
        runEvents(ev, 3000); return report(sc.c_str(), 1, 1);
    } else if (sc == "orphan") {         // NoteOn with no NoteOff ever: watchdog releases at g_maxHoldMs
        ev = {{0, 1, 60, 100}};
        runEvents(ev, 5000); return report(sc.c_str(), 1, 1);
    } else if (sc == "inhibit") {        // update session: no energize gets through, releases still do
        return scenarioInhibit();
    } else if (sc == "verified_off") {   // coilsVerifiedOff() waits for a VERIFIED OFF; lastEnergizeMs()
        return scenarioVerifiedOff();
    } else if (sc == "verified_off_pending") {   // queued strike / owed OFF / held note keep it false
        return scenarioVerifiedOffPending();
    } else if (sc == "sweep") {          // the bring-up sweep: armed strikes, verified releases
        return scenarioSweep();
    } else if (sc == "steps") {          // 2.1.5: distinct loudness steps
        return scenarioSteps();
    } else if (sc == "calstrike") {      // 2.1.5: the listening calibration's strike
        return scenarioCalstrike();
    } else if (sc == "boardaddr") {      // 2.1.6: a board at another address
        return scenarioBoardAddr();
    } else if (sc == "smooth") {         // 2.1.7: velsmooth
        return scenarioSmooth();
    } else if (sc == "comp") {           // 2.1.7: strike-delay compensation
        return scenarioComp();
    } else if (sc == "holddrop") {       // 2.1.7: holdpwm / holdafter
        return scenarioHoldDrop();
    } else if (sc == "strikewin") {      // 2.1.8: PWM only for the strike
        return scenarioStrikeWin();
    } else if (sc == "topfull") {        // 2.1.8: the top step at full
        return scenarioTopFull();
    } else if (sc == "guard") {          // 2.1.8: checked writes and the board scrub
        return scenarioGuard();
    } else if (sc == "health_reprobe") { // a board off the bus: offline at once, back within ~1 s
        return scenarioHealthReprobe();
    }
    fprintf(stderr, "unknown scenario '%s'\n", sc.c_str());
    return 2;
}
