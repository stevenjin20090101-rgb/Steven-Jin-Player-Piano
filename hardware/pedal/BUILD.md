# Sustain-pedal actuator — build note

**Status: CAD v2, 2026-11-28. Printable now. The piano-side sizes are placeholders until
they're measured at the school piano (§1).** It presses the sustain pedal's foot from outside
the piano. Nothing is drilled, and nothing on the piano is opened.

The mechanism is left open on purpose (Steven's call). Only what spins or can be fiddled
with is covered:
- a TPU bellows over the lead screw;
- a cap on the screw's tail;
- a shield round the coupler;
- a cap over the motor driver's buttons.

> Part of the Player Piano project. © 2026 Steven Jin — see [`../../LICENSE`](../../LICENSE).

![At the placeholder sizes](renders/mechanism.png)
![If the scan's true scale is 0.7: same parts, plus a riser](renders/scale-0.7-with-riser.png)

## Files

| File | What it is |
|---|---|
| `cad/build_pedal_actuator.py` | Builds everything in Fusion from named parameters, re-scales the scan, checks collisions at home and at both stops, and exports. It is the source of truth. |
| `cad/level_scan.py` | The same scan levelling as a stand-alone script. |
| `pedal-actuator.f3d` | The Fusion design, with the scan, the parameters and a hidden print layout. |
| `pedal-actuator.step` | The assembly, printed and bought parts together. |
| `stl/*.stl` | One file per printed part, already turned to its print orientation, in mm. |

**Frame:** X is the player's right, Y points into the piano (Y = 0 is the front face of
the rail the pedals come through), and Z is up from the floor, in mm. The sustain pedal's
press point is X = 0.

## 1. Measuring sheet (at the school piano)

The Polycam scan isn't to size. Its true scale lies between 0.4 and 0.7. The placeholders
assume 0.4. Measure with the **pedal up**, in mm:

| # | Parameter | What to measure | Placeholder |
|---|---|---|---|
| 1 | `pedal_top` | Top of the sustain pedal, 55 mm out from the rail, above the floor | 95 |
| 2 | `pedal_travel` | How far that point goes down until the dampers fully clear the strings (watch them) | 20 |
| 3 | `pedal_w` | Pedal width at that point | 34 |
| 4 | `lip_z` | Bottom edge of the wooden rail the pedals come through, above the floor | 66 |
| 5 | — | Force to press that point to full lift (kitchen scale). Also the force near the top as it rises. | — |
| 6 | — | How far the pedal sticks out of the rail (for the record) | — |

Also confirm:
- **Is that rail part of the case?** It must not be a removable panel.
- **Does the left pedal sit lower than the sustain pedal?** It did in the scan.
- **Coupler bore:** 5 or 8 mm?
- **The T8 screw is 4-start:** 8 mm of travel per turn.

**To update the model:**
1. In Fusion, go to Modify › Change Parameters and enter measurements 1–4.
2. Set `scan_scale` = measurement 1 ÷ 237.
3. Set `scan_x_shift` = 22.5 × `scan_scale`.
4. Run `cad/build_pedal_actuator.py` (Utilities › Scripts and Add-Ins). It re-imports the scan
   from `~/Downloads/Steinway Paddle/` at the new scale.
5. Its report must end with `interference: none` and `layout problems: none`.
6. Run `export()` (or ask Claude) to refresh the STLs, STEP and f3d.

**What adapts by itself:**
- The pad widens to `pedal_w` + 10.
- The frame steps sideways to clear a wide pedal.
- If the frame would be taller than `printer_z` (250 mm), the extra height goes into a
  separate **riser** under it, and the frame still prints upright in one piece.
- `press_y` (default −55) can be anywhere from about −31 to −66. Pressing closer to the
  rail means less travel and a stronger push-back from the pedal's spring, which helps
  power-off return.

The script checks both ends of the scale range: 0.4 builds as drawn, and 0.7 builds with a
65 mm riser. Both come out with no collisions.

## 2. Safety (unattended school install)

**What the design guarantees:**
- **Push only.** The felt pad rests on the pedal. Nothing hooks around the pedal, so the
  unit can press but never pull or hold.
- **Zero force at rest.** At home the pad is 3 mm above the pedal.
- **Power off means pedal up.** The Tr8×8 screw is back-drivable, and the SERVO42C's shaft
  turns freely when it's disabled or unpowered. The piano's spring pushes the pad, nut and
  screw back up.
  - §9 test 2 proves there's enough margin.
  - If there isn't, fit a return spring to the two spare M3 inserts at the spine's front
    edge.
- **Hard stops at both ends, inside the actuator, frame to arm.**
  - The up stop sits 2.5 mm above home.
  - The down stop is an M5 screw set to full damper lift + 1 mm, short of the pedal's own
    bottom-out.
  - The motor can push about 190 N, so the stops are what protect the piano.
  - The optical endstop is the home sensor, not a barrier.
- **The push load never reaches the motor.** It goes nut → screw → 8 mm collar → KP08
  bearing → frame. The motor only supplies torque, through the coupler.
- **The piano holds it, in compression.** The pedal pushes the unit up, and the lip
  bracket's tongue bears up under the pedal rail. The VHB only keeps it in place.
- **What's covered:**
  - The lead screw: the bellows above the nut and the cap on its tail.
  - The coupler and collar: the shield.
  - The SERVO42C's OLED and menu buttons: the driver cap, so nobody can change `En` or
    `Protect` by poking it.
- **Left open by choice:** the pad over the pedal, and the arm moving past its two stops.
  - A foot on the pedal under the pad, or a finger at a stop, gets pressed.
  - What limits it: `Ma` set no higher than the pedal needs, `Protect` on, a felt pad, and
    chamfered pad edges.
  - Put a label on the unit.

**Must do (each closes a real failure):**
1. **SERVO42C menu `En` = H (active high), plus a 10 kΩ pull-down from EN to GND.** MKS
   ships EN active-low. On that default, a C6 that's off, booting or crashed would leave the
   motor *enabled*. Never select `Hold`.
2. **`Protect` = Enable**, so the driver lets go on a sustained stall.
3. Set **`Ma`** as low as still presses the pedal reliably. Start at 800 mA. That also caps
   the pinch force.
4. Use a **UL-listed 24 V brick**, with a **2 A slow-blow fuse** and a **P6KE30A TVS** at
   the jack.
5. **No PLA.** The motor runs at 60–80 °C. The frame and arm are PA6-CF; the box and caps
   are PETG; the bellows is TPU.
6. **VHB on bare wood or the case**, never on a polished finish.
7. **Label:** *Piano pedal machine — keep feet and hands clear. To stop: pull the power
   lead.*

The C6 firmware still has to provide the lift on comms loss (pedal up within 2 s of losing
the tablet), a watchdog, and EN low at boot. That is the BLE node session, not this folder.

## 3. Parts to buy

You already have the SERVO42C, 2× MGN12H on 150 mm rails, the 150 mm T8 set with KP08,
the XIAO ESP32C6, the LM2596 modules and the 5.5 mm jacks.

| Qty | Part | For |
|---|---|---|
| 1 | Flexible coupler **5 × 8 mm**, D19 L25 | Motor to screw (your set's is listed as 8 × 8) |
| 1 | Shaft collar, 8 mm bore, set-screw type, OD ≤ 16, width ≤ 9 | Push stop under the KP08 |
| 1 | Optical endstop module, TCST2103 (3-pin) | Home sensor |
| 28 / 4 / 1 | Heat-set inserts M3×5.7 (OD 4.6) / M4×8.1 (OD 6.3) / M5×9.5 (OD 7.1) | +3 M4 if a riser is needed |
| 20 / 2 / 8 / 8 | M3 socket head ×8 / ×6 / ×10 / ×12 | See §6 |
| 2 / 2 | M4×12 / M4×16, with washers (large ones for the M4×16) | KP08 / lip bracket (+3 M4×16 for a riser) |
| 1 + 1 | M5×25 socket head + M5 nut | Down stop + jam nut |
| 2 | Urethane bumper 8 × 2 mm (e.g. 3M Bumpon SJ5302) | Both stop faces |
| — | 3M VHB 5952 (1.1 mm), 25 mm wide; IPA wipes | Rail face and underside |
| — | 3 mm adhesive felt under the pad; 1 mm felt under the foot | Pedal finish, floor |
| — | TPU 95A filament (a few grams) | Bellows |
| 1 | UL-listed 24 V ≥ 2 A brick, 5.5 × 2.1 plug (e.g. Mean Well GST60A24-P1J) | Own always-on supply |
| 1 + 1 | Inline 5×20 fuse holder + 2 A slow-blow fuse | Input |
| 1 + 1 | P6KE30A TVS + 10 kΩ resistor | Input clamp; EN pull-down |
| — | Floor cable cover for the DC lead | Trip hazard |

## 4. Printing

Every STL is exported in its print orientation. Drop it on the bed as it is.

| Part | Material | Size (mm) | Settings | Supports |
|---|---|---|---|---|
| `frame` | PA6-CF | 86 × 98 × **244 tall** | 0.2 mm, 5 walls, 40 % gyroid, 5 mm brim | Under the up-stop block only (a 12 mm flat overhang). Needs ≥ `printer_z` of Z. |
| `pusher-arm` | PA6-CF | 83 × 65 × 68 | 0.2, 5 walls, 50 % | None |
| `lip-bracket` | PA6-CF | 50 × 99 × 47 | 0.2, 5 walls, 40 % | None |
| `bellows-shelf`, `endstop-bracket` | PA6-CF | small | 0.2, 100 % | None |
| `electronics-box`, `-lid` | PETG | 86 × 87 × 40 | 0.2, 3 walls, 20 % | None |
| `tail-cap`, `coupler-shield`, `driver-cap` | PETG (black looks right) | small | 0.2, 3 walls | None |
| `screw-bellows` | **TPU 95A** | Ø22 × 34 | 0.2 mm, 2 walls (0.8 mm), no infill, 20 mm/s, no retraction | None (45° folds) |
| `riser` (only when the build reports one) | PETG | 66 × 98 × the riser's height | 0.2, 4 walls, 20 % | None |

**PA6-CF:**
- Dry it at 80 °C for 8–12 h before printing, and print from a dry box.
- Use a hardened nozzle at 270–290 °C, a bed at 80–100 °C with glue, and an enclosure.

## 5. Tolerances (FDM, 0.4 nozzle)

| Feature | Modelled | Fits |
|---|---|---|
| M3 / M4 / M5 heat-set hole | Ø4.0×6 / Ø5.6×8.5 / Ø6.4×10 | Inserts in §3 |
| M3 / M4 / M5 clearance; M3 counterbore | Ø3.4 / Ø4.5 / Ø5.5; Ø6.2 | |
| T8 nut bore / screw clearance in the arm | Ø10.5 / Ø9.6 | Nut 10.2 (hand press) / screw 8 |
| Nut flange screws | Ø2.6 pilot × 10 | M3×12 through flange and bellows ring, self-tapping |
| Motor boss pocket / shaft hole | Ø22.6 × 2.4 / Ø10 | 22 × 2 boss / 5 mm shaft |
| Endstop slot vs blade | 3.1 vs 2.0 | 0.55 per side |
| Bellows top ring in the shelf | Ø20.8 into Ø20.4 | 0.4 TPU press fit |
| Driver cap on the motor body | 0.15 per side | Push fit; a dot of hot glue if loose |
| Tail cap bore | Ø11 | 8 mm screw, no contact |
| XIAO pocket / DC jack hole | 21.4 × 17.9 × 2.2 / Ø11.2 | Board 21 × 17.5 / check your jack |
| Lip-bracket slots | Ø4.5, ±8 mm vertical | Height setting at install |
| Running clearances | ≥ 1 mm | Arm to spine, wing to carriage, nut flange to endstop (2 mm at the up stop) |

If your printer runs tight, change `INS_*` or `CLR_*` at the top of the script and rebuild.

## 6. Assembly

Set inserts with a soldering iron: about 280 °C in PA6-CF, about 240 °C in PETG.
- **Frame:**
  - M3: 6 rail, 2 shelf, 2 endstop bracket, 2 coupler shield (plate underside),
    4 electronics box, 2 spare
  - M4: 2 KP08, 2 lip bracket
  - M5: 1 down stop
- **Arm:** M3: 2 underneath, for the tail cap.
- **Endstop bracket:** M3: 2 underneath.
- **Box:** M3: 4 lid, 2 LM2596.

**Order of assembly:**
1. Bolt the **rail** to the spine with M3×8 ×6. Leave the carriage's plastic retainer in
   until the carriage is on the rail.
2. Press the **T8 nut** into the arm from the top. Lay the bellows' bottom ring on the
   flange and fix both with M3×12 ×4. Bolt the **arm** to the carriage with M3×12 ×4,
   through the counterbores on its left face.
3. Fit the **bellows shelf**, with the bellows' top ring facing down, using M3×10 ×2. Fit
   the **KP08** loosely with M4×12 ×2.
4. Feed the **lead screw** down from the top:
   1. Through the motor plate's Ø10 hole, then the KP08.
   2. Slip the **8 mm collar** onto it in the gap above the shelf.
   3. Through the shelf and the bellows, then turn it into the nut.
   4. Squeeze the bellows and press its top ring up into the shelf's recess.
5. Screw the **tail cap** under the arm (M3×8 ×2).
6. Fit the **coupler** to the screw top. Lower the **motor** onto the plate and fix it from
   below with M3×8 ×4. Tighten the coupler's screw on the shaft's flat.
7. **Align:**
   1. Turn the screw by hand to run the arm full stroke both ways.
   2. With the arm in mid-stroke, tighten the KP08 and nut screws.
   3. Push the collar up against the KP08 inner ring and lock it.
   4. Lock the KP08's set screws.
   5. Lube with dry PTFE.
   6. Unpowered, push the arm up and down by hand. It should take a steady few kilograms
      (about 25–40 N) with no tight spots. Binding here is what would stop the pedal coming
      up with power off.
8. Screw the **coupler shield** up into the plate (M3×10 ×2).
9. Fit the **endstop bracket** (M3×10 ×2) and hang the sensor under it (M3×10 ×2), arms
   down. The blade must pass through the slot without touching.
10. **Stops:** stick the up-stop bumper under the up-stop block. Thread the M5×25 into the
    down-stop block with its jam nut, bumper on its head. Set it in §8.
11. **Electronics:**
    1. LM2596 on its standoffs (M3×6 ×2).
    2. XIAO in its cradle, USB-C to the lid. A dab of hot glue holds it.
    3. Jack in the lid.
    4. Box to the spine (M3×8 ×4); lid on (M3×8 ×4).
12. Set the SERVO42C menu (§2: `En` = H, `Protect`, `Ma`). **Then** push the **driver cap**
    on; it covers the buttons.
13. Stick the felt under the pad and under the foot.
14. **Riser builds only:** bolt the frame's foot to the riser (M4×16 ×3) before step 11.

## 7. Wiring

**Power:**
1. Brick → jack (lid) → 2 A slow-blow fuse → P6KE30A across + and −.
2. From there to the SERVO42C's V+ and GND, and to the LM2596's input.

**5 V supply:** set the LM2596 to **5.0 V with a meter before connecting the XIAO**, then
seal the pot. Its output goes to the XIAO's 5V and GND.

**Motor control:**
- XIAO → SERVO42C EN / STP / DIR (wire Com per the manual for your variant), or UART to its
  4-pin header. Fit both.
- **10 kΩ from EN to GND.**

**Endstop:** module to 3.3 V (or 5 V with a 10 k / 20 k divider on its output), S to a GPIO,
G to GND.

**Pins:** choose them in the firmware session. Avoid C6 GPIO 4, 5, 8, 9 and 15.

## 8. Installing at the piano, and setting the stops

1. Enter your measurements (§1), rebuild, and reprint what changed (usually the arm and lip
   bracket, sometimes the frame or a riser).
2. Clean the rail face and its underside with IPA where the lip bracket goes.
3. Stand the unit to the right of the sustain pedal, with the pad over the press point and
   the arm at home.
4. Bolt the lip bracket loosely to the spine's back edge (M4×16 with large washers). Put
   VHB on its tongue's top and on the back of its plate.
5. Slide the bracket up until the tongue meets the rail's underside. Press hard for 30 s and
   tighten both bolts.
6. Leave it **24 h before running**.
7. **Home and check the gap:**
   1. Power up. It homes to the endstop.
   2. A 3 mm card should just slide between the felt and the pedal.
8. **Set the down stop:**
   1. Jog down until the dampers fully clear the strings.
   2. Wind the M5 up until its bumper meets the arm's wing at that point plus 1 mm.
   3. Lock the jam nut.
   4. Check that the pedal is **not** bottomed out there.
9. Run the DC lead under a floor cable cover. Fix the label.

## 9. Tests (pass = all of these)

1. **Power-off return.** With the actuator holding the pedal fully down, pull the DC plug.
   The dampers must be back on the strings within 1 s, 10 tries out of 10.
2. **Back-drive margin.** Measure the pedal's return force near the top of its travel
   (kitchen scale). Then, motor unpowered, push the arm up from full-down with a luggage
   scale.
   - The return force must be **≥ 1.5×** the push force.
   - If it isn't, re-align and lube, or press closer to the rail (`press_y`), or fit the
     return spring.
3. **Stops.** Drive into each hard stop at full current for 2 s. Nothing cracks or moves,
   and `Protect` releases.
4. **Bellows.** Run 50 full strokes. Nothing binds, and the bellows never rubs the turning
   screw hard enough to slow it.
5. **Boot.** Power-cycle and reset the C6 repeatedly. The pad never moves down on its own.
6. **Heat.** 10 × 30 s holds. The motor case stays under 60 °C, and nothing near it softens.
7. **Link loss** (once the firmware exists). Drop the tablet's Bluetooth mid-hold. The pedal
   is up within 2 s.
8. **Homing.** Home 20 times. The home position repeats within 0.1 mm.

## 10. Open items

- **Every piano-side number is a placeholder** until §1 is measured.
- **The four checks under §1:** the rail is part of the case, the left pedal's height, the
  coupler bore, and the T8 is 4-start.
- The frame needs ≥ `printer_z` (250 mm) of Z height. Lower `printer_z` for a smaller
  printer and the riser takes the rest.
- **Follow-up (its own session, already started):**
  - the C6 BLE node firmware;
  - the app sending CC64 and the stop sequence over that link;
  - updating `docs/PEDAL_NODE_PCB.md` (BLE, own always-on supply, no RJ45/XT60);
  - deciding what replaces the PCA9685 hobby-servo code in `src/pedal.cpp`.

*Player Piano — © 2026 Steven Jin. Licensed under the MIT License.*
