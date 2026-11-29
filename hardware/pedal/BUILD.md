# Sustain-pedal actuator — build note

**Status: CAD v3, 2026-11-28. Printable now. The piano-side sizes are placeholders until
they're measured at the school piano (§1).**

The design has two parts:
- **Part A, the piano mount,** is screwed to the piano once: countersunk deck screws go up
  into the pedal rail's underside and into its face.
- **Part B, the actuator,** hangs from Part A on four M4 bolts through vertical slots into
  Part A's heat-set inserts. That gives ±12 mm of height adjustment at install.

**Nothing touches the floor,** so the floor height doesn't matter.

**The control box is part of the frame**, one PA6-CF print:
- **One block:** the box shares the spine's wall, and its top is flush with the motor lip.
  Its back is flush with the 10 mm flange that bolts to Part A, and that flange matches
  Part A's face, so the two parts read as one block.
- **One lid:** only a flat PETG lid comes off. The XIAO sits right behind it, so carbon
  fibre doesn't block its Bluetooth.
- **Underneath:** the underside slopes 45° down into the spine. The flange's plate carries
  on up into the box as one back panel, blended where they meet. The 12 V brick plugs into
  a barrel jack pointing down out of that slope.
- **Back brace:** at the top, the box reaches back to the piano's lower panel. A 70 mm cove
  sweeps it down into the back panel. A 3 mm gray TPU pad on its face bears on the panel,
  so the tower leans on the piano instead of only hanging off Part A. It stays well clear
  of the pedal rail.

The mechanism is left open by choice. Only what spins or can be fiddled with is covered:
- a TPU bellows over the lead screw. Both ends are recessed: the bottom ring sits on the
  brass nut's flange in a pocket in the arm, flush with its top, and the top ring presses
  into the shelf;
- a cap on the screw's tail;
- a solid shield round the coupler: a block with a channel down its middle, open toward
  the spine;
- a cap over the motor driver's buttons.

> Part of the Player Piano project. © 2026 Steven Jin — see [`../../LICENSE`](../../LICENSE).

## Files

| File | What it is |
|---|---|
| `cad/build_pedal_actuator.py` | Builds everything in Fusion from named parameters, checks collisions at home and at both stops, makes the joints, and exports. It is the source of truth. |
| `cad/level_scan.py` | The same scan levelling as a stand-alone script. |
| `pedal-actuator.f3d` | The Fusion design (9 MB). It has the scan, the parameters, both joints and a hidden print layout. |
| `pedal-actuator.step` | The assembly with every bought part modelled (12 MB: the lead screw has its real thread). |
| `stl/*.stl` | 18 printed parts, already turned to their print orientation, in mm. |

**Frame:** X is the player's right, Y points into the piano (Y = 0 is the pedal rail's
front face), and Z is up from the floor, in mm. The sustain pedal's press point is X = 0.

**Joints in Fusion:**
- Drag the "Moving carriage" to run the arm through its stroke (joint *Carriage stroke*,
  −24 to +2.5 mm).
- Drag Part B to slide it on Part A (joint *Part B height on Part A*, ±12 mm).
- Everything else is grounded, so a drag can only move those two along their joints.

## 1. Measuring sheet (at the school piano)

Measure with the pedal up, in mm. The placeholders assume the scan's scale is 0.4. Its
true scale lies between 0.4 and 0.7, and both ends build clean.

| # | Parameter | What to measure | Placeholder |
|---|---|---|---|
| 1 | `pedal_top` | Top of the sustain pedal, 55 mm out from the rail, above the floor | 95 |
| 2 | `pedal_travel` | How far that point goes down until the dampers fully clear the strings | 20 |
| 3 | `pedal_w` | Pedal width at that point | 34 |
| 4 | `lip_z` | Underside of the pedal rail, above the floor | 66 |
| 5 | `rail_face_h` | Height of the pedal rail's front face (at least 40) | 55 |
| 6 | `mount_depth` | How far back the rail's underside is solid wood: Part A's tongue and its screws go there | 60 |
| 7 | — | How thick the rail is, so 32 mm deck screws don't come through | — |
| 8 | — | Force to press point 1 to full lift (kitchen scale), and the force near the top as it rises | — |
| 9 | `panel_setback` | At the height of the box's top (about 210–255 mm up at the placeholders), how far the lower panel sits **behind** the rail's front face | 7 |

The only thing that really matters is the pedal's height **relative to the rail**: #1
minus #4. Part B's ±12 mm slots absorb small errors.

**To update the model:**
1. In Fusion, go to Modify › Change Parameters and enter #1–#6 and #9.
2. Set `scan_scale` = #1 ÷ 237, and `scan_x_shift` = 22.5 × `scan_scale`.
3. Run the script.
4. Its report must end with `interference: none` and `layout problems: none`.
5. Run `export()`.

**What adapts by itself:** the pad widens with the pedal, and the frame steps sideways for
a wide pedal or pad. The box rides with the motor plate, since its top is the plate's top.
The flange follows Part A's face. The frame stays under 250 mm tall: 214 mm at scale 0.4,
225 at 0.7.

## 2. Safety (unattended school install)

**What the design guarantees:**
- **Push only.** The pad's TPU cushion rests on the pedal. Nothing hooks around it, so it
  can press but never pull or hold. At rest it's 3 mm above the pedal: no load while idle.
- **Power off means pedal up.** The Tr8×8 screw is back-drivable, and the SERVO42C's shaft
  turns freely when it's disabled or unpowered, so the piano's spring returns the pedal.
  - §9 test 2 proves there's enough margin.
  - If there isn't, the spine has two spare M3 inserts for a return spring.
- **Hard stops at both ends, inside the actuator.**
  - The up stop sits 2.5 mm above home, with a TPU bumper.
  - The down stop is an M5 screw with a TPU cap. Set it to full damper lift + 1 mm, short of
    where the pedal bottoms out. The motor can push about 190 N; the stops protect the piano.
  - The optical endstop is the home sensor, not a barrier.
- **The push never reaches the motor.** It goes nut → screw → printed collar → KP08
  bearing → frame. The motor only supplies torque.
- **The piano holds it in compression.** The pedal pushes Part B up into Part A, and Part A
  up into the rail. The deck screws only carry the unit's weight.
- **Covered:** the screw (bellows and tail cap), the coupler and collar (shield), and the
  driver's OLED and buttons (cap), so nobody can change `En` or `Protect`.
- **Left open by choice:** the pad over the pedal, and the arm moving past its stops.
  `Ma` set no higher than needed, `Protect` on, the soft cushion and rounded pad edges
  limit a pinch. Put a label on it.

**Must do:**
1. **SERVO42C `En` = H (active high), plus a 10 kΩ pull-down from EN to GND.** MKS ships
   EN active-low. On that default, a C6 that's off or booting leaves the motor *enabled*.
   Never select `Hold`.
2. **`Protect` = Enable.** Set **`Ma`** as low as still presses the pedal; start at 800 mA.
3. **Supply:** your ALITOVE 12 V 5 A brick. The SERVO42C takes 7–28 V, so it runs slower at
   12 V but has plenty of force. An inline 3 A fuse at the brick is strongly recommended.
4. **No PLA.** The motor runs at 60–80 °C. Use PA6-CF, PETG and TPU as listed in §4.
5. **Label:** *Piano pedal machine — keep feet and hands clear. To stop: unplug the
   pedal's power brick.*

The C6 firmware still has to lift the pedal within 2 s of losing the tablet, run a
watchdog, and hold EN low at boot. That is the BLE node session's work.

## 3. Parts: what you already have, and the two things you don't

**Already in your orders:**
- MKS SERVO42C
- 150 mm T8 set: Tr8x8 screw, brass nut, 2× KP08, an **8×8** coupler. A printed 5→8 mm
  sleeve adapts the coupler to the motor's 5 mm shaft.
- uxcell MGN12 rail + MGN12H carriage
- MakerHawk optical endstop with its 1 m XH2.54 cable
- Seeed XIAO ESP32C6
- LM2596S with voltmeter (Frienda 4-pack)
- ALITOVE 12 V 5 A brick
- CENTROPOWER 5.5 × 2.1 mm plug pairs. One female, with its screw terminals, is the box's
  power socket.
- WAGO 221 lever nuts
- Heat-set inserts: Ktehloy M3 × 6 × 5 and M5 × 8 × 7, ruthex M4 × 8.1
- Screws: Fgruh M3–M6 socket-head kit, M4×18 button heads, M3 nuts

**Not in your orders:**
- 6 × #8 × 1¼″ (32 mm) deck or wood screws, for Part A.
- 1 × 10 kΩ resistor, for the EN pull-down.
- Optional: an inline 3 A fuse.

**Fasteners by job:**

| Qty | Fastener | Job |
|---|---|---|
| 6 | M3×8 | Rail to spine. Pull the end-hole orange plugs out first, or use the 4 middle holes. |
| 4 + 4 | M3×12 | Carriage to arm; nut + bellows ring to arm (self-tapping into Ø2.6 pilots) |
| 2 | M3×10 + washers | Pad to arm, through its ±12 mm slots |
| 2 | M3×8 | Tail cap |
| 4 | M3×8 | Motor to plate (no more than 4 mm into the motor) |
| 2 | M4×12 | KP08 |
| 2 + 2 + 2 | M3×10 | Shelf; endstop bracket; coupler shield |
| 2 | M3×8 | Endstop board under its bracket |
| 4 + 4 | M3×8, M3×6 | Lid; LM2596 standoffs |
| 1 | Zip tie, ≤ 4 mm | Barrel jack in its boss |
| 4 | M4×16 + washers | Part B to Part A, seated in the 4 mm counterbores, so the 10 mm flange still takes M4×16. Use longer ones if you add spacers. |
| 1 + 1 | M5×25 + M5 nut | Down stop + jam nut |
| 1 + 1 | M3×8 + M3 nut | Collar set screw |

## 4. Printing

Every STL is exported in its print orientation. Drop it on the bed as it is.

| Part | Material | Notes |
|---|---|---|
| `frame` | PA6-CF | 120 × 118 × 214 mm, upright, motor lip on top, with the electronics box built in. Brim. Support under the up-stop block and inside the box under its roof (a 41 mm span). The box's underside, the corner fill and the flange's chamfer are all 45° and need none. |
| `pusher-arm`, `pad` | PA6-CF | Flat bottoms down |
| `piano-mount` | PA6-CF | 84 × 65 × 70 mm, on its front face. The tongue stands up. |
| `bellows-shelf`, `endstop-bracket`, `shaft-collar`, `5-8-mm-shaft-sleeve` | PA6-CF | 100 % infill |
| `electronics-box-lid`, `coupler-shield`, `driver-cap`, `tail-cap`, `spacer-4-mm` | PETG (black) | The lid must be PETG, not CF: the XIAO's antenna is behind it. Print the spacer as 2, 4 or 8 mm (scale Z) only if you need one. |
| `screw-bellows`, `pad-cushion`, `up-stop-bumper`, `down-stop-cap`, `back-pad` | **TPU 95A** (gray) | 0.2 mm, 2 walls, 20 mm/s, no retraction |

**PA6-CF:**
- Dry it at 80 °C for 8–12 h before printing.
- Use a hardened nozzle at 270–290 °C, a bed at 80–100 °C with glue, and an enclosure.

## 5. Tolerances (FDM, 0.4 nozzle)

| Feature | Modelled |
|---|---|
| M3 insert (Ktehloy 5 × 6) | Ø4.3 × 6.5 |
| M4 insert (ruthex 6.3 × 8.1) | Ø5.6 × 8.6 |
| M5 insert (Ktehloy 7 × 8) | Ø6.4 × 8.5 |
| Clearance M3 / M4 / M5 | Ø3.4 / 4.5 / 5.5 |
| Counterbore M3 / M4 | Ø6.2 / 7.8 |
| Deck screws | Ø4.6 clearance, 90° countersink Ø9.4 |
| Nut pocket in the arm (flange Ø22 + bellows ring Ø22) | Ø22.5 × 5.0 deep |
| T8 nut bore (below the pocket) / screw clearance | Ø10.5 / 9.6 |
| Nut flange screws | Ø2.6 pilot, 10 deep from the pocket floor |
| Bellows top ring in the shelf | Ø20.8 into 20.4 (TPU press fit) |
| Driver cap on the motor | 0.15 per side (push fit) |
| Motor pocket in the plate's lip (`motor_lip`, 8 deep) | 42.9 square with 4.5 chamfered corners, for the 42.3 front cap |
| Coupler shield channel | Ø25 round the Ø19 coupler |
| Barrel jack boss | Ø12.4 bore for the socket end, then a 13.4 × 14.4 pocket for the terminal block. Sized for the generic 38 × 14 × 13 female: **measure yours** and tell me if it differs. |
| XIAO cradle | 21 × 17.8 board flat against it. Ledges hold the ends, the long edges stay free for wires, and the lid stops it 0.5 mm off the USB-C. |
| Lid in its rebate | 0.2 per side, 2.5 deep, flush |
| Part B slot counterbores | 8.4 wide, 4 deep from the front |
| 5→8 sleeve | OD 7.9 in the 8 mm bore, ID 5.15 with a key for the shaft's flat |
| Endstop slot vs blade | 6.3 vs 2.0 |
| Cable openings | Every guide and pass-through is ≥ 10 × 8 mm, so an XH 3- or 6-pin plug goes through it |
| Part B slots | ±12 mm vertical |
| Pad slots | ±12 mm along the pedal |

## 6. Assembly

Set the inserts first: about 280 °C in PA6-CF, about 240 °C in PETG.

| Part | Inserts |
|---|---|
| Frame | 22 M3 (4 of them in the box: lid and LM2596), 2 M4 (KP08), 1 M5 (down stop) |
| Arm | 2 M3 (tail cap) |
| Pad | 2 M3 |
| Endstop bracket | 2 M3 |
| Part A | 4 M4 |

**Order of assembly:**
1. Bolt the rail to the spine. Slide the carriage on, keeping its plastic retainer in until
   it's on the rail.
2. Drop the nut into the pocket in the arm's top, body down, so the flange sits on the
   pocket floor. Lay the bellows' bottom ring on the flange; its top is now flush with the
   arm. Screw ring and flange down with four M3×12 (7 mm into the pilots). Bolt the arm to
   the carriage.
3. Fit the shelf, the KP08 (loosely), the printed collar on the screw above the shelf, and
   the screw:
   1. Feed it down through the plate's Ø10 hole, the KP08, the collar and the shelf.
   2. Turn it into the nut.
   3. Press the bellows' top ring into the shelf.
4. Screw the tail cap under the arm.
5. Push the 5→8 sleeve onto the motor shaft, key on the flat. Fit the coupler. Lower the
   motor into the pocket in the plate's lip, so its front cap sits sunk in it, with the
   6-pin connector toward the electronics box. Screw it from below and tighten the coupler.
   The two screws over the spine go in through side pockets under the plate: slip each
   screw in from the mechanism side, and turn it up with the short arm of an L-key.
6. **Align:**
   1. Run the arm through its full stroke by hand.
   2. Tighten the KP08 and nut screws at mid-stroke.
   3. Lock the collar up against the KP08's inner ring.
   4. Lube with dry PTFE.
   5. Unpowered, the arm must move with a steady few-kilogram push and no tight spots.
7. Slide the coupler shield on sideways from the pedal side, channel toward the spine, and screw it up
   into the plate with two M3×10 through its deep counterbores (a long 2.5 mm hex key
   reaches). Take it off again whenever you need the coupler or motor screws. Fit the
   endstop bracket, then the sensor (blade through
   the slot, not touching). Fit both stop bumpers and the M5 down stop with its TPU cap.
8. **Electronics** (the box is open on the lid side):
   1. LM2596 on its standoffs on the spine face, display facing out.
   2. Barrel jack: socket end down into the boss in the box floor, screws facing you. Zip
      tie it through the channel behind it.
   3. XIAO flat in its cradle at the top, parts facing you, USB-C down. Plug USB-C in here
      to flash it; the lid has to come off for that.
   4. The endstop cable comes straight through the spine's pass-through. The motor cable
      drops from its connector into the slot in the box's top.
   5. Screw the lid on (four M3×8).
9. Set the SERVO42C menu (§2). **Then** push the driver cap on.
10. Glue the TPU cushion under the pad, and bolt the pad on. Stick the TPU back pad on the
    back brace's face (thin VHB or CA).

## 7. Wiring

1. The 12 V brick plugs into the barrel jack under the box. Inside, the jack's two
   terminals go to a WAGO 221 (centre pin = +12 V on these, but check with a meter).
2. Feed the SERVO42C's V+/GND and the LM2596's input from that WAGO.
3. Set the LM2596 to **5.0 V**; its own display shows it. Seal the pot, then feed the
   XIAO's 5V and GND.
4. **Motor:** XIAO → SERVO42C EN / STP / DIR (or UART), with **10 kΩ from EN to GND**.
5. **Endstop:** XH cable → VCC 3.3 V, GND, SIG to a GPIO.
6. Choose the pins in the firmware session. Avoid C6 GPIO 4, 5, 8, 9 and 15.

## 8. Installing at the piano

1. Enter the measurements (§1), rebuild, and reprint what changed.
2. **Part A:** hold it under the pedal rail, to the right of the sustain pedal, with its
   left edge 56 mm right of the pedal's centre at the placeholder sizes (the model shows the
   exact place). Drill 3 mm pilots. Drive 4 deck screws up into the underside and 2 into the
   face.
3. **Part B:** hang it on Part A with 4 × M4×16 and washers through the slots.
   1. Home it: power up and let it find the endstop.
   2. Slide Part B until a 3 mm card just passes between the cushion and the pedal.
   3. Tighten the four bolts.
   4. Add spacer plates if it needs to stand further from the rail.
   5. The back pad should just touch the lower panel. If there's a gap, print the pad
      thicker; if it presses hard, thinner. It's there to brace, not to clamp.
4. **Pad:** slide it along the pedal in its slots to the press point, then tighten.
5. **Down stop:**
   1. Jog down until the dampers fully clear the strings.
   2. Set the M5 cap to touch the arm's wing there, plus 1 mm.
   3. Lock the jam nut.
   4. Check that the pedal itself is not bottomed out.
6. Secure the power lead, and fix the label.

## 9. Tests (pass = all of these)

1. **Power-off return:** at full press, unplug the brick. The dampers are back on the
   strings within 1 s, 10 out of 10 times.
2. **Back-drive margin:** the pedal's return force near the top of its travel is ≥ 1.5×
   the force to push the unpowered arm up (luggage scale). If not: re-align, lube, press
   closer to the rail, or fit the return spring.
3. **Stops:** drive into each stop at full current for 2 s. Nothing cracks or moves, and
   `Protect` releases.
4. **Bellows:** 50 full strokes. No binding, and the bellows never drags on the turning
   screw.
5. **Boot:** power-cycle and reset the C6 repeatedly. The pad never moves down on its own.
6. **Heat:** 10 × 30 s holds. The motor case stays under 60 °C.
7. **Link loss** (once the firmware exists): drop the tablet's Bluetooth mid-hold. The pedal
   is up within 2 s.
8. **Homing:** 20 times, repeating within 0.1 mm.

## 10. Open items

- **Every piano-side number is a placeholder** until §1 is measured.
- Check the left pedal's height (it looked lower in the scan), and that the T8 is 4-start
  (8 mm per turn).
- Renders for this note are still to come. Fusion had another design in front when this
  version was built.
- **Measure the barrel jack** (overall length, socket diameter and length, block width and
  height). The boss is drawn for the common 38 × 14 × 13 mm female; CENTROPOWER doesn't
  publish a drawing.
- The XIAO's outline (21 × 17.8) is Seeed's. Its thickness and part positions are from the
  standard XIAO layout; check the USB-C clears the lid when it's in.
- **Follow-up (its own session):** the C6 BLE firmware, the app link, `PEDAL_NODE_PCB.md`,
  and what replaces the hobby-servo code in `src/pedal.cpp`.

*Player Piano — © 2026 Steven Jin. Licensed under the MIT License.*
