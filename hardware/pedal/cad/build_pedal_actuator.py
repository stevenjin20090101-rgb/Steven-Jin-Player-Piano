# ============================================================================
#  Player Piano - ESP32-S3 self-playing acoustic piano
#  Copyright (c) 2026 Steven Jin <stevenjin20090101@gmail.com>
#  Original author & creator: Steven Jin.
#  Licensed under the MIT License (see LICENSE). This copyright and attribution
#  notice MUST be preserved in all copies or substantial portions of the work.
#  Authorship provenance (Ed25519 fingerprint): eab16a502f679465  - see PROVENANCE.md
# ============================================================================
# Sustain-pedal actuator — Fusion build script.
#
# Builds the whole actuator (printed parts, bought parts as reference bodies, the
# levelled piano scan, and a hidden print layout for the STLs) in the active Fusion
# design from the user parameters below. Run it from Fusion (Utilities > Scripts and
# Add-Ins > + > this file) or through the Fusion MCP. Re-running deletes what it made
# and builds it again: change a value in Modify > Change Parameters, re-run, export.
#
# Frame: X = the player's right, Y = into the piano (Y = 0 is the front face of the
# rail the pedals come through), Z = up from the floor, millimetres. The sustain
# pedal's press point is X = 0.
#
# The mechanism is left open on purpose (Steven, 2026-11-28); only what spins or can
# be fiddled with is covered: a TPU bellows over the lead screw, a cap on the screw's
# tail, a shield round the coupler, and a slip-on cap over the driver's buttons.
#
# Safety rules this geometry carries (hardware/pedal/BUILD.md, docs/PEDAL_NODE_PCB.md):
#  - the pad only rests on the pedal: nothing hooks it, so it can push but never hold;
#  - at home the pad is pad_gap above the pedal, so the idle unit loads nothing;
#  - both hard stops are frame-to-arm, inside the actuator; the down stop is set to
#    full damper lift + over_travel, short of the pedal's own bottom-out;
#  - the lead screw (Tr8x8, 4-start) is back-drivable; its push goes nut -> screw ->
#    8 mm collar -> KP08 bearing -> frame, never into the motor's bearings.

import math
import os
import tempfile
import adsk.core
import adsk.fusion

# --------------------------------------------------------------------------------
# Parameters: (name, default, unit, comment). Lengths in mm. Each becomes a Fusion
# user parameter; an existing parameter's value wins over the default here.
# --------------------------------------------------------------------------------
PARAMS = [
    # Piano interface — MEASURE THESE at the school piano. Placeholders come from the
    # Polycam scan at an assumed scale of 0.4 (the scan's true scale is 0.4-0.7).
    ("pedal_top",    95.0, "mm", "MEASURE: top of the sustain pedal at the press point, pedal up"),
    ("pedal_travel", 20.0, "mm", "MEASURE: press-point travel from pedal up to full damper lift"),
    ("press_y",     -55.0, "mm", "Press point, mm in front of the pedal rail (negative; -31 to -66)"),
    ("pedal_w",      34.0, "mm", "MEASURE: pedal width at the press point"),
    ("lip_z",        66.0, "mm", "MEASURE: bottom edge of the rail the pedals come through"),
    ("lip_depth",    35.0, "mm", "How far the hold-down tongue reaches under the rail"),
    # Actuator choices
    ("pad_gap",       3.0, "mm", "Pad clearance above the pedal at home (zero force idle)"),
    ("over_travel",   1.0, "mm", "Down stop sits this far past full damper lift"),
    ("up_margin",     2.5, "mm", "Home (endstop) to the hard up stop"),
    ("felt",          3.0, "mm", "Adhesive felt under the pad"),
    ("pad_x",        44.0, "mm", "Pad width across the pedal (grows to pedal_w + 10)"),
    ("pad_y",        30.0, "mm", "Pad depth along the pedal"),
    ("arm_h",        18.0, "mm", "Arm thickness"),
    ("spine_x",      62.0, "mm", "X of the rail-mounting face (grows with pedal_w)"),
    ("rail_y",      -40.0, "mm", "Y of the rail centreline"),
    ("vhb",           1.1, "mm", "VHB tape thickness (3M 5952)"),
    ("printer_z",   250.0, "mm", "Printer build height; a taller frame gets a riser"),
    ("scan_scale",    0.4, "",   "Scan scale = true pedal-tip height / 237"),
    ("scan_x_shift",  9.0, "mm", "Scan shift so the sustain pedal sits on X = 0"),
]

# Fit and fastener constants (FDM, 0.4 mm nozzle; see BUILD.md "Tolerances").
INS_M3 = (4.0, 6.0)      # heat-set insert M3 x 5.7 (OD 4.6): hole dia, depth
INS_M4 = (5.6, 8.5)      # heat-set insert M4 x 8.1 (OD 6.3)
INS_M5 = (6.4, 10.0)     # heat-set insert M5 x 9.5 (OD 7.1)
CLR_M3, CLR_M4, CLR_M5 = 3.4, 4.5, 5.5
CB_M3 = 6.2              # counterbore for an M3 socket head (5.5)

SCAN_OBJ = os.path.expanduser("~/Downloads/Steinway Paddle/Steinway Paddle.obj")
MM = 0.1                 # Fusion internal units are cm
ASM_NAME = "Sustain pedal actuator"
PRINT_NAME = "Print layout (STL)"
SCAN_NAME = "Piano scan (reference)"

app = adsk.core.Application.get()
tbm = adsk.fusion.TemporaryBRepManager.get()


# ------------------------------- geometry helpers --------------------------------
def P(x, y, z):
    return adsk.core.Point3D.create(x * MM, y * MM, z * MM)

def Vec(x, y, z):
    return adsk.core.Vector3D.create(x, y, z)

def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = min(x0, x1), max(x0, x1)
    y0, y1 = min(y0, y1), max(y0, y1)
    z0, z1 = min(z0, z1), max(z0, z1)
    obb = adsk.core.OrientedBoundingBox3D.create(
        P((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), Vec(1, 0, 0), Vec(0, 1, 0),
        (x1 - x0) * MM, (y1 - y0) * MM, (z1 - z0) * MM)
    return tbm.createBox(obb)

def cyl(p0, p1, d):
    return tbm.createCylinderOrCone(P(*p0), d / 2 * MM, P(*p1), d / 2 * MM)

def cone(x, y, z0, d0, z1, d1):
    return tbm.createCylinderOrCone(P(x, y, z0), d0 / 2 * MM, P(x, y, z1), d1 / 2 * MM)

def cylz(x, y, z0, z1, d):  return cyl((x, y, z0), (x, y, z1), d)
def cylx(y, z, x0, x1, d):  return cyl((x0, y, z), (x1, y, z), d)
def cyly(x, z, y0, y1, d):  return cyl((x, y0, z), (x, y1, z), d)

def U(a, *bs):
    for b in bs:
        tbm.booleanOperation(a, b, adsk.fusion.BooleanTypes.UnionBooleanType)
    return a

def D(a, *bs):
    for b in bs:
        tbm.booleanOperation(a, b, adsk.fusion.BooleanTypes.DifferenceBooleanType)
    return a

def halfspace(point, normal, size=4000.0):
    """A huge box filling the side of the plane through `point` that `normal` points to."""
    n = Vec(*normal); n.normalize()
    u = Vec(1, 0, 0) if abs(n.x) < 0.9 else Vec(0, 1, 0)
    u = u.crossProduct(n); u.normalize()        # u ⟂ n
    w = n.crossProduct(u)                       # u × w = n
    c = P(point[0] + n.x * size / 2, point[1] + n.y * size / 2, point[2] + n.z * size / 2)
    obb = adsk.core.OrientedBoundingBox3D.create(c, u, w, size * MM, size * MM, size * MM)
    return tbm.createBox(obb)

def wedge_xz(xa, za, xb, zb, y0, y1):
    """Right triangle in XZ (thickness along Y): right angle at (xa, za), legs to xb and zb."""
    body = box(xa, xb, y0, y1, za, zb)
    nx, nz = (zb - za), (xb - xa)               # normal to the hypotenuse
    if nx * (xa - xb) > 0:                      # make it point away from (xa, za)
        nx, nz = -nx, -nz
    return D(body, halfspace((xb, 0, za), (nx, 0, nz)))

def rbox_z(x0, x1, y0, y1, z0, z1, r):
    """Box with its four vertical edges rounded to radius r."""
    b = U(box(x0 + r, x1 - r, y0, y1, z0, z1), box(x0, x1, y0 + r, y1 - r, z0, z1))
    for (x, y) in ((x0 + r, y0 + r), (x1 - r, y0 + r), (x0 + r, y1 - r), (x1 - r, y1 - r)):
        U(b, cylz(x, y, z0, z1, 2 * r))
    return b

def slot_y(x, zc, half, y0, y1, d):
    """Slot through Y, elongated along Z by +-half."""
    return U(box(x - d / 2, x + d / 2, y0, y1, zc - half, zc + half),
             cyly(x, zc - half, y0, y1, d), cyly(x, zc + half, y0, y1, d))

def moved(body, dx=0.0, dy=0.0, dz=0.0):
    b = tbm.copy(body)
    m = adsk.core.Matrix3D.create()
    m.translation = Vec(dx * MM, dy * MM, dz * MM)
    tbm.transform(b, m)
    return b


# ------------------------------- parameters --------------------------------------
def read_params(design):
    ups = design.userParameters
    p = {}
    for name, default, unit, comment in PARAMS:
        up = ups.itemByName(name)
        if up is None:
            expr = ("%g %s" % (default, unit)) if unit else ("%g" % default)
            up = ups.add(name, adsk.core.ValueInput.createByString(expr), unit, comment)
        p[name] = up.value / MM if unit == "mm" else up.value
    return p


def layout(p):
    """Every derived position, from the parameters. Returns a dict (mm)."""
    L = dict(p)
    L["T"] = 12.0                                    # spine thickness
    L["pad_x"] = max(p["pad_x"], p["pedal_w"] + 10.0)
    # the arm's adapter (its -X face is S - 29) must clear the pedal by 4 mm
    S = max(p["spine_x"], p["pedal_w"] / 2 + 33.0); L["S"] = S
    Yr = p["rail_y"]; L["Yr"] = Yr
    Ys = Yr - 27.5; L["Ys"] = Ys                     # screw sits in front of the carriage
    Xs = S - 15.0; L["Xs"] = Xs                      # KP08 shaft height off its base = 15
    L["arm_bot"] = p["pedal_top"] + p["pad_gap"] + p["felt"]
    L["arm_top"] = L["arm_bot"] + p["arm_h"]
    # carriage bolts sit 10 mm either side of its centre; their counterbores (r 3.1)
    # stay clear above the arm so a hex key reaches them
    L["zc0"] = L["arm_top"] + 15.0
    L["car_z0"], L["car_z1"] = L["zc0"] - 22.75, L["zc0"] + 22.75
    L["ad_bot"], L["ad_top"] = L["arm_bot"], L["zc0"] + 23.0
    L["stroke"] = p["pad_gap"] + p["pedal_travel"] + p["over_travel"]
    L["up_stop"] = L["ad_top"] + p["up_margin"]
    L["down_stop"] = L["ad_bot"] - L["stroke"]
    # stops and the arm's wing sit beside the carriage on its +Y side
    L["st_y0"], L["st_y1"] = Yr + 14.0, Yr + 24.5
    L["wing_y0"], L["wing_y1"] = Yr + 14.5, Yr + 23.5
    L["ds_head_top"] = L["down_stop"] - 2.0          # 2 mm urethane bumper on top
    L["ds_block_top"] = L["ds_head_top"] - 5.0 - 4.0 - 2.0
    # endstop: TCST2103 hung arms-down over the wing, its length along X; a 2 mm blade
    # (thin in X) on the wing enters the slot at home
    L["blade_y"] = Yr + 19.0
    L["sens_x"] = S - 26.0
    L["flag_top"] = L["ad_top"] + 12.0
    L["axis"] = L["flag_top"] - 1.5
    L["sens_tip"] = L["axis"] - 2.6
    L["sens_top"] = L["sens_tip"] + 10.8
    L["eb_z0"] = L["sens_top"] + 1.6                 # endstop bracket underside
    L["eb_z1"] = L["eb_z0"] + 8.0
    # TPU bellows from the nut flange to the shelf: 14 mm when the arm is at the up stop
    L["bel_min"] = 14.0
    L["shelf_z0"] = L["ad_top"] + 3.5 + p["up_margin"] + L["bel_min"]
    L["shelf_z1"] = L["shelf_z0"] + 4.0
    # 8 mm collar under the KP08 bearing (it carries the push into the bearing)
    L["col_z0"] = L["shelf_z1"] + 1.0
    L["col_z1"] = L["col_z0"] + 9.0
    L["kp_z"] = L["col_z1"] + 7.25
    L["cp_z0"] = L["kp_z"] + 7.25 + 3.0
    L["cp_z1"] = L["cp_z0"] + 25.0
    L["mp_z0"] = L["cp_z1"] + 2.5
    L["mp_z1"] = L["mp_z0"] + 8.0
    L["mot_z1"] = L["mp_z1"] + 53.0
    L["scr_top"] = L["mp_z1"] - 23.0 - 0.5
    L["scr_bot"] = L["scr_top"] - 150.0
    L["rail_z1"] = L["kp_z"] - 7.5                   # rail top 1 mm under the KP08 base
    L["rail_z0"] = L["rail_z1"] - 150.0
    L["sp_front"] = Ys - 42.5
    L["sp_back"] = Yr + 28.0
    # a frame taller than the printer stands on a separate riser
    L["rz"] = max(0.0, L["mp_z1"] - p["printer_z"])
    return L


def place(L):
    """Positions several parts share (filled after layout)."""
    S, T, Yr, Ys, Xs, rz = L["S"], L["T"], L["Yr"], L["Ys"], L["Xs"], L["rz"]
    yb0, yb1 = L["sp_front"] + 5, L["sp_back"] - 6
    L["box_y"] = (yb0, yb1)
    L["box_z"] = (rz + 14.0, rz + 100.0)
    L["box_mounts"] = [(yb0 + 15, rz + 30.0), (yb0 + 15, rz + 85.0),
                       (yb1 - 15, rz + 30.0), (yb1 - 15, rz + 85.0)]
    L["lm_c"] = ((yb0 + yb1) / 2 - 8, rz + 42.0)
    L["lm_holes"] = [(L["lm_c"][0] - 15, L["lm_c"][1] + 7.5), (L["lm_c"][0] + 15, L["lm_c"][1] - 7.5)]
    L["xiao_y"], L["xiao_z"] = yb1 - 16.0, rz + 30.0
    L["jack_y"], L["jack_z"] = yb0 + 18.0, rz + 64.0
    L["ebox"] = (S + T + 1, S + T + 41)
    lb = max(L["lip_z"] + 30.0, rz + 20.0)
    L["lip_bolts_z"] = [lb, lb + 40.0]
    L["lip_top"] = lb + 60.0
    L["shelf_bolts"] = [(Ys - 8.0, L["shelf_z0"] + 9.0), (Ys + 8.0, L["shelf_z0"] + 9.0)]
    L["eb_bolts"] = [(L["blade_y"] - 5.0, L["eb_z1"] + 6.0), (L["blade_y"] + 5.0, L["eb_z1"] + 6.0)]
    L["cs_posts"] = [(Xs - 20.0, Ys - 20.5), (Xs - 20.0, Ys + 20.5)]   # coupler shield screws
    L["tail_ins"] = [(Xs - 10.0, Ys), (Xs + 10.0, Ys)]
    L["riser_bolts"] = [(S - 14.0, L["sp_front"] + 30.0), (S - 14.0, L["sp_back"] - 20.0),
                        (S + 30.0, (L["sp_front"] + L["sp_back"]) / 2)]


def check_layout(L):
    problems = []
    lowest_car = L["car_z0"] - L["stroke"]
    if lowest_car < L["rail_z0"] + 2:
        problems.append("carriage runs off the rail bottom (%.1f < %.1f)" % (lowest_car, L["rail_z0"]))
    if L["car_z1"] + L["up_margin"] > L["rail_z1"] - 2:
        problems.append("carriage runs off the rail top")
    if L["scr_bot"] > L["ad_top"] - L["stroke"] - 11.5 - 5:
        problems.append("lead screw too short for the stroke")
    if L["ds_block_top"] - 18 < L["rz"] + 10:
        problems.append("down-stop block hits the foot: pedal too low for this layout")
    py0, py1 = L["press_y"] - L["pad_y"] / 2, L["press_y"] + L["pad_y"] / 2
    if py0 < L["Ys"] - 14 or py1 > L["wing_y1"]:
        problems.append("press_y outside the arm's reach (%.0f..%.0f); move rail_y" %
                        (L["Ys"] - 14 + L["pad_y"] / 2, L["wing_y1"] - L["pad_y"] / 2))
    if L["sp_back"] > -8:
        problems.append("frame too close to the piano (sp_back %.1f)" % L["sp_back"])
    if L["mp_z1"] - L["rz"] > L["printer_z"]:
        problems.append("frame taller than the printer")
    return problems


# ------------------------------- the parts ---------------------------------------
def frame_body(L):
    """Spine, foot, motor plate, stops: one PA6-CF print, upright as assembled."""
    S, T, Yr, Ys, Xs, rz = L["S"], L["T"], L["Yr"], L["Ys"], L["Xs"], L["rz"]
    fr, bk = L["sp_front"], L["sp_back"]
    mp0, mp1 = L["mp_z0"], L["mp_z1"]
    f = box(S, S + T, fr, bk, rz, mp0)                                   # spine
    foot = box(S - 22, S + 44, fr, bk, rz, rz + 8)                       # foot, corners
    for (pt, n) in (((S - 22, fr + 6, 0), (-1, -1, 0)), ((S - 22, bk - 6, 0), (-1, 1, 0)),
                    ((S + 44, fr + 6, 0), (1, -1, 0)), ((S + 44, bk - 6, 0), (1, 1, 0))):
        D(foot, halfspace(pt, n))                                        # chamfered (looks)
    U(f, foot)
    for y0 in (fr, bk - 4):                                              # back ribs
        U(f, wedge_xz(S + T, rz + 8, S + 44, rz + 110, y0, y0 + 4))
    U(f, box(Xs - 27, S + T, Ys - 31.5, Ys + 31.5, mp0, mp1))            # motor plate
    for y0 in (Ys - 31.5, Ys + 28.5):                                    # plate webs
        U(f, wedge_xz(S, mp0, Xs - 27, mp0 - 30, y0, y0 + 3))
    # up stop: its underside is the stop face (2 mm urethane bumper under it)
    U(f, box(S - 12, S, L["st_y0"], L["st_y1"], L["up_stop"] + 2, L["up_stop"] + 14))
    # down-stop block: M5 screw + jam nut + bumper on top; 45 deg underside
    dt = L["ds_block_top"]
    ds = box(S - 12, S, L["st_y0"], L["st_y1"], dt - 18, dt)
    D(ds, halfspace((S, 0, dt - 18), (-1, 0, -1)))
    U(f, ds)
    # --- holes ---
    for k in range(6):                                                   # rail inserts
        z = L["rail_z0"] + 12.5 + 25 * k
        D(f, cylx(Yr, z, S - 0.1, S + INS_M3[1], INS_M3[0]))
    for y in (Ys - 21, Ys + 21):                                         # KP08 inserts M4
        D(f, cylx(y, L["kp_z"], S - 0.1, S + INS_M4[1], INS_M4[0]))
    for (y, z) in L["shelf_bolts"] + L["eb_bolts"]:                      # shelf, endstop
        D(f, cylx(y, z, S - 0.1, S + INS_M3[1], INS_M3[0]))
    # motor plate: boss pocket, shaft hole, 4 counterbored M3 from below
    D(f, cylz(Xs, Ys, mp1 - 2.4, mp1 + 1, 22.0 + 2 * 0.3))
    D(f, cylz(Xs, Ys, mp0 - 1, mp1 + 1, 10.0))
    for dx in (-15.5, 15.5):
        for dy in (-15.5, 15.5):
            D(f, cylz(Xs + dx, Ys + dy, mp0 - 1, mp1 + 1, CLR_M3))
            D(f, cylz(Xs + dx, Ys + dy, mp0 - 1, mp0 + 3.5, CB_M3))
    for (x, y) in L["cs_posts"]:                                         # coupler shield
        D(f, cylz(x, y, mp0 - 0.1, mp0 + INS_M3[1], INS_M3[0]))
    D(f, cylz(S - 6, (L["st_y0"] + L["st_y1"]) / 2, dt - INS_M5[1], dt + 1, INS_M5[0]))
    for (y, z) in L["box_mounts"]:                                       # electronics box
        D(f, cylx(y, z, S + T - INS_M3[1], S + T + 0.1, INS_M3[0]))
    for z in L["lip_bolts_z"]:                                           # lip bracket M4
        D(f, cyly(S + T / 2, z, bk - INS_M4[1], bk + 0.1, INS_M4[0]))
    if rz > 0:                                                           # riser bolts
        for (x, y) in L["riser_bolts"]:
            D(f, cylz(x, y, rz - 1, rz + 9, CLR_M4))
    # spare: two M3 inserts near the spine's front edge for an optional return-spring
    # bracket (BUILD.md §9 test 2)
    for y in (fr + 6.0, fr + 14.0):
        D(f, cylx(y, L["shelf_z0"] - 5.0, S - 0.1, S + INS_M3[1], INS_M3[0]))
    return f


def riser_body(L):
    """Hollow PETG block under the frame when a tall pedal makes the frame too tall."""
    S, rz = L["S"], L["rz"]
    fr, bk = L["sp_front"], L["sp_back"]
    r = D(box(S - 22, S + 44, fr, bk, 0, rz), box(S - 17, S + 39, fr + 5, bk - 5, -1, rz - 6))
    for (x, y) in L["riser_bolts"]:
        U(r, cylz(x, y, 0, rz, 12.0))
        D(r, cylz(x, y, rz - INS_M4[1], rz + 1, INS_M4[0]))
    return r


def arm_body(L):
    """Pusher arm: carriage adapter + nut boss + arm + pad + stop wing + endstop blade.
    One PA6-CF print, upright as assembled (its bottom face is flat)."""
    S, Yr, Ys, Xs = L["S"], L["Yr"], L["Ys"], L["Xs"]
    z0, z1 = L["ad_bot"], L["ad_top"]
    ax0 = Xs - 14                                       # adapter -X face
    a = box(ax0, S - 13, Ys - 14, L["wing_y1"], z0, z1)                 # over the carriage
    U(a, box(S - 13, S - 1, Ys - 14, Yr - 14.5, z0, z1))                 # nut boss beside it
    U(a, box(S - 13, S - 1, L["wing_y0"], L["wing_y1"], z0, z1))         # stop wing
    # arm + pad, with chamfered top edges and a rounded-off tip
    px0 = -L["pad_x"] / 2
    py0, py1 = L["press_y"] - L["pad_y"] / 2, L["press_y"] + L["pad_y"] / 2
    at = L["arm_top"]
    arm = box(px0, ax0 + 0.01, py0, py1, z0, at)
    D(arm, halfspace((0, py0, at - 3), (0, -1, 1)), halfspace((0, py1, at - 3), (0, 1, 1)),
           halfspace((px0, 0, at - 4), (-1, 0, 1)),
           halfspace((px0, py0 + 5, 0), (-1, -1, 0)), halfspace((px0, py1 - 5, 0), (-1, 1, 0)))
    U(a, arm)
    # endstop blade: 2 mm thick in X, on the wing, rising into the sensor's slot
    U(a, box(L["sens_x"] - 1.0, L["sens_x"] + 1.0, L["wing_y0"] + 0.5, L["wing_y1"] - 0.5,
             z1 - 0.01, L["flag_top"]))
    # --- holes ---
    D(a, cylz(Xs, Ys, z0 - 1, z1 + 1, 9.6))                              # screw clearance
    D(a, cylz(Xs, Ys, z1 - 12.0, z1 + 1, 10.2 + 2 * 0.15))               # nut body
    for k in range(4):                                                   # nut screws, self-tap
        ang = math.radians(45 + 90 * k)
        D(a, cylz(Xs + 8 * math.cos(ang), Ys + 8 * math.sin(ang), z1 - 10, z1 + 1, 2.6))
    for dy in (-10, 10):                                                 # carriage bolts
        for dz in (-10, 10):
            D(a, cylx(Yr + dy, L["zc0"] + dz, ax0 - 1, S - 12.9, CLR_M3))
            D(a, cylx(Yr + dy, L["zc0"] + dz, ax0 - 1, ax0 + 7.0, CB_M3))
    for (x, y) in L["tail_ins"]:                                         # tail cap inserts
        D(a, cylz(x, y, z0 - 0.1, z0 + INS_M3[1], INS_M3[0]))
    return a


def shelf_body(L):
    """L-bracket under the KP08: holds the bellows' top ring. PA6-CF, printed on its back."""
    S, Ys, Xs = L["S"], L["Ys"], L["Xs"]
    z0, z1 = L["shelf_z0"], L["shelf_z1"]
    b = U(box(S - 4, S, Ys - 14, Ys + 14, z0, z0 + 13),                  # tab on the spine
          box(Xs - 14, S - 4, Ys - 14, Ys + 14, z0, z1))                 # shelf
    D(b, cylz(Xs, Ys, z0 - 1, z1 + 1, 12.0))
    D(b, cylz(Xs, Ys, z0 - 1, z0 + 2.5, 20.4))                           # bellows top ring
    for (y, z) in L["shelf_bolts"]:
        D(b, cylx(y, z, S - 5, S + 1, CLR_M3))
    return b


def endstop_bracket_body(L):
    """L-bracket the TCST2103 hangs under. PA6-CF, printed on its back."""
    S, by = L["S"], L["blade_y"]
    z0, z1 = L["eb_z0"], L["eb_z1"]
    b = U(box(S - 4, S, by - 9, by + 9, z0, z1 + 12),
          box(L["sens_x"] - 17.5, S - 4, by - 9, by + 9, z0, z1))
    for dx in (-9.5, 9.5):
        D(b, cylz(L["sens_x"] + dx, by, z0 - 0.1, z0 + INS_M3[1], INS_M3[0]))
    for (y, z) in L["eb_bolts"]:
        D(b, cylx(y, z, S - 5, S + 1, CLR_M3))
    return b


def bellows_body(L, length, z0, n=6):
    """TPU bellows round the lead screw. Bottom ring (clamped under the nut screws),
    n folds, top ring (pressed into the shelf). Overall `length` from z0."""
    x, y = L["Xs"], L["Ys"]
    rb, rt = 1.5, 2.5                         # ring heights
    zz0, zz1 = z0 + rb, z0 + length - rt
    pitch = (zz1 - zz0) / n
    w = 1.1                                   # radial offset ~0.8 mm normal wall at 45°
    outer = U(cylz(x, y, z0, zz0 + 0.01, 22.0), cylz(x, y, zz1 - 0.01, z0 + length, 20.8))
    inner = U(cylz(x, y, z0 - 1, zz0 + 0.02, 9.0), cylz(x, y, zz1 - 0.02, z0 + length + 1, 10.0))
    for i in range(n):
        za, zm, zb = zz0 + i * pitch, zz0 + (i + 0.5) * pitch, zz0 + (i + 1) * pitch
        U(outer, cone(x, y, za, 15.0, zm, 20.0), cone(x, y, zm, 20.0, zb, 15.0))
        U(inner, cone(x, y, za - 0.01, 15.0 - 2 * w, zm, 20.0 - 2 * w),
                 cone(x, y, zm, 20.0 - 2 * w, zb + 0.01, 15.0 - 2 * w))
    D(outer, inner)
    for k in range(4):                        # holes for the nut's flange screws
        ang = math.radians(45 + 90 * k)
        D(outer, cylz(x + 8 * math.cos(ang), y + 8 * math.sin(ang), z0 - 1, zz0 + 0.5, CLR_M3))
    return outer


def tail_cap_body(L):
    """Cup round the lead screw's tail, screwed under the arm; it moves with the arm."""
    Xs, Ys, z0 = L["Xs"], L["Ys"], L["ad_bot"]
    depth = (z0 - L["scr_bot"]) + 3.0
    c = U(rbox_z(Xs - 14, Xs + 14, Ys - 7, Ys + 7, z0 - 3, z0, 3.0),
          cylz(Xs, Ys, z0 - 3 - depth - 2, z0 - 2.9, 16.0))
    D(c, cylz(Xs, Ys, z0 - 3 - depth, z0 + 1, 11.0))
    for (x, y) in L["tail_ins"]:
        D(c, cylz(x, y, z0 - 4, z0 + 1, CLR_M3))
    return c


def coupler_shield_body(L):
    """Clear-of-everything shield round the coupler: a C open toward the spine,
    screwed up into the motor plate. PETG."""
    S, Ys, Xs = L["S"], L["Ys"], L["Xs"]
    z0, z1 = L["kp_z"] + 8.0, L["mp_z0"]
    w = 2.0
    y0, y1 = Ys - 25.0, Ys + 25.0                   # inside the plate webs (Ys -+ 28.5)
    x0 = Xs - 25.0
    c = D(rbox_z(x0, S - 1, y0, y1, z0, z1, 6.0), rbox_z(x0 + w, S + 5, y0 + w, y1 - w, z0 - 1, z1 + 1, 4.0))
    for (x, y) in L["cs_posts"]:                    # ears, screwed up into the plate
        U(c, cylz(x, y, z1 - 6, z1, 8.0))
        D(c, cylz(x, y, z1 - 7, z1 + 1, CLR_M3))
    return c


def driver_cap_body(L):
    """Slip-on cap over the SERVO42C's driver (OLED and menu buttons). PETG."""
    Xs, Ys, z1 = L["Xs"], L["Ys"], L["mot_z1"]
    a = 42.3 / 2 + 0.15                               # snug push fit on the motor body
    w = 2.0
    c = D(rbox_z(Xs - a - w, Xs + a + w, Ys - a - w, Ys + a + w, z1 - 24, z1 + w, 4.0),
          rbox_z(Xs - a, Xs + a, Ys - a, Ys + a, z1 - 25, z1, 2.0))
    # opening for the 6-pin power/control connector and its cable (+X side)
    D(c, box(Xs + a - 1, Xs + a + w + 1, Ys - 10, Ys + 10, z1 - 25, z1 - 1))
    D(c, halfspace((Xs, Ys - a - w, z1 + w - 2.5), (0, -1, 1)),
         halfspace((Xs, Ys + a + w, z1 + w - 2.5), (0, 1, 1)),
         halfspace((Xs - a - w, Ys, z1 + w - 2.5), (-1, 0, 1)),
         halfspace((Xs + a + w, Ys, z1 + w - 2.5), (1, 0, 1)))
    return c


def lip_bracket_body(L):
    """L-bracket: plate stuck to the pedal rail's face, tongue pressed up under it.
    PA6-CF, printed lying on its spine-side face."""
    S, T, bk, v = L["S"], L["T"], L["sp_back"], L["vhb"]
    x0, x1 = S - 6, S + 44
    zt = L["lip_z"] - v                      # tongue top
    b = box(x0, x1, bk, -v, zt - 8, L["lip_top"])                       # plate
    U(b, box(x0, x1, bk, L["lip_depth"], zt - 8, zt))                    # tongue
    for z in L["lip_bolts_z"]:
        D(b, slot_y(S + T / 2, z, 8.0, bk - 1, -v + 1, CLR_M4))
    return b


def ebox_bodies(L):
    """Electronics box (XIAO ESP32C6, LM2596, jack) and its lid. PETG."""
    x0, x1 = L["ebox"]
    y0, y1 = L["box_y"]
    z0, z1 = L["box_z"]
    w = 2.5
    bx = D(box(x0, x1, y0, y1, z0, z1), box(x0 + w, x1 + 1, y0 + w, y1 - w, z0 + w, z1 - w))
    corners = [(y0 + 6, z0 + 6), (y0 + 6, z1 - 6), (y1 - 6, z0 + 6), (y1 - 6, z1 - 6)]
    for (y, z) in corners:                                               # lid bosses
        U(bx, cylx(y, z, x0 + w - 0.1, x1, 8.0))
        D(bx, cylx(y, z, x1 - INS_M3[1], x1 + 0.1, INS_M3[0]))
    for (y, z) in L["box_mounts"]:                                       # to the spine
        D(bx, cylx(y, z, x0 - 0.1, x0 + w + 0.1, CLR_M3))
    for (y, z) in L["lm_holes"]:                                         # LM2596 standoffs
        U(bx, cylx(y, z, x0 + w - 0.1, x0 + w + 6.0, 7.0))
        D(bx, cylx(y, z, x0 + w + 6.0 - INS_M3[1], x0 + w + 6.1, INS_M3[0]))
    cx0, cx1 = x1 - 22.0, x1 - 0.3                                       # XIAO cradle
    U(bx, box(cx0, cx1, L["xiao_y"] - 11.0, L["xiao_y"] + 11.0, z0 + w - 0.1, L["xiao_z"]))
    D(bx, box(x1 - 21.4 - 0.3, x1 - 0.3 + 0.1, L["xiao_y"] - 8.95, L["xiao_y"] + 8.95,
              L["xiao_z"] - 2.2, L["xiao_z"] + 1))
    for y in (y1 - 22, y0 + 10):                                         # cable holes
        D(bx, cylz(x0 + 20, y, z1 - w - 1, z1 + 1, 8.0))
    lid = box(x1, x1 + w, y0 + 0.5, y1 - 0.5, z0 + 0.5, z1 - 0.5)
    for (y, z) in corners:
        D(lid, cylx(y, z, x1 - 1, x1 + w + 1, CLR_M3))
    D(lid, cylx(L["jack_y"], L["jack_z"], x1 - 1, x1 + w + 1, 11.2))     # DC jack
    D(lid, box(x1 - 1, x1 + w + 1, L["xiao_y"] - 5, L["xiao_y"] + 5,
               L["xiao_z"] - 1.2, L["xiao_z"] + 3.8))                     # USB-C
    return bx, lid


def bought_bodies(L):
    """Reference bodies for the bought parts, at home position: name -> (body, look, moves)."""
    S, Yr, Ys, Xs = L["S"], L["Yr"], L["Ys"], L["Xs"]
    mp1 = L["mp_z1"]
    out = {}
    # NEMA17 body: 42.3 square with its usual chamfered vertical edges
    m = box(Xs - 21.15, Xs + 21.15, Ys - 21.15, Ys + 21.15, mp1, mp1 + 39)
    for sx in (-1, 1):
        for sy in (-1, 1):
            D(m, halfspace((Xs + sx * 21.15, Ys + sy * (21.15 - 4.0), 0), (sx, sy, 0)))
    U(m, cylz(Xs, Ys, mp1 - 2.0, mp1 + 0.01, 22.0), cylz(Xs, Ys, mp1 - 23, mp1 - 1.9, 5.0))
    out["SERVO42C motor"] = (m, "Paint - Enamel Glossy (Dark Grey)", False)
    # driver board 39 x 39 behind it; the 6-pin connector sticks out 6 mm past the body
    drv = box(Xs - 19.5, Xs + 19.5, Ys - 19.5, Ys + 19.5, mp1 + 39, mp1 + 53)
    U(drv, box(Xs + 19.5, Xs + 27.15, Ys - 8.5, Ys + 8.5, mp1 + 41, mp1 + 51))
    out["SERVO42C driver"] = (drv, "Plastic - Glossy (Green)", False)
    cp = D(cylz(Xs, Ys, L["cp_z0"], L["cp_z1"], 19.0),
           cylz(Xs, Ys, L["cp_z1"] - 12.5, L["cp_z1"] + 1, 5.0),
           cylz(Xs, Ys, L["cp_z0"] - 1, L["cp_z1"] - 12.5, 8.0))
    out["Coupler 5x8 D19 L25"] = (cp, "Aluminum - Satin", False)
    kp = U(box(S - 5, S, Ys - 27.5, Ys + 27.5, L["kp_z"] - 6.5, L["kp_z"] + 6.5),
           cylz(Xs, Ys, L["kp_z"] - 7.25, L["kp_z"] + 7.25, 28.0))
    D(kp, cylz(Xs, Ys, L["kp_z"] - 9, L["kp_z"] + 9, 8.0))
    out["KP08 pillow block"] = (kp, "Aluminum - Satin", False)
    out["Shaft collar 8 mm"] = (D(cylz(Xs, Ys, L["col_z0"], L["col_z1"], 16.0),
                                  cylz(Xs, Ys, L["col_z0"] - 1, L["col_z1"] + 1, 8.0)),
                                "Steel - Satin", False)
    out["T8 lead screw Tr8x8"] = (cylz(Xs, Ys, L["scr_bot"], L["scr_top"], 8.0), "Stainless Steel - Satin", False)
    nut = D(U(cylz(Xs, Ys, L["ad_top"], L["ad_top"] + 3.5, 22.0),
              cylz(Xs, Ys, L["ad_top"] - 11.5, L["ad_top"] + 0.01, 10.2)),
            cylz(Xs, Ys, L["ad_top"] - 13, L["ad_top"] + 5, 8.0))
    out["T8 brass nut"] = (nut, "Brass - Polished", True)
    out["MGN12 rail 150"] = (box(S - 8, S, Yr - 6, Yr + 6, L["rail_z0"], L["rail_z1"]), "Steel - Satin", False)
    car = D(box(S - 13, S - 3, Yr - 13.5, Yr + 13.5, L["car_z0"], L["car_z1"]),
            box(S - 8.2, S, Yr - 6.2, Yr + 6.2, L["car_z0"] - 1, L["car_z1"] + 1))
    out["MGN12H carriage"] = (car, "Steel - Satin", True)
    # endstop TCST2103 module, arms down, slot across X
    sx, sy = L["sens_x"], L["blade_y"]
    sb = D(box(sx - 12.25, sx + 12.25, sy - 3.15, sy + 3.15, L["sens_tip"], L["sens_top"]),
           box(sx - 1.55, sx + 1.55, sy - 4, sy + 4, L["sens_tip"] - 1, L["sens_tip"] + 7.7))
    U(sb, box(sx - 16.5, sx + 16.5, sy - 5.1, sy + 5.1, L["sens_top"], L["sens_top"] + 1.6))
    out["Optical endstop TCST2103"] = (sb, "Plastic - Matte (Black)", False)
    ys = (L["st_y0"] + L["st_y1"]) / 2
    out["Up-stop bumper"] = (cylz(S - 6, ys, L["up_stop"], L["up_stop"] + 2, 8.0), "Rubber - Soft", False)
    ds = U(cylz(S - 6, ys, L["ds_block_top"] - 10, L["ds_head_top"] - 5, 5.0),
           cylz(S - 6, ys, L["ds_head_top"] - 5, L["ds_head_top"], 8.5),
           cylz(S - 6, ys, L["ds_block_top"] + 2, L["ds_block_top"] + 6, 9.2),
           cylz(S - 6, ys, L["ds_head_top"], L["down_stop"], 8.0))
    out["Down-stop M5 screw + bumper"] = (ds, "Stainless Steel - Satin", False)
    py0, py1 = L["press_y"] - L["pad_y"] / 2, L["press_y"] + L["pad_y"] / 2
    out["Felt pad 3 mm"] = (box(-L["pad_x"] / 2 + 3, L["pad_x"] / 2 - 3, py0 + 2, py1 - 2,
                                L["arm_bot"] - L["felt"], L["arm_bot"]), "Rubber - Soft", True)
    v = L["vhb"]
    out["VHB under the rail"] = (box(S - 6, S + 44, 0, L["lip_depth"], L["lip_z"] - v, L["lip_z"]),
                                 "Plastic - Matte (Blue)", False)
    out["VHB on the rail face"] = (box(S - 6, S + 44, -v, 0, L["lip_z"], L["lip_top"]),
                                   "Plastic - Matte (Blue)", False)
    xb1 = L["ebox"][1]
    out["Seeed XIAO ESP32C6"] = (U(box(xb1 - 21.3, xb1 - 0.3, L["xiao_y"] - 8.75, L["xiao_y"] + 8.75,
                                       L["xiao_z"] - 2.0, L["xiao_z"] - 0.8),
                                   box(xb1 - 7.8, xb1 + 0.6, L["xiao_y"] - 4.5, L["xiao_y"] + 4.5,
                                       L["xiao_z"] - 0.8, L["xiao_z"] + 2.4)),
                                 "Plastic - Glossy (Blue)", False)
    x0b = L["ebox"][0] + 2.5 + 6.0
    lc = L["lm_c"]
    lm = U(box(x0b, x0b + 1.6, lc[0] - 21.5, lc[0] + 21.5, lc[1] - 10.5, lc[1] + 10.5),
           box(x0b + 1.6, x0b + 14, lc[0] - 16, lc[0] + 16, lc[1] - 9, lc[1] + 9))
    out["LM2596 buck (set 5.0 V, sealed)"] = (lm, "Plastic - Glossy (Blue)", False)
    out["DC jack 5.5x2.1 panel"] = (U(cylx(L["jack_y"], L["jack_z"], xb1 - 14, xb1 + 2.5, 10.8),
                                      cylx(L["jack_y"], L["jack_z"], xb1 + 2.5, xb1 + 4.5, 13.5)),
                                    "Plastic - Matte (Black)", False)
    return out


def pedal_placeholder(L):
    w = L["pedal_w"]
    return box(-w / 2, w / 2, L["press_y"] - 15, 20, L["pedal_top"] - 14, L["pedal_top"])


# ------------------------------- the scan ----------------------------------------
def ensure_scan(design, scale, x_shift):
    """(Re)import the levelled Polycam scan at `scale` if it isn't there at that scale."""
    root = design.rootComponent
    tag = "%.4f,%.2f" % (scale, x_shift)
    old = None
    for i in range(root.occurrences.count):
        o = root.occurrences.item(i)
        if o.component.name == SCAN_NAME:
            old = o
    if old is not None:
        a = old.component.attributes.itemByName("pedal", "scan")
        if a is not None and a.value == tag:
            return "scan kept (scale %.3f)" % scale
    if not os.path.exists(SCAN_OBJ):
        return "scan not found at %s; skipped" % SCAN_OBJ
    th = math.radians(121.39)
    c, s = math.cos(th), math.sin(th)
    uh, wh, yh = (c, 0.0, s), (-s, 0.0, c), (0.0, 1.0, 0.0)
    a_, b_, cw = 0.0496, -0.04617, 0.02047
    u_face = -0.215
    def add(*vs): return tuple(sum(v[i] for v in vs) for i in range(3))
    def mul(k, v): return tuple(k * x for x in v)
    def dot(p, q): return sum(p[i] * q[i] for i in range(3))
    def cross(p, q): return (p[1]*q[2] - p[2]*q[1], p[2]*q[0] - p[0]*q[2], p[0]*q[1] - p[1]*q[0])
    def norm(v):
        n = math.sqrt(dot(v, v)); return mul(1 / n, v)
    zh = norm(add(yh, mul(-b_, uh), mul(-cw, wh)))
    right = mul(-1, wh)
    xh = norm(add(right, mul(-dot(right, zh), zh)))
    yh2 = cross(zh, xh)
    origin = add(mul(u_face, uh), mul(a_ + b_ * u_face, yh))
    k = 1000.0 * scale
    tmp = os.path.join(tempfile.gettempdir(), "pedal_scan_levelled.obj")
    with open(SCAN_OBJ, encoding="utf-8", errors="replace") as f, open(tmp, "w") as o:
        for line in f:
            if line.startswith("v "):
                p = tuple(float(t) for t in line.split()[1:4])
                d = add(p, mul(-1, origin))
                o.write("v %.2f %.2f %.2f\n" % (dot(d, xh) * k + x_shift, dot(d, yh2) * k, dot(d, zh) * k))
            elif line.startswith("f "):
                o.write("f " + " ".join(t.split("/")[0] for t in line.split()[1:]) + "\n")
    if old is not None:
        old.deleteMe()
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = SCAN_NAME
    bf = comp.features.baseFeatures.add()
    bf.startEdit()
    comp.meshBodies.add(tmp, adsk.fusion.MeshUnits.MillimeterMeshUnit, bf)
    bf.finishEdit()
    comp.meshBodies.item(0).name = "Steinway pedal scan (scale %.3f)" % scale
    comp.attributes.add("pedal", "scan", tag)
    return "scan imported at scale %.3f" % scale


# ------------------------------- assembly ----------------------------------------
def add_part(parent, name, bodies, light=True):
    """bodies: list of (temp_body, appearance_name, body_name)."""
    occ = parent.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = name
    bf = comp.features.baseFeatures.add()
    bf.startEdit()
    for (b, _, _) in bodies:
        comp.bRepBodies.add(b, bf)
    bf.finishEdit()
    lib = app.materialLibraries.itemByName("Fusion Appearance Library")
    design = adsk.fusion.Design.cast(app.activeProduct)
    for i, (_, apname, bname) in enumerate(bodies):
        body = comp.bRepBodies.item(i)
        body.name = bname
        # once a library appearance has been used it lives in the design; reuse that copy
        ap = None
        if apname:
            ap = design.appearances.itemByName(apname) or lib.appearances.itemByName(apname)
        if ap is not None:
            body.appearance = ap
    occ.isLightBulbOn = light
    return occ


def delete_old(root):
    for name in (ASM_NAME, PRINT_NAME):
        for i in range(root.occurrences.count - 1, -1, -1):
            o = root.occurrences.item(i)
            if o.component.name == name:
                o.deleteMe()


def interference(parts, L):
    """parts: list of (name, temp_body, moves). Checks home, up stop and down stop."""
    report = []
    states = [("home", 0.0), ("up stop", L["up_margin"]), ("down stop", -L["stroke"])]
    skip = {frozenset(("MGN12H carriage", "MGN12 rail 150"))}
    for sname, dz in states:
        placed = [(n, moved(b, dz=dz) if mv else b, mv) for (n, b, mv) in parts]
        for i in range(len(placed)):
            for j in range(i + 1, len(placed)):
                ni, bi, mi = placed[i]
                nj, bj, mj = placed[j]
                if not (mi or mj) or frozenset((ni, nj)) in skip:
                    continue
                if sname == "down stop" and "Sustain pedal" in (ni + nj):
                    continue                       # the pedal moves with the pad there
                a = tbm.copy(bi)
                ok = tbm.booleanOperation(a, tbm.copy(bj), adsk.fusion.BooleanTypes.IntersectionBooleanType)
                if ok and a.faces.count > 0 and a.volume > 5e-4:
                    report.append("%s: %s x %s = %.1f mm3" % (sname, ni, nj, a.volume * 1000))
    stat = [(n, b) for (n, b, mv) in parts if not mv]
    for i in range(len(stat)):
        for j in range(i + 1, len(stat)):
            a = tbm.copy(stat[i][1])
            ok = tbm.booleanOperation(a, tbm.copy(stat[j][1]), adsk.fusion.BooleanTypes.IntersectionBooleanType)
            if ok and a.faces.count > 0 and a.volume > 5e-4:
                report.append("static: %s x %s = %.1f mm3" % (stat[i][0], stat[j][0], a.volume * 1000))
    return report


# how each printed part lies on the bed: rotation (axis, degrees) or None
PRINT_POSE = {
    "Lip bracket": ((1, 0, 0), 90),          # on its spine-side face; tongue stands up
    "Electronics box": ((0, 1, 0), -90),     # opening up
    "Electronics box lid": ((0, 1, 0), -90),
    "Bellows shelf": ((0, 1, 0), 90),        # on the face that meets the spine
    "Endstop bracket": ((0, 1, 0), 90),
    "Tail cap": ((1, 0, 0), 180),            # flange on the bed
    "Coupler shield": ((1, 0, 0), 180),      # top on the bed
    "Driver cap": ((1, 0, 0), 180),          # top on the bed
    "Riser": ((1, 0, 0), 180),               # top plate on the bed
}

def print_pose(name, body):
    """Copy of a printed part turned to its print orientation, resting on Z = 0."""
    b = tbm.copy(body)
    pose = PRINT_POSE.get(name)
    if pose:
        m = adsk.core.Matrix3D.create()
        m.setToRotation(math.radians(pose[1]), Vec(*pose[0]), P(0, 0, 0))
        tbm.transform(b, m)
    bb = b.boundingBox
    t = adsk.core.Matrix3D.create()
    t.translation = Vec(-bb.minPoint.x, -bb.minPoint.y, -bb.minPoint.z)
    tbm.transform(b, t)
    return b


def run(_context):
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    p = read_params(design)
    L = layout(p)
    place(L)
    problems = check_layout(L)
    for msg in problems:
        print("LAYOUT PROBLEM:", msg)
    print(ensure_scan(design, p["scan_scale"], p["scan_x_shift"]))

    delete_old(root)
    asm_occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    asm = asm_occ.component
    asm.name = ASM_NAME

    ebox, lid = ebox_bodies(L)
    bel_home = bellows_body(L, L["shelf_z0"] + 2.5 - (L["ad_top"] + 3.5), L["ad_top"] + 3.5)
    CF, PG, TPU = "Plastic - Matte (Black)", "Plastic - Matte (Gray)", "Rubber - Hard"
    printed = [
        ("Frame", frame_body(L), CF, "PA6-CF", False),
        ("Pusher arm", arm_body(L), CF, "PA6-CF", True),
        ("Lip bracket", lip_bracket_body(L), CF, "PA6-CF", False),
        ("Bellows shelf", shelf_body(L), CF, "PA6-CF", False),
        ("Endstop bracket", endstop_bracket_body(L), CF, "PA6-CF", False),
        ("Electronics box", ebox, PG, "PETG", False),
        ("Electronics box lid", lid, PG, "PETG", False),
        ("Tail cap", tail_cap_body(L), CF, "PETG", True),
        ("Coupler shield", coupler_shield_body(L), CF, "PETG", False),
        ("Driver cap", driver_cap_body(L), CF, "PETG", False),
    ]
    if L["rz"] > 0:
        printed.append(("Riser", riser_body(L), PG, "PETG", False))
    for (n, b, ap, mat, _) in printed:
        add_part(asm, "%s (print, %s)" % (n, mat), [(tbm.copy(b), ap, n)])
    add_part(asm, "Screw bellows (print, TPU 95A)", [(tbm.copy(bel_home), TPU, "Screw bellows")])
    bought = bought_bodies(L)
    for n, (b, ap, _) in bought.items():
        add_part(asm, n + " (buy)", [(tbm.copy(b), ap, n)])
    pedal = pedal_placeholder(L)
    add_part(asm, "Sustain pedal (placeholder from scan)", [(tbm.copy(pedal), "Brass - Matte", "Sustain pedal")])

    # interference (the bellows flexes, so it is left out)
    parts = [(n, b, mv) for (n, b, _, _, mv) in printed]
    parts += [(n, b, mv) for n, (b, _, mv) in bought.items()]
    parts += [("Sustain pedal", pedal, False)]
    rep = interference(parts, L)

    # print layout (hidden) for the STL export; the bellows prints at its free length
    pocc = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    pcomp = pocc.component
    pcomp.name = PRINT_NAME
    prints = [(n, b, ap) for (n, b, ap, _, _) in printed]
    prints.append(("Screw bellows", bellows_body(L, 34.0, 0.0), TPU))
    x = 0.0
    for (n, b, ap) in prints:
        pb = print_pose(n, b)
        bb = pb.boundingBox
        t = adsk.core.Matrix3D.create()
        t.translation = Vec(x * MM, 0, 0)
        tbm.transform(pb, t)
        add_part(pcomp, n, [(pb, ap, n)])
        x += (bb.maxPoint.x - bb.minPoint.x) / MM + 20
    pocc.isLightBulbOn = False

    print("parameters:", ", ".join("%s=%g" % (k, p[k]) for k, _, _, _ in PARAMS))
    for k in ("S", "arm_bot", "zc0", "ad_top", "stroke", "up_stop", "down_stop", "shelf_z0",
              "kp_z", "mp_z0", "mot_z1", "rail_z0", "rail_z1", "scr_bot", "scr_top", "rz"):
        print("  %-10s %7.1f" % (k, L[k]))
    for (n, b, ap) in prints:
        pb = print_pose(n, b)
        bb = pb.boundingBox
        print("  print %-20s %5.0f x %5.0f x %5.0f mm  %6.1f cm3" % (
            n, (bb.maxPoint.x - bb.minPoint.x) / MM, (bb.maxPoint.y - bb.minPoint.y) / MM,
            (bb.maxPoint.z - bb.minPoint.z) / MM, b.volume))
    print("interference:", "none" if not rep else "")
    for r in rep:
        print("  ", r)
    print("layout problems:", "none" if not problems else len(problems))


def export(out_dir):
    """STL per printed part (print orientation), STEP of the assembly, f3d archive."""
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    em = design.exportManager
    stl_dir = os.path.join(out_dir, "stl")
    os.makedirs(stl_dir, exist_ok=True)
    for f in os.listdir(stl_dir):                    # parts may have been renamed/removed
        if f.endswith(".stl"):
            os.remove(os.path.join(stl_dir, f))
    pr = asmc = None
    for i in range(root.occurrences.count):
        o = root.occurrences.item(i)
        if o.component.name == PRINT_NAME:
            pr = o.component
        if o.component.name == ASM_NAME:
            asmc = o.component
    names = []
    for i in range(pr.occurrences.count):
        comp = pr.occurrences.item(i).component
        body = comp.bRepBodies.item(0)
        fn = os.path.join(stl_dir, comp.name.lower().replace(" ", "-") + ".stl")
        opt = em.createSTLExportOptions(body, fn)
        opt.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
        opt.isBinaryFormat = True
        em.execute(opt)
        names.append(fn)
    step = os.path.join(out_dir, "pedal-actuator.step")
    em.execute(em.createSTEPExportOptions(step, asmc))
    f3d = os.path.join(out_dir, "pedal-actuator.f3d")
    em.execute(em.createFusionArchiveExportOptions(f3d))
    for n in names + [step, f3d]:
        print(os.path.relpath(n, out_dir), os.path.getsize(n))
