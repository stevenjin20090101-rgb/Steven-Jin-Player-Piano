# ============================================================================
#  Player Piano - ESP32-S3 self-playing acoustic piano
#  Copyright (c) 2026 Steven Jin <stevenjin20090101@gmail.com>
#  Original author & creator: Steven Jin.
#  Licensed under the MIT License (see LICENSE). This copyright and attribution
#  notice MUST be preserved in all copies or substantial portions of the work.
#  Authorship provenance (Ed25519 fingerprint): eab16a502f679465  - see PROVENANCE.md
# ============================================================================
# Sustain-pedal actuator — Fusion build script (CAD v3).
#
# Builds the whole actuator in the active Fusion design from the user parameters:
#   Part A  "Piano mount"  screwed with countersunk deck screws up into the pedal rail's
#           underside and into its face; carries four M4 heat-set inserts.
#   Part B  "Actuator"     hangs from Part A on M4 bolts through vertical slots (+-12 mm)
#           — nothing touches the floor, so the floor height doesn't matter.
# plus every bought part modelled from its listing (SERVO42C, Tr8x8 lead screw with a
# real 4-start thread, MGN12 rail and MGN12H carriage, KP08, coupler, MakerHawk optical
# endstop, XIAO ESP32C6, LM2596 with voltmeter), the heat-set inserts (gold), and two
# Fusion joints: the carriage slides through its stroke, the actuator slides on the mount.
#
# Run it from Fusion (Utilities > Scripts and Add-Ins) or the Fusion MCP. Re-running
# deletes what it made and builds it again: change a value in Modify > Change
# Parameters, re-run, export().
#
# Frame: X = the player's right, Y = into the piano (Y = 0 is the front face of the
# pedal rail), Z = up from the floor, mm. The sustain pedal's press point is X = 0.
#
# Safety rules this geometry carries (hardware/pedal/BUILD.md):
#  - the pad only rests on the pedal: nothing hooks it, so it can push but never hold;
#  - at home the pad is pad_gap above the pedal, so the idle unit loads nothing;
#  - both hard stops are frame-to-arm, inside the actuator; the down stop is set to
#    full damper lift + over_travel, short of the pedal's own bottom-out;
#  - the Tr8x8 screw is back-drivable; its push goes nut -> screw -> collar -> KP08
#    bearing -> frame, never into the motor's bearings;
#  - the pedal pushes the actuator up into Part A, and Part A up into the piano:
#    the deck screws only carry the unit's weight.

import math
import os
import tempfile
import adsk.core
import adsk.fusion

PARAMS = [
    # Piano interface — MEASURE at the school piano (placeholders: scan at scale 0.4)
    ("pedal_top",    95.0, "mm", "MEASURE: top of the sustain pedal at the press point, pedal up"),
    ("pedal_travel", 20.0, "mm", "MEASURE: press-point travel from pedal up to full damper lift"),
    ("press_y",     -55.0, "mm", "Press point, mm in front of the pedal rail (negative)"),
    ("pedal_w",      34.0, "mm", "MEASURE: pedal width at the press point"),
    ("lip_z",        66.0, "mm", "MEASURE: underside of the pedal rail above the floor"),
    ("rail_face_h",  55.0, "mm", "MEASURE: height of the pedal rail's front face (min 40)"),
    ("mount_depth",  60.0, "mm", "How far Part A reaches under the rail (check the rail is that deep)"),
    # Actuator choices
    ("pad_gap",       3.0, "mm", "Pad clearance above the pedal at home (zero force idle)"),
    ("over_travel",   1.0, "mm", "Down stop sits this far past full damper lift"),
    ("up_margin",     2.5, "mm", "Home (endstop) to the hard up stop"),
    ("cushion",       3.0, "mm", "TPU cushion under the pad"),
    ("pad_t",         8.0, "mm", "Pad block thickness"),
    ("pad_x",        44.0, "mm", "Pad width across the pedal (grows to pedal_w + 10)"),
    ("pad_y",        30.0, "mm", "Pad depth along the pedal"),
    ("arm_h",        18.0, "mm", "Arm thickness"),
    ("spine_x",      62.0, "mm", "X of the rail-mounting face (grows with pedal_w)"),
    ("spacer",        0.0, "mm", "Spacer plates between Part B and Part A (0/2/4/8)"),
    ("motor_lip",     8.0, "mm", "Lip round the stepper's base; its front cap sits sunk in it (0 = flat)"),
    ("panel_setback", 7.0, "mm", "MEASURE: how far the lower panel sits behind the rail's face, at the box's height"),
    ("printer_z",   250.0, "mm", "Printer build height"),
    ("scan_scale",    0.4, "",   "Scan scale = true pedal-tip height / 237"),
    ("scan_x_shift",  9.0, "mm", "Scan shift so the sustain pedal sits on X = 0"),
]

# Heat-set inserts Steven owns: (hole dia, hole depth, insert OD, insert length)
INS = {
    "M3": (4.3, 6.5, 5.0, 6.0),     # Ktehloy M3 x 6 x 5
    "M4": (5.6, 8.6, 6.3, 8.1),     # ruthex RX-M4x8.1
    "M5": (6.4, 8.5, 7.0, 8.0),     # Ktehloy M5 x 8 x 7
}
CLR = {"M3": 3.4, "M4": 4.5, "M5": 5.5}
CB_M3, CB_M4 = 6.2, 7.8           # socket-head counterbores
DECK = (4.6, 9.4)                 # #8 deck screw: clearance, countersink head dia (90 deg)

SCAN_OBJ = os.path.expanduser("~/Downloads/Steinway Paddle/Steinway Paddle.obj")
MM = 0.1
ASM_NAME = "Sustain pedal actuator"
ACT_NAME = "Actuator (Part B)"
MOV_NAME = "Moving carriage"
MOUNT_NAME = "Piano mount (Part A, print PA6-CF)"
PRINT_NAME = "Print layout (STL)"
SCAN_NAME = "Piano scan (reference)"
SCRATCH_NAME = "scratch (frame rounds)"

CF, PG, TPU, GOLD = "Plastic - Matte (Black)", "Plastic - Matte (Gray)", "Plastic - Matte (Gray)", "Brass - Polished"

app = adsk.core.Application.get()
tbm = adsk.fusion.TemporaryBRepManager.get()
_INSERTS = {"static": [], "moving": [], "mount": []}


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

def cone(p0, d0, p1, d1):
    return tbm.createCylinderOrCone(P(*p0), d0 / 2 * MM, P(*p1), d1 / 2 * MM)

def sph(x, y, z, d):
    return tbm.createSphere(P(x, y, z), d / 2 * MM)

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
    n = Vec(*normal); n.normalize()
    u = Vec(1, 0, 0) if abs(n.x) < 0.9 else Vec(0, 1, 0)
    u = u.crossProduct(n); u.normalize()
    w = n.crossProduct(u)
    c = P(point[0] + n.x * size / 2, point[1] + n.y * size / 2, point[2] + n.z * size / 2)
    obb = adsk.core.OrientedBoundingBox3D.create(c, u, w, size * MM, size * MM, size * MM)
    return tbm.createBox(obb)

def wedge_xz(xa, za, xb, zb, y0, y1):
    """Right triangle in XZ (thickness along Y): right angle at (xa, za)."""
    body = box(xa, xb, y0, y1, za, zb)
    nx, nz = (zb - za), (xb - xa)
    if nx * (xa - xb) > 0:
        nx, nz = -nx, -nz
    return D(body, halfspace((xb, 0, za), (nx, 0, nz)))

def wedge_xy(xa, ya, xb, yb, z0, z1):
    """Right triangle in XY (thickness along Z): right angle at (xa, ya)."""
    body = box(xa, xb, ya, yb, z0, z1)
    nx, ny = (yb - ya), (xb - xa)
    if nx * (xa - xb) > 0:
        nx, ny = -nx, -ny
    return D(body, halfspace((xb, ya, 0), (nx, ny, 0)))

def rbox_z(x0, x1, y0, y1, z0, z1, r):
    """Box with its four vertical edges rounded."""
    b = U(box(x0 + r, x1 - r, y0, y1, z0, z1), box(x0, x1, y0 + r, y1 - r, z0, z1))
    for (x, y) in ((x0 + r, y0 + r), (x1 - r, y0 + r), (x0 + r, y1 - r), (x1 - r, y1 - r)):
        U(b, cylz(x, y, z0, z1, 2 * r))
    return b

def rbox_x(x0, x1, y0, y1, z0, z1, r):
    """Box with its four edges parallel to X rounded."""
    b = U(box(x0, x1, y0 + r, y1 - r, z0, z1), box(x0, x1, y0, y1, z0 + r, z1 - r))
    for (y, z) in ((y0 + r, z0 + r), (y1 - r, z0 + r), (y0 + r, z1 - r), (y1 - r, z1 - r)):
        U(b, cylx(y, z, x0, x1, 2 * r))
    return b

def rbox_y(x0, x1, y0, y1, z0, z1, r):
    """Box with its four edges parallel to Y rounded."""
    b = U(box(x0 + r, x1 - r, y0, y1, z0, z1), box(x0, x1, y0, y1, z0 + r, z1 - r))
    for (x, z) in ((x0 + r, z0 + r), (x1 - r, z0 + r), (x0 + r, z1 - r), (x1 - r, z1 - r)):
        U(b, cyly(x, z, y0, y1, 2 * r))
    return b

def rbox(x0, x1, y0, y1, z0, z1, r):
    """Box with every edge and corner rounded to r (no hard angles)."""
    b = U(box(x0 + r, x1 - r, y0 + r, y1 - r, z0, z1),
          box(x0 + r, x1 - r, y0, y1, z0 + r, z1 - r),
          box(x0, x1, y0 + r, y1 - r, z0 + r, z1 - r))
    xs, ys, zs = (x0 + r, x1 - r), (y0 + r, y1 - r), (z0 + r, z1 - r)
    for y in ys:
        for z in zs:
            U(b, cylx(y, z, xs[0], xs[1], 2 * r))
    for x in xs:
        for z in zs:
            U(b, cyly(x, z, ys[0], ys[1], 2 * r))
    for x in xs:
        for y in ys:
            U(b, cylz(x, y, zs[0], zs[1], 2 * r))
    for x in xs:
        for y in ys:
            for z in zs:
                U(b, sph(x, y, z, 2 * r))
    return b

def slot(axis, c, half, along, thru0, thru1, d):
    """Slot through `axis` ('x' or 'y'), elongated along `along` ('z' or 'y') by +-half.
    c = centre (x, y, z)."""
    x, y, z = c
    if axis == "y" and along == "z":
        return U(box(x - d / 2, x + d / 2, thru0, thru1, z - half, z + half),
                 cyly(x, z - half, thru0, thru1, d), cyly(x, z + half, thru0, thru1, d))
    if axis == "z" and along == "y":
        return U(box(x - d / 2, x + d / 2, y - half, y + half, thru0, thru1),
                 cylz(x, y - half, thru0, thru1, d), cylz(x, y + half, thru0, thru1, d))
    if axis == "z" and along == "x":
        return U(box(x - half, x + half, y - d / 2, y + d / 2, thru0, thru1),
                 cylz(x - half, y, thru0, thru1, d), cylz(x + half, y, thru0, thru1, d))
    raise ValueError("slot axis")

def moved(body, dx=0.0, dy=0.0, dz=0.0):
    b = tbm.copy(body)
    m = adsk.core.Matrix3D.create()
    m.translation = Vec(dx * MM, dy * MM, dz * MM)
    tbm.transform(b, m)
    return b

def insert(body, p, direction, size, group):
    """Cut a heat-set insert hole at entry point p going along `direction` (unit axis
    tuple) into `body`, and record a gold insert body in `group`."""
    hd, depth, od, ln = INS[size]
    dx, dy, dz = direction
    a = (p[0] - dx * 0.1, p[1] - dy * 0.1, p[2] - dz * 0.1)
    b = (p[0] + dx * depth, p[1] + dy * depth, p[2] + dz * depth)
    D(body, cyl(a, b, hd))
    i0 = (p[0] + dx * 0.2, p[1] + dy * 0.2, p[2] + dz * 0.2)
    i1 = (p[0] + dx * (0.2 + ln), p[1] + dy * (0.2 + ln), p[2] + dz * (0.2 + ln))
    _INSERTS[group].append(D(cyl(i0, i1, od), cyl(i0, i1, CLR[size] - 0.4)))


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
    L = dict(p)
    L["T"] = 12.0
    L["mt"] = 10.0                                    # Part A face-plate thickness
    L["pad_x"] = max(p["pad_x"], p["pedal_w"] + 10.0)
    # the arm's adapter (-X face at S - 29) clears the pedal and the pad
    S = max(p["spine_x"], p["pedal_w"] / 2 + 33.0, L["pad_x"] / 2 + 31.0); L["S"] = S
    # Part B's flange (6 mm) bolts to Part A's front face, through any spacers
    L["fl_y1"] = -L["mt"] - p["spacer"]
    L["fl_y0"] = L["fl_y1"] - 10.0                     # 10 mm flange
    L["sp_back"] = L["fl_y1"] - 6.0                    # the rail and arm are set from here
    Yr = L["sp_back"] - 28.0; L["Yr"] = Yr
    Ys = Yr - 27.5; L["Ys"] = Ys
    Xs = S - 15.0; L["Xs"] = Xs
    L["felt_bot"] = p["pedal_top"] + p["pad_gap"]
    L["pad_bot"] = L["felt_bot"] + p["cushion"]
    L["arm_bot"] = L["pad_bot"] + p["pad_t"]
    L["arm_top"] = L["arm_bot"] + p["arm_h"]
    L["zc0"] = L["arm_top"] + 15.0
    L["car_z0"], L["car_z1"] = L["zc0"] - 22.75, L["zc0"] + 22.75
    L["ad_bot"], L["ad_top"] = L["arm_bot"], L["zc0"] + 23.0
    L["stroke"] = p["pad_gap"] + p["pedal_travel"] + p["over_travel"]
    L["up_stop"] = L["ad_top"] + p["up_margin"]
    L["down_stop"] = L["ad_bot"] - L["stroke"]
    L["st_y0"], L["st_y1"] = Yr + 14.0, Yr + 24.5
    L["wing_y0"], L["wing_y1"] = Yr + 14.5, Yr + 23.5
    L["ds_head_top"] = L["down_stop"] - 4.0           # 4 mm TPU cap on the M5 head
    L["ds_block_top"] = L["ds_head_top"] - 5.0 - 4.0 - 2.0
    # MakerHawk optical endstop, hung PCB-up / sensor-down over the wing
    L["blade_y"] = Yr + 19.0
    L["sens_x"] = S - 26.0
    L["flag_top"] = L["ad_top"] + 12.0
    L["axis"] = L["flag_top"] - 1.5
    L["sens_tip"] = L["axis"] - 3.0
    L["pcb_bot"] = L["sens_tip"] + 11.0
    L["eb_z0"] = L["pcb_bot"] + 1.6
    L["eb_z1"] = L["eb_z0"] + 8.0
    L["pt_z0"] = L["eb_z1"] + 14.0                    # cable pass-through in the spine
    L["pt_z1"] = L["pt_z0"] + 10.0
    L["pt_y0"], L["pt_y1"] = Yr + 6.0, Yr + 26.0
    # bellows, shelf, printed collar, KP08, coupler, motor plate. The nut flange and
    # the bellows' bottom ring sit in a 5 mm pocket, flush with the arm's top.
    L["nut_pocket"] = 5.0                              # flange 3.5 + bellows ring 1.5
    L["bel_z0"] = L["ad_top"] - 1.5                    # bellows ring, on the flange
    L["shelf_z0"] = L["ad_top"] + p["up_margin"] + 14.0
    L["shelf_z1"] = L["shelf_z0"] + 4.0
    L["col_z0"] = L["shelf_z1"] + 1.0
    L["col_z1"] = L["col_z0"] + 9.0
    L["kp_z"] = L["col_z1"] + 7.25
    L["cp_z0"] = L["kp_z"] + 7.25 + 3.0
    L["cp_z1"] = L["cp_z0"] + 25.0
    L["mp_z0"] = L["cp_z1"] + 2.5
    L["mp_z1"] = L["mp_z0"] + 8.0
    L["mot_z1"] = L["mp_z1"] + 52.6
    L["scr_top"] = L["mp_z1"] - 23.0 - 0.5
    L["scr_bot"] = L["scr_top"] - 150.0
    L["rail_z1"] = L["kp_z"] - 7.5
    L["rail_z0"] = L["rail_z1"] - 150.0
    L["sp_front"] = Ys - 42.5
    # Part A (mount) and the flange slots
    lz = p["lip_z"]
    L["m_x0"], L["m_x1"] = S - 6.0, S + 78.0
    L["ins_x"] = [S + 26.0, S + 60.0]
    # inserts use the rail's lower 60 mm; the flange matches Part A's whole face
    ih = min(p["rail_face_h"], 60.0)
    L["ins_z"] = [lz + 16.0, lz + ih - 16.0]
    # (and always 4 mm above the slot counterbores, so they never break out of the top)
    L["fl_z0"], L["fl_z1"] = lz - 10.0, lz + max(p["rail_face_h"], ih + 4.0)
    # frame bottom
    L["z_fb"] = min(L["rail_z0"], L["ds_block_top"] - 18.0, L["fl_z0"]) - 3.0
    # electronics box, built into the frame beside the spine. Its top is flush with the
    # motor lip, its back with the flange, its front with the spine; the underside slopes
    # 45 deg down into the spine so the frame still prints without support there.
    L["box_xo"] = S + L["T"] + 44.5                    # outer face, where the lid sits
    L["box_z1"] = L["mp_z1"] + p["motor_lip"]          # top
    L["box_zb"] = L["box_z1"] - 86.0                   # bottom edge of the lid face
    L["box_z0"] = L["box_zb"] - 44.5                   # where the underside meets the spine
    L["box_y"] = (L["sp_front"], L["fl_y1"])
    # back brace (Steven's): the box's top reaches back to the piano's lower panel, with a
    # 70 mm cove down into the back panel; a 3 mm TPU pad on its face bears on the panel
    L["brace_pad"], L["brace_r"] = 3.0, 70.0
    L["brace_yb"] = p["panel_setback"] - L["brace_pad"]          # the brace's rigid face
    L["brace_z0"] = L["box_z1"] - 46.0                           # bottom of that face
    dy = L["brace_yb"] - L["fl_y1"]
    R = L["brace_r"]
    L["brace_zc"] = L["brace_z0"] - math.sqrt(max(R * R - (R - dy) ** 2, 0.0)) if 0 < dy < R else None
    back = -L["fl_y1"]                                           # back plane to the rail face
    L["brace_zx"] = (L["brace_zc"] + math.sqrt(R * R - (R - back) ** 2)
                     if L["brace_zc"] is not None and dy > back else None)   # cove crosses Y = 0
    return L


def place(L):
    S, T, Yr, Ys, Xs = L["S"], L["T"], L["Yr"], L["Ys"], L["Xs"]
    y0, y1 = L["box_y"]
    zt, zb = L["box_z1"], L["box_zb"]
    w = L["box_w"] = 3.5                                          # box walls
    # lid screws: four bosses in the box's corners, inserts facing the lid
    L["lid_bosses"] = [(y0 + 7.0, zt - 7.0), (y1 - 7.0, zt - 7.0), (y0 + 7.0, zb + 9.0), (y1 - 7.0, zb + 9.0)]
    # LM2596 on the spine face, front half, under a 25 mm cable space at the top
    L["lm_c"] = (y0 + w + 2.0 + 33.15, zt - w - 25.0 - 18.15)    # module centre (Y, Z)
    L["lm_holes"] = [(L["lm_c"][0] + sy * 30.15, L["lm_c"][1] + sz * 15.15)
                     for sy in (-1, 1) for sz in (-1, 1)]
    # XIAO ESP32C6 flat behind the PETG lid, USB-C down, antenna at the top
    L["xiao_y"], L["xiao_z"] = y1 - 26.0, zt - w - 3.0 - 10.5    # PCB centre (Y, Z)
    # barrel jack, socket pointing down out of the box's underside (X, Y, mouth Z)
    L["jack"] = (S + T + 11.0, L["lm_c"][0], L["box_z0"] - 1.0)
    L["shelf_bolts"] = [(Ys - 8.0, L["shelf_z0"] + 9.0), (Ys + 8.0, L["shelf_z0"] + 9.0)]
    L["eb_bolts"] = [(L["blade_y"] - 5.0, L["eb_z1"] + 6.0), (L["blade_y"] + 5.0, L["eb_z1"] + 6.0)]
    L["cs_posts"] = [(Xs - 20.0, Ys - 20.5), (Xs - 20.0, Ys + 20.5)]
    L["tail_ins"] = [(Xs - 10.0, Ys), (Xs + 10.0, Ys)]
    L["pad_ins"] = [(-(L["pad_x"] / 2 - 8.0), L["press_y"]), ((L["pad_x"] / 2 - 8.0), L["press_y"])]


def check_layout(L):
    pr = []
    if L["car_z0"] - L["stroke"] < L["rail_z0"] + 2:
        pr.append("carriage runs off the rail bottom")
    if L["scr_bot"] > L["ad_top"] - L["nut_pocket"] - L["stroke"] - 11.5 - 5:
        pr.append("lead screw too short for the stroke")
    py0, py1 = L["press_y"] - L["pad_y"] / 2 - 12, L["press_y"] + L["pad_y"] / 2 + 12
    if py0 < L["Ys"] - 14 or py1 > L["wing_y1"]:
        pr.append("press_y +-12 outside the arm's reach (%.0f..%.0f)" % (L["Ys"] - 14, L["wing_y1"]))
    if L["z_fb"] < 8:
        pr.append("frame bottom %.0f mm off the floor: too low" % L["z_fb"])
    if L["mp_z1"] + L["motor_lip"] - L["z_fb"] > L["printer_z"]:
        pr.append("frame taller than the printer (%.0f mm)" % (L["mp_z1"] + L["motor_lip"] - L["z_fb"]))
    if not 0 <= L["motor_lip"] <= 30:
        pr.append("motor_lip outside 0..30 mm (the stator starts 8 mm up; 30 leaves the back cap in air)")
    xo = L["box_xo"]
    for x in L["ins_x"]:                     # Part B's slot screws stay reachable from the front
        if x < xo and L["box_zb"] - (xo - x) < L["ins_z"][1] + 12.0 + 4.2 + 8.0:
            pr.append("box underside too low over Part B's slot screw at X %.0f" % x)
    if L["brace_zc"] is None:
        pr.append("no room for the back brace: panel_setback puts the panel at the frame's back")
    elif L["brace_zx"] is not None and L["brace_zx"] - 12.0 < L["lip_z"] + L["rail_face_h"] + 3.0:
        pr.append("the back brace's cove reaches down to the pedal rail")
    if L["jack"][2] < 60.0:
        pr.append("barrel jack under 60 mm off the floor: no room for the plug")
    if L["rail_face_h"] < 40:
        pr.append("rail_face_h under 40 mm: Part A's inserts won't fit")
    return pr


# ------------------------------- printed parts -----------------------------------
def frame_body(L):
    """Part B's frame: spine, 10 mm flange to Part A, motor plate with its lip, stops, and
    the electronics box, all one PA6-CF print, upright. Only the box's lid comes off.
    Top, back and front are flush planes, so it reads as one block."""
    S, T, Yr, Ys, Xs = L["S"], L["T"], L["Yr"], L["Ys"], L["Xs"]
    fr, zb = L["sp_front"], L["z_fb"]
    yb = L["fl_y1"]                                       # back plane, against Part A
    mp0, mp1 = L["mp_z0"], L["mp_z1"]
    zt = L["box_z1"]                                      # one top: motor lip, spine, box
    xo, zbx, z0b = L["box_xo"], L["box_zb"], L["box_z0"]
    y0, y1 = L["box_y"]
    w = L["box_w"]
    slope = ((xo, 0, zbx), (1, 0, -1))                    # the box's 45 deg underside
    spine = box(S, S + T, fr, yb, zb, zt)
    for (pt, n) in (((S, fr + 3, 0), (-1, -1, 0)), ((S + T, fr + 3, 0), (1, -1, 0))):
        D(spine, halfspace(pt, n))                         # chamfered front edges
    f = spine
    foot = box(S, S + T + 8, fr, yb, zb, zb + 5)           # print-stability foot (not on the floor)
    for (pt, n) in (((S + T + 8, fr + 6, 0), (1, -1, 0)), ((S + T + 8, yb - 6, 0), (1, 1, 0))):
        D(foot, halfspace(pt, n))
    U(f, foot)
    # flange to Part A: 10 mm, Part A's face outline, a 6 mm chamfer under its front edge
    fy0, fy1, fz0, fz1 = L["fl_y0"], L["fl_y1"], L["fl_z0"], L["fl_z1"]
    under = ((0, fy0, fz0 + 6.0), (0, -1, -1))
    fl = rbox_y(S, L["m_x1"], fy0, fy1, fz0, fz1, 3.0)
    D(fl, halfspace(*under))
    fl_keep = tbm.copy(fl)
    U(f, fl)
    # the flange's plate carries on up into the box, so the back is one panel from the
    # flange to the top, and the box sits on it; a 45 deg fill runs up the spine corner
    U(f, box(S, L["box_xo"], fy0, fy1, fz0 + 6.0, zt))
    gus = wedge_xy(S + T, fy0, S + T + 9, fy0 - 9, fz0, zt)
    D(gus, halfspace(*under))
    U(f, gus)
    if L["brace_zc"] is not None:                         # back brace with its 70 mm cove
        R, zc = L["brace_r"], L["brace_zc"]
        br = box(S, L["box_xo"], fy1 - 0.01, L["brace_yb"], zc, zt)
        D(br, cylx(fy1 + R, zc, S - 1, L["box_xo"] + 1, 2 * R))
        U(f, br)
    # motor plate, lip to the common top
    mp = box(Xs - 27, S + T, Ys - 31.5, Ys + 31.5, mp0, zt)
    for (pt, n) in (((Xs - 27, Ys - 31.5 + 6, 0), (-1, -1, 0)), ((Xs - 27, Ys + 31.5 - 6, 0), (-1, 1, 0))):
        D(mp, halfspace(pt, n))
    U(f, mp)
    for y in (Ys - 31.5, Ys + 28.5):
        U(f, wedge_xz(S, mp0, Xs - 27, mp0 - 30, y, y + 3))
    U(f, box(S - 12, S, L["st_y0"], L["st_y1"], L["up_stop"] + 2, L["up_stop"] + 14))
    dt = L["ds_block_top"]
    ds = box(S - 12, S, L["st_y0"], L["st_y1"], dt - 18, dt)
    D(ds, halfspace((S, 0, dt - 18), (-1, 0, -1)))
    U(f, ds)
    # --- electronics box: outer shell, then the inside ---
    bx = box(S + T - 3, xo, y0, y1, z0b - 4, zt)
    D(bx, halfspace(*slope))
    U(f, bx)
    cav = box(S + T, xo - 2.5 + 0.01, y0 + w, y1 - w, z0b - 10, zt - w)
    D(cav, halfspace((xo, 0, zbx + w * math.sqrt(2)), (1, 0, -1)))
    D(f, cav)
    U(f, fl_keep)                                         # the flange stays whole at any scale
    D(f, rbox_x(xo - 2.5, xo + 1, y0 + 2.5, y1 - 2.5, zbx + 2.5, zt - 2.5, 3.0))   # lid rebate
    for (y, z) in L["lid_bosses"]:                        # lid screw bosses, into the corners
        top = z > (zbx + zt) / 2
        b = U(cylx(y, z, xo - 14.5, xo - 2.5, 9.0),
              box(xo - 14.5, xo - 2.5, y - 4.5, y + 4.5, z, zt - w + 0.01) if top
              else box(xo - 14.5, xo - 2.5, y - 4.5, y + 4.5, z0b - 10, z))
        D(b, halfspace(*slope))
        U(f, b)
        insert(f, (xo - 2.5, y, z), (-1, 0, 0), "M3", "static")
    for (y, z) in L["lm_holes"]:                          # LM2596 standoffs on the spine face
        U(f, cylx(y, z, S + T - 0.1, S + T + 6.0, 8.0))
        insert(f, (S + T + 6.0, y, z), (-1, 0, 0), "M3", "static")
    cy, cz = L["xiao_y"], L["xiao_z"]                     # XIAO cradle, hung from the roof
    xb, pz0, pz1 = xo - 7.3, cz - 10.5, cz + 10.5
    cr = box(xb - 3.0, xb, cy - 10.9, cy + 10.9, pz0 - 2.0, zt - w + 0.01)
    U(cr, box(xb, xb + 1.6, cy - 10.9, cy - 5.2, pz0 - 2.0, pz0),          # ledges beside USB-C
          box(xb, xb + 1.6, cy + 5.2, cy + 10.9, pz0 - 2.0, pz0),
          box(xb, xb + 1.6, cy - 10.9, cy + 10.9, pz1, zt - w + 0.01))     # stop at the top
    U(f, cr)
    jx, jy, jz = L["jack"]                                # barrel-jack boss, socket down
    boss = U(rbox_z(jx - 10.2, jx + 10.2, jy - 10.7, jy + 10.7, jz + 5.0, jz + 26.0, 4.0),
             cone((jx, jy, jz), 15.4, (jx, jy, jz + 5.01), 25.4))
    tie = box(S + T - 1, jx, jy - 10.7, jy + 10.7, jz + 5.0, jz + 26.0)
    D(tie, halfspace((S + T, 0, jz + 5.0), (1, 0, -1)))
    U(boss, tie)
    U(f, boss)
    D(f, cylz(jx, jy, jz - 1, jz + 16.0, 12.4))                            # the barrel
    D(f, box(jx - 6.7, jx + 6.7, jy - 7.2, jy + 7.2, jz + 16.0, jz + 27.0))  # terminal block
    D(f, box(jx - 9.5, jx - 7.1, jy - 12.0, jy + 12.0, jz + 19.0, jz + 23.5))  # zip-tie channel
    D(f, slot("z", (S + T + 9.0, Ys, 0), 6.0, "y", zt - w - 1, zt + 1, 10.0))  # motor cable in
    # endstop cable, straight through the spine into the box
    D(f, rbox_x(S - 1, S + T + 1, L["pt_y0"], L["pt_y1"], L["pt_z0"], L["pt_z1"], 4.0))
    # --- flange slots: through, counterbored 4 mm from the front (screws as before) ---
    for x in L["ins_x"]:
        zc = (L["ins_z"][0] + L["ins_z"][1]) / 2
        half = (L["ins_z"][1] - L["ins_z"][0]) / 2 + 12.0
        D(f, slot("y", (x, 0, zc), half, "z", fy0 - 1, fy1 + 1, CLR["M4"]))
        D(f, slot("y", (x, 0, zc), half, "z", fy0 - 20, fy0 + 4.0, CB_M4 + 0.6))
    # --- motor pocket in the lip: 42.3 square front cap, 4.5 chamfers, +0.3 a side ---
    if L["motor_lip"] > 0:
        h, c = 21.45, 42.3 - 4.5 + 0.3 * math.sqrt(2) - 21.45
        pocket = box(Xs - h, Xs + h, Ys - h, Ys + h, mp1, zt + 1)
        for sx in (-1, 1):
            for sy in (-1, 1):
                D(pocket, halfspace((Xs + sx * h, Ys + sy * c, 0), (sx, sy, 0)))
        D(f, pocket)
    # --- holes and inserts ---
    for k in range(6):
        insert(f, (S, Yr, L["rail_z0"] + 12.5 + 25 * k), (1, 0, 0), "M3", "static")
    for y in (Ys - 21, Ys + 21):
        insert(f, (S, y, L["kp_z"]), (1, 0, 0), "M4", "static")
    for (y, z) in L["shelf_bolts"] + L["eb_bolts"]:
        insert(f, (S, y, z), (1, 0, 0), "M3", "static")
    D(f, cylz(Xs, Ys, mp1 - 2.4, mp1 + 1, 22.6))
    D(f, cylz(Xs, Ys, mp0 - 1, mp1 + 1, 10.0))
    for dx in (-15.5, 15.5):
        for dy in (-15.5, 15.5):
            D(f, cylz(Xs + dx, Ys + dy, mp0 - 1, mp1 + 1, CLR["M3"]))
            D(f, cylz(Xs + dx, Ys + dy, mp0 - 1, mp0 + 3.5, CB_M3))
    # the two motor screws over the spine: a pocket open to the mechanism side, so the
    # screw goes in sideways and an L-key turns it up into the motor
    for dy in (-15.5, 15.5):
        D(f, box(S - 4.0, Xs + 15.5 + 4.0, Ys + dy - 4.0, Ys + dy + 4.0, mp0 - 13.0, mp0 + 0.01))
    for (x, y) in L["cs_posts"]:
        insert(f, (x, y, mp0), (0, 0, 1), "M3", "static")
    insert(f, (S - 6, (L["st_y0"] + L["st_y1"]) / 2, dt), (0, 0, -1), "M5", "static")
    for y in (fr + 6.0, fr + 14.0):                        # spare: return-spring bracket
        insert(f, (S, y, L["shelf_z0"] - 5.0), (1, 0, 0), "M3", "static")
    return f


def mount_body(L):
    """Part A: L-bracket screwed to the pedal rail (deck screws up into its underside and
    into its face), four M4 inserts for Part B. PA6-CF, printed on its front face."""
    mt, lz = L["mt"], L["lip_z"]
    x0, x1 = L["m_x0"], L["m_x1"]
    top = lz + L["rail_face_h"]
    plate = rbox(x0, x1, -mt, 2.0, lz - 10, top, 3.0)
    tongue = rbox(x0, x1, -mt, L["mount_depth"], lz - 10, lz + 2.0, 3.0)
    m = U(plate, tongue)
    D(m, box(x0 - 1, x1 + 1, 0, L["mount_depth"] + 5, lz, top + 5))   # flat against the rail
    D(m, box(x0 - 1, x1 + 1, -0.01, 3.0, lz - 3.0, lz + 0.01))        # relief for the rail's edge
    # deck screws: four up into the underside, two into the face (countersunk)
    for x in (x0 + 12, x1 - 12):
        for y in (18.0, L["mount_depth"] - 12):
            D(m, cylz(x, y, lz - 11, lz + 1, DECK[0]))
            D(m, cone((x, y, lz - 10.01), DECK[1], (x, y, lz - 10 + (DECK[1] - DECK[0]) / 2), DECK[0]))
    xm = L["S"] + 43.0
    for z in (lz + 14.0, top - 14.0):
        D(m, cyly(xm, z, -mt - 1, 1, DECK[0]))
        D(m, cone((xm, -mt - 0.01, z), DECK[1], (xm, -mt + (DECK[1] - DECK[0]) / 2, z), DECK[0]))
    for x in L["ins_x"]:
        for z in L["ins_z"]:
            insert(m, (x, -mt, z), (0, 1, 0), "M4", "mount")
    return m


def spacer_body(L):
    """One 4 mm spacer plate (print 0-3 of them, 2/4/8 mm) to set Part B's distance."""
    x0, x1 = L["S"] + 14, L["m_x1"]
    s = rbox_y(x0, x1, -20, -16, L["fl_z0"], L["fl_z1"], 5.0)
    for x in L["ins_x"]:
        zc = (L["ins_z"][0] + L["ins_z"][1]) / 2
        half = (L["ins_z"][1] - L["ins_z"][0]) / 2 + 12.0
        D(s, slot("y", (x, 0, zc), half, "z", -21, -15, CLR["M4"]))
    return s


def arm_body(L):
    """Pusher arm: carriage adapter + nut boss + arm + stop wing + endstop blade. The
    pad bolts under its tip through +-12 mm slots. PA6-CF, upright (flat bottom)."""
    S, Yr, Ys, Xs = L["S"], L["Yr"], L["Ys"], L["Xs"]
    z0, z1 = L["ad_bot"], L["ad_top"]
    ax0 = Xs - 14
    a = box(ax0, S - 13, Ys - 14, L["wing_y1"], z0, z1)
    U(a, box(S - 13, S - 1, Ys - 14, Yr - 14.5, z0, z1))
    U(a, box(S - 13, S - 1, L["wing_y0"], L["wing_y1"], z0, z1))
    px0 = -L["pad_x"] / 2
    ay0, ay1 = L["press_y"] - L["pad_y"] / 2 - 12, L["press_y"] + L["pad_y"] / 2 + 12
    at = L["arm_top"]
    arm = box(px0, ax0 + 0.01, ay0, ay1, z0, at)
    D(arm, halfspace((0, ay0, at - 3), (0, -1, 1)), halfspace((0, ay1, at - 3), (0, 1, 1)),
           halfspace((px0, 0, at - 4), (-1, 0, 1)),
           halfspace((px0, ay0 + 6, 0), (-1, -1, 0)), halfspace((px0, ay1 - 6, 0), (-1, 1, 0)))
    for (x, y) in L["pad_ins"]:                             # pad slots, counterbored from the top
        D(arm, slot("z", (x, y, 0), 12.0, "y", z0 - 1, at + 1, CLR["M3"]))
        D(arm, slot("z", (x, y, 0), 12.0, "y", z0 + 5, at + 1, CB_M3 + 0.4))
    U(a, arm)
    U(a, box(L["sens_x"] - 1.0, L["sens_x"] + 1.0, L["wing_y0"] + 0.5, L["wing_y1"] - 0.5,
             z1 - 0.01, L["flag_top"]))
    # nut pocket: the brass flange and the bellows' bottom ring sit flush with the top
    pk = z1 - L["nut_pocket"]
    D(a, cylz(Xs, Ys, z0 - 1, z1 + 1, 9.6))
    D(a, cylz(Xs, Ys, pk, z1 + 1, 22.5))
    D(a, cylz(Xs, Ys, pk - 12.0, pk + 0.1, 10.5))
    for k in range(4):
        ang = math.radians(45 + 90 * k)
        D(a, cylz(Xs + 8 * math.cos(ang), Ys + 8 * math.sin(ang), pk - 10, pk + 0.1, 2.6))
    for dy in (-10, 10):
        for dz in (-10, 10):
            D(a, cylx(Yr + dy, L["zc0"] + dz, ax0 - 1, S - 12.9, CLR["M3"]))
            D(a, cylx(Yr + dy, L["zc0"] + dz, ax0 - 1, ax0 + 7.0, CB_M3))
    for (x, y) in L["tail_ins"]:
        insert(a, (x, y, z0), (0, 0, 1), "M3", "moving")
    return a


def pad_body(L):
    """The pad block, bolted under the arm tip through its slots. PA6-CF."""
    hx, hy = L["pad_x"] / 2, L["pad_y"] / 2
    p = rbox(-hx, hx, L["press_y"] - hy, L["press_y"] + hy, L["pad_bot"], L["arm_bot"], 3.0)
    for (x, y) in L["pad_ins"]:
        insert(p, (x, y, L["arm_bot"]), (0, 0, -1), "M3", "moving")
    return p


def cushion_body(L):
    """TPU cushion glued under the pad (the only thing that touches the pedal)."""
    hx, hy = L["pad_x"] / 2 - 2, L["pad_y"] / 2 - 2
    return rbox(-hx, hx, L["press_y"] - hy, L["press_y"] + hy, L["felt_bot"], L["pad_bot"], 1.2)


def shelf_body(L):
    S, Ys, Xs = L["S"], L["Ys"], L["Xs"]
    z0, z1 = L["shelf_z0"], L["shelf_z1"]
    b = U(rbox_x(S - 4, S, Ys - 14, Ys + 14, z0, z0 + 13, 3.0),
          rbox_z(Xs - 14, S - 3.9, Ys - 14, Ys + 14, z0, z1, 4.0))
    D(b, cylz(Xs, Ys, z0 - 1, z1 + 1, 12.0))
    D(b, cylz(Xs, Ys, z0 - 1, z0 + 2.5, 20.4))
    for (y, z) in L["shelf_bolts"]:
        D(b, cylx(y, z, S - 5, S + 1, CLR["M3"]))
    return b


def endstop_bracket_body(L):
    """L-bracket the MakerHawk endstop hangs under, with a cable guide on top. PA6-CF."""
    S, by = L["S"], L["blade_y"]
    z0, z1 = L["eb_z0"], L["eb_z1"]
    xe = L["sens_x"] + 14.25                       # PCB end nearest the spine
    b = U(rbox_x(S - 4, S, by - 9, by + 9, z0, z1 + 12, 3.0),
          rbox_z(xe - 37.0, S - 3.9, by - 9, by + 9, z0, z1, 4.0))
    gx = xe - 10.0                                  # cable guide ring on top, plug-sized
    U(b, D(rbox_x(gx - 3, gx + 3, by - 8, by + 8, z1 - 0.1, z1 + 12, 3.0),
           rbox_x(gx - 4, gx + 4, by - 5, by + 5, z1 + 1.5, z1 + 10, 1.5)))
    for u in (3.5, 31.5):                           # PCB holes, 28 apart
        insert(b, (xe - u, by, z0), (0, 0, 1), "M3", "static")
    for (y, z) in L["eb_bolts"]:
        D(b, cylx(y, z, S - 5, S + 1, CLR["M3"]))
    return b


def bellows_body(L, length, z0, n=6):
    """TPU bellows round the lead screw: ring under the nut screws, n folds, top ring
    pressed into the shelf. Gray TPU 95A."""
    x, y = L["Xs"], L["Ys"]
    rb, rt = 1.5, 2.5
    zz0, zz1 = z0 + rb, z0 + length - rt
    pitch = (zz1 - zz0) / n
    w = 1.1
    outer = U(cylz(x, y, z0, zz0 + 0.01, 22.0), cylz(x, y, zz1 - 0.01, z0 + length, 20.8))
    inner = U(cylz(x, y, z0 - 1, zz0 + 0.02, 9.0), cylz(x, y, zz1 - 0.02, z0 + length + 1, 10.0))
    for i in range(n):
        za, zm, zb = zz0 + i * pitch, zz0 + (i + 0.5) * pitch, zz0 + (i + 1) * pitch
        U(outer, cone((x, y, za), 15.0, (x, y, zm), 20.0), cone((x, y, zm), 20.0, (x, y, zb), 15.0))
        U(inner, cone((x, y, za - 0.01), 15.0 - 2 * w, (x, y, zm), 20.0 - 2 * w),
                 cone((x, y, zm), 20.0 - 2 * w, (x, y, zb + 0.01), 15.0 - 2 * w))
    D(outer, inner)
    for k in range(4):
        ang = math.radians(45 + 90 * k)
        D(outer, cylz(x + 8 * math.cos(ang), y + 8 * math.sin(ang), z0 - 1, zz0 + 0.5, CLR["M3"]))
    return outer


def tail_cap_body(L):
    Xs, Ys, z0 = L["Xs"], L["Ys"], L["ad_bot"]
    depth = (z0 - L["scr_bot"]) + 3.0
    c = U(rbox(Xs - 14, Xs + 14, Ys - 7, Ys + 7, z0 - 3, z0, 1.2),
          cylz(Xs, Ys, z0 - 3 - depth - 2, z0 - 2.9, 16.0), sph(Xs, Ys, z0 - 3 - depth - 2, 16.0))
    D(c, cylz(Xs, Ys, z0 - 3 - depth, z0 + 1, 11.0))
    for (x, y) in L["tail_ins"]:
        D(c, cylz(x, y, z0 - 4, z0 + 1, CLR["M3"]))
    return c


def coupler_shield_body(L):
    """Solid block round the coupler, hung under the motor plate. A Ø25 channel (3 mm
    round the Ø19 coupler) runs through it and opens toward the spine, so it slides on
    sideways once the coupler is in. PETG; the slicer's infill keeps it light."""
    S, Ys, Xs = L["S"], L["Ys"], L["Xs"]
    z0, z1 = L["kp_z"] + 8.0, L["mp_z0"]
    y0, y1 = Ys - 25.0, Ys + 25.0
    x0 = Xs - 25.0
    c = rbox_z(x0, S - 1, y0, y1, z0, z1, 6.0)
    D(c, cylz(Xs, Ys, z0 - 1, z1 + 1, 25.0), box(Xs, S + 5, Ys - 12.5, Ys + 12.5, z0 - 1, z1 + 1))
    for (x, y) in L["cs_posts"]:                    # M3x10 up into the plate's inserts
        D(c, cylz(x, y, z0 - 1, z1 + 1, CLR["M3"]))
        D(c, cylz(x, y, z0 - 1, z1 - 6.0, CB_M3))
    return c


def driver_cap_body(L):
    Xs, Ys, z1 = L["Xs"], L["Ys"], L["mot_z1"]
    a = 42.3 / 2 + 0.15
    w = 2.0
    c = D(rbox(Xs - a - w, Xs + a + w, Ys - a - w, Ys + a + w, z1 - 24, z1 + w, 2.0),
          rbox_z(Xs - a, Xs + a, Ys - a, Ys + a, z1 - 25, z1, 2.0))
    D(c, box(Xs + a - 1, Xs + a + w + 1, Ys - 10, Ys + 10, z1 - 25, z1 - 1))
    return c


def collar_body(L):
    """Printed 8 mm thrust collar under the KP08 (M3 nut trap + M3x8 set screw)."""
    Xs, Ys = L["Xs"], L["Ys"]
    z0, z1 = L["col_z0"], L["col_z1"]
    c = D(cylz(Xs, Ys, z0, z1, 16.0), cylz(Xs, Ys, z0 - 1, z1 + 1, 8.2))
    zm = (z0 + z1) / 2
    D(c, cylx(Ys, zm, Xs - 9, Xs - 3.9, 3.4), box(Xs - 7.2, Xs - 4.6, Ys - 3.2, Ys + 3.2, zm - 3.2, z1 + 1))
    return c


def sleeve_body(L):
    """Printed 5 -> 8 mm sleeve so the set's 8x8 coupler fits the SERVO42C's 5 mm shaft."""
    Xs, Ys = L["Xs"], L["Ys"]
    z1 = L["cp_z1"] - 0.5
    z0 = z1 - 12.0
    s = D(cylz(Xs, Ys, z0, z1, 7.9), cylz(Xs, Ys, z0 - 1, z1 + 1, 5.15))
    U(s, box(Xs - 2.6, Xs + 2.6, Ys + 2.0, Ys + 2.6, z0, z1))     # D-flat key
    D(s, box(Xs - 0.4, Xs + 0.4, Ys - 5, Ys - 1, z0 - 1, z1 + 1))  # slit so it clamps
    return s


def bumper_bodies(L):
    S = L["S"]
    ys = (L["st_y0"] + L["st_y1"]) / 2
    up = cylz(S - 6, ys, L["up_stop"], L["up_stop"] + 2, 8.0)
    dn = D(cylz(S - 6, ys, L["ds_head_top"] - 4.5, L["down_stop"], 11.0),
           cylz(S - 6, ys, L["ds_head_top"] - 5, L["ds_head_top"], 8.7))
    return up, dn


def lid_body(L):
    """The box's lid: a flat panel set flush into the box's side, in PETG so the XIAO's
    antenna sits behind plastic, not carbon fibre. A window for the LM2596's voltmeter and
    a light window for the XIAO's LEDs."""
    xo, zt, zb = L["box_xo"], L["box_z1"], L["box_zb"]
    y0, y1 = L["box_y"]
    lid = rbox_x(xo - 2.5, xo, y0 + 2.7, y1 - 2.7, zb + 2.7, zt - 2.7, 2.8)
    for (y, z) in L["lid_bosses"]:
        D(lid, cylx(y, z, xo - 3.5, xo + 1, CLR["M3"]))
    lc = L["lm_c"]
    D(lid, rbox_x(xo - 3.5, xo + 1, lc[0] - 22, lc[0] + 2, lc[1] - 7, lc[1] + 7, 2.0))      # display
    cy, cz = L["xiao_y"], L["xiao_z"]
    D(lid, rbox_x(xo - 3.5, xo + 1, cy - 8.5, cy + 8.5, cz - 4.5, cz - 2.0, 1.2))          # LEDs
    return lid


# ------------------------------- bought parts ------------------------------------
def servo42c_bodies(L):
    Xs, Ys, m = L["Xs"], L["Ys"], L["mp_z1"]
    h = 21.15

    def body42(z0, z1, ch):
        b = box(Xs - h, Xs + h, Ys - h, Ys + h, z0, z1)
        for sx in (-1, 1):
            for sy in (-1, 1):
                D(b, halfspace((Xs + sx * h, Ys + sy * (h - ch), 0), (sx, sy, 0)))
        return b
    caps = U(body42(m, m + 8, 4.5), body42(m + 31, m + 39, 4.5))
    U(caps, cylz(Xs, Ys, m - 2.0, m + 0.01, 22.0))
    shaft = D(cylz(Xs, Ys, m - 23, m - 2.0, 5.0), box(Xs - 3, Xs + 3, Ys + 2.0, Ys + 3, m - 24, m - 1.9))
    stator = body42(m + 8, m + 31, 3.5)
    pz = m + 41
    pcb = box(Xs - 19.5, Xs + 19.5, Ys - 19.5, Ys + 19.5, pz, pz + 1.6)
    for dx in (-15.5, 15.5):
        for dy in (-15.5, 15.5):
            U(pcb, cylz(Xs + dx, Ys + dy, m + 39, pz, 5.0))
    screws = None
    for dx in (-15.5, 15.5):
        for dy in (-15.5, 15.5):
            s = cylz(Xs + dx, Ys + dy, pz + 1.6, pz + 4.6, 5.5)
            screws = s if screws is None else U(screws, s)
    con6 = box(Xs + 19.5 - 5.0, Xs + 27.15, Ys - 8.5, Ys + 8.5, pz + 1.6, pz + 10.6)
    con4 = box(Xs - 5.5, Xs + 5.5, Ys - 19.5 - 1.5, Ys - 19.5 + 5.0, pz + 1.6, pz + 9.6)
    oled = box(Xs - 6, Xs + 6, Ys - 4, Ys + 6, pz + 1.6, pz + 3.4)
    btns = None
    for dx in (-8.0, 0.0, 8.0):
        b = cylz(Xs + dx, Ys + 16.0, pz + 1.6, pz + 3.1, 3.5)
        btns = b if btns is None else U(btns, b)
    return [("SERVO42C motor caps", caps, "Paint - Enamel Glossy (Black)"),
            ("SERVO42C stator", stator, "Paint - Enamel Glossy (Dark Grey)"),
            ("SERVO42C shaft 5 mm D", shaft, "Stainless Steel - Satin"),
            ("SERVO42C driver PCB 39x39", pcb, "Plastic - Matte (Black)"),
            ("SERVO42C board screws", screws, "Steel - Satin"),
            ("SERVO42C 6-pin V+ Gnd Com En Stp Dir", con6, "Plastic - Glossy (Green)"),
            ("SERVO42C 4-pin motor", con4, "Plastic - Glossy (Green)"),
            ("SERVO42C OLED", oled, "Plastic - Glossy (Blue)"),
            ("SERVO42C Next Enter Menu", btns, "Plastic - Matte (White)")]


def rail_carriage_bodies(L):
    S, Yr = L["S"], L["Yr"]
    z0r, z1r = L["rail_z0"], L["rail_z1"]
    rail = box(S - 8, S, Yr - 6, Yr + 6, z0r, z1r)
    for sy in (-1, 1):
        D(rail, cylz(S - 5.0, Yr + sy * 6.0, z0r - 1, z1r + 1, 2.6))      # ball grooves
    plugs = None
    for k in range(6):
        z = z0r + 12.5 + 25 * k
        D(rail, cylx(Yr, z, S - 8.1, S + 0.1, 3.5), cylx(Yr, z, S - 8.1, S - 3.5, 6.0))
        if k in (0, 5):
            pl = cylx(Yr, z, S - 8.0, S - 4.0, 6.0)
            plugs = pl if plugs is None else U(plugs, pl)
    c0, c1 = L["car_z0"], L["car_z1"]
    body = box(S - 13, S - 3, Yr - 13.5, Yr + 13.5, c0 + 6.55, c1 - 6.55)
    seals = U(box(S - 12.6, S - 3, Yr - 13.2, Yr + 13.2, c0, c0 + 6.55),
              box(S - 12.6, S - 3, Yr - 13.2, Yr + 13.2, c1 - 6.55, c1))
    chan = box(S - 8.2, S + 1, Yr - 6.2, Yr + 6.2, c0 - 1, c1 + 1)
    D(body, tbm.copy(chan))
    D(seals, chan)
    for dy in (-10, 10):
        for dz in (-10, 10):
            D(body, cylx(Yr + dy, L["zc0"] + dz, S - 13.1, S - 9.5, 2.5))
    nip = U(cylz(S - 10.5, Yr, c0 - 3.0, c0 + 0.01, 3.0), cylz(S - 10.5, Yr, c0 - 4.5, c0 - 3.0, 4.6))
    return ([("MGN12 rail 150", rail, "Steel - Satin", False),
             ("MGN12 rail end plugs", plugs, "Plastic - Glossy (Red)", False)],
            [("MGN12H carriage body", body, "Steel - Satin"),
             ("MGN12H end seals", seals, "Plastic - Matte (Black)"),
             ("MGN12H grease nipple", nip, "Brass - Polished")])


def kp08_body(L):
    S, Xs, Ys, kz = L["S"], L["Xs"], L["Ys"], L["kp_z"]
    base = U(box(S - 5, S, Ys - 21, Ys + 21, kz - 6.5, kz + 6.5),
             cyl((S - 5, Ys - 21, kz), (S, Ys - 21, kz), 13.0), cyl((S - 5, Ys + 21, kz), (S, Ys + 21, kz), 13.0))
    D(base, cyl((S - 6, Ys - 21, kz), (S + 1, Ys - 21, kz), 4.8), cyl((S - 6, Ys + 21, kz), (S + 1, Ys + 21, kz), 4.8))
    house = U(cylz(Xs, Ys, kz - 6.5, kz + 6.5, 28.0), box(Xs, S - 4.9, Ys - 14, Ys + 14, kz - 6.5, kz + 6.5))
    U(house, base)
    D(house, cylz(Xs, Ys, kz - 8, kz + 8, 22.0))
    ring = D(cylz(Xs, Ys, kz - 7.25, kz + 7.25, 22.0), cylz(Xs, Ys, kz - 8, kz + 8, 8.0))
    return [("KP08 housing", house, "Aluminum - Satin"), ("KP08 insert bearing", ring, "Steel - Satin")]


def coupler_body(L):
    Xs, Ys, z0, z1 = L["Xs"], L["Ys"], L["cp_z0"], L["cp_z1"]
    c = D(cylz(Xs, Ys, z0, z1, 19.0), cylz(Xs, Ys, z0 - 1, z1 + 1, 8.0))
    for i, z in enumerate((z0 + 8.0, z0 + 12.5, z0 + 17.0)):
        side = 1 if i % 2 == 0 else -1
        D(c, box(Xs - 10, Xs + 10, Ys - side * 10, Ys + side * 6.5, z - 0.4, z + 0.4))
    for z in (z0 + 3.5, z1 - 3.5):
        D(c, cylx(Ys, z, Xs - 10, Xs - 3.5, 3.5))
    return c


def nut_body(L):
    Xs, Ys = L["Xs"], L["Ys"]
    t = L["ad_top"] - L["nut_pocket"]                 # flange seat: the pocket floor
    n = U(cylz(Xs, Ys, t, t + 3.5, 22.0), cylz(Xs, Ys, t - 11.5, t + 0.01, 10.2))
    D(n, cylz(Xs, Ys, t - 13, t + 5, 8.0))
    for k in range(4):
        ang = math.radians(45 + 90 * k)
        D(n, cylz(Xs + 8 * math.cos(ang), Ys + 8 * math.sin(ang), t - 1, t + 5, 3.5))
    return n


def endstop_bodies(L):
    """MakerHawk optical endstop (listing drawing): PCB 35 x 11 stadium, holes 28 apart,
    slot sensor 14.2 long with a 6.3 mm gap centred 14.25 from one end, XH2.54 3-pin
    at the other end; everything hangs under the PCB."""
    sx, by = L["sens_x"], L["blade_y"]
    xe = sx + 14.25
    pb = L["pcb_bot"]
    pcb = U(box(xe - 29.5, xe - 5.5, by - 5.5, by + 5.5, pb, pb + 1.6),
            cylz(xe - 5.5, by, pb, pb + 1.6, 11.0), cylz(xe - 29.5, by, pb, pb + 1.6, 11.0))
    for u in (3.5, 31.5):
        D(pcb, cylz(xe - u, by, pb - 1, pb + 3, 3.2))
    sens = box(xe - 21.4, xe - 7.2, by - 3.2, by + 3.2, L["sens_tip"], pb)
    D(sens, box(xe - 17.4, xe - 11.1, by - 4, by + 4, L["sens_tip"] - 1, L["sens_tip"] + 8.0))
    xh = box(xe - 28.4, xe - 22.2, by - 3.7, by + 3.7, pb - 7.0, pb)
    plug = box(xe - 28.0, xe - 22.6, by - 3.5, by + 3.5, pb - 7.0 - 9.6, pb - 7.0)
    return [("Endstop PCB (MakerHawk)", pcb, "Plastic - Matte (Black)"),
            ("Endstop slot sensor", sens, "Plastic - Matte (Black)"),
            ("Endstop XH2.54 3-pin", xh, "Plastic - Matte (White)"),
            ("Endstop XH plug + cable", plug, "Plastic - Matte (White)")]


def electronics_bodies(L):
    xb = L["S"] + L["T"] + 6.0                             # LM2596 board on its standoffs
    lc = L["lm_c"]
    pcb = box(xb, xb + 1.6, lc[0] - 33.15, lc[0] + 33.15, lc[1] - 18.15, lc[1] + 18.15)
    for (y, z) in L["lm_holes"]:
        D(pcb, cylx(y, z, xb - 1, xb + 3, 3.2))
    disp = box(xb + 1.6, xb + 9.0, lc[0] - 21, lc[0] + 1, lc[1] - 6, lc[1] + 6)
    ind = cyl((xb + 1.6, lc[0] + 12, lc[1] - 4), (xb + 8.6, lc[0] + 12, lc[1] - 4), 12.5)
    chip = box(xb + 1.6, xb + 6.1, lc[0] + 4, lc[0] + 14, lc[1] + 6, lc[1] + 15)
    caps = U(cyl((xb + 1.6, lc[0] + 25, lc[1] + 8), (xb + 12.6, lc[0] + 25, lc[1] + 8), 8.0),
             cyl((xb + 1.6, lc[0] - 25, lc[1] + 8), (xb + 12.6, lc[0] - 25, lc[1] + 8), 8.0))
    term = U(box(xb + 1.6, xb + 11.6, lc[0] - 33, lc[0] - 25.5, lc[1] - 10, lc[1] + 0),
             box(xb + 1.6, xb + 11.6, lc[0] + 25.5, lc[0] + 33, lc[1] - 10, lc[1] + 0))
    pot = box(xb + 1.6, xb + 11.6, lc[0] - 8, lc[0] + 2, lc[1] + 9, lc[1] + 14)
    # Seeed XIAO ESP32C6: 21 x 17.8 PCB (Seeed wiki); 1.0 thick, 7 castellated pads a side
    # on 2.54, USB-C 8.94 x 7.35 x 3.26 at one end, chip mid-board, ceramic antenna and
    # U.FL at the far end, BOOT/RESET beside the USB-C. Stood flat behind the lid, parts
    # facing the lid, USB-C down.
    cy, cz = L["xiao_y"], L["xiao_z"]
    px, pz0 = L["box_xo"] - 7.3, cz - 10.5
    xiao = box(px, px + 1.0, cy - 8.9, cy + 8.9, pz0, pz0 + 21.0)
    for k in range(7):
        for s in (-1, 1):
            D(xiao, cylx(cy + s * 8.9, pz0 + 2.88 + 2.54 * k, px - 0.1, px + 1.1, 1.0))
    usb = box(px + 1.0, px + 4.26, cy - 4.47, cy + 4.47, pz0 - 1.0, pz0 + 6.35)
    xchip = U(box(px + 1.0, px + 1.9, cy - 2.5, cy + 2.5, pz0 + 9.0, pz0 + 14.0),
             box(px + 1.0, px + 1.8, cy - 6.5, cy - 3.5, pz0 + 9.5, pz0 + 12.5))     # + flash
    ant = U(box(px + 1.0, px + 2.1, cy - 3.0, cy + 0.2, pz0 + 18.4, pz0 + 20.0),
            box(px + 1.0, px + 2.25, cy + 3.0, cy + 5.6, pz0 + 17.4, pz0 + 20.0))     # + U.FL
    btn = U(box(px + 1.0, px + 1.6, cy - 8.2, cy - 5.6, pz0 + 1.0, pz0 + 3.0),
            box(px + 1.0, px + 1.6, cy + 5.6, cy + 8.2, pz0 + 1.0, pz0 + 3.0))
    led = U(box(px + 1.0, px + 1.5, cy - 7.5, cy - 6.7, pz0 + 6.5, pz0 + 8.1),
            box(px + 1.0, px + 1.5, cy + 6.7, cy + 7.5, pz0 + 6.5, pz0 + 8.1))
    # CENTROPOWER female 5.5 x 2.1 barrel jack with screw terminals (generic 38 x 14 x 13):
    # round socket end down through the box floor, terminal block up, screws to the lid
    jx, jy, jz = L["jack"]
    jbar = D(cylz(jx, jy, jz, jz + 16.0, 11.5), cylz(jx, jy, jz - 1, jz + 12.0, 5.6))
    U(jbar, cylz(jx, jy, jz + 1.0, jz + 12.5, 2.1))
    jblk = box(jx - 6.5, jx + 6.5, jy - 7.0, jy + 7.0, jz + 16.0, jz + 38.0)
    for s in (-1, 1):
        D(jblk, cylz(jx, jy + s * 3.5, jz + 30.0, jz + 38.1, 3.0))
    jscr = U(cylx(jy - 3.5, jz + 33.5, jx + 6.49, jx + 7.0, 4.5),
             cylx(jy + 3.5, jz + 33.5, jx + 6.49, jx + 7.0, 4.5))
    return [("LM2596 PCB 66x36 (voltmeter version)", pcb, "Plastic - Glossy (Blue)"),
            ("LM2596 display", disp, "Plastic - Glossy (Red)"),
            ("LM2596 inductor", ind, "Plastic - Matte (Black)"),
            ("LM2596 chip", chip, "Plastic - Matte (Black)"),
            ("LM2596 capacitors", caps, "Aluminum - Satin"),
            ("LM2596 terminal blocks", term, "Plastic - Glossy (Blue)"),
            ("LM2596 trim pot", pot, "Plastic - Glossy (Blue)"),
            ("Seeed XIAO ESP32C6 PCB", xiao, "Plastic - Matte (Black)"),
            ("XIAO USB-C", usb, "Steel - Satin"),
            ("XIAO ESP32-C6 chip + flash", xchip, "Plastic - Matte (Black)"),
            ("XIAO antenna + U.FL", ant, "Plastic - Glossy (White)"),
            ("XIAO BOOT + RESET buttons", btn, "Plastic - Matte (Gray)"),
            ("XIAO LEDs", led, "Plastic - Glossy (Yellow)"),
            ("Barrel jack 5.5x2.1 socket (CENTROPOWER female)", jbar, "Plastic - Matte (Black)"),
            ("Barrel jack terminal block", jblk, "Plastic - Glossy (Green)"),
            ("Barrel jack terminal screws", jscr, "Steel - Satin")]


def pedal_placeholder(L):
    w = L["pedal_w"]
    return box(-w / 2, w / 2, L["press_y"] - 15, 20, L["pedal_top"] - 14, L["pedal_top"])


# ------------------------------- the scan ----------------------------------------
def ensure_scan(design, scale, x_shift):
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
    """bodies: list of (temp_body, appearance_name, body_name). Returns the occurrence."""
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
        ap = None
        if apname:
            ap = design.appearances.itemByName(apname) or lib.appearances.itemByName(apname)
        if ap is not None:
            body.appearance = ap
    occ.isLightBulbOn = light
    return occ


def add_group(parent, name):
    occ = parent.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ.component


def threaded_screw(parent, L):
    """Tr8x8 lead screw (8 mm major, 2 mm pitch, 4 starts, 8 mm lead) as a real thread:
    the 4-lobed cross-section swept along the axis with a 360 deg turn per 8 mm.
    Falls back to a plain 8 mm rod if the sweep fails."""
    Xs, Ys, z0, z1 = L["Xs"], L["Ys"], L["scr_bot"], L["scr_top"]
    occ = parent.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = "T8 lead screw Tr8x8 4-start (buy, in set)"

    def f(u):                                   # axial profile, period 2 mm (Tr8x2 flank 15 deg)
        rmaj, rmin = 4.0, 2.85
        if u < 0.73:
            return rmaj
        if u < 1.065:
            return rmaj - (rmaj - rmin) * (u - 0.73) / 0.335
        if u < 1.665:
            return rmin
        return rmin + (rmaj - rmin) * (u - 1.665) / 0.335
    ok = True
    pl_in = comp.constructionPlanes.createInput()
    pl_in.setByOffset(comp.xYConstructionPlane, adsk.core.ValueInput.createByReal(z0 * MM))
    plane = comp.constructionPlanes.add(pl_in)
    sk = comp.sketches.add(plane)
    pts = adsk.core.ObjectCollection.create()
    n = 160
    for i in range(n):
        th = 2 * math.pi * i / n
        u = (-8.0 * th / (2 * math.pi)) % 2.0
        r = f(u)
        pts.add(sk.modelToSketchSpace(P(Xs + r * math.cos(th), Ys + r * math.sin(th), z0)))
    pts.add(pts.item(0))
    sk.sketchCurves.sketchFittedSplines.add(pts)
    sk2 = comp.sketches.add(comp.xZConstructionPlane)
    line = sk2.sketchCurves.sketchLines.addByTwoPoints(sk2.modelToSketchSpace(P(Xs, Ys, z0)),
                                                       sk2.modelToSketchSpace(P(Xs, Ys, z1)))
    note = "threaded"
    if sk.profiles.count == 0:
        ok = False
        note = "no closed profile"
    if ok:
        path = comp.features.createPath(line, False)
        si = comp.features.sweepFeatures.createInput(sk.profiles.item(0), path,
                                                     adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        si.twistAngle = adsk.core.ValueInput.createByString("%g deg" % (360.0 * (z1 - z0) / 8.0))
        try:
            comp.features.sweepFeatures.add(si)
        except Exception as e:          # cosmetic only: fall back to a plain rod below
            ok = False
            note = "sweep failed (%s)" % str(e).splitlines()[0][:80]
    if not ok:
        bf = comp.features.baseFeatures.add()
        bf.startEdit()
        comp.bRepBodies.add(cylz(Xs, Ys, z0, z1, 8.0), bf)
        bf.finishEdit()
    sk.isVisible = False
    sk2.isVisible = False
    plane.isLightBulbOn = False
    lib = app.materialLibraries.itemByName("Fusion Appearance Library")
    design = adsk.fusion.Design.cast(app.activeProduct)
    ap = design.appearances.itemByName("Stainless Steel - Satin") or lib.appearances.itemByName("Stainless Steel - Satin")
    for i in range(comp.bRepBodies.count):
        comp.bRepBodies.item(i).appearance = ap
        comp.bRepBodies.item(i).name = "Tr8x8 lead screw"
    return note


def find_occ(root, name):
    for i in range(root.allOccurrences.count):
        o = root.allOccurrences.item(i)
        if o.component.name == name:
            return o
    return None


def slider_joint(root, occ_a, occ_b, zmin, zmax, name):
    body = occ_b.bRepBodies.item(0)
    geo = adsk.fusion.JointGeometry.createByPoint(body.vertices.item(0))
    ji = root.asBuiltJoints.createInput(occ_a, occ_b, geo)
    ji.setAsSliderJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
    j = root.asBuiltJoints.add(ji)
    j.name = name
    lim = adsk.fusion.SliderJointMotion.cast(j.jointMotion).slideLimits
    lim.isMinimumValueEnabled = True
    lim.minimumValue = zmin * MM
    lim.isMaximumValueEnabled = True
    lim.maximumValue = zmax * MM
    return j


def round_frame_top(root, L, body):
    """Rounds on the frame, done with a real Fusion fillet on a scratch copy and copied
    back, so the assembly, the interference check and frame.stl all get them:
      2.5 mm  the common top's outer edges (motor lip, spine, box) and the cable slot
      1.5 mm  the box's lid face, round its outside (the lid sits in a 2.5 mm rebate)
      2.5 mm  the box underside's front edge
      6.0 mm  blends where the underside runs into the spine and the back panel, and
              where the flange's top runs into the panel, so they read as one surface
      1.0 mm  lead-in on the motor pocket
    If Fusion can't blend a set, it drops the last sets one at a time and says so."""
    Xs, Ys = L["Xs"], L["Ys"]
    zt, xo, zbx = L["box_z1"], L["box_xo"], L["box_zb"]
    y0, y1 = L["box_y"]
    fy0, fz1, sx, z0b = L["fl_y0"], L["fl_z1"], L["S"] + L["T"], L["box_z0"]
    ybk = L["brace_yb"]
    pk = 21.6 if L["motor_lip"] > 0 else -1.0
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = SCRATCH_NAME
    bf = comp.features.baseFeatures.add()
    bf.startEdit()
    comp.bRepBodies.add(body, bf)
    bf.finishEdit()
    b = comp.bRepBodies.item(0)
    sets = {k: adsk.core.ObjectCollection.create()
            for k in ("top", "lid face", "back corner", "underside", "blend", "pocket")}

    def near(a, v):
        return abs(a - v) < 0.02
    for e in b.edges:
        if e.geometry.curveType != adsk.core.Curve3DTypes.Line3DCurveType:
            continue
        p, q = e.startVertex.geometry, e.endVertex.geometry
        x0, yy0, z0, x1, yy1, z1 = p.x / MM, p.y / MM, p.z / MM, q.x / MM, q.y / MM, q.z / MM
        mx, my = (x0 + x1) / 2, (yy0 + yy1) / 2
        if near(x0, xo) and near(x1, xo):
            if ((near(yy0, y0) and near(yy1, y0)) or (near(yy0, y1) and near(yy1, y1))
                    or (near(yy0, fy0) and near(yy1, fy0)) or (near(yy0, ybk) and near(yy1, ybk))
                    or (near(z0, zt) and near(z1, zt)) or (near(z0, zbx) and near(z1, zbx))):
                sets["lid face"].add(e)
            elif near(z0, fz1) and near(z1, fz1):
                sets["blend"].add(e)                       # flange top into the panel
        elif near(yy0, ybk) and near(yy1, ybk) and not (near(z0, zt) and near(z1, zt)):
            sets["back corner"].add(e)                     # the brace's face
        elif near(x0, L["S"]) and near(x1, L["S"]) and near(yy0, y1) and near(yy1, y1):
            sets["back corner"].add(e)                     # spine's back corner, into the cove
        elif near(x0, sx) and near(x1, sx) and near(z0, z0b) and near(z1, z0b):
            sets["blend"].add(e)                           # underside into the spine
        elif (near(yy0, fy0) and near(yy1, fy0) and abs(x1 - x0) > 1 and abs(z1 - z0) > 1
              and min(x0, x1) > sx - 0.1):
            sets["blend"].add(e)                           # underside into the back panel
        elif near(z0, zt) and near(z1, zt):
            sets["pocket" if abs(mx - Xs) <= pk and abs(my - Ys) <= pk else "top"].add(e)
        elif ((near(yy0, y0) and near(yy1, y0)) or (near(yy0, y1) and near(yy1, y1))) \
                and abs(x1 - x0) > 1 and abs(z1 - z0) > 1 and min(x0, x1) > L["S"] + L["T"] - 3.1:
            sets["underside"].add(e)
    plan = [("top", 2.5, True), ("lid face", 1.5, True), ("back corner", 2.5, True),
            ("underside", 2.5, False), ("blend", 6.0, True), ("pocket", 1.0, False)]
    done, out = None, None
    for keep in (["top", "lid face", "back corner", "underside", "blend", "pocket"],
                 ["top", "lid face", "underside", "blend", "pocket"],
                 ["top", "lid face", "underside", "pocket"], ["top", "lid face", "pocket"],
                 ["top", "pocket"], ["pocket"]):
        fi = comp.features.filletFeatures.createInput()
        for (k, r, chain) in plan:
            if k in keep and sets[k].count:
                fi.edgeSetInputs.addConstantRadiusEdgeSet(sets[k], adsk.core.ValueInput.createByReal(r * MM), chain)
        try:
            ff = comp.features.filletFeatures.add(fi)
        except RuntimeError as ex:
            print("frame rounds: Fusion could not blend %s (%s); trying fewer" % ("+".join(keep), str(ex)[:80]))
            continue
        out = tbm.copy(comp.bRepBodies.item(0))
        ff.deleteMe()
        done = keep
        break
    print("frame rounds: " + ", ".join("%s %d" % (k, sets[k].count) for k in sets)
          + "; applied: " + ("+".join(done) if done else "none"))
    if out is None:
        out = tbm.copy(b)
    bf.deleteMe()
    occ.deleteMe()
    return out


def delete_old(root):
    for i in range(root.asBuiltJoints.count - 1, -1, -1):
        root.asBuiltJoints.item(i).deleteMe()
    for name in (ASM_NAME, PRINT_NAME, SCRATCH_NAME):
        for i in range(root.occurrences.count - 1, -1, -1):
            o = root.occurrences.item(i)
            if o.component.name == name:
                o.deleteMe()


def interference(parts, L):
    """parts: list of (name, temp_body, moves). Checks home, up stop and down stop."""
    report = []
    states = [("home", 0.0), ("up stop", L["up_margin"]), ("down stop", -L["stroke"])]
    skip = {frozenset(("MGN12H carriage body", "MGN12 rail 150")),
            frozenset(("MGN12H end seals", "MGN12 rail 150"))}
    for sname, dz in states:
        placed = [(n, moved(b, dz=dz) if mv else b, mv) for (n, b, mv) in parts]
        for i in range(len(placed)):
            for j in range(i + 1, len(placed)):
                ni, bi, mi = placed[i]
                nj, bj, mj = placed[j]
                if mi == mj or frozenset((ni, nj)) in skip:
                    continue
                if sname == "down stop" and "Sustain pedal" in (ni + nj):
                    continue
                a = tbm.copy(bi)
                ok = tbm.booleanOperation(a, tbm.copy(bj), adsk.fusion.BooleanTypes.IntersectionBooleanType)
                if ok and a.faces.count > 0 and a.volume > 5e-4:
                    report.append("%s: %s x %s = %.1f mm3" % (sname, ni, nj, a.volume * 1000))
    for grp in (True, False):                     # parts that move together, at home
        same = [(n, b) for (n, b, mv) in parts if mv == grp]
        for i in range(len(same)):
            for j in range(i + 1, len(same)):
                if frozenset((same[i][0], same[j][0])) in skip:
                    continue
                a = tbm.copy(same[i][1])
                ok = tbm.booleanOperation(a, tbm.copy(same[j][1]), adsk.fusion.BooleanTypes.IntersectionBooleanType)
                if ok and a.faces.count > 0 and a.volume > 5e-4:
                    report.append("home: %s x %s = %.1f mm3" % (same[i][0], same[j][0], a.volume * 1000))
    return report


def back_pad_body(L):
    """TPU pad glued on the back brace's face; the only thing that touches the panel."""
    z0, zt, yb = L["brace_z0"], L["box_z1"], L["brace_yb"]
    return rbox_y(L["S"] + 4, L["box_xo"] - 4, yb, yb + L["brace_pad"], z0 + 4, zt - 4, 2.0)


PRINT_POSE = {
    "Back pad": ((1, 0, 0), 90),
    "Piano mount": ((1, 0, 0), 90),          # on its front face; the tongue stands up
    "Spacer 4 mm": ((1, 0, 0), 90),
    "Electronics box lid": ((0, 1, 0), -90),
    "Bellows shelf": ((0, 1, 0), 90),
    "Endstop bracket": ((0, 1, 0), 90),
    "Tail cap": ((1, 0, 0), 180),
    "Coupler shield": ((1, 0, 0), 180),
    "Driver cap": ((1, 0, 0), 180),
    "Down-stop cap": ((1, 0, 0), 180),
}

def print_pose(name, body):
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
    for g in _INSERTS:
        _INSERTS[g] = []
    p = read_params(design)
    L = layout(p)
    place(L)
    problems = check_layout(L)
    for msg in problems:
        print("LAYOUT PROBLEM:", msg)
    print(ensure_scan(design, p["scan_scale"], p["scan_x_shift"]))
    delete_old(root)

    frame = round_frame_top(root, L, frame_body(L))
    arm = arm_body(L)
    pad = pad_body(L)
    mount = mount_body(L)
    lid = lid_body(L)
    up_b, dn_b = bumper_bodies(L)
    bel_home = bellows_body(L, L["shelf_z0"] + 2.5 - L["bel_z0"], L["bel_z0"])
    static_printed = [
        ("Frame", frame, CF, "PA6-CF"),
        ("Bellows shelf", shelf_body(L), CF, "PA6-CF"),
        ("Endstop bracket", endstop_bracket_body(L), CF, "PA6-CF"),
        ("Shaft collar", collar_body(L), CF, "PA6-CF"),
        ("5-8 mm shaft sleeve", sleeve_body(L), CF, "PA6-CF"),
        ("Electronics box lid", lid, CF, "PETG"),
        ("Coupler shield", coupler_shield_body(L), CF, "PETG"),
        ("Driver cap", driver_cap_body(L), CF, "PETG"),
        ("Up-stop bumper", up_b, TPU, "TPU 95A"),
        ("Back pad", back_pad_body(L), TPU, "TPU 95A"),
        ("Down-stop cap", dn_b, TPU, "TPU 95A"),
    ]
    moving_printed = [
        ("Pusher arm", arm, CF, "PA6-CF"),
        ("Pad", pad, CF, "PA6-CF"),
        ("Pad cushion", cushion_body(L), TPU, "TPU 95A"),
        ("Tail cap", tail_cap_body(L), CF, "PETG"),
    ]
    rail_parts, car_parts = rail_carriage_bodies(L)
    static_bought = servo42c_bodies(L) + kp08_body(L) + endstop_bodies(L) + electronics_bodies(L)
    static_bought += [("Coupler 8x8 D19 L25 (in set)", coupler_body(L), "Aluminum - Satin")]
    static_bought += [(n, b, ap) for (n, b, ap, _) in rail_parts]
    ys = (L["st_y0"] + L["st_y1"]) / 2
    S = L["S"]
    m5 = U(cylz(S - 6, ys, L["ds_block_top"] - 8, L["ds_head_top"] - 5, 5.0),
           cylz(S - 6, ys, L["ds_head_top"] - 5, L["ds_head_top"], 8.5),
           cylz(S - 6, ys, L["ds_block_top"] + 2, L["ds_block_top"] + 6, 9.2))
    static_bought += [("Down-stop M5x25 + jam nut", m5, "Stainless Steel - Satin")]
    moving_bought = car_parts + [("T8 brass nut", nut_body(L), "Brass - Polished")]
    pedal = pedal_placeholder(L)

    # --- assembly tree ---
    asm = add_group(root, ASM_NAME)
    add_part(asm, MOUNT_NAME, [(tbm.copy(mount), CF, "Piano mount")])
    add_part(asm, "Heat-set inserts (Part A)", [(b, GOLD, "insert") for b in _INSERTS["mount"]])
    add_part(asm, "Sustain pedal (placeholder from scan)", [(tbm.copy(pedal), "Brass - Matte", "Sustain pedal")])
    act = add_group(asm, ACT_NAME)
    for (n, b, ap, mat) in static_printed:
        add_part(act, "%s (print, %s)" % (n, mat), [(tbm.copy(b), ap, n)])
    add_part(act, "Screw bellows (print, TPU 95A)", [(tbm.copy(bel_home), TPU, "Screw bellows")])
    for (n, b, ap) in static_bought:
        add_part(act, n + " (buy)", [(tbm.copy(b), ap, n)])
    add_part(act, "Heat-set inserts", [(b, GOLD, "insert") for b in _INSERTS["static"]])
    screw_note = threaded_screw(act, L)
    mov = add_group(act, MOV_NAME)
    for (n, b, ap, mat) in moving_printed:
        add_part(mov, "%s (print, %s)" % (n, mat), [(tbm.copy(b), ap, n)])
    for (n, b, ap) in moving_bought:
        add_part(mov, n + " (buy)", [(tbm.copy(b), ap, n)])
    add_part(mov, "Heat-set inserts (moving)", [(b, GOLD, "insert") for b in _INSERTS["moving"]])

    # --- joints: the carriage through its stroke; Part B on Part A within its slots ---
    jnote = []
    o_mov, o_frame = find_occ(root, MOV_NAME), find_occ(root, "Frame (print, PA6-CF)")
    o_act, o_mount = find_occ(root, ACT_NAME), find_occ(root, MOUNT_NAME)
    slider_joint(root, o_mov, o_frame, -L["stroke"], p["up_margin"], "Carriage stroke")
    jnote.append("carriage stroke %.1f..+%.1f" % (-L["stroke"], p["up_margin"]))
    slider_joint(root, o_act, o_mount, -12.0, 12.0, "Part B height on Part A")
    jnote.append("Part B on Part A -12..+12")
    # --- grounding: the assembly is pinned and every part rides with its group, so a
    # drag can only slide Part B on its joint and the carriage on its stroke ---
    # (setting the flag reorders the list, so take the list first)
    for comp, keep in ((asm, ACT_NAME), (act, MOV_NAME), (mov, None)):
        for o in [comp.occurrences.item(i) for i in range(comp.occurrences.count)]:
            if o.component.name != keep:
                o.isGroundToParent = True
    find_occ(root, ASM_NAME).isGrounded = True
    jnote.append("grounded")

    # --- interference (inserts, bellows, threaded screw left out) ---
    parts = [(n, b, False) for (n, b, _, _) in static_printed]
    parts += [(n, b, False) for (n, b, _) in static_bought]
    parts += [("Piano mount", mount, False), ("Sustain pedal", pedal, False),
              ("Lead screw (envelope)", cylz(L["Xs"], L["Ys"], L["scr_bot"], L["scr_top"], 8.0), False)]
    parts += [(n, b, True) for (n, b, _, _) in moving_printed]
    parts += [(n, b, True) for (n, b, _) in moving_bought]
    rep = interference(parts, L)

    # --- print layout (hidden) ---
    pcomp = add_group(root, PRINT_NAME)
    prints = [(n, b, ap) for (n, b, ap, _) in static_printed + moving_printed]
    prints += [("Piano mount", mount, CF), ("Spacer 4 mm", spacer_body(L), CF),
               ("Screw bellows", bellows_body(L, 34.0, 0.0), TPU)]
    x = 0.0
    sizes = []
    for (n, b, ap) in prints:
        pb = print_pose(n, b)
        bb = pb.boundingBox
        sizes.append((n, (bb.maxPoint.x - bb.minPoint.x) / MM, (bb.maxPoint.y - bb.minPoint.y) / MM,
                      (bb.maxPoint.z - bb.minPoint.z) / MM, b.volume))
        t = adsk.core.Matrix3D.create()
        t.translation = Vec(x * MM, 0, 0)
        tbm.transform(pb, t)
        add_part(pcomp, n, [(pb, ap, n)])
        x += (bb.maxPoint.x - bb.minPoint.x) / MM + 20
    for o in [pcomp.occurrences.item(i) for i in range(pcomp.occurrences.count)]:
        o.isGroundToParent = True
    for name in (PRINT_NAME, SCAN_NAME):
        o = find_occ(root, name)
        if o is not None:
            o.isGrounded = True
    find_occ(root, PRINT_NAME).isLightBulbOn = False

    print("parameters:", ", ".join("%s=%g" % (k, p[k]) for k, _, _, _ in PARAMS))
    for k in ("S", "Yr", "felt_bot", "arm_bot", "ad_top", "stroke", "down_stop", "up_stop", "kp_z",
              "mp_z0", "mot_z1", "rail_z0", "rail_z1", "z_fb", "box_z0", "box_z1", "fl_z0", "fl_z1"):
        print("  %-10s %7.1f" % (k, L[k]))
    for (n, sx, sy, sz, v) in sizes:
        print("  print %-22s %5.0f x %5.0f x %5.0f mm  %6.1f cm3" % (n, sx, sy, sz, v))
    print("inserts: %d static, %d moving, %d in Part A" % (len(_INSERTS["static"]), len(_INSERTS["moving"]),
                                                           len(_INSERTS["mount"])))
    print("lead screw:", screw_note)
    print("joints:", "; ".join(jnote))
    print("interference:", "none" if not rep else "")
    for r in rep:
        print("  ", r)
    print("layout problems:", "none" if not problems else len(problems))


def pedal_design():
    """The open design that holds the actuator, whichever document is in front."""
    for i in range(app.documents.count):
        d = app.documents.item(i)
        des = adsk.fusion.Design.cast(d.products.itemByProductType("DesignProductType"))
        if des is None:
            continue
        r = des.rootComponent
        for j in range(r.occurrences.count):
            if r.occurrences.item(j).component.name == ASM_NAME:
                return des
    raise RuntimeError("no open design holds '%s'" % ASM_NAME)


def export(out_dir):
    design = pedal_design()
    root = design.rootComponent
    em = design.exportManager
    stl_dir = os.path.join(out_dir, "stl")
    os.makedirs(stl_dir, exist_ok=True)
    for f in os.listdir(stl_dir):
        if f.endswith(".stl"):
            os.remove(os.path.join(stl_dir, f))
    pr = find_occ(root, PRINT_NAME).component
    asmc = find_occ(root, ASM_NAME).component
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
