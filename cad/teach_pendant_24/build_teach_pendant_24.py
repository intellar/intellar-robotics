"""
Parametric FreeCAD CAD generator for the Intellar Robotics Teach Pendant (2.4" ILI9341, portrait).

Replaces TeachPendant28 (damaged 2.8" screen). Same concept, smaller and with fixed tolerances:
  - 2.4" SPI TFT module (PCB 42.72 x 77.18 mm, glass 60.26 mm long, 4x M3 holes)
  - Intellar Engine main_board (35.31 x 55.88 mm) screwed down on 3x M2 bosses at its own corner holes
    (Pad_e101140 / e57635 / e57633 of main_board.kicad_pcb, pad Ø4 / drill Ø2.1)
  - peri_ecran_touch adapter (36.27 x 10.87 mm) plugged in the TFT 14-pin header J2
  - LiPo 800 mAh (40 x 25 x 8 mm) + anti-puncture retainer plate
  - peri_imu_chain (14.48 x 12.21 mm, no mounting holes) -> pocket + hold-down clamp + M2 screws

Run with FreeCAD:
    "C:\\Program Files\\FreeCAD 26.3\\bin\\freecadcmd.exe" build_teach_pendant_24.py

Coordinate convention (screen seen from the front, portrait):
    X = width  (screen short axis)      Y = length (screen long axis, +Y = J4 / top end, -Y = J2 header end)
    Z = height (0 = outer bottom, +Z toward the screen glass)
    Origin (X=0, Y=0) = centre of the TFT PCB.
"""

import os
import FreeCAD as App
import Part
import Mesh

OUT_DIR = os.path.dirname(os.path.abspath(__file__))
FC_DIR = os.path.join(OUT_DIR, "freecad")
STEP_DIR = os.path.join(OUT_DIR, "step")
STL_DIR = os.path.join(OUT_DIR, "stl")
for d in (FC_DIR, STEP_DIR, STL_DIR):
    os.makedirs(d, exist_ok=True)

# ---------------------------------------------------------------------------
# TFT 2.4" module (from the mechanical drawing)
# ---------------------------------------------------------------------------
SCR_W = 42.72           # PCB width  (X)
SCR_L = 77.18           # PCB length (Y)
GLASS_L = 60.26         # glass / metal frame length (Y)
GLASS_TOP_MARGIN = SCR_L - GLASS_L - 10.41     # 6.51 mm from J4 end
GLASS_BOT_MARGIN = 10.41                       # from J2 end
GLASS_CY = (SCR_L / 2.0 - GLASS_TOP_MARGIN) - GLASS_L / 2.0     # +1.95 mm

# Clearance around the screen inside the bezel: "un peu moins de 1 mm de chaque cote"
SCR_CLEAR = 0.8         # per side  (2.8 version only had 0.4 total and a glass recess SMALLER than the glass)

HOLE_DX = SCR_W / 2.0 - 3.00                   # +/-18.36
HOLE_Y_TOP = SCR_L / 2.0 - 3.00                # +35.59
HOLE_Y_BOT = -SCR_L / 2.0 + 6.92               # -31.67
SCREEN_HOLES_TOP = [(-HOLE_DX, HOLE_Y_TOP), (HOLE_DX, HOLE_Y_TOP)]
SCREEN_HOLES_BOT = [(-HOLE_DX, HOLE_Y_BOT), (HOLE_DX, HOLE_Y_BOT)]

PCB_T = 1.6             # TFT PCB thickness (assumed)
PCB_ZONE_D = PCB_T + 0.3        # bezel recess depth that holds the PCB
GLASS_ZONE_D = 4.0              # bezel recess depth above PCB for glass + touch + frame  (MEASURE & ADJUST)
FRONT_T = 1.6                   # front plate thickness of the bezel
BEZEL_H = PCB_ZONE_D + GLASS_ZONE_D + FRONT_T

# Viewing window (2.4": active area 36.72 x 48.96)
WIN_W = 39.0
WIN_L = 51.5
WIN_CY = GLASS_CY

# ---------------------------------------------------------------------------
# Case
# ---------------------------------------------------------------------------
WALL = 2.2
FLOOR = 2.0
CORNER_R = 5.0
INNER_W = 44.6                          # 44.32 recess + a bit
OUTER_W = INNER_W + 2 * WALL            # 49.0
Y_OUT_BOT = -41.7
Y_OUT_TOP = 42.2
OUTER_L = Y_OUT_TOP - Y_OUT_BOT         # 83.9
OUTER_CY = (Y_OUT_TOP + Y_OUT_BOT) / 2.0

BODY_H = 23.5                           # top of body = underside of TFT PCB

# Components
BATT_L, BATT_W, BATT_H = 43.0, 27.0, 8.6        # pocket (battery 40 x 25 x 8)
MB_L, MB_W = 56.6, 36.2                         # pocket for main_board 55.88 x 35.31
MB_BOARD_L, MB_BOARD_W = 55.88, 35.31
MB_T = 1.6
MB_Z = FLOOR + BATT_H + 1.4                     # 12.0  underside of main_board
ENG_X0 = -MB_W / 2.0                            # centred in X: free strips on both sides for the D-shaped screw posts
ENG_CX = ENG_X0 + MB_W / 2.0
ENG_Y0 = -21.5
ENG_Y1 = ENG_Y0 + MB_L
ENG_CY = (ENG_Y0 + ENG_Y1) / 2.0
# board origin (KiCad top-left corner of the Edge.Cuts) in case coordinates; board rel (xr, yr) -> (BX0 + xr, BY0 - yr)
BX0 = ENG_X0 + (MB_W - MB_BOARD_W) / 2.0
BY0 = ENG_Y1 - (MB_L - MB_BOARD_L) / 2.0

BATT_CX = ENG_CX + 1.0                          # JST battery connectors are on the -X edge
BATT_CY = ENG_CY

# peri_ecran_touch adapter (36.27 x 10.87) plugged under the TFT header J2 (female header 8.5 mm tall)
ADAPT_L, ADAPT_W = 36.27, 10.87
ADAPT_Z_TOP = BODY_H - 8.5 + 0.0                # adapter top surface
ADAPT_Z_BOT = ADAPT_Z_TOP - 1.6
ADAPT_Y0 = -SCR_L / 2.0 + 0.6
ADAPT_Y1 = ADAPT_Y0 + ADAPT_W

# peri_imu_chain: 14.48 x 12.21, 1.6 thick, under the adapter (adapter is high, IMU is low)
IMU_BW, IMU_BL = 14.478, 12.211
IMU_PW, IMU_PL = IMU_BW + 0.6, IMU_BL + 0.7     # pocket
IMU_Z = 7.0                                      # platform top
IMU_POCKET_D = 1.2
IMU_BOARD_TOP = IMU_Z - IMU_POCKET_D + 1.6       # 7.4
IMU_CX = ENG_CX
IMU_CY = -32.75
IX0 = IMU_CX - IMU_BW / 2.0
IY0 = IMU_CY + IMU_BL / 2.0                      # board top edge (KiCad "top" = +Y)

# Hold-down clamp for the IMU board (it has no mounting holes): M2 self-tapping screws
CLAMP_T = 1.6
CLAMP_OVERLAP = 1.2           # mm of board edge covered by the clamp
CLAMP_HOLE_OFF = 2.9          # screw axis distance from board edge
CLAMP_BOSS_R = 2.4
M2_PILOT_R = 0.8
M2_CLEAR_R = 1.15
# main_board mounting holes (3x "Pad_e*" in intellar-engine/hardware/main_board/main_board.kicad_pcb:
# pad Ø4 mm, drill Ø2.1 mm = M2 clearance). They are the board's own corner holes, so the engine is
# screwed down on 3 M2 bosses instead of being held by a flat clamp.
# KiCad coordinates are given relative to the Edge.Cuts bounding-box top-left (35.306 x 55.88 mm).
MB_ORIGIN_KICAD = (128.2695, 74.798)
MB_HOLES_KICAD = [(130.937, 77.211),    # Pad_e101140  (corner near the JST / battery end)
                  (161.163, 127.884),   # Pad_e57635   (opposite corner, next to the Debug header end)
                  (130.810, 128.265)]   # Pad_e57633   (third corner)
MB_HOLES = [(kx - MB_ORIGIN_KICAD[0], ky - MB_ORIGIN_KICAD[1]) for kx, ky in MB_HOLES_KICAD]
MB_BOSS_R = 2.5               # M2 boss radius (board pad is Ø4, the boss covers it)
M2_PILOT_D = 6.0              # thread engagement in the boss (M2x8: 1.6 PCB + 6.4)
IMU_CLAMP_XR = (8.6, 12.8)

M3_PILOT_R = 1.35
M3_CLEAR_R = 1.7


def rounded_box(length, width, height, radius, z0=0.0, cy=0.0):
    """Box centered in X, centered on cy in Y, rounded vertical corners (length along Y, width along X)."""
    box = Part.makeBox(width, length, height, App.Vector(-width / 2.0, -length / 2.0, z0))
    edges = [e for e in box.Edges if abs(e.Vertexes[0].Point.x - e.Vertexes[1].Point.x) < 1e-6
             and abs(e.Vertexes[0].Point.y - e.Vertexes[1].Point.y) < 1e-6]
    shape = box.makeFillet(min(radius, width / 2.0 - 0.1), edges)
    shape.translate(App.Vector(0, cy, 0))
    return shape


def make_box(cx, cy, z0, lx, ly, lz):
    return Part.makeBox(lx, ly, lz, App.Vector(cx - lx / 2.0, cy - ly / 2.0, z0))


def box_xyxy(x0, y0, x1, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, App.Vector(x0, y0, z0))


def cyl(x, y, z0, h, r):
    return Part.makeCylinder(r, h, App.Vector(x, y, z0))


def board_to_case(xr, yr):
    return BX0 + xr, BY0 - yr


def build_body():
    body = rounded_box(OUTER_L, OUTER_W, BODY_H, CORNER_R, 0.0, OUTER_CY)
    cav_y0, cav_y1 = Y_OUT_BOT + WALL, Y_OUT_TOP - WALL
    cavity = rounded_box(cav_y1 - cav_y0, INNER_W, BODY_H - FLOOR + 1.0, 2.8, FLOOR, (cav_y0 + cav_y1) / 2.0)
    body = body.cut(cavity)

    # --- 1. Battery pocket ribs (LiPo 43 x 27 pocket, height 8.6) -------------------------------------------
    rib_t = 1.2
    bx0, bx1 = BATT_CX - BATT_W / 2.0, BATT_CX + BATT_W / 2.0
    by0, by1 = BATT_CY - BATT_L / 2.0, BATT_CY + BATT_L / 2.0
    # end stops (full width)
    body = body.fuse(box_xyxy(bx0 - rib_t, by1, bx1 + rib_t, by1 + rib_t, FLOOR, FLOOR + BATT_H))
    body = body.fuse(box_xyxy(bx0 - rib_t, by0 - rib_t, bx1 + rib_t, by0, FLOOR, FLOOR + BATT_H))
    # side ribs: only short segments at both ends, middle left open for the JST wire
    for (sx0, sx1) in ((bx0 - rib_t, bx0), (bx1, bx1 + rib_t)):
        body = body.fuse(box_xyxy(sx0, by0, sx1, by0 + 10.0, FLOOR, FLOOR + BATT_H))
        body = body.fuse(box_xyxy(sx0, by1 - 10.0, sx1, by1, FLOOR, FLOOR + BATT_H))

    # --- 2. main_board ledges + lateral stop posts -----------------------------------------------------------
    ledges = [((0.3, 0.3), (5.3, 1.5)), ((0.3, 54.4), (5.3, 55.6)),
              ((30.0, 54.4), (35.0, 55.6)), ((30.5, 0.3), (32.5, 1.5))]
    for (xa, ya), (xb, yb) in ledges:
        xa_c, ya_c = board_to_case(xa, ya)
        xb_c, yb_c = board_to_case(xb, yb)
        body = body.fuse(box_xyxy(min(xa_c, xb_c), min(ya_c, yb_c), max(xa_c, xb_c), max(ya_c, yb_c), FLOOR, MB_Z))
    post_top = MB_Z + 1.0
    ex1 = ENG_X0 + MB_W
    posts = [
        (ex1, ENG_Y0 - 1.5, ex1 + 1.8, ENG_Y0 + 3.0), (ENG_X0 - 1.8, ENG_Y0 - 1.5, ENG_X0, ENG_Y0 + 3.0),
        (ENG_X0, ENG_Y0 - 1.5, ENG_X0 + 4.0, ENG_Y0), (ex1 - 4.0, ENG_Y0 - 1.5, ex1, ENG_Y0),
        (ENG_X0, ENG_Y1, ENG_X0 + 4.0, ENG_Y1 + 1.5),
    ]
    for (xa, ya, xb, yb) in posts:
        body = body.fuse(box_xyxy(xa, ya, xb, yb, FLOOR, post_top))

    # --- 3. main_board mounting bosses (3x M2) under the board's own corner holes ----------------------------
    # The board rests on the boss tops (z = MB_Z) and is screwed from above (head on the Ø4 pad).
    for xr, yr in MB_HOLES:
        x, y = board_to_case(xr, yr)
        body = body.fuse(cyl(x, y, FLOOR, MB_Z - FLOOR, MB_BOSS_R))
    for xr, yr in MB_HOLES:
        x, y = board_to_case(xr, yr)
        body = body.cut(cyl(x, y, MB_Z - M2_PILOT_D, M2_PILOT_D + 0.5, M2_PILOT_R))

    # --- 4. IMU platform + pocket + clamp bosses ------------------------------------------------------------
    px0, px1 = IMU_CX - IMU_PW / 2.0, IMU_CX + IMU_PW / 2.0
    py0, py1 = IMU_CY - IMU_PL / 2.0, IMU_CY + IMU_PL / 2.0
    body = body.fuse(box_xyxy(px0 - 1.6, py0 - 1.6, px1 + 1.6, py1 + 1.6, FLOOR, IMU_Z))
    imu_boss_top = IMU_BOARD_TOP - 0.1
    for xr in IMU_CLAMP_XR:
        x, y = IX0 + xr, IY0 + CLAMP_HOLE_OFF
        body = body.fuse(cyl(x, y, FLOOR, imu_boss_top - FLOOR, CLAMP_BOSS_R - 0.2))
    body = body.cut(box_xyxy(px0, py0, px1, py1, IMU_Z - IMU_POCKET_D, IMU_Z + 1.0))
    # ribbon slots left / right of the pocket (the two 8-pin FPC connectors are on the short ends)
    for (sx0, sx1) in ((px0 - 1.7, px0 + 0.5), (px1 - 0.5, px1 + 1.7)):
        body = body.cut(box_xyxy(sx0, IMU_CY - 4.0, sx1, IMU_CY + 4.0, IMU_Z - IMU_POCKET_D, IMU_Z + 1.0))
    for xr in IMU_CLAMP_XR:
        x, y = IX0 + xr, IY0 + CLAMP_HOLE_OFF
        body = body.cut(cyl(x, y, imu_boss_top - 6.0, 6.5, M2_PILOT_R))

    # --- 5. 4x M3 screen posts ---------------------------------------------------------------------------------
    # Engine (top holes) and adapter (bottom holes) pass under the PCB where a round boss would be ->
    # D-shaped post against the wall + overhanging lip (engine / adapter slide under the lip)
    lip_t = 6.0
    for hx, hy in SCREEN_HOLES_TOP + SCREEN_HOLES_BOT:
        sgn = 1 if hx > 0 else -1
        wall_x = sgn * INNER_W / 2.0
        post_x_in = sgn * (MB_W / 2.0 + 0.4)
        lip_x_in = sgn * (HOLE_DX - 3.4)
        ya, yb = hy - 3.2, hy + 3.2
        body = body.fuse(box_xyxy(min(post_x_in, wall_x), ya, max(post_x_in, wall_x), yb, FLOOR, BODY_H))
        body = body.fuse(box_xyxy(min(lip_x_in, wall_x), ya, max(lip_x_in, wall_x), yb, BODY_H - lip_t, BODY_H))
        body = body.cut(cyl(hx, hy, BODY_H - (lip_t - 0.8), lip_t, M3_PILOT_R))

    # --- 6. USB-C opening on the -X wall, aligned with main_board USB-C (24.26 mm from the "top" end) ---------
    usb_x, usb_y = board_to_case(0.0, 24.26)
    usb_z = MB_Z + MB_T + 1.6
    body = body.cut(make_box(-INNER_W / 2.0 - 1.1, usb_y, usb_z - 3.75, 4.4, 13.0, 7.5))

    # --- 7. Lanyard slot on the +Y end wall ---------------------------------------------------------------------
    body = body.cut(make_box(8.0, Y_OUT_TOP - 1.0, 5.0, 10.0, WALL * 2.0 + 1.0, 4.0))

    return body


def build_bezel():
    bezel = rounded_box(OUTER_L, OUTER_W, BEZEL_H, CORNER_R, 0.0, OUTER_CY)
    rw = SCR_W + 2 * SCR_CLEAR           # 44.32
    rl = SCR_L + 2 * SCR_CLEAR           # 78.78
    bezel = bezel.cut(make_box(0.0, 0.0, -0.5, rw, rl, PCB_ZONE_D + 0.5))
    gl = GLASS_L + 2 * SCR_CLEAR         # 61.86 (the 2.8 had a glass recess smaller than the glass!)
    bezel = bezel.cut(make_box(0.0, GLASS_CY, PCB_ZONE_D - 0.01, rw, gl, GLASS_ZONE_D + 0.01))
    bezel = bezel.cut(make_box(0.0, WIN_CY, -1.0, WIN_W, WIN_L, BEZEL_H + 2.0))
    for hx, hy in SCREEN_HOLES_TOP + SCREEN_HOLES_BOT:
        bezel = bezel.cut(cyl(hx, hy, -1.0, BEZEL_H + 2.0, M3_CLEAR_R))
        bezel = bezel.cut(cyl(hx, hy, BEZEL_H - 2.2, 3.0, 3.0))
    return bezel


def build_retainer():
    return rounded_box(BATT_L - 0.6, BATT_W - 0.6, 1.2, 2.0, 0.0)


def build_clamp(length, spacing_half, width_total=6.6):
    """Flat hold-down bar (print flat). Local origin = centre of the screw row; board edge is at y = -CLAMP_HOLE_OFF."""
    y0 = -(CLAMP_HOLE_OFF + CLAMP_OVERLAP)
    y1 = 1.9
    bar = box_xyxy(-length / 2.0, y0, length / 2.0, y1, 0.0, CLAMP_T)
    for sx in (-spacing_half, spacing_half):
        bar = bar.cut(cyl(sx, 0.0, -0.5, CLAMP_T + 1.0, M2_CLEAR_R))
    return bar


def export_part(doc, name, shape):
    obj = doc.addObject("Part::Feature", name)
    obj.Shape = shape
    doc.recompute()
    shape.exportStep(os.path.join(STEP_DIR, f"{name}.step"))
    Mesh.export([obj], os.path.join(STL_DIR, f"{name}.stl"))
    bb = shape.BoundBox
    print(f"[OK] {name}: {bb.XLength:.1f} x {bb.YLength:.1f} x {bb.ZLength:.1f} mm  valid={shape.isValid()} solids={len(shape.Solids)} vol={shape.Volume:.0f}")


def main():
    doc = App.newDocument("TeachPendant24")
    export_part(doc, "TeachPendant24_Body", build_body())
    export_part(doc, "TeachPendant24_Bezel", build_bezel())
    export_part(doc, "TeachPendant24_BattRetainer", build_retainer())
    imu_len = IMU_CLAMP_XR[1] - IMU_CLAMP_XR[0] + 4.5
    export_part(doc, "TeachPendant24_ClampIMU", build_clamp(imu_len, (IMU_CLAMP_XR[1] - IMU_CLAMP_XR[0]) / 2.0))
    fc_path = os.path.join(FC_DIR, "TeachPendant24.FCStd")
    doc.saveAs(fc_path)
    print(f"[OK] FreeCAD document saved -> {fc_path}")


main()


