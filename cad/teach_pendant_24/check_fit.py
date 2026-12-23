"""Fit check: dummy components vs printed parts (common volume must be ~0). Run with freecadcmd."""
import os, sys, re
import FreeCAD as App
import Part

HERE = os.path.dirname(os.path.abspath(__file__))
src = open(os.path.join(HERE, "build_teach_pendant_24.py"), encoding="utf8").read().replace("\nmain()\n", "\n")
ns = {"__file__": os.path.join(HERE, "build_teach_pendant_24.py")}
exec(compile(src, "build", "exec"), ns)
g = ns
V = App.Vector

body = g["build_body"]()
bezel = g["build_bezel"]()
bezel.translate(V(0, 0, g["BODY_H"]))

def B(x0, y0, z0, x1, y1, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))

def chk(name, shape, others):
    for oname, o in others:
        c = shape.common(o).Volume
        flag = "  <-- COLLISION" if c > 0.5 else ""
        print(f"{name:34s} vs {oname:8s}: {c:9.2f} mm3{flag}")

BH = g["BODY_H"]
# screen module: PCB + glass stack
pcb = B(-g["SCR_W"]/2, -g["SCR_L"]/2, BH, g["SCR_W"]/2, g["SCR_L"]/2, BH + g["PCB_T"])
gy0 = g["GLASS_CY"] - g["GLASS_L"]/2
glass = B(-g["SCR_W"]/2, gy0, BH + g["PCB_T"], g["SCR_W"]/2, gy0 + g["GLASS_L"], BH + g["PCB_T"] + 3.6)
# subtract screw holes from the PCB
for hx, hy in g["SCREEN_HOLES_TOP"] + g["SCREEN_HOLES_BOT"]:
    pcb = pcb.cut(g["cyl"](hx, hy, BH - 1, 5, 1.6))
header = B(-16.51-1.3, -g["SCR_L"]/2 + 0.7, BH - 8.5, 16.51+1.3, -g["SCR_L"]/2 + 3.3, BH)
adapter = B(-g["ADAPT_L"]/2, g["ADAPT_Y0"], g["ADAPT_Z_BOT"], g["ADAPT_L"]/2, g["ADAPT_Y1"], g["ADAPT_Z_TOP"])
batt = B(g["BATT_CX"] - 20.0/ 1.0 * 0.675, g["BATT_CY"] - 20.0, g["FLOOR"], g["BATT_CX"] + 20.0/1.0*0.675, g["BATT_CY"] + 20.0, g["FLOOR"] + 8.0)  # 27 x 40 x 8
batt = B(g["BATT_CX"] - 12.5, g["BATT_CY"] - 20.0, g["FLOOR"], g["BATT_CX"] + 12.5, g["BATT_CY"] + 20.0, g["FLOOR"] + 8.0)
BX0, BY0 = g["BX0"], g["BY0"]
eng = B(BX0, BY0 - 55.88, g["MB_Z"], BX0 + 35.31, BY0, g["MB_Z"] + 1.6)
# tall parts: JST on left edge (y 33.7..37.4 rel, 6 mm), USB-C at left edge, ESP32 3.3, rest 2 mm
eng_parts = B(BX0 + 0.5, BY0 - 55.0, g["MB_Z"] + 1.6, BX0 + 34.8, BY0 - 0.5, g["MB_Z"] + 1.6 + 3.3)
jst = B(BX0 + 1.0, BY0 - 39.0, g["MB_Z"] + 1.6, BX0 + 6.0, BY0 - 32.0, g["MB_Z"] + 1.6 + 6.0)
imu = B(g["IX0"], g["IY0"] - 12.211, g["IMU_Z"] - g["IMU_POCKET_D"], g["IX0"] + 14.478, g["IY0"], g["IMU_BOARD_TOP"])
imu_parts = B(g["IX0"] + 0.3, g["IY0"] - 11.9, g["IMU_BOARD_TOP"], g["IX0"] + 14.2, g["IY0"] - 0.3, g["IMU_BOARD_TOP"] + 1.6)
# IMU clamp in place (the engine is screwed down on its own 3 corner holes, checked below)
ci = g["build_clamp"](g["IMU_CLAMP_XR"][1] - g["IMU_CLAMP_XR"][0] + 4.5, (g["IMU_CLAMP_XR"][1] - g["IMU_CLAMP_XR"][0]) / 2)
ci.translate(V(g["IX0"] + sum(g["IMU_CLAMP_XR"]) / 2, g["IY0"] + g["CLAMP_HOLE_OFF"], g["IMU_BOARD_TOP"] - 0.1))
ret = g["build_retainer"]()
ret.translate(V(g["BATT_CX"], g["BATT_CY"], g["FLOOR"] + 8.6))

ob = [("body", body), ("bezel", bezel)]
for n, s in [("screen PCB", pcb), ("screen glass", glass), ("J2 header", header), ("adapter", adapter), ("battery", batt),
             ("engine PCB", eng), ("engine parts", eng_parts), ("JST", jst), ("IMU PCB", imu), ("IMU parts", imu_parts),
             ("clamp IMU", ci), ("retainer", ret)]:
    chk(n, s, ob)
# main_board M2 mounting bosses (board's 3 corner holes: Pad_e101140 / e57635 / e57633)
print("-- main_board M2 bosses --")
for i, (xr, yr) in enumerate(g["MB_HOLES"], 1):
    hx, hy = BX0 + xr, BY0 - yr
    pilot = g["cyl"](hx, hy, g["MB_Z"] - g["M2_PILOT_D"] + 0.5, g["M2_PILOT_D"] - 1.0, g["M2_PILOT_R"] - 0.05)
    wall = g["cyl"](hx, hy, g["FLOOR"], g["MB_Z"] - g["FLOOR"] - 0.5, g["MB_BOSS_R"] - 0.1)
    head = g["cyl"](hx, hy, g["MB_Z"] + 1.6, 1.8, 2.0)
    print(f"  hole {i} case=({hx:8.3f},{hy:8.3f}) pilot void={pilot.common(body).Volume:5.2f} (0=OK) "
          f"boss solid={wall.common(body).Volume:7.1f} head vs body/bezel={head.common(body).Volume:.2f}/{head.common(bezel).Volume:.2f}")
print("clamp IMU vs IMU PCB:", ci.common(imu).Volume, " vs imu parts:", ci.common(imu_parts).Volume)
print("body vs bezel:", body.common(bezel).Volume)
print("bezel bbox", bezel.BoundBox, "\nbody bbox", body.BoundBox)
print("BEZEL_H", g["BEZEL_H"], "Total height", BH + g["BEZEL_H"])

for n,s in [('engPCB',eng),('engparts',eng_parts),('clampIMU',ci)]:
    c=s.common(body)
    for so in c.Solids: print('COLL',n,so.BoundBox, so.Volume)
