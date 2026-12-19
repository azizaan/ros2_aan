#!/usr/bin/env python3
"""arena_world.sdf sesuai Rulebook & Appendix V1.1. Origin = tengah lapangan, merah x<0, biru x>0."""
import math, os, re, shutil, sys

W = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else "~/ros2_aan/src/robot_bridge/worlds/arena_world.sdf")
old = open(W).read()
head = old.split("<!-- Lapangan Utama -->")[0]                      # physics, plugin, lampu
robot = ""
m = re.search(r'<model name="vehicle_blue">.*?</model>', old, re.S)
if m:
    robot = m.group(0)
    # robot di Start/Retry Zone biru (pojok), menghadap +Y
    robot = re.sub(r"<pose>[^<]*</pose>", "<pose>5.15 -5.15 0.01 0 0 1.5708</pose>", robot, count=1)

def rgb(r, g, b): return (r/255, g/255, b/255)
GR, GB = rgb(240,210,210), rgb(170,210,230)
SHARED, SPOT, GREY, BROWN = rgb(245,240,200), rgb(40,100,50), rgb(190,190,185), rgb(100,62,0)
ZR, ZB = rgb(223,34,34), rgb(50,0,255)
L1R, L1B = rgb(235,180,160), rgb(150,215,220)
RMR, RMB = rgb(200,150,140), rgb(130,180,200)
TAR, TAB = rgb(245,170,60), rgb(60,170,245)
RED, BLUE = (0.86,0.14,0.16), (0.12,0.22,0.65)
n = 0

def shape(geom, pose, color, collide=True, visual=True):
    global n; n += 1
    c = "%.3f %.3f %.3f 1" % color
    p = " ".join("%.5f" % v for v in pose)
    s = ""
    if visual:
        s += f'<visual name="v{n}"><pose>{p}</pose><geometry>{geom}</geometry><material><ambient>{c}</ambient><diffuse>{c}</diffuse></material></visual>\n'
    if collide:
        s += f'<collision name="c{n}"><pose>{p}</pose><geometry>{geom}</geometry><surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface></collision>\n'
    return s

def box(x0, x1, y0, y1, z0, z1, color, collide=True):
    return shape(f"<box><size>{x1-x0:.4f} {y1-y0:.4f} {z1-z0:.4f}</size></box>",
                 ((x0+x1)/2, (y0+y1)/2, (z0+z1)/2, 0, 0, 0), color, collide)

def paint(x0, x1, y0, y1, z, color, layer=1):                        # cat lantai, visual saja
    return box(x0, x1, y0, y1, z, z + 0.001*layer, color, False)

def both(x0, x1, y0, y1, z, cr, cb, layer=1):                        # x0,x1 sisi biru, merah = cermin
    return paint(x0, x1, y0, y1, z, cb, layer) + paint(-x1, -x0, y0, y1, z, cr, layer)

a = ""
# Ground
a += box(-5.5, 0, -5.5, 5.5, -0.05, 0, GR) + box(0, 5.5, -5.5, 5.5, -0.05, 0, GB)
for x0 in (4.0, 4.8):
    a += both(x0, x0+0.7, -5.5, -4.8, 0, ZR, ZB)                     # Start/Retry
a += both(3.5, 5.5, 4.5, 5.5, 0, GR, GB, 2)                          # Storage (warna = ground)
a += paint(-0.6, 0.6, -4.85, -3.65, 0, SHARED)                       # Ground Shared Area
a += paint(-0.5, 0.5, 3.75, 4.75, 0, SHARED)                         # area Mustika
a += paint(-0.1, 0.1, -4.35, -4.15, 0, BROWN, 2)                     # sel tengah grid
# Boundary 50x100
for b in [(-5.55,5.55,5.5,5.55), (-5.55,5.55,-5.55,-5.5), (-5.55,-5.5,-5.5,5.5), (5.5,5.55,-5.5,5.5)]:
    a += box(*b, 0, 0.1, BROWN)
# Center divider
for y0, y1 in [(-5.5,-4.85), (-3.65,-3.0), (3.0,3.75), (4.75,5.5)]:
    a += box(-0.015, 0.015, y0, y1, 0, 0.05, BROWN)
for y0, y1 in [(-2.22,-1.5), (1.5,2.22)]:
    a += box(-0.015, 0.015, y0, y1, 0.6, 0.65, BROWN)
# Level 1 dan Level 2
a += box(-3, 3, -3, 3, 0, 0.6, GREY)
a += both(0, 2.97, -2.97, 2.97, 0.6, L1R, L1B)
a += box(-1.5, 1.5, -1.5, 1.5, 0.6, 0.9, GREY)
for y0, y1 in [(-2.97,-2.22), (2.22,2.97)]:
    a += paint(-0.5, 0.5, y0, y1, 0.6, SHARED, 2)                    # L1 Shared Area
# L1 perimeter barrier, terbuka hanya di Transfer Area
for s in (-1, 1):
    x = sorted((s*2.97, s*3.0))
    a += box(*x, -2.97, -1.8, 0.6, 0.65, GREY) + box(*x, -0.8, 2.97, 0.6, 0.65, GREY)
    a += box(-3, 3, *sorted((s*2.97, s*3.0)), 0.6, 0.65, GREY)
# Building spot
for sx in (-1, 1):
    for sy in (-1, 1):
        for c, z in ((2.72, 0.6), (1.25, 0.9)):
            a += paint(sx*c-0.25, sx*c+0.25, sy*c-0.25, sy*c+0.25, z, SPOT, 3)
for y in (-2.72, 2.72):
    a += paint(-0.25, 0.25, y-0.25, y+0.25, 0.6, SPOT, 3)
a += both(1.5, 2.2, 2.27, 2.97, 0.6, ZR, ZB, 3)                      # L1 Retry
# Stairs, Transfer Area, ramp
roll = -math.atan2(0.6, 3.5)
for s, st, rm, ta in ((-1, L1R, RMR, TAR), (1, L1B, RMB, TAB)):
    x = sorted((s*3.0, s*4.0))
    for i in range(3):
        a += box(*x, -2.7+0.3*i, -2.4+0.3*i, 0, 0.15*(i+1), st)
    a += box(*x, -1.8, -0.8, 0, 0.6, st) + paint(*x, -1.8, -0.8, 0.6, ta)
    t = 0.02
    a += shape(f"<box><size>1.0 {math.hypot(3.5,0.6):.4f} {t}</size></box>",
               (s*3.5, 0.95 + math.sin(roll)*t/2, 0.3 - math.cos(roll)*t/2, roll, 0, 0), rm)
# Pillar: badan + cincin 24 segmen (receptacle d180 dalam 100)
for py, base, h in ((4.25, 0.0, 0.5), (0.0, 0.9, 0.8)):
    a += shape(f"<cylinder><radius>0.135</radius><length>{h-0.1}</length></cylinder>",
               (0, py, base+(h-0.1)/2, 0, 0, 0), BROWN)
    for i in range(24):
        th = 2*math.pi*i/24
        a += shape("<box><size>0.045 0.0354 0.1</size></box>",
                   (0.1125*math.cos(th), py+0.1125*math.sin(th), base+h-0.05, 0, 0, th), BROWN)

def body(name, mass, inertia, pose, geom, visuals, mu=0.6):
    return f'''<model name="{name}"><pose>{pose}</pose><link name="link">
<inertial><mass>{mass}</mass><inertia><ixx>{inertia:.6f}</ixx><iyy>{inertia:.6f}</iyy><izz>{inertia:.6f}</izz></inertia></inertial>
{visuals}<collision name="col"><geometry>{geom}</geometry><surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>
</link></model>
'''

def vis(name, geom, color, pose="0 0 0 0 0 0"):
    c = "%.3f %.3f %.3f 1" % color
    return f'<visual name="{name}"><pose>{pose}</pose><geometry>{geom}</geometry><material><ambient>{c}</ambient><diffuse>{c}</diffuse></material></visual>\n'

objs = ""
# 20 Earth Block per tim: 5 x 2 x 2 di Storage
g = "<box><size>0.35 0.35 0.35</size></box>"
for team, s, col in (("merah", -1, RED), ("biru", 1, (0.2,0.3,0.75))):
    k = 0
    for layer in range(2):
        for j in range(2):
            for i in range(5):
                k += 1
                pose = f"{s*(5.32-0.36*i):.3f} {5.32-0.36*j:.3f} {0.176+0.351*layer:.3f} 0 0 0"
                objs += body(f"earth_{team}_{k}", 0.6, 0.6*0.35**2/6, pose, g, vis("v", g, col))
# 12 Sky Block (Figure 4). (baris dari atas, kolom, arah sisi MERAH)
yaw = {"L": 0, "R": math.pi, "T": -math.pi/2, "B": math.pi/2}
layout = [(0,0,"T"),(0,2,"L"),(0,4,"B"),(1,1,"R"),(1,3,"R"),(2,0,"B"),(2,4,"T"),
          (3,1,"L"),(3,3,"L"),(4,0,"T"),(4,2,"R"),(4,4,"B")]
half = "<box><size>0.099 0.198 0.198</size></box>"
for k, (r, c, d) in enumerate(layout, 1):
    pose = f"{-0.4+0.2*c:.3f} {-4.25+0.4-0.2*r:.3f} 0.101 0 0 {yaw[d]:.5f}"
    v = vis("merah", half, RED, "-0.0495 0 0 0 0 0") + vis("biru", half, BLUE, "0.0495 0 0 0 0 0")
    objs += body(f"sky_{k}", 0.22, 0.22*0.198**2/6, pose, "<box><size>0.198 0.198 0.198</size></box>", v)
# Mustika di Mustika Pillar
g = "<sphere><radius>0.105</radius></sphere>"
objs += body("mustika", 0.27, 0.4*0.27*0.105**2, "0 4.25 0.556 0 0 0", g, vis("v", g, (1.0,0.85,0.05)))

shutil.copy(W, W + ".bak")
open(W, "w").write(f'''{head}<!-- Lapangan Utama -->
<model name="arena"><static>true</static><link name="arena_link">
{a}</link></model>
{objs}
{robot}
  </world>
</sdf>
''')
print("[OK]", W)
