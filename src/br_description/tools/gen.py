#!/usr/bin/env python3
"""Generate br_description ROS package: BR robot URDF + ABU Robocon 2027 field URDF.
Model coords (from the web model, mm): x forward, y up, z right.
ROS (REP-103, m): x forward, y left, z up  ->  (x, -z, y)/1000
"""
import math, os, sys
OUT = sys.argv[1]
PKG = 'br_description'
os.makedirs(f'{OUT}/urdf', exist_ok=True); os.makedirs(f'{OUT}/meshes', exist_ok=True)
os.makedirs(f'{OUT}/launch', exist_ok=True); os.makedirs(f'{OUT}/rviz', exist_ok=True)

def P(x, y, z): return (x/1000, -z/1000, y/1000)          # model position -> ROS
def S(sx, sy, sz): return (sx/1000, sz/1000, sy/1000)      # model box size -> ROS
f = lambda v: ' '.join(f'{a:.4f}'.rstrip('0').rstrip('.') if abs(a) > 1e-9 else '0' for a in v)

MATS = {'alu': '0.73 0.75 0.78 1', 'red': '0.89 0 0.17 1', 'dark': '0.13 0.13 0.13 1', 'rubber': '0.08 0.08 0.08 1',
        'roller': '0.23 0.23 0.23 1', 'steel': '0.47 0.49 0.53 1', 'deck': '0.17 0.18 0.21 1', 'blue': '0.18 0.36 0.84 1',
        'green': '0.12 0.48 0.29 1', 'pad': '0.23 0.25 0.28 1', 'foam': '0.11 0.11 0.11 1', 'grey': '0.6 0.6 0.6 1'}

class Link:
    def __init__(s, name, mass): s.name, s.mass, s.vis, s.bb = name, mass, [], []
    def add(s, geom, xyz, rpy, mat, ext):
        s.vis.append((geom, xyz, rpy, mat))
        s.bb.append([(xyz[i]-ext[i]/2, xyz[i]+ext[i]/2) for i in range(3)])
    def box(s, size_m, pos_m, mat):           # model mm
        sz, p = S(*size_m), P(*pos_m)
        s.add(f'<box size="{f(sz)}"/>', p, (0, 0, 0), mat, sz)
    def cylZ(s, r, ln, pos_m, mat):           # model axis z  -> ROS axis y
        p = P(*pos_m); r, ln = r/1000, ln/1000
        s.add(f'<cylinder radius="{r:.4f}" length="{ln:.4f}"/>', p, (math.pi/2, 0, 0), mat, (2*r, ln, 2*r))
    def cylY(s, r, ln, pos_m, mat):           # model axis y (vertical) -> ROS z
        p = P(*pos_m); r, ln = r/1000, ln/1000
        s.add(f'<cylinder radius="{r:.4f}" length="{ln:.4f}"/>', p, (0, 0, 0), mat, (2*r, 2*r, ln))
    def xml(s, collision=True):
        o = [f'  <link name="{s.name}">']
        for g, xyz, rpy, m in s.vis:
            o.append(f'    <visual><origin xyz="{f(xyz)}" rpy="{f(rpy)}"/><geometry>{g}</geometry><material name="{m}"/></visual>')
        if collision:
            for g, xyz, rpy, m in s.vis:
                o.append(f'    <collision><origin xyz="{f(xyz)}" rpy="{f(rpy)}"/><geometry>{g}</geometry></collision>')
        if s.mass > 0:
            if s.bb:
                lo = [min(b[i][0] for b in s.bb) for i in range(3)]; hi = [max(b[i][1] for b in s.bb) for i in range(3)]
            else: lo, hi = [-.01]*3, [.01]*3
            c = [(lo[i]+hi[i])/2 for i in range(3)]; d = [max(hi[i]-lo[i], .01) for i in range(3)]
            m = s.mass
            ix, iy, iz = m*(d[1]**2+d[2]**2)/12, m*(d[0]**2+d[2]**2)/12, m*(d[0]**2+d[1]**2)/12
            o.append(f'    <inertial><origin xyz="{f(c)}"/><mass value="{m}"/>'
                     f'<inertia ixx="{ix:.6f}" ixy="0" ixz="0" iyy="{iy:.6f}" iyz="0" izz="{iz:.6f}"/></inertial>')
        o.append('  </link>')
        return '\n'.join(o)

links, joints = [], []
def L(name, mass):
    l = Link(name, mass); links.append(l); return l
def J(name, typ, parent, child, xyz=(0, 0, 0), rpy=(0, 0, 0), axis=None, lim=None, mimic=None, effort=100, vel=1.0):
    o = [f'  <joint name="{name}" type="{typ}">', f'    <parent link="{parent}"/>', f'    <child link="{child}"/>',
         f'    <origin xyz="{f(xyz)}" rpy="{f(rpy)}"/>']
    if axis: o.append(f'    <axis xyz="{f(axis)}"/>')
    if lim: o.append(f'    <limit lower="{lim[0]:.4f}" upper="{lim[1]:.4f}" effort="{effort}" velocity="{vel}"/>')
    elif typ == 'continuous': o.append(f'    <limit effort="{effort}" velocity="{vel}"/>')
    if mimic: o.append(f'    <mimic joint="{mimic}" multiplier="1" offset="0"/>')
    o.append('  </joint>'); joints.append('\n'.join(o))

# ---------------- base ----------------
V, H = 25, 12
L('base_footprint', 0)
b = L('base_link', 12.5)
J('base_footprint_joint', 'fixed', 'base_footprint', 'base_link')
for z in (-254, 254): b.box((540, V, H), (0, 62.5, z), 'alu')
for x in (-270, 270): b.box((H, V, 496), (x, 62.5, 0), 'alu')
for x in (-120, 120): b.box((V, H, 496), (x, 69, 0), 'alu')
b.box((540, 4, 520), (0, 77, 0), 'deck')
for z in (-150, 150): b.box((10, 18, 26), (279, 62, z), 'dark')
b.box((160, 50, 75), (40, 104, -80), 'blue')          # battery 6S
b.box((120, 30, 90), (40, 94, 80), 'green')           # electronics
b.cylY(22, 26, (200, 465, 0), 'red')                  # E-stop on front tower
for x in (180, -180):
    for z in (295, -295): b.cylZ(21, 80, (x, 63.5, z-75 if z > 0 else z+75), 'dark')   # mecanum motors
for x in (140, 255):                                   # front tower
    for z in (-200, 200):
        b.box((V, 365, H), (x, 79+182.5, z), 'alu'); b.box((40, 30, 36), (x, 425, z-22 if z > 0 else z+22), 'dark')
    b.box((V, H, 376), (x, 446, 0), 'alu')
for z in (-300, 300):                                  # rear leg guides + motors
    b.box((H, 120, V), (-286, 110, z), 'alu'); b.box((18, 40, 30), (-292, 100, z-20 if z > 0 else z+20), 'dark')
    b.cylZ(22, 50, (-228, 160, z-50 if z > 0 else z+50), 'dark')
for z in (-270, 270):                                  # gripper mast
    b.box((V, 598, H), (-262, 379, z), 'alu'); b.box((8, 560, 10), (-249, 379, z), 'steel')
b.box((V, H, 552), (-262, 684, 0), 'alu'); b.cylZ(22, 60, (-215, 660, -230), 'dark')

# mecanum wheels (model z>0 = right side)
for nm, x, z in (('front_right', 180, 295), ('front_left', 180, -295), ('rear_right', -180, 295), ('rear_left', -180, -295)):
    w = L(f'wheel_{nm}', 0.6)
    w.cylZ(63.5, 46, (0, 0, 0), 'roller'); w.cylZ(56, 4, (0, 0, 23), 'steel'); w.cylZ(56, 4, (0, 0, -23), 'steel'); w.cylZ(40, 46, (0, 0, 0), 'steel')
    J(f'wheel_{nm}_joint', 'continuous', 'base_link', f'wheel_{nm}', P(x, 63.5, z), axis=(0, 1, 0), effort=10, vel=40)

# ---------------- front leg module ----------------
FX = 305
fc = L('front_carriage', 0.9)
J('front_deploy', 'prismatic', 'base_link', 'front_carriage', axis=(1, 0, 0), lim=(0, .120), effort=50, vel=.5)
for z in (-180, 180): fc.box((300, V, H), (FX-150, 425, z), 'alu')
fc.box((8, 80, 412), (FX-20, 400, 0), 'steel')
for s_ in (-1, 1): fc.box((30, 40, 18), (FX, 390, s_*176), 'dark')
fc.cylZ(5, 400, (FX-26, 395, 0), 'steel'); fc.cylZ(24, 70, (FX-62, 395, 0), 'dark'); fc.box((30, 40, 40), (FX-40, 395, 0), 'dark')

def leg(lk, x, z, ln, driven):
    lk.box((V, ln, 24), (x, 40+ln/2, z), 'red')
    lk.box((6, ln-60, 10), (x-math.copysign(15.5, x), 40+ln/2, z), 'steel')
    for o in (-17, 17): lk.box((40, 50, 4), (x, 40, z+o), 'alu')
    if driven: lk.cylZ(15, 40, (x-math.copysign(1, x)*-30, 100, z), 'dark')
fl = L('front_legs', 1.2)
J('front_legs_joint', 'prismatic', 'front_carriage', 'front_legs', axis=(0, 0, 1), lim=(-.020, .330), effort=400, vel=.8)
for z in (200, -200): leg(fl, FX, z, 410, False)
fl.box((V, H, 376), (FX, 446, 0), 'red')
for nm, z in (('right', 200), ('left', -200)):
    fw = L(f'front_foot_wheel_{nm}', 0.08); fw.cylZ(30, 24, (0, 0, 0), 'rubber')
    J(f'front_foot_wheel_{nm}_joint', 'continuous', 'front_legs', f'front_foot_wheel_{nm}', P(FX, 30, z), axis=(0, 1, 0), effort=2, vel=40)

# ---------------- rear legs (independent, synced in software) ----------------
RX = -305
for nm, z in (('right', 300), ('left', -300)):
    rl = L(f'rear_leg_{nm}', 0.7)
    J(f'rear_leg_{nm}_joint', 'prismatic', 'base_link', f'rear_leg_{nm}', axis=(0, 0, 1), lim=(-.320, .040), effort=400, vel=.8)
    leg(rl, RX, z, 420, True)
    rw = L(f'rear_foot_wheel_{nm}', 0.08); rw.cylZ(30, 24, (0, 0, 0), 'rubber')
    J(f'rear_foot_wheel_{nm}_joint', 'continuous', f'rear_leg_{nm}', f'rear_foot_wheel_{nm}', P(RX, 30, z), axis=(0, 1, 0), effort=3, vel=40)

# ---------------- gripper ----------------
gc = L('gripper_carriage', 1.0)
J('gripper_lift', 'prismatic', 'base_link', 'gripper_carriage', axis=(0, 0, 1), lim=(0, .350), effort=200, vel=.6)
for y in (100, 600): gc.box((V, H, 560), (-262, y, 0), 'alu')
for z in (-270, 270): gc.box((30, 520, 26), (-250, 350, z), 'dark')
for z in (-120, 120): gc.box((300, 10, 16), (-150, 115, z), 'steel')
gs = L('gripper_shift', 0.3)
J('gripper_side_shift', 'prismatic', 'gripper_carriage', 'gripper_shift', axis=(0, 1, 0), lim=(-.090, .090), effort=100, vel=.3)
gs.box((60, 30, 60), (-150, 115, 0), 'dark')
gh = L('gripper_head', 1.0)
J('gripper_head_deploy', 'prismatic', 'gripper_shift', 'gripper_head', axis=(1, 0, 0), lim=(-.230, 0), effort=50, vel=.5)
for y in (120, 560): gh.box((V, H, 500), (-60, y, 0), 'alu')
gh.cylZ(6, 480, (-60, 140, 0), 'steel'); gh.cylZ(22, 60, (-30, 140, 0), 'dark')

def main_pad(lk, sg):   # sg = model-z side
    lk.box((200, 660, 6), (-250, 340, sg*8), 'pad'); lk.box((190, 640, 8), (-250, 340, sg*1), 'foam')
    for y in (120, 560): lk.box((100, H, V), (-105, y, sg*20), 'alu')
    lk.box((30, 40, 30), (-60, 120, sg*20), 'dark')
pl = L('main_clamp_left', 0.5); main_pad(pl, -1)
pr = L('main_clamp_right', 0.5); main_pad(pr, 1)
J('main_clamp_left_joint', 'prismatic', 'gripper_head', 'main_clamp_left', axis=(0, 1, 0), lim=(.100, .229), effort=150, vel=.2)
J('main_clamp_right_joint', 'prismatic', 'gripper_head', 'main_clamp_right', axis=(0, -1, 0), lim=(.100, .229), mimic='main_clamp_left_joint', effort=150, vel=.2)

tb = L('top_clamp_base', 0.35)
J('top_clamp_lift', 'prismatic', 'gripper_head', 'top_clamp_base', axis=(0, 0, 1), lim=(0, .240), effort=60, vel=.5)
tb.box((V, H, 360), (-90, 560, 0), 'alu'); tb.cylZ(18, 50, (-60, 600, 0), 'dark')
for z in (-160, 160):
    tb.box((V, 340, H), (-90, 390, z), 'alu')                      # rails riding in the head bearings
    gh.box((40, 30, 30), (-90, 560, z), 'dark'); gh.box((40, 30, 30), (-90, 480, z), 'dark'); gh.box((12, 90, 25), (-72, 520, z), 'alu')
def top_pad(lk, sg):
    lk.box((160, V, H), (-170, 560, sg*22), 'alu'); lk.cylZ(60, 10, (-250, 560, sg*5), 'pad'); lk.cylZ(50, 6, (-250, 560, -sg), 'foam')
tl = L('top_clamp_left', 0.12); top_pad(tl, -1)
tr = L('top_clamp_right', 0.12); top_pad(tr, 1)
J('top_clamp_left_joint', 'prismatic', 'top_clamp_base', 'top_clamp_left', axis=(0, 1, 0), lim=(.095, .150), effort=40, vel=.3)
J('top_clamp_right_joint', 'prismatic', 'top_clamp_base', 'top_clamp_right', axis=(0, -1, 0), lim=(.095, .150), mimic='top_clamp_left_joint', effort=40, vel=.3)
ro = L('top_clamp_rotor', 0.05); ro.cylZ(12, 60, (0, 0, 0), 'steel')
J('top_clamp_flip', 'revolute', 'top_clamp_base', 'top_clamp_rotor', P(-250, 560, 0), axis=(0, 1, 0), lim=(-math.pi, math.pi), effort=4, vel=6)

# tool / sensor frames (fixed, no geometry)
def frame(name, parent, pos_m, rpy=(0, 0, 0)):
    L(name, 0); J(f'{name}_joint', 'fixed', parent, name, P(*pos_m), rpy)
frame('main_clamp_tcp', 'gripper_head', (-250, 175, 0))          # centre of the lower Earth Block when gripped
frame('top_clamp_tcp', 'top_clamp_rotor', (0, 0, 0))
frame('imu_link', 'base_link', (0, 130, 0))
frame('tof_front_left', 'base_link', (284, 62, -150))
frame('tof_front_right', 'base_link', (284, 62, 150))
frame('tof_front_down', 'front_legs', (FX+40, 80, 0), (0, math.pi/2, 0))
frame('tof_rear_down', 'base_link', (-276, 60, 0), (0, math.pi/2, 0))
frame('tof_side_left', 'base_link', (0, 100, -320), (0, 0, math.pi/2))
frame('tof_gripper_back', 'gripper_head', (-60, 340, 0), (0, 0, math.pi))
frame('gripper_camera', 'gripper_head', (-60, 700, 0), (0, math.pi/4, math.pi))
frame('sky_color_sensor', 'top_clamp_base', (-250, 700, 0), (0, math.pi/2, 0))

def write(path, name, lks, jts, mats, collision=True):
    o = ['<?xml version="1.0"?>', f'<!-- Generated by gen.py. Units: metre, kg. REP-103 axes: x forward, y left, z up. -->',
         f'<robot name="{name}">']
    for k, v in mats.items(): o.append(f'  <material name="{k}"><color rgba="{v}"/></material>')
    o += [l.xml(collision) for l in lks] + jts + ['</robot>', '']
    open(path, 'w').write('\n'.join(o))
write(f'{OUT}/urdf/br_robot.urdf', 'abu2027_br', links, joints, MATS)
print('robot links', len(links), 'joints', len(joints), 'mass', round(sum(l.mass for l in links), 2))

# ---------------- field (static) ----------------
# field frame: origin centre of field on the floor, x = towards Blue side, y = towards the Storage/Mustika side (top of Appendix plan).
FM = dict(MATS)
FM.update({'gnd_red': '0.94 0.82 0.82 1', 'gnd_blue': '0.67 0.82 0.9 1', 'shared': '0.96 0.94 0.78 1', 'wood': '0.39 0.24 0 1',
           'zone_red': '0.87 0.13 0.13 1', 'zone_blue': '0.2 0 1 1', 'l1_red': '0.92 0.71 0.63 1', 'l1_blue': '0.59 0.84 0.86 1',
           'ramp_red': '0.78 0.59 0.55 1', 'ramp_blue': '0.51 0.71 0.78 1', 'tf_red': '0.96 0.67 0.24 1', 'tf_blue': '0.24 0.67 0.96 1',
           'l2': '0.75 0.75 0.73 1', 'pillar': '0.54 0.35 0.1 1', 'ball': '0.95 0.82 0.1 1', 'card': '0.72 0.54 0.35 1'})
fl_ = Link('field', 0)
def fb(x0, x1, y0, y1, z0, z1, mat, lk=None):   # field box from bounds (Appendix plan coords mm: X right, Z down)
    lk = lk or fl_
    # ROS: x = X, y = -Z
    xs, ys = sorted((x0/1000, x1/1000)), sorted((-y0/1000, -y1/1000))
    sz = (xs[1]-xs[0], ys[1]-ys[0], (z1-z0)/1000); p = ((xs[0]+xs[1])/2, (ys[0]+ys[1])/2, (z0+z1)/2000)
    lk.add(f'<box size="{f(sz)}"/>', p, (0, 0, 0), mat, sz)
def fcyl(X, Z, r, h0, h1, mat, lk=None):
    lk = lk or fl_; p = (X/1000, -Z/1000, (h0+h1)/2000)
    lk.add(f'<cylinder radius="{r/1000:.4f}" length="{(h1-h0)/1000:.4f}"/>', p, (0, 0, 0), mat, (2*r/1000, 2*r/1000, (h1-h0)/1000))
fb(-5500, 0, -5500, 5500, -20, 0, 'gnd_red'); fb(0, 5500, -5500, 5500, -20, 0, 'gnd_blue')
fb(-5550, 5550, -5550, -5500, -20, 100, 'wood'); fb(-5550, 5550, 5500, 5550, -20, 100, 'wood')
fb(-5550, -5500, -5500, 5500, -20, 100, 'wood'); fb(5500, 5550, -5500, 5500, -20, 100, 'wood')
for a, c in ((-5500, -4750), (-3750, -3000), (3000, 3650), (4850, 5500)): fb(-15, 15, a, c, 0, 50, 'wood')
for s_ in (-1, 1):
    red = s_ < 0; X = (lambda a, c: (a, c)) if red else (lambda a, c: (-c, -a))
    zc, l1, tfc = ('zone_red', 'l1_red', 'tf_red') if red else ('zone_blue', 'l1_blue', 'tf_blue')
    for a, c in ((-5500, -4800), (-4700, -4000)): fb(*X(a, c), 4800, 5500, 0, 2, zc)                  # start/retry zones
    fb(*X(-5500, -3500), -5500, -4500, 0, 1, 'gnd_red' if red else 'gnd_blue')                          # storage area
    fb(*X(-4000, -3000), 800, 1800, 0, 598, l1); fb(*X(-4000, -3000), 800, 1800, 598, 600, tfc)       # transfer area
    for a, c, hh in ((1800, 2100, 450), (2100, 2400, 300), (2400, 2700, 150)): fb(*X(-4000, -3000), a, c, 0, hh, l1)   # stairs
    fb(*X(-3000, 0), -3000, 3000, 0, 600, l1)                                                            # level 1
    fb(*X(-2200, -1500), -2970, -2270, 600, 602, zc)                                                     # L1 retry zone
    xo = s_*2985                                                                                         # L1 perimeter barrier
    fb(xo-15, xo+15, -3000, 800, 600, 650, 'wood'); fb(xo-15, xo+15, 1800, 3000, 600, 650, 'wood')
    fb(*X(-3000, 0), -3000, -2970, 600, 650, 'wood'); fb(*X(-3000, 0), 2970, 3000, 600, 650, 'wood')
    for a, c in ((-2970, -2470), (2470, 2970)): fb(*X(-2970, -2470), a, c, 600, 603, 'green')          # L1 corner building spots
    # ramp wedge mesh (1 x 3.5 x 0.6 m), low end at Z=-2700, high end at Z=800
    xc = (-3500 if red else 3500)/1000
    fl_.add(f'<mesh filename="package://{PKG}/meshes/ramp_wedge.stl"/>', (xc, 0.95, 0), (0, 0, 0), 'ramp_red' if red else 'ramp_blue', (1, 3.5, .6))
for a, c in ((-2970, -2220), (2220, 2970)):
    fb(-500, 500, a, c, 600, 602, 'shared'); fb(-250, 250, -2970 if a < 0 else 2470, -2470 if a < 0 else 2970, 600, 604, 'green')
fb(-15, 15, -2220, -1500, 600, 650, 'wood'); fb(-15, 15, 1500, 2220, 600, 650, 'wood')
fb(-1500, 1500, -1500, 1500, 600, 900, 'l2')
for a, c in ((-1500, -1000), (1000, 1500)):
    for d, e in ((-1500, -1000), (1000, 1500)): fb(a, c, d, e, 900, 903, 'green')
fcyl(0, 0, 135, 900, 1700, 'pillar')
fb(-600, 600, 3650, 4850, 0, 2, 'shared'); fb(-500, 500, -4750, -3750, 0, 2, 'shared')
fcyl(0, -4250, 135, 0, 500, 'pillar')
# initial game objects (separate link so it can be hidden)
go = Link('initial_game_objects', 0)
for s_ in (-1, 1):
    x0 = -5500 if s_ < 0 else 3500
    for i in range(5):
        for j in range(2):
            for k in range(2):
                X_ = x0+200+i*400; Z_ = -5250+j*500
                go.add('<box size="0.35 0.35 0.35"/>', (X_/1000, -Z_/1000, (175+k*352)/1000), (0, 0, 0), 'zone_red' if s_ < 0 else 'zone_blue', (.35, .35, .35))
for i in range(5):
    for j in range(5):
        if (i+j) % 2 or (i == 2 and j == 2): continue
        X_ = -400+i*200; Z_ = 3850+j*200
        go.add('<box size="0.19 0.19 0.19"/>', (X_/1000, -Z_/1000, .096), (0, 0, 0), 'card', (.19, .19, .19))
go.add('<sphere radius="0.105"/>', (0, 4.25, .554), (0, 0, 0), 'ball', (.21, .21, .21))
fj = ['  <joint name="field_objects_joint" type="fixed">\n    <parent link="field"/>\n    <child link="initial_game_objects"/>\n    <origin xyz="0 0 0" rpy="0 0 0"/>\n  </joint>']
write(f'{OUT}/urdf/abu2027_field.urdf', 'abu2027_field', [fl_, go], fj, FM)
print('field visuals', len(fl_.vis), 'objects', len(go.vis))

# ramp wedge STL (centred on x and y; length along y from +1.75 (z=0) to -1.75 (z=0.6))
def stl_wedge(path):
    W, Lh, Hh = .5, 1.75, .6
    A = (-W, Lh, 0); B = (W, Lh, 0); C = (W, -Lh, 0); D = (-W, -Lh, 0); E = (W, -Lh, Hh); F = (-W, -Lh, Hh)
    tris = [(A, B, C), (A, C, D), (A, E, B), (A, F, E), (D, E, F), (D, C, E), (A, D, F), (B, E, C)]
    def n(t):
        u = [t[1][i]-t[0][i] for i in range(3)]; v = [t[2][i]-t[0][i] for i in range(3)]
        c = (u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0]); m = math.sqrt(sum(a*a for a in c)) or 1
        return [a/m for a in c]
    o = ['solid ramp_wedge']
    for t in tris:
        o.append('  facet normal %.6f %.6f %.6f' % tuple(n(t))); o.append('    outer loop')
        for p in t: o.append('      vertex %.6f %.6f %.6f' % p)
        o.append('    endloop'); o.append('  endfacet')
    o.append('endsolid ramp_wedge'); open(path, 'w').write('\n'.join(o)+'\n')
stl_wedge(f'{OUT}/meshes/ramp_wedge.stl')
