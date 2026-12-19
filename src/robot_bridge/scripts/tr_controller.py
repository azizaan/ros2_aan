#!/usr/bin/env python3
"""Kontrol TR manual (Fantech) + mekanisme + payload/handover untuk simulasi lomba.

Desain TR mengikuti video referensi (lihat models/robots/tr_*.sdf):
  * Base mecanum holonomik (4 roda) via slide_x/slide_y/slide_z/slide_yaw.
  * Lift vertikal 0..0.75 m membawa frame depan turquoise (dua kolom rahang
    yang menjepit 2 Earth bertumpuk atau Mustika), rel atas putih + slider
    biru, kamera POV /tr/camera/image_raw, dan baki/laci Sky abu-abu di
    belakang.
  * TR dibatasi hanya di Ground Area + jalur ramp/tangga/Transfer Area;
    tidak bisa keluar lapangan 11x11 m atau masuk L1/L2 lain (Rulebook 4.3).

Kontrol Fantech (default sama dengan config/fantech_wgps.yaml):
  axis 1 = maju/mundur, axis 0 = geser kiri/kanan, axis 2 = putar.
  Tombol 4/0  = lift naik/turun.
  Tombol 1 (B)= Rahang: ambil 2 Earth / Mustika, atau taruh di Transfer Area.
  Tombol 3 (X)= Baki Sky: ambil Sky (warna tim) / serahkan Sky di Transfer Area.
  Tombol 6    = laci maju/masuk (manual).
  Tombol 7/9  = speed up/down.

Penyerahan ke BR lewat 3 service std_srvs/Trigger:
  /tr/take_earth, /tr/take_sky, /tr/take_mustika
BR auto memanggil service ini ketika menunggu handover (wait_for_tr).
"""
import json
import math
import os
import xml.etree.ElementTree as ET

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import Joy, JointState
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import Trigger

CLEARANCE = 0.005
WHEEL_R = 0.065
WHEEL_L = 0.34
WHEEL_X, WHEEL_Y = 0.13, 0.23
LIFT_MAX = 0.75
GRIP_OPEN = 0.0
GRIP_EARTH = 0.045   # inner jaw gap 0.43 - 2*0.045 ~= 0.34 m (Earth)
GRIP_MUSTIKA = 0.115  # inner jaw gap 0.43 - 2*0.115 = 0.21 m (Mustika)
LACI_OUT = 0.10
LACI_STOW = 0.0

# Geometri mekanisme TR baru (lihat models/robots/tr_*.sdf).
CLAMP_X = 0.24          # titik jepit depan (frame turquoise) dari pusat roda
TRAY_X = -0.19          # pusat baki/laci Sky (sebelum laci maju)
EARTH_BOTTOM_OFFSET = 0.175
EARTH_TOP_OFFSET = 0.525
MUSTIKA_OFFSET = 0.30   # pusat Mustika di tengah frame saat lift 0
SKY_OFFSET = 0.2865     # pusat Sky di baki: lantai 0.18 + tebal 0.0075 + setengah 0.099

# Batas lapangan dan area operasi TR (Rulebook 4.3.1):
# TR hanya boleh di Ground Area + jalur ramp/tangga/Transfer Area di sisi L1.
# Badan robot tidak boleh menembus L1/L2 atau keluar lapangan.
FIELD_HALF = 5.5        # muka dalam pagar lapangan (11 m x 11 m)
FOOT_HALF_X = 0.31      # setengah panjang footprint (depan capit s/d belakang baki)
FOOT_HALF_Y = 0.26      # setengah lebar footprint
AREA_HALF = 0.31        # radius aman proyeksi badan untuk batas area L1/strip
L1_HALF = 3.0
L1_CLEAR = L1_HALF + AREA_HALF          # 3.31: pusat tidak boleh masuk L1/L2
STRIP_Y_HALF = 2.7                      # ramp/tangga/transfer: y -2.7..2.7, |x| 3..4
STRIP_X_MIN = L1_HALF + AREA_HALF       # 3.31
STRIP_X_MAX = 4.0 - AREA_HALF           # 3.69
GROUND_BESIDE_STRIP_MIN = 4.0 + AREA_HALF  # 4.31: badan tidak menabrak sisi strip

BTN_DOWN, BTN_GRIP, BTN_SKY, BTN_UP, BTN_LACI, BTN_SPD_UP, BTN_SPD_DN = 0, 1, 3, 4, 6, 7, 9


def q_mul(a, b):
    x1, y1, z1, w1 = a
    x2, y2, z2, w2 = b
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def q_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def q_pitch(pitch):
    return (0.0, math.sin(pitch / 2.0), 0.0, math.cos(pitch / 2.0))


def ramp_stairs(y):
    if -0.8 <= y <= 2.7:
        return 0.6 * (2.7 - y) / 3.5
    if -1.8 <= y < -0.8:
        return 0.6
    if -2.1 <= y < -1.8:
        return 0.45
    if -2.4 <= y < -2.1:
        return 0.30
    if -2.7 <= y < -2.4:
        return 0.15
    return 0.0


def surface_at(px, py):
    ax, ay = abs(px), abs(py)
    if ax <= 1.5 and ay <= 1.5:
        return 0.9
    if ax <= 3.0 and ay <= 3.0:
        return 0.6
    if 3.0 <= ax <= 4.0:
        return ramp_stairs(py)
    return 0.0


# Titik sudut footprint TR untuk mengikuti tinggi ramp/tangga di sisi L1.
_TERRAIN_PTS = ((-FOOT_HALF_X, -FOOT_HALF_Y), (FOOT_HALF_X, -FOOT_HALF_Y),
                (FOOT_HALF_X, FOOT_HALF_Y), (-FOOT_HALF_X, FOOT_HALF_Y),
                (0.0, 0.0))


def _strip_region(x, y, yaw):
    """Posisi pusat TR yang valid: Ground Area atau jalur akses Transfer Area."""
    ax, ay = abs(x), abs(y)
    # Terlarang: proyeksi badan masuk L1/L2 (di luar Transfer Area/ramp/tangga).
    if ax < L1_CLEAR and ay < L1_CLEAR:
        return False
    if ay <= STRIP_Y_HALF:
        # Di sepanjang sisi L1: hanya di strip 1 m (ramp/tangga/transfer) atau
        # di ground sebelah timurnya, tidak boleh di celah sela/tepi samping.
        return (STRIP_X_MIN <= ax <= STRIP_X_MAX) or (ax >= GROUND_BESIDE_STRIP_MIN)
    return True


def footprint_extents(yaw):
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
    return c * FOOT_HALF_X + s * FOOT_HALF_Y, s * FOOT_HALF_X + c * FOOT_HALF_Y


def in_field(x, y, yaw):
    ex, ey = footprint_extents(yaw)
    return (abs(x) <= FIELD_HALF - ex - 0.005
            and abs(y) <= FIELD_HALF - ey - 0.005)


def can_stand(x, y, yaw):
    return in_field(x, y, yaw) and _strip_region(x, y, yaw)


def terrain(x, y, yaw):
    """Tinggi tumpuan TR.

    Hanya mengikuti ramp/tangga/Transfer Area bila pusat robot berada di strip
    samping L1 yang sah (3.31..3.69 m). Dari ground di samping bibir strip,
    robot tidak ikut terangkat (tidak bisa memanjat dinding tinggi dari samping).
    """
    ax = abs(x)
    if not (STRIP_X_MIN <= ax <= STRIP_X_MAX):
        return 0.0
    c, s = math.cos(yaw), math.sin(yaw)
    h = 0.0
    for a, b in _TERRAIN_PTS:
        px = x + c * a - s * b
        py = y + s * a + c * b
        if 3.0 <= abs(px) <= 4.0:
            h = max(h, ramp_stairs(py))
    return h


def load_world_objects():
    world = os.path.join(get_package_share_directory('robot_bridge'), 'worlds', 'arena_world.sdf')
    root = ET.parse(world).getroot()
    objs = {}
    for model in root.iter('model'):
        name = model.get('name')
        if not name:
            continue
        pose_el = model.find('pose')
        if pose_el is None or not pose_el.text:
            continue
        vals = [float(v) for v in pose_el.text.split()]
        if len(vals) < 4:
            continue
        objs[name] = (vals[0], vals[1], vals[2], vals[5] if len(vals) >= 6 else 0.0)
    return objs


class TrController(Node):
    def __init__(self):
        super().__init__('tr_controller')
        self.side = self.declare_parameter('side', 'blue').value
        self.team = self.side
        self.sgn = 1.0 if self.side == 'blue' else -1.0
        self.require_sanctuary = bool(self.declare_parameter('require_sanctuary', True).value)
        self.x0, self.y0, self.yaw0 = self.sgn * 5.15, -5.15, math.pi / 2.0
        self.model_yaw = math.pi / 2.0

        self.pub_slide = {k: self.create_publisher(Float64, f'/tr/slide_{k}_vel', 10)
                          for k in ('x', 'y', 'z', 'yaw')}
        self.pub_wheel = {k: self.create_publisher(Float64, f'/tr/wheel_{k}_vel', 10)
                          for k in ('fl', 'fr', 'rl', 'rr')}
        self.pub_lift = self.create_publisher(Float64, '/tr/lift_cmd', 10)
        self.pub_grip_l = self.create_publisher(Float64, '/tr/grip_l_cmd', 10)
        self.pub_grip_r = self.create_publisher(Float64, '/tr/grip_r_cmd', 10)
        self.pub_laci = self.create_publisher(Float64, '/tr/laci_cmd', 10)
        self.pub_status = self.create_publisher(String, '/tr/status', 10)
        self.pub_odom = self.create_publisher(Odometry, '/tr/odom', 10)

        self.pose_cli = self.create_client(SetEntityPose, '/world/arena_world/set_pose')
        self.pending_futs = []

        self.q = {}
        self.create_subscription(JointState, '/tr/joint_states', self.on_js, 10)
        self.create_subscription(Joy, '/joy', self.on_joy, 10)
        self.create_subscription(
            Bool, '/br/freeze', self.on_freeze, 10)
        self.create_subscription(
            Bool, '/br/sanctuary_ready', self.on_sanctuary,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.ready = {'earth': None, 'sky': None, 'mustika': None}
        self.srv_take = {}
        for kind in ('earth', 'sky', 'mustika'):
            self.srv_take[kind] = self.create_service(
                Trigger, f'/tr/take_{kind}',
                lambda req, resp, k=kind: self.on_take(k, req, resp))

        self.objs = load_world_objects()
        suffix = 'biru' if self.side == 'blue' else 'merah'
        self.earth_columns = self._earth_columns(suffix)
        self.earth_claimed = set()
        # Blok Sky sisi tim masing-masing (cadangan 1 blok lagi di sisi yang sama).
        self.sky_order = ['sky_3', 'sky_12', 'sky_7'] if self.side == 'blue' else ['sky_1', 'sky_10', 'sky_6']
        self.sky_claimed = set()
        self.sky_flip = math.pi / 2.0 if self.side == 'red' else -math.pi / 2.0
        self.mustika_name = 'mustika'
        self.mustika_claimed = False
        self.sanctuary_ready = False

        self.attached = []   # dict(name, kind): earth_bottom/earth_top/sky/mustika
        self.ready_wait = None
        self.last_payload_update = -9.0

        self.lift_cmd = 0.0
        self.grip_cmd = GRIP_OPEN
        self.laci_cmd = LACI_STOW
        self.lift_manual = 0
        self.axes = [0.0] * 8
        self.speed = 1.5  # default cukup cepat untuk match 180 s; tombol 9/7 untuk pelan/cepat
        self.prev_btn = {}
        self.last_joy = -9.0
        self.frozen = False
        self.pending = None
        self.laci_manual = False
        self._laci_retract_at = -1.0
        self._status_last = None

        self.warned_service = False
        self.create_timer(0.04, self.tick)
        self.status('SIAP')

    def _earth_columns(self, suffix):
        groups = {}
        prefix = f'earth_{suffix}_'
        for name, (x, y, z, yaw) in self.objs.items():
            if name.startswith(prefix):
                key = (round(x, 3), round(y, 3))
                groups.setdefault(key, []).append((z, name))
        cols = []
        for (x, y), items in sorted(groups.items()):
            items.sort()
            if len(items) >= 2:
                cols.append({'x': x, 'y': y, 'ids': [items[0][1], items[1][1]]})
        return cols

    def status(self, text):
        if text == self._status_last:
            return
        self._status_last = text
        self.pub_status.publish(String(data=text))
        self.get_logger().info(f'[status] {text}')

    def on_js(self, msg):
        self.q.update(zip(msg.name, msg.position))

    def on_freeze(self, msg):
        self.frozen = bool(msg.data)
        if self.frozen:
            self.axes = [0.0] * len(self.axes)
            self.lift_manual = 0

    def on_sanctuary(self, msg):
        self.sanctuary_ready = bool(msg.data)

    def on_take(self, kind, req, resp):
        item = self.ready.get(kind)
        if item is None:
            resp.success = False
            resp.message = 'belum ada handover'
            return resp
        self.ready[kind] = None
        resp.success = True
        resp.message = json.dumps({'kind': kind, 'ids': item})
        self.status(f'BR AMBIL {kind.upper()}')
        return resp

    # --------------------------------------------------------------- pose
    def pose4(self):
        q = self.q
        if 'slide_x' not in q:
            return None
        sx = q.get('slide_x', 0.0)
        sy = q.get('slide_y', 0.0)
        sz = q.get('slide_z', 0.0)
        syaw = q.get('slide_yaw', 0.0)
        x = self.x0 - sy
        y = self.y0 + sx
        z = sz
        yaw = self.yaw0 + syaw
        return x, y, z, yaw

    def clamp_point(self, pose):
        x, y, _, yaw = pose
        return x + math.cos(yaw) * CLAMP_X, y + math.sin(yaw) * CLAMP_X

    def in_transfer_zone(self, pose):
        x, y, z, _ = pose
        return (
            abs(x - self.sgn * 3.5) <= 0.75
            and -2.85 <= y <= 0.20
            and z >= 0.22
        )

    # -------------------------------------------------------------- drive
    def on_joy(self, msg):
        now = self.now()
        self.last_joy = now
        self.axes = list(msg.axes)
        b = lambda i: i < len(msg.buttons) and msg.buttons[i] == 1
        edge = lambda i: b(i) and not self.prev_btn.get(i, False)
        if self.frozen:
            self.prev_btn = {}
            return
        self.lift_manual = (1 if b(BTN_UP) else 0) - (1 if b(BTN_DOWN) else 0)
        if edge(BTN_SPD_UP):
            self.speed = round(min(self.speed + 0.1, 2.0), 2)
            self.status(f'SPEED x{self.speed:.1f}')
        if edge(BTN_SPD_DN):
            self.speed = round(max(self.speed - 0.1, 0.2), 2)
            self.status(f'SPEED x{self.speed:.1f}')
        if edge(BTN_GRIP):
            self.action_main()
        if edge(BTN_SKY):
            self.action_sky()
        if edge(BTN_LACI):
            self.laci_manual = not self.laci_manual
            self.laci_cmd = LACI_OUT if self.laci_manual else LACI_STOW
            self.status('LACI MAJU' if self.laci_manual else 'LACI MASUK')
        self.prev_btn = {i: b(i) for i in (BTN_GRIP, BTN_SKY, BTN_LACI, BTN_SPD_UP, BTN_SPD_DN)}

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def apply_deadzone(self, v):
        return 0.0 if abs(v) < 0.12 else max(-1.0, min(1.0, v))

    def _drive_cmds(self):
        if self.frozen or (self.axes is not None and self.now() - self.last_joy > 0.5):
            return 0.0, 0.0, 0.0
        vx = self.apply_deadzone(self.axes[1] if len(self.axes) > 1 else 0.0) * self.speed
        vy = self.apply_deadzone(self.axes[0] if len(self.axes) > 0 else 0.0) * self.speed
        wz = self.apply_deadzone(self.axes[2] if len(self.axes) > 2 else 0.0) * 2.0 * self.speed
        return vx, vy, wz

    # ------------------------------------------------------------ payload
    def _pose_request_q(self, name, x, y, z, quat):
        req = SetEntityPose.Request()
        req.entity.name = name
        req.entity.type = Entity.MODEL
        req.pose.position.x = float(x)
        req.pose.position.y = float(y)
        req.pose.position.z = float(z)
        qx, qy, qz, qw = quat
        req.pose.orientation.x, req.pose.orientation.y = qx, qy
        req.pose.orientation.z, req.pose.orientation.w = qz, qw
        return req

    def send_pose_q(self, name, x, y, z, quat):
        if not self.pose_cli.service_is_ready():
            if not self.warned_service:
                self.get_logger().warn('service set_pose belum siap')
                self.warned_service = True
            return None
        return self.pose_cli.call_async(self._pose_request_q(name, x, y, z, quat))

    def flush_pose_requests(self):
        self.pending_futs = [f for f in self.pending_futs if not f.done()]
        return not self.pending_futs

    def update_attached(self, force=False):
        if not self.attached:
            return
        if not self.pose_cli.service_is_ready():
            return
        now = self.now()
        if not force and now - self.last_payload_update < 0.05:
            return
        self.pending_futs = [f for f in self.pending_futs if not f.done()]
        if self.pending_futs:
            return
        self.last_payload_update = now
        pose = self.pose4()
        if pose is None:
            return
        x, y, z, yaw = pose
        lift = self.q.get('lift_joint', 0.0)
        laci = self.q.get('baki_joint', 0.0)
        c, s = math.cos(yaw), math.sin(yaw)
        for ent in self.attached:
            kind = ent['kind']
            if kind in ('earth_bottom', 'earth_top'):
                xl, yl = CLAMP_X, 0.0
                zl = lift + (EARTH_BOTTOM_OFFSET if kind == 'earth_bottom'
                             else EARTH_TOP_OFFSET)
                quat = q_yaw(yaw)
            elif kind == 'mustika':
                xl, yl = CLAMP_X, 0.0
                zl = lift + MUSTIKA_OFFSET
                quat = q_yaw(yaw)
            else:  # sky
                xl, yl = TRAY_X - laci, 0.0
                zl = SKY_OFFSET + lift
                quat = q_mul(q_yaw(yaw), q_pitch(self.sky_flip))
            wx = x + c * xl - s * yl
            wy = y + s * xl + c * yl
            wz = z + zl
            fut = self.pose_cli.call_async(
                self._pose_request_q(ent['name'], wx, wy, wz, quat))
            self.pending_futs.append(fut)

    def attached_names(self):
        return [e['name'] for e in self.attached]

    def carrying_earth(self):
        return any(e['kind'].startswith('earth') for e in self.attached)

    def carrying_sky(self):
        return any(e['kind'] == 'sky' for e in self.attached)

    def carrying_mustika(self):
        return any(e['kind'] == 'mustika' for e in self.attached)

    def carrying_any_block(self):
        return self.carrying_earth() or self.carrying_sky()

    # ------------------------------------------------------------- actions
    def action_main(self):
        if self.pending is not None:
            return
        pose = self.pose4()
        if pose is None:
            return
        if self.carrying_earth() or self.carrying_mustika():
            if not self.in_transfer_zone(pose):
                self.status('BAWA KE TRANSFER AREA')
                return
            kind = 'place_earth' if self.carrying_earth() else 'place_mustika'
            key = 'earth' if kind == 'place_earth' else 'mustika'
            if self.ready[key] is not None or (self.ready_wait and self.ready_wait['kind'] == key):
                self.status('TUNGGU BR AMBIL HANDOVER')
                return
            self.pending = (kind, None)
            if kind == 'place_earth':
                self.lift_cmd = 0.0
            else:
                self.lift_cmd = min(LIFT_MAX, 1.405 - pose[2] - MUSTIKA_OFFSET)
                self.status('TR Tahan bola, luruskan ke wadah')
            return
        # Bila hanya membawa Sky di baki belakang, rahang masih boleh mengambil
        # 2 Earth (total tepat 3 blok, sesuai batas Rulebook). Mustika tetap
        # dilarang selama ada blok apa pun (dicek di bawah).
        # Pilih Earth / Mustika
        cp = self.clamp_point(pose)
        near_col = None
        best = 1e9
        if pose[2] < 0.25:
            for col in self.earth_columns:
                if col['ids'][0] in self.earth_claimed or col['ids'][1] in self.earth_claimed:
                    continue
                d = math.hypot(cp[0] - col['x'], cp[1] - col['y'])
                if d < best:
                    best, near_col = d, col
        mx, my, mz, _ = self.objs.get(self.mustika_name, (0, 4.25, 0.505, 0))
        d_mus = math.hypot(cp[0] - mx, cp[1] - my)
        if (not self.mustika_claimed and d_mus < 0.75 and d_mus < best
                and pose[2] < 0.25):
            if self.carrying_any_block():
                self.status('TIDAK BOLEH BAWA MUSTIKA + BLOK')
                return
            if self.require_sanctuary and not self.sanctuary_ready:
                self.status('TUNGGU SANCTUARY MANDATE')
                return
            self.pending = ('pick_mustika', None)
            self.lift_cmd = max(0.0, min(LIFT_MAX, 0.505 - pose[2] - MUSTIKA_OFFSET))
            self.status('TR Bawa bola ke petak serah')
            return
        if near_col is not None and best < 0.55:
            self.pending = ('pick_earth', near_col)
            self.lift_cmd = 0.0
            self.status('AMBIL EARTH')
            return
        self.status('TIDAK ADA TARGET RAHANG')

    def action_sky(self):
        if self.pending is not None:
            return
        pose = self.pose4()
        if pose is None:
            return
        if self.carrying_mustika():
            self.status('MUSTIKA TIDAK BOLEH DENGAN BLOK')
            return
        if self.carrying_sky():
            if not self.in_transfer_zone(pose):
                self.status('BAWA SKY KE TRANSFER AREA')
                return
            if self.ready['sky'] is not None or (self.ready_wait and self.ready_wait['kind'] == 'sky'):
                self.status('TUNGGU BR AMBIL SKY')
                return
            self.pending = ('place_sky', None)
            self.lift_cmd = max(0.0, min(LIFT_MAX, 1.405 - pose[2] - SKY_OFFSET))
            self.status('TR Tahan Sky, luruskan ke capit BR')
            return
        if pose[2] > 0.25:
            self.status('TURUN KE GROUND UNTUK AMBIL SKY')
            return
        best, target = 1e9, None
        for name in self.sky_order:
            if name in self.sky_claimed or name not in self.objs:
                continue
            sx, sy, _, _ = self.objs[name]
            d = math.hypot(pose[0] - sx, pose[1] - sy)
            if d < best:
                best, target = d, name
        if target is None:
            self.status('SKY HABIS')
            return
        if best > 0.90:
            self.status('DEKATI SKY DI GROUND SHARED')
            return
        self.pending = ('pick_sky', target)
        self.lift_cmd = 0.0
        self.laci_cmd = LACI_OUT
        self.status('LACI MAJU - AMBIL SKY')
        self._laci_retract_at = self.now() + 0.35

    def _poll_ready_wait(self):
        if self.ready_wait is None:
            return
        futs = self.ready_wait['futs']
        if any(f is None for f in futs):
            self.get_logger().warn('handover pose tidak terkirim (service belum siap)')
            self.ready_wait = None
            self.status('HANDOVER GAGAL - COBA LAGI')
            return
        if not futs or all(f.done() for f in futs):
            ok = True
            for f in futs:
                try:
                    res = f.result()
                    if res is not None and hasattr(res, 'success') and not res.success:
                        ok = False
                except Exception as exc:
                    ok = False
                    self.get_logger().warn(f'set_pose handover gagal: {exc}')
            if not ok:
                # Service siap tetapi Gazebo menolak; jangan hilangkan blok.
                self.get_logger().warn('handover set_pose ditolak Gazebo')
                self.ready_wait = None
                self.status('HANDOVER GAGAL')
                return
            kind = self.ready_wait['kind']
            self.ready[kind] = self.ready_wait['ids']
            self.ready_wait = None
            self.status(f'{kind.upper()} SIAP DI TRANSFER')
        else:
            self.ready_wait['futs'] = [f for f in futs if not f.done()]

    def _execute_pending(self):
        self._poll_ready_wait()
        if self.pending is None:
            return
        kind, data = self.pending
        pose = self.pose4()
        if pose is None:
            return
        target_lift = {
            'pick_earth': 0.0,
            'pick_sky': 0.0,
            'pick_mustika': max(0.0, min(LIFT_MAX, 0.505 - pose[2] - MUSTIKA_OFFSET)),
            'place_earth': 0.0,
            'place_sky': max(0.0, min(LIFT_MAX, 1.405 - pose[2] - SKY_OFFSET)),
            'place_mustika': max(0.0, min(LIFT_MAX, 1.405 - pose[2] - MUSTIKA_OFFSET)),
        }[kind]
        if kind.startswith('place_') and not self.in_transfer_zone(pose):
            self.pending = None
            self.status('DI LUAR TRANSFER AREA - DIBATALKAN')
            return
        if abs(self.q.get('lift_joint', 0.0) - target_lift) > 0.03:
            self.lift_cmd = target_lift
            return
        if kind.startswith('place_'):
            if not self.pose_cli.service_is_ready():
                self.status('MENUNGGU SERVICE SET_POSE')
                return
        # jangan eksekusi sebelum request pose sebelumnya selesai (hindari race)
        self.pending_futs = [f for f in self.pending_futs if not f.done()]
        if self.pending_futs:
            return
        if kind == 'pick_earth':
            col = data
            self.earth_claimed.update(col['ids'])
            self.attached.append({'name': col['ids'][0], 'kind': 'earth_bottom'})
            self.attached.append({'name': col['ids'][1], 'kind': 'earth_top'})
            self.grip_cmd = GRIP_EARTH
            self.update_attached(force=True)
            self.status('2 EARTH DIJEPIT')
        elif kind == 'pick_sky':
            self.sky_claimed.add(data)
            self.attached.append({'name': data, 'kind': 'sky'})
            self.laci_cmd = LACI_STOW
            self.update_attached(force=True)
            self.status('SKY DI BAKI')
        elif kind == 'pick_mustika':
            self.mustika_claimed = True
            self.attached.append({'name': self.mustika_name, 'kind': 'mustika'})
            self.grip_cmd = GRIP_MUSTIKA
            self.update_attached(force=True)
            self.status('TR Tahan bola, luruskan ke wadah')
        elif kind == 'place_earth':
            ids = [e['name'] for e in self.attached if e['kind'] == 'earth_bottom']
            ids += [e['name'] for e in self.attached if e['kind'] == 'earth_top']
            self.attached = [e for e in self.attached if not e['kind'].startswith('earth')]
            self.grip_cmd = GRIP_OPEN
            hx, hy = self.sgn * 3.5, -1.59
            futs = [self.send_pose_q(ids[0], hx, hy, 0.775, q_yaw(0.0)),
                    self.send_pose_q(ids[1], hx, hy, 1.125, q_yaw(0.0))]
            self.ready_wait = {'kind': 'earth', 'ids': ids, 'futs': futs}
            self.status('MENYERAHKAN EARTH')
        elif kind == 'place_sky':
            ids = [e['name'] for e in self.attached if e['kind'] == 'sky']
            self.attached = [e for e in self.attached if e['kind'] != 'sky']
            self.laci_cmd = LACI_STOW
            hx, hy = self.sgn * 3.5, -1.59
            futs = [self.send_pose_q(ids[0], hx, hy, 1.405,
                                     q_mul(q_yaw(0.0), q_pitch(self.sky_flip)))]
            self.ready_wait = {'kind': 'sky', 'ids': ids, 'futs': futs}
            self.status('MENYERAHKAN SKY')
        elif kind == 'place_mustika':
            ids = [e['name'] for e in self.attached if e['kind'] == 'mustika']
            self.attached = [e for e in self.attached if e['kind'] != 'mustika']
            self.grip_cmd = GRIP_OPEN
            hx, hy = self.sgn * 3.5, -1.59
            futs = [self.send_pose_q(ids[0], hx, hy, 1.405, q_yaw(0.0))]
            self.ready_wait = {'kind': 'mustika', 'ids': ids, 'futs': futs}
            self.status('TR Serahkan Mustika')
        self.pending = None

    # --------------------------------------------------------------- tick
    def tick(self):
        if not self.q:
            return
        pose = self.pose4()
        if pose is None:
            return
        x, y, z, yaw = pose

        if not self.frozen:
            if self.pending is None and self.lift_manual != 0:
                self.lift_cmd = min(max(self.lift_cmd + self.lift_manual * 0.8 * 0.04, 0.0), LIFT_MAX)
                self.status('MENGANGKAT' if self.lift_manual > 0 else 'MENURUNKAN')
            if self.now() >= self._laci_retract_at:
                self._laci_retract_at = -1.0
                if not self.laci_manual:
                    self.laci_cmd = LACI_STOW
            self._execute_pending()

        # drive + batas lapangan/area operasi (TR tidak boleh keluar lapangan,
        # tidak boleh masuk L1/L2 selain Transfer Area, dan hanya naik lewat
        # ramp/tangga, bukan memanjat dinding dari samping).
        vx, vy, wz = self._drive_cmds()
        c, s = math.cos(yaw), math.sin(yaw)
        vwx = c * vx - s * vy
        vwy = s * vx + c * vy
        dt = 0.04
        nx, ny = x + vwx * dt, y + vwy * dt
        if not can_stand(nx, ny, yaw):
            if can_stand(nx, y, yaw):
                vwy = 0.0
            elif can_stand(x, ny, yaw):
                vwx = 0.0
            else:
                vwx = vwy = 0.0
            # Jika sudah terlanjur di posisi tidak sah, dorong kembali ke dalam.
            if not can_stand(x, y, yaw):
                vwx = -math.copysign(0.5, x) if abs(x) > FIELD_HALF - 0.4 else vwx
                vwy = -math.copysign(0.5, y) if abs(y) > FIELD_HALF - 0.4 else vwy
        # konversi ke sumbu slide model (model di-spawn yaw +90)
        qdx = vwx * math.cos(self.model_yaw) + vwy * math.sin(self.model_yaw)
        qdy = -vwx * math.sin(self.model_yaw) + vwy * math.cos(self.model_yaw)
        # qdy adalah komponen sumbu y model -> world (-x) saat model yaw 90;
        # slide_y_link bergerak di sumbu +y model, jadi qdot_y = komponen tsb.
        tgt_z = terrain(x, y, yaw) + CLEARANCE
        dq_z = max(-2.0, min(2.0, 8.0 * (tgt_z - z)))
        self.pub_slide['x'].publish(Float64(data=float(qdx)))
        self.pub_slide['y'].publish(Float64(data=float(qdy)))
        self.pub_slide['z'].publish(Float64(data=float(dq_z)))
        self.pub_slide['yaw'].publish(Float64(data=float(wz)))
        # roda mecanum (animasi visual)
        w = {
            'fl': vx - vy - WHEEL_L * wz,
            'fr': vx + vy + WHEEL_L * wz,
            'rl': vx + vy - WHEEL_L * wz,
            'rr': vx - vy + WHEEL_L * wz,
        }
        for k, v in w.items():
            self.pub_wheel[k].publish(Float64(data=float(v / WHEEL_R)))

        # mekanisme
        self.pub_lift.publish(Float64(data=float(self.lift_cmd)))
        self.pub_grip_l.publish(Float64(data=float(self.grip_cmd)))
        self.pub_grip_r.publish(Float64(data=float(self.grip_cmd)))
        self.pub_laci.publish(Float64(data=float(self.laci_cmd)))

        self.update_attached()

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = f'{self.side}_tr'
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = z
        odom.pose.pose.orientation.z = math.sin(yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.pub_odom.publish(odom)


def main():
    rclpy.init()
    node = TrController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
