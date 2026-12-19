#!/usr/bin/env python3
"""Misi otomatis BR (mecanum) meniru alur simulasi video referensi.

Koordinat arena (m), yaw derajat (0 = hadap +x, 90 = hadap +y). Gripper ada
di BELAKANG badan. Langkah sisi MERAH ditulis di MISSION dan dicerminkan
otomatis untuk sisi BIRU.

Alur misi (seperti video TR manual + BR otomatis):
  Ramp North/Arc/Climb/Cross/Face -> Membuka capit ->
  Earth + Sky menara 1 (L1 shared) -> Earth + Sky menara 2 (L1 corner) ->
  tukar Mustika (diserahkan TR di Transfer Area) ->
  bawa Mustika naik ke L2 dengan kaki -> enshrine di Central Pillar.

Selain gerak lurus, misi memakai mecanum penuh (linear.x/linear.y/angular.z)
untuk strafing samping, diagonal, dan putar di tempat. Capit utama, capit atas,
lift, side-shift, kaki depan/belakang, dan flip Sky digerakkan sungguhan.
Di simulasi, blok diserahkan/dipindahkan lewat service Gazebo set_pose
(bridge ros_gz_interfaces/SetEntityPose) sehingga tampak dibawa oleh gripper;
di robot asli manipulator fisik yang menggenggam blok.

Topik kontrol:
  /br/freeze       std_msgs/Bool   true = Freeze, false = Resume
  /br/start        std_msgs/Bool   start switch (bila require_start=true)
  /mission/state   std_msgs/String IDLE/RUNNING/PAUSED/RECOVERY/DONE/ABORTED
  /mission/status  std_msgs/String status langkah terbaru (mirip video)
  /mission/score   std_msgs/String ringkasan skor RulebookScorer
"""
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from robot_bridge.mission_bt import (
    Action, Fallback, Retry, Sequence, run_tree,
)
from robot_bridge.mission_fsm import MissionFSM, State
from robot_bridge.rulebook import RulebookScorer

ARM = ["front_deploy", "front_legs", "rear_leg_right", "rear_leg_left", "gripper_lift", "gripper_side_shift",
       "gripper_head_deploy", "main_clamp", "top_clamp_lift", "top_clamp", "top_clamp_flip"]
LEGS_SIAGA = [("arm", "front_legs", 0.33), ("arm", "rear_leg_right", 0.04), ("arm", "rear_leg_left", 0.04)]

# Kecepatan mengikuti video: lajur lurus ~1.2 m/s (sebelumnya 0.5), ramp ~0.75 m/s.
V_LANE = 1.2
V_RAMP = 0.75
V_STRAFE = 1.1
V_PRECISE = 0.35

# Urutan MERAH (x negatif). Sisi BIRU dicerminkan otomatis oleh mirror().
MISSION = [
    # ---------------------------------------------------------- Siap + ramp
    ("status", "Siap"),
    ("arm", "front_deploy", 0.12),
    *LEGS_SIAGA,
    ("arm", "gripper_head_deploy", -0.23),
    ("arm", "gripper_lift", 0.0),
    ("arm", "gripper_side_shift", 0.0),
    ("arm", "main_clamp", 0.229),
    ("arm", "top_clamp_lift", 0.24),
    ("arm", "top_clamp", 0.15),
    ("arm", "top_clamp_flip", 0.0),
    ("wait", 0.4),

    ("status", "Ramp North"),
    ("drive", -4.35, -5.15, 90, 8.45, V_LANE, 90),          # lurus cepat 8.45 m di lajur luar

    ("status", "Ramp Arc"),
    ("move", -3.50, 3.30, 90, V_STRAFE),                    # mecanum geser samping ke tengah ramp

    ("status", "Ramp Climb"),
    ("drive", -3.50, 3.30, -90, 4.00, V_RAMP, 90),          # naik ramp sampai bibir Transfer Area

    ("status", "Ramp Cross"),
    ("move", -2.60, -1.11, 90, 1.1),                        # tunggu di luar kotak Transfer Area
    ("status", "Ramp Face"),

    # ---------------------------------------------------- Transfer: Earth 1
    ("status", "Membuka capit"),
    ("arm", "main_clamp", 0.229),
    ("arm", "top_clamp", 0.15),
    ("arm", "top_clamp_lift", 0.24),
    ("wait", 0.3),

    ("status", "Menunggu Earth"),
    ("stage_earth", 0),                                     # TR mensimulasikan serah 2 Earth bertumpuk
    ("wait", 0.4),
    ("status", "Mendekati Earth"),
    ("move", -3.50, -1.11, 90, 1.1),                        # masuk Transfer Area setelah Earth siap
    ("status", "Menjepit Earth"),
    ("arm", "main_clamp", 0.172),                           # jepit 2 Earth (0.172 = Earth Block)
    ("wait", 0.45),
    ("attach", "main"),
    ("status", "Mengangkat"),
    ("arm", "gripper_lift", 0.025),                          # angkat sedikit dari platform
    ("wait", 0.3),

    ("status", "Mundur"),
    ("move", -2.10, -1.11, 90, V_STRAFE),                   # straf timur lewat bukaan barrier
    ("status", "Turn Earth"),
    ("move", -2.10, -2.15, 90, 1.1),                        # titik putar aman di barat L2
    ("move", -2.10, -2.15, 180, 1.1),                       # hadap barat: gripper di timur
    ("status", "Cross Earth"),
    ("move", -0.48, -2.60, 180, 1.1),                       # mundur holonomik ke Shared Spot L1
    ("status", "Seat Earth"),
    ("arm", "gripper_lift", 0.0),
    ("wait", 0.3),
    ("arm", "main_clamp", 0.229),
    ("wait", 0.45),
    ("place_earth", 0.0, -2.60),
    ("wait", 0.4),
    ("status", "Cross Back"),
    ("move", -0.90, -2.60, 180, 1.1),                      # mundur lepas dari menara

    # Kembali ke Transfer Area (tetap sisi barat; tidak menabrak Center Divider)
    ("move", -2.10, -2.15, 180, 1.1),
    ("move", -2.10, -2.15, 90, 1.1),
    ("move", -2.10, -1.11, 90, 1.1),
    ("move", -2.60, -1.11, 90, 1.1),                        # tunggu di luar Transfer Area

    # ------------------------------------------------------- Transfer: Sky 1
    ("status", "Mendekati Sky"),
    ("arm", "top_clamp_flip", math.pi / 2),                 # merah: merah di atas; biru dicerminkan -pi/2
    ("arm", "main_clamp", 0.229),
    ("arm", "top_clamp", 0.15),
    ("arm", "top_clamp_lift", 0.24),
    ("wait", 0.4),
    ("stage_sky", 0),                                       # Sky sisi tim merah, diputar team-color di atas
    ("move", -3.50, -1.11, 90, 1.1),                        # masuk Transfer Area setelah Sky siap
    ("wait", 0.3),
    ("status", "Grip Sky"),
    ("arm", "top_clamp", 0.101),                            # jepit Sky Block
    ("wait", 0.4),
    ("attach", "top"),
    ("status", "Lift Sky"),
    ("arm", "top_clamp_lift", 0.24),
    ("wait", 0.2),

    ("status", "Back Sky"),
    ("move", -2.10, -1.11, 90, V_STRAFE),
    ("move", -2.10, -2.15, 90, 1.1),
    ("status", "Turn Sky"),
    ("move", -2.10, -2.15, 180, 1.1),
    ("status", "Line Sky"),
    ("move", -0.48, -2.60, 180, 1.1),
    ("status", "Merapat ke menara"),
    ("move", -0.48, -2.60, 180, 0.25),
    ("status", "Place"),
    ("arm", "top_clamp", 0.15),
    ("wait", 0.45),
    ("place_sky", 0.0, -2.60),
    ("wait", 0.35),
    ("status", "Withdraw"),
    ("move", -0.90, -2.60, 180, 0.95),
    ("status", "Fold Sky"),
    ("arm", "top_clamp_lift", 0.0),
    ("arm", "top_clamp_flip", 0.0),
    ("wait", 0.35),

    # Kembali ke Transfer Area untuk Earth ke-2
    ("move", -2.10, -2.15, 180, 1.1),
    ("move", -2.10, -2.15, 90, 1.1),
    ("move", -2.10, -1.11, 90, 1.1),
    ("move", -2.60, -1.11, 90, 1.1),                        # tunggu di luar Transfer Area

    # ---------------------------------------------------- Transfer: Earth 2
    ("status", "Menunggu Earth"),
    ("stage_earth", 2),                                     # Earth ke-3,4
    ("wait", 0.4),
    ("arm", "main_clamp", 0.229),
    ("arm", "gripper_lift", 0.0),
    ("wait", 0.2),
    ("status", "Seek Earth"),
    ("status", "Mendekati Earth"),
    ("move", -3.50, -1.11, 90, 1.1),                        # masuk Transfer Area setelah Earth siap
    ("status", "Menjepit Earth"),
    ("arm", "main_clamp", 0.172),
    ("wait", 0.45),
    ("attach", "main"),
    ("arm", "gripper_lift", 0.025),
    ("wait", 0.3),
    ("status", "Mundur"),
    ("move", -2.10, -1.11, 90, V_STRAFE),
    ("move", -2.10, -2.15, 90, 1.1),
    ("status", "Turn Earth"),
    ("move", -2.10, -2.15, 0, 1.1),
    ("status", "To L1"),
    ("status", "Cross Earth"),
    ("move", -2.24, -2.64, 0, 1.1),                         # posisi sisi barat L1 corner
    ("arm", "gripper_side_shift", -0.08),                   # geser samping capit ke titik menara
    ("wait", 0.3),
    ("status", "Seat Earth"),
    ("arm", "gripper_lift", 0.0),
    ("wait", 0.3),
    ("arm", "main_clamp", 0.229),
    ("wait", 0.45),
    ("place_earth", -2.72, -2.72),                          # L1 Building Spot barat daya
    ("wait", 0.35),
    ("move", -1.84, -2.64, 0, 1.1),
    ("arm", "gripper_side_shift", 0.0),
    ("wait", 0.2),

    # Kembali ke Transfer Area untuk Sky ke-2
    ("move", -2.10, -2.15, 0, 1.1),
    ("move", -2.10, -2.15, 90, 1.1),
    ("move", -2.10, -1.11, 90, 1.1),
    ("move", -2.60, -1.11, 90, 1.1),                        # tunggu di luar Transfer Area

    # ------------------------------------------------------- Transfer: Sky 2
    ("status", "Mendekati Sky"),
    ("arm", "top_clamp_flip", math.pi / 2),
    ("arm", "main_clamp", 0.229),
    ("arm", "top_clamp", 0.15),
    ("arm", "top_clamp_lift", 0.24),
    ("wait", 0.4),
    ("stage_sky", 1),
    ("move", -3.50, -1.11, 90, 1.1),                        # masuk Transfer Area setelah Sky siap
    ("wait", 0.3),
    ("status", "Grip Sky"),
    ("arm", "top_clamp", 0.101),
    ("wait", 0.4),
    ("attach", "top"),
    ("status", "Lift Sky"),
    ("arm", "top_clamp_lift", 0.24),
    ("wait", 0.2),
    ("status", "Back Sky"),
    ("move", -2.10, -1.11, 90, V_STRAFE),
    ("move", -2.10, -2.15, 90, 1.1),
    ("status", "Turn Sky"),
    ("move", -2.10, -2.15, 0, 1.1),
    ("status", "Line Sky"),
    ("move", -2.24, -2.64, 0, 1.1),
    ("arm", "gripper_side_shift", -0.08),
    ("wait", 0.3),
    ("status", "Merapat ke menara"),
    ("move", -2.24, -2.64, 0, 0.25),
    ("status", "Place"),
    ("arm", "top_clamp", 0.15),
    ("wait", 0.45),
    ("place_sky", -2.72, -2.72),
    ("wait", 0.35),
    ("status", "Withdraw"),
    ("move", -1.84, -2.64, 0, 1.1),
    ("arm", "gripper_side_shift", 0.0),
    ("wait", 0.2),
    ("status", "Fold Sky"),
    ("arm", "top_clamp_lift", 0.0),
    ("arm", "top_clamp_flip", 0.0),
    ("wait", 0.35),

    # Kembali ke Transfer Area untuk Mustika
    ("move", -2.10, -2.15, 0, 1.1),
    ("move", -2.10, -2.15, 90, 1.1),
    ("move", -2.10, -1.11, 90, 1.1),
    ("move", -2.60, -1.11, 90, 1.1),                        # tunggu di luar Transfer Area

    # ------------------------------------------------------------- Mustika
    ("status", "Patrol Fold"),
    ("status", "Mencari Mustika"),
    ("arm", "main_clamp", 0.229),
    ("arm", "top_clamp", 0.15),
    ("arm", "top_clamp_lift", 0.24),
    ("arm", "gripper_lift", 0.0),
    ("wait", 0.3),
    ("stage_mustika",),                                     # TR tahan bola di titik serah
    ("wait", 0.35),
    ("status", "Mengonfirmasi Mustika"),
    ("status", "Membuka wadah Mustika"),
    ("arm", "top_clamp", 0.15),
    ("wait", 0.2),
    ("status", "TR Tahan bola, luruskan ke wadah"),
    ("move", -3.50, -1.11, 90, 1.1),
    ("status", "Membuka capit Mustika"),
    ("arm", "top_clamp", 0.108),                            # jepit bola Mustika (diameter 0.21 m)
    ("wait", 0.45),
    ("attach", "top"),
    ("status", "Melipat wadah"),
    ("arm", "top_clamp_lift", 0.0),                         # lipat/aman-kan wadah saat membawa
    ("wait", 0.4),
    ("status", "Membawa Mustika"),

    # Bawa Mustika ke sisi barat L2 (titik naik)
    ("move", -2.10, -1.11, 90, V_STRAFE),
    ("move", -2.10, 0.0, 90, 1.1),
    ("move", -2.10, 0.0, 0, 1.1),
    ("move", -1.78, 0.0, 0, 0.35),

    # ------------------------------------------------------- Naik ke L2
    ("status", "Luruskan posisi ke L2"),
    ("arm", "front_legs", 0.30),
    ("arm", "rear_leg_right", 0.0),
    ("arm", "rear_leg_left", 0.0),
    ("wait", 0.8),
    ("status", "Mustika Raise Body"),
    ("lift", 0.32),
    ("wait", 1.2),
    ("status", "Menaikkan sisi depan"),
    ("arm", "front_legs", -0.02),
    ("wait", 0.45),
    ("status", "Mustika Retract Rear"),
    ("arm", "rear_leg_right", -0.32),
    ("arm", "rear_leg_left", -0.32),
    ("wait", 0.8),
    ("status", "Menaikkan sisi belakang"),
    ("move", -1.26, 0.0, 0, 0.35),
    ("arm", "front_legs", 0.0),
    ("wait", 0.45),
    ("arm", "rear_leg_right", -0.30),
    ("arm", "rear_leg_left", -0.30),
    ("lift", 0.30),
    ("wait", 1.6),
    ("arm", "front_legs", 0.33),
    ("arm", "rear_leg_right", 0.04),
    ("arm", "rear_leg_left", 0.04),
    ("lift", 0.0),
    ("wait", 1.4),

    # ------------------------------------------- Enshrine Mustika di pilar
    ("status", "Bawa Mustika ke L2"),
    ("arm", "gripper_lift", 0.16),
    ("arm", "top_clamp_lift", 0.24),
    ("wait", 0.6),
    ("move", -1.26, -0.80, 0, 0.70),                        # mecanum keliling pilar lewat selatan
    ("move", 1.20, -0.80, 0, 0.95),
    ("move", 1.20, 0.0, 0, 0.65),
    ("move", 0.48, 0.0, 0, 0.45),                           # dekati pilar sejajar sumbu x (capit mengapit pilar)
    ("status", "Enshrine Mustika"),
    ("arm", "top_clamp", 0.15),
    ("wait", 0.5),
    ("place_mustika", 0.0, 0.0, 1.805),
    ("wait", 0.45),
    ("move", 0.80, 0.0, 0, 0.50),
    ("status", "Selesai"),
    ("score",),
]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def mirror(s):
    m = lambda d: (180.0 - d + 180.0) % 360.0 - 180.0
    if s[0] in ("go", "move"):
        return (s[0], -s[1], s[2], m(s[3])) + tuple(s[4:])
    if s[0] == "drive":
        return ("drive", -s[1], s[2], m(s[3]), s[4], s[5], m(s[6]))
    if s[0] == "arm" and s[1] in ("gripper_side_shift", "top_clamp_flip"):
        return ("arm", s[1], -s[2])
    if s[0] in ("place_earth", "place_sky", "place_mustika"):
        return (s[0], -s[1]) + tuple(s[2:])
    return s


def body(vwx, vwy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vwx + s * vwy, -s * vwx + c * vwy


def drive_cmd(x, y, yaw, x0, y0, line_deg, dist, speed, face_deg):
    """(vx, vy, wz) badan, atau None jika sudah sampai."""
    h, f = math.radians(line_deg), math.radians(face_deg)
    dx, dy = x - x0, y - y0
    if math.cos(h) * dx + math.sin(h) * dy >= dist:
        return None
    ct = -math.sin(h) * dx + math.cos(h) * dy
    k = max(-0.3, min(0.3, -1.5 * ct))
    vx, vy = body(speed * math.cos(h) - k * math.sin(h), speed * math.sin(h) + k * math.cos(h), yaw)
    return vx, vy, max(-1.5, min(1.5, 3.0 * wrap(f - yaw)))


def move_cmd(x, y, yaw, tx, ty, tyaw_deg, speed, tol=0.02):
    """(vx, vy, wz) badan menuju pose, atau None jika sudah sampai."""
    ex, ey, d = tx - x, ty - y, math.hypot(tx - x, ty - y)
    eyaw = wrap(math.radians(tyaw_deg) - yaw)
    if d < tol and abs(eyaw) < math.radians(3):
        return None
    v = 0.0 if d < 1e-6 else min(speed, max(0.04, 1.5 * d)) if d >= tol else 0.0
    vx, vy = body(v * ex / d if d > 1e-6 else 0.0, v * ey / d if d > 1e-6 else 0.0, yaw)
    return vx, vy, max(-1.5, min(1.5, 3.0 * eyaw))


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


class Mission(Node):
    def __init__(self):
        super().__init__("br_mission")
        side = self.declare_parameter("side", "red").value
        self.side = side
        self.team = side
        self.sgn = -1.0 if side == "red" else 1.0
        self.freeze_topic = self.declare_parameter("freeze_topic", "/br/freeze").value
        self.start_topic = self.declare_parameter("start_topic", "/br/start").value
        self.require_start = self.declare_parameter("require_start", False).value
        self.match_time_limit = float(self.declare_parameter("match_time_limit", 180.0).value)
        self.nav_goal_attempts = int(self.declare_parameter("nav_goal_attempts", 3).value)
        self.step_attempts = int(self.declare_parameter("step_attempts", 2).value)
        self.wait_for_tr = bool(self.declare_parameter("wait_for_tr", False).value)
        self.arm = {k: self.create_publisher(Float64, f"/br/{k}", 10) for k in ARM}
        self.lift = self.create_publisher(Float64, "/br/body_lift", 10)
        self.vel = self.create_publisher(Twist, "/br/cmd_vel", 10)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf = Buffer()
        self.tl = TransformListener(self.tf, self)
        self.steps = MISSION if side == "red" else [mirror(s) for s in MISSION]
        self.state_pub = self.create_publisher(String, "/mission/state", 10)
        self.status_pub = self.create_publisher(String, "/mission/status", 10)
        self.score_pub = self.create_publisher(String, "/mission/score", 10)
        self.sanctuary_pub = self.create_publisher(
            Bool, "/br/sanctuary_ready",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.sanctuary_ready = False
        self.take_clients = {
            kind: self.create_client(Trigger, f"/tr/take_{kind}")
            for kind in ("earth", "sky", "mustika")}
        self.tr_wait_logged = set()
        self.fsm = MissionFSM(on_state=self.on_state)
        self.frozen = False
        self.start_requested = False
        self.t0 = None
        self.timed_out = False
        self.create_subscription(Bool, self.freeze_topic, self.on_freeze, 10)
        self.create_subscription(Bool, self.start_topic, self.on_start, 10)

        # Payload / blok simulasi (ditangani service Gazebo set_pose).
        self.pose_cli = self.create_client(SetEntityPose, "/world/arena_world/set_pose")
        self.q = {}
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.scorer = RulebookScorer()
        suffix = "merah" if side == "red" else "biru"
        self.earth_names = [f"earth_{suffix}_{i}" for i in range(1, 5)]
        # Figure 4 Rulebook: blok Sky di sisi tim masing-masing dengan warna tim di atas.
        self.sky_names = ["sky_1", "sky_10"] if side == "red" else ["sky_3", "sky_12"]
        # Blok Sky dibuat 2 kotak setengah (merah -x, biru +x). Putar +pi/2 -> merah
        # di atas (tim merah), -pi/2 -> biru di atas (tim biru) lewat top_clamp_flip.
        self.sky_flip = math.pi / 2.0 if side == "red" else -math.pi / 2.0
        self.staged_main = []
        self.staged_top = None
        self.pinned = {}      # name -> (x, y, z, quat)
        self.attached = []    # list dict(name, kind): earth_bottom/earth_top/sky/mustika
        self.pending_futs = []
        self.last_payload_update = -9.0
        self.warned_service = False
        self.place_earth_count = 0
        self.place_sky_count = 0

    # ------------------------------------------------------------ callbacks
    def on_state(self, state):
        self.state_pub.publish(String(data=state))
        self.get_logger().info(f"state -> {state}")

    def on_js(self, msg):
        self.q.update(zip(msg.name, msg.position))

    def status(self, text):
        self.status_pub.publish(String(data=text))
        self.get_logger().info(f"[status] {text} sim={self.now():.1f}")

    def stop_motion(self):
        cmd = Twist()
        for _ in range(3):
            self.vel.publish(cmd)

    def on_freeze(self, msg):
        if msg.data:
            self.frozen = True
            self.stop_motion()
            if self.fsm.state in (State.RUNNING, State.RECOVERY):
                self.fsm.transition(State.PAUSED)
                self.get_logger().warn("FREEZE aktif: misi dipause")
        else:
            self.frozen = False
            if self.fsm.state is State.PAUSED:
                self.fsm.transition(State.RUNNING)
                self.get_logger().info("RESUME: misi dilanjutkan")

    def on_start(self, msg):
        if msg.data and not self.start_requested:
            self.start_requested = True
            self.get_logger().info("start switch diterima")

    # --------------------------------------------------------------- timing
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def check_timeout(self):
        if self.t0 is None or self.match_time_limit <= 0 or self.timed_out:
            return self.timed_out
        if self.now() - self.t0 < self.match_time_limit:
            return False
        self.timed_out = True
        self.stop_motion()
        if self.fsm.state in (State.RUNNING, State.PAUSED, State.RECOVERY):
            self.fsm.finish()
        self.get_logger().warn("waktu pertandingan habis: robot berhenti, state DONE")
        return True

    def pause(self, sec):
        """Tunggu `sec` detik waktu aktif; timer berhenti saat FREEZE."""
        remaining = max(0.0, float(sec))
        last = self.now()
        while rclpy.ok() and remaining > 0.0:
            if self.check_timeout():
                return False
            if self.frozen:
                self.vel.publish(Twist())
                self.update_payloads()
                rclpy.spin_once(self, timeout_sec=0.05)
                last = self.now()
                continue
            self.update_payloads()
            rclpy.spin_once(self, timeout_sec=0.05)
            cur = self.now()
            dt = cur - last
            last = cur
            if dt > 0:
                remaining -= min(dt, 0.5)
        return rclpy.ok()

    def wait_while_frozen(self):
        while rclpy.ok() and self.frozen:
            if self.check_timeout():
                return False
            self.vel.publish(Twist())
            self.update_payloads()
            rclpy.spin_once(self, timeout_sec=0.05)
        return rclpy.ok() and not self.timed_out

    def pose3(self):
        t = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time()).transform
        q = t.rotation
        yaw = math.atan2(
            2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.translation.x, t.translation.y, t.translation.z, yaw

    def pose(self):
        x, y, _, yaw = self.pose3()
        return x, y, yaw

    # ------------------------------------------------------- payload / blok
    def _pose_request_q(self, name, x, y, z, quat):
        req = SetEntityPose.Request()
        req.entity.name = name
        req.entity.type = Entity.MODEL
        req.pose.position.x = float(x)
        req.pose.position.y = float(y)
        req.pose.position.z = float(z)
        qx, qy, qz, qw = quat
        req.pose.orientation.x = qx
        req.pose.orientation.y = qy
        req.pose.orientation.z = qz
        req.pose.orientation.w = qw
        return req

    def _pose_request(self, name, x, y, z, yaw=0.0, pitch=0.0):
        return self._pose_request_q(name, x, y, z, q_mul(q_yaw(yaw), q_pitch(pitch)))

    def flush_pose_requests(self, timeout=2.0):
        """Tunggu semua set_pose async selesai agar tidak ada teleport basi setelah release."""
        end = time.monotonic() + timeout
        while rclpy.ok():
            self.pending_futs = [f for f in self.pending_futs if not f.done()]
            if not self.pending_futs:
                break
            if time.monotonic() >= end:
                self.get_logger().warn("flush_pose_requests: masih ada request set_pose")
                break
            rclpy.spin_once(self, timeout_sec=0.01)
        self.pending_futs = [f for f in self.pending_futs if not f.done()]

    def set_pose(self, name, x, y, z, yaw=0.0, pitch=0.0, wait=True):
        return self.set_pose_q(name, x, y, z, q_mul(q_yaw(yaw), q_pitch(pitch)), wait=wait)

    def set_pose_q(self, name, x, y, z, quat, wait=True):
        if not self.pose_cli.service_is_ready():
            self.pose_cli.wait_for_service(timeout_sec=0.2)
        if not self.pose_cli.service_is_ready():
            if not self.warned_service:
                self.get_logger().warn(
                    "service /world/arena_world/set_pose belum ada; "
                    "payload blok tidak dipindahkan")
                self.warned_service = True
            return False
        fut = self.pose_cli.call_async(self._pose_request_q(name, x, y, z, quat))
        if wait:
            end = time.monotonic() + 1.0
            while rclpy.ok() and not fut.done() and time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.01)
            return fut.done()
        return True

    def update_payloads(self, force=False):
        if not self.pinned and not self.attached:
            return
        if not self.pose_cli.service_is_ready():
            if not self.warned_service:
                self.get_logger().warn(
                    "service /world/arena_world/set_pose belum siap")
                self.warned_service = True
            return
        now = self.now()
        if not force and now - self.last_payload_update < 0.06:
            return
        # Hanya satu batch request in-flight supaya tidak ada pose basi yang
        # dieksekusi setelah blok dilepas/dipasang.
        self.pending_futs = [f for f in self.pending_futs if not f.done()]
        if self.pending_futs:
            return
        self.last_payload_update = now
        for name, (x, y, z, quat) in list(self.pinned.items()):
            fut = self.pose_cli.call_async(self._pose_request_q(name, x, y, z, quat))
            self.pending_futs.append(fut)
        if self.attached:
            try:
                px, py, pz, yaw = self.pose3()
            except Exception:
                return
            q = self.q
            lift = q.get("gripper_lift", 0.0)
            side = q.get("gripper_side_shift", 0.0)
            head = q.get("gripper_head_deploy", 0.0)
            tlift = q.get("top_clamp_lift", 0.0)
            flip = q.get("top_clamp_flip", 0.0)
            c, s = math.cos(yaw), math.sin(yaw)
            for ent in self.attached:
                kind = ent["kind"]
                xl, yl = head - 0.25, side
                if kind == "earth_bottom":
                    zl = lift + 0.175
                elif kind == "earth_top":
                    zl = lift + 0.525
                else:
                    zl = lift + 0.56 + tlift
                wx = px + c * xl - s * yl
                wy = py + s * xl + c * yl
                wz = pz + zl
                if kind == "sky":
                    quat = q_mul(q_yaw(yaw), q_pitch(flip))
                else:
                    quat = q_yaw(yaw)
                fut = self.pose_cli.call_async(
                    self._pose_request_q(ent["name"], wx, wy, wz, quat))
                self.pending_futs.append(fut)

    def publish_sanctuary(self):
        ready = self.scorer.sanctuary_fulfilled(self.team)
        if ready != self.sanctuary_ready:
            self.sanctuary_ready = ready
            self.sanctuary_pub.publish(Bool(data=ready))
            self.get_logger().info(f"sanctuary_ready -> {ready}")

    def take_handover(self, kind, count):
        client = self.take_clients[kind]
        log = self.get_logger()
        if kind not in self.tr_wait_logged:
            self.tr_wait_logged.add(kind)
            log.info(f"menunggu penyerahan {kind} dari TR manual...")
        while rclpy.ok():
            if self.check_timeout():
                return None
            if self.frozen:
                self.vel.publish(Twist())
                self.update_payloads()
                rclpy.spin_once(self, timeout_sec=0.05)
                continue
            if not client.service_is_ready():
                client.wait_for_service(timeout_sec=0.2)
            if client.service_is_ready():
                fut = client.call_async(Trigger.Request())
                end = time.monotonic() + 0.6
                while rclpy.ok() and not fut.done() and time.monotonic() < end:
                    self.update_payloads()
                    rclpy.spin_once(self, timeout_sec=0.02)
                if fut.done():
                    res = fut.result()
                    if res is not None and res.success:
                        try:
                            data = json.loads(res.message)
                            ids = data.get("ids", [])
                        except Exception:
                            ids = []
                        if len(ids) >= count:
                            return ids[:count]
            self.vel.publish(Twist())
            self.update_payloads()
            rclpy.spin_once(self, timeout_sec=0.05)
        return None

    def stage_earth(self, idx):
        if self.wait_for_tr:
            ids = self.take_handover("earth", 2)
            if ids is None:
                return False
            self.flush_pose_requests()
            self.staged_main = ids
            self.scorer.record_transfer(ids[0], self.team, kind="earth")
            self.scorer.record_transfer(ids[1], self.team, kind="earth")
            return True
        self.flush_pose_requests()
        pair = [self.earth_names[idx], self.earth_names[idx + 1]]
        x, y = self.sgn * 3.50, -1.59
        ok = self.set_pose(pair[0], x, y, 0.60 + 0.175, 0.0)
        ok = self.set_pose(pair[1], x, y, 0.60 + 0.525, 0.0) and ok
        self.staged_main = pair
        self.scorer.record_transfer(pair[0], self.team, kind="earth")
        self.scorer.record_transfer(pair[1], self.team, kind="earth")
        return ok

    def stage_sky(self, idx):
        if self.wait_for_tr:
            ids = self.take_handover("sky", 1)
            if ids is None:
                return False
            self.flush_pose_requests()
            self.staged_top = ids[0]
            self.scorer.record_transfer(ids[0], self.team, kind="sky")
            return True
        self.flush_pose_requests()
        name = self.sky_names[idx]
        x, y = self.sgn * 3.50, -1.59
        yaw = math.pi / 2.0
        quat = q_mul(q_yaw(yaw), q_pitch(self.sky_flip))
        ok = self.set_pose_q(name, x, y, 1.405, quat)
        self.pinned[name] = (x, y, 1.405, quat)
        self.staged_top = name
        self.scorer.record_transfer(name, self.team, kind="sky")
        return ok

    def stage_mustika(self):
        if self.wait_for_tr:
            ids = self.take_handover("mustika", 1)
            if ids is None:
                return False
            self.flush_pose_requests()
            self.staged_top = ids[0]
            return True
        self.flush_pose_requests()
        name = "mustika"
        x, y = self.sgn * 3.50, -1.59
        quat = q_yaw(0.0)
        ok = self.set_pose_q(name, x, y, 1.405, quat)
        self.pinned[name] = (x, y, 1.405, quat)
        self.staged_top = name
        return ok

    def attach_payload(self, mode):
        self.flush_pose_requests()
        if mode == "main":
            for i, name in enumerate(self.staged_main):
                self.pinned.pop(name, None)
                self.attached.append(
                    {"name": name, "kind": "earth_bottom" if i == 0 else "earth_top"})
            self.staged_main = []
        elif mode == "top":
            name = self.staged_top
            if name is not None:
                self.pinned.pop(name, None)
                kind = "mustika" if name == "mustika" else "sky"
                self.attached.append({"name": name, "kind": kind})
                self.staged_top = None
        self.update_payloads(force=True)
        self.flush_pose_requests()
        return True

    def _drop_attached(self, mode):
        self.flush_pose_requests()
        drop, keep = [], []
        for ent in self.attached:
            if mode == "earth" and ent["kind"].startswith("earth"):
                drop.append(ent)
            elif mode == "top" and ent["kind"] in ("sky", "mustika"):
                drop.append(ent)
            else:
                keep.append(ent)
        self.attached = keep
        return drop

    def place_earth(self, x, y):
        drop = self._drop_attached("earth")
        if len(drop) < 2:
            self.get_logger().warn("place_earth: payload Earth tidak lengkap")
            return False
        ok = self.set_pose(drop[0]["name"], x, y, 0.60 + 0.175, 0.0)
        ok = self.set_pose(drop[1]["name"], x, y, 0.60 + 0.525, 0.0) and ok
        idx = min(self.place_earth_count, 1)
        spot, shared = [("L1-SHARED", True), ("L1-CORNER", False)][idx]
        self.scorer.place_earth(drop[0]["name"], self.team, spot, 1, 1, shared=shared)
        self.scorer.place_earth(drop[1]["name"], self.team, spot, 1, 2, shared=shared)
        self.place_earth_count += 1
        return ok

    def place_sky(self, x, y):
        drop = self._drop_attached("top")
        if not drop:
            self.get_logger().warn("place_sky: payload Sky tidak ada")
            return False
        name = drop[0]["name"]
        try:
            _, _, _, robot_yaw = self.pose3()
        except Exception:
            robot_yaw = 0.0
        quat = q_mul(q_yaw(robot_yaw), q_pitch(self.sky_flip))
        ok = self.set_pose_q(name, x, y, 1.399, quat)
        idx = min(self.place_sky_count, 1)
        spot, shared = [("L1-SHARED", True), ("L1-CORNER", False)][idx]
        self.scorer.place_sky(
            name, spot, 1, top_color=self.team, shared=shared, placed_by=self.team)
        self.place_sky_count += 1
        self.publish_sanctuary()
        return ok

    def place_mustika(self, x, y, z):
        drop = self._drop_attached("top")
        if not drop:
            self.get_logger().warn("place_mustika: payload Mustika tidak ada")
            return False
        ok = self.set_pose(drop[0]["name"], x, y, z, 0.0)
        enshrined = self.scorer.enshrine_mustika(self.team)
        self.get_logger().info(
            f"Mustika enshrined={enshrined}, sanctuary={self.scorer.sanctuary_fulfilled(self.team)}")
        return ok

    def publish_score(self):
        detail = self.scorer.score(self.team)
        payload = json.dumps(detail, default=str, sort_keys=True)
        self.score_pub.publish(String(data=payload))
        self.get_logger().info(f"[score] {self.team}: total={detail['total']} {payload}")
        return True

    # -------------------------------------------------------------- actions
    def publish(self, pub, v):
        for _ in range(3):
            if not self.wait_while_frozen():
                return False
            if self.check_timeout():
                return False
            pub.publish(Float64(data=float(v)))
            if not self.pause(0.05):
                return False
        return True

    def run_ctrl(self, fn, timeout, name):
        elapsed = 0.0
        last = self.now()
        while rclpy.ok():
            if self.check_timeout():
                self.vel.publish(Twist())
                return False
            if self.frozen:
                self.vel.publish(Twist())
                self.update_payloads()
                rclpy.spin_once(self, timeout_sec=0.05)
                last = self.now()
                continue
            try:
                x, y, yaw = self.pose()
            except Exception:
                self.update_payloads()
                rclpy.spin_once(self, timeout_sec=0.05)
                cur = self.now()
                dt = cur - last
                last = cur
                if dt > 0:
                    elapsed += min(dt, 0.5)
                if elapsed >= timeout:
                    self.vel.publish(Twist())
                    self.get_logger().warn(f"{name}: TF belum siap, waktu habis")
                    return False
                continue
            c = fn(x, y, yaw)
            cmd = Twist()
            if c is None:
                self.vel.publish(cmd)
                return True
            cmd.linear.x, cmd.linear.y, cmd.angular.z = c
            self.vel.publish(cmd)
            self.update_payloads()
            rclpy.spin_once(self, timeout_sec=0.05)
            cur = self.now()
            dt = cur - last
            last = cur
            if dt > 0:
                elapsed += min(dt, 0.5)
            if elapsed >= timeout:
                self.vel.publish(Twist())
                self.get_logger().warn(f"{name}: waktu habis, coba lagi")
                return False
        self.vel.publish(Twist())
        return False

    def move(self, x, y, yaw_deg, speed):
        try:
            px, py, _ = self.pose()
            d = math.hypot(x - px, y - py)
            dyaw = abs(wrap(math.radians(yaw_deg) - self.pose()[2]))
        except Exception:
            d = 3.0
            dyaw = 1.5
        timeout = 2.5 * d / max(speed, 0.05) + 2.0 * dyaw / 1.2 + 10.0
        return self.run_ctrl(
            lambda a, b, c: move_cmd(a, b, c, x, y, yaw_deg, speed),
            timeout, "move")

    def drive(self, x0, y0, line_deg, dist, speed, face_deg):
        return self.run_ctrl(
            lambda a, b, c: drive_cmd(a, b, c, x0, y0, line_deg, dist, speed, face_deg),
            3.0 * dist / max(speed, 0.05) + 8.0, "drive")

    def _cancel_goal(self, handle):
        try:
            fut = handle.cancel_goal_async()
        except Exception:
            return
        spin_end = self.now() + 1.0
        while rclpy.ok() and not fut.done() and self.now() < spin_end:
            self.update_payloads()
            rclpy.spin_once(self, timeout_sec=0.02)

    def _go_once(self, x, y, yaw_deg):
        if not self.nav.wait_for_server(timeout_sec=0.5):
            return False
        yaw = math.radians(yaw_deg)
        goal = NavigateToPose.Goal()
        p = goal.pose
        p.header.frame_id = "map"
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        send_fut = self.nav.send_goal_async(goal)
        while rclpy.ok() and not send_fut.done():
            if self.check_timeout():
                return False
            self.update_payloads()
            rclpy.spin_once(self, timeout_sec=0.05)
        if not send_fut.done():
            return False
        handle = send_fut.result()
        if handle is None or not handle.accepted:
            return False
        if self.frozen:
            self._cancel_goal(handle)
            return None
        result_fut = handle.get_result_async()
        while rclpy.ok() and not result_fut.done():
            if self.check_timeout():
                self._cancel_goal(handle)
                return False
            if self.frozen:
                self._cancel_goal(handle)
                return None
            self.update_payloads()
            rclpy.spin_once(self, timeout_sec=0.05)
        if not result_fut.done():
            return False
        result = result_fut.result()
        if result is None:
            return False
        return result.status == 4

    def go(self, x, y, yaw_deg):
        attempts = 0
        while rclpy.ok() and attempts < self.nav_goal_attempts:
            if self.check_timeout():
                return False
            if not self.wait_while_frozen():
                return False
            result = self._go_once(x, y, yaw_deg)
            if result is None:
                self.get_logger().info("goal Nav2 dibatalkan karena FREEZE")
                continue
            if result:
                return True
            attempts += 1
            if attempts < self.nav_goal_attempts:
                self.get_logger().warn("goal Nav2 gagal, coba lagi")
                if not self.pause(1.0):
                    return False
        return False

    # ------------------------------------------------------------------ BT
    def build_tree(self):
        def step_action(index, s):
            name = f"[{index}/{len(self.steps)}] {s[0]}"
            kind = s[0]
            if kind == "status":
                return Action(lambda ctx, text=s[1]: (self.status(text), True)[1], name)
            if kind == "arm":
                key, val = s[1], s[2]
                return Action(lambda ctx, key=key, val=val: self.publish(self.arm[key], val),
                              f"{name}:{key}")
            if kind == "lift":
                val = s[1]
                return Action(lambda ctx, val=val: self.publish(self.lift, val), name)
            if kind == "wait":
                sec = s[1]
                return Action(lambda ctx, sec=sec: self.pause(sec), name)
            if kind == "stage_earth":
                return Action(lambda ctx, idx=s[1]: self.stage_earth(idx), name)
            if kind == "stage_sky":
                return Action(lambda ctx, idx=s[1]: self.stage_sky(idx), name)
            if kind == "stage_mustika":
                return Action(lambda ctx: self.stage_mustika(), name)
            if kind == "attach":
                return Action(lambda ctx, mode=s[1]: self.attach_payload(mode), name)
            if kind == "place_earth":
                return Action(lambda ctx, x=s[1], y=s[2]: self.place_earth(x, y), name)
            if kind == "place_sky":
                return Action(lambda ctx, x=s[1], y=s[2]: self.place_sky(x, y), name)
            if kind == "place_mustika":
                return Action(lambda ctx, x=s[1], y=s[2], z=s[3]: self.place_mustika(x, y, z), name)
            if kind == "score":
                return Action(lambda ctx: self.publish_score(), name)
            if kind == "move":
                def retry_cb(ctx, tries, index=index, s=s):
                    self.get_logger().warn(f"ulang langkah {index}: {s} ({tries})")
                    return self.pause(0.5)
                leaf = Action(lambda ctx, s=s: self.move(*s[1:]), name)
                return Retry(leaf, attempts=self.step_attempts, on_retry=retry_cb,
                             name=f"retry:{name}")
            if kind == "drive":
                def retry_cb(ctx, tries, index=index, s=s):
                    self.get_logger().warn(f"ulang langkah {index}: {s} ({tries})")
                    return self.pause(0.5)
                leaf = Action(lambda ctx, s=s: self.drive(*s[1:]), name)
                return Retry(leaf, attempts=self.step_attempts, on_retry=retry_cb,
                             name=f"retry:{name}")
            if kind == "go":
                return Action(lambda ctx, s=s: self.go(*s[1:]), name)
            self.get_logger().warn(f"langkah tidak dikenal: {s}")
            return Action(lambda ctx: True, name)

        steps = [step_action(i, s) for i, s in enumerate(self.steps, 1)]
        mission_seq = Sequence(steps, name="mission")

        def recover(ctx):
            if not self.timed_out:
                self.stop_motion()
                self.get_logger().error("langkah gagal: RECOVERY -> ABORTED")
                if self.fsm.state in (State.RUNNING, State.PAUSED):
                    self.fsm.transition(State.RECOVERY)
                if self.fsm.state is State.RECOVERY:
                    self.fsm.transition(State.ABORTED)
            return True

        return Fallback([mission_seq, Action(recover, "recovery")])


def main():
    rclpy.init()
    m = Mission()
    m.fsm.reset()
    if any(s[0] == "go" for s in m.steps):
        m.get_logger().info("menunggu Nav2...")
        while rclpy.ok() and not m.nav.wait_for_server(timeout_sec=0.5):
            rclpy.spin_once(m, timeout_sec=0.05)
    while rclpy.ok():
        try:
            m.pose()
            break
        except Exception:
            rclpy.spin_once(m, timeout_sec=0.1)
    if m.require_start:
        m.get_logger().info(f"menunggu start switch di {m.start_topic}...")
        while rclpy.ok() and not m.start_requested:
            rclpy.spin_once(m, timeout_sec=0.1)
    if not rclpy.ok():
        return
    m.fsm.transition(State.RUNNING)
    m.sanctuary_pub.publish(Bool(data=False))
    m.t0 = m.now()
    if m.frozen:
        m.fsm.transition(State.PAUSED)
    if not m.check_timeout():
        m.pause(1.0)
    if not m.timed_out:
        status = run_tree(m.build_tree(), ctx=m)
        m.get_logger().info(f"behavior tree selesai: {status}")
    if m.fsm.state in (State.RUNNING, State.PAUSED, State.RECOVERY):
        m.fsm.finish()
    m.stop_motion()
    m.get_logger().info(f"misi selesai (state={m.fsm.state.value}, timeout={m.timed_out})")
    m.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
