#!/usr/bin/env python3
"""Misi otomatis BR (mecanum) dengan FSM + Behavior Tree.

Koordinat arena (m), yaw derajat (0 = hadap +x, 90 = hadap +y). Gripper ada di
BELAKANG badan. Langkah sisi BIRU dicerminkan otomatis dari sisi MERAH:

  ("arm", kunci, nilai)                     perintah sendi -> /br/<kunci>
  ("lift", m)                               angkat badan -> /br/body_lift
  ("move", x, y, yaw, v)                    ke pose (kontrol langsung)
  ("drive", x0, y0, arah, jarak, v, hadap)  lurus di garis
  ("go", x, y, yaw)                         Nav2 NavigateToPose
  ("wait", detik)

Topik kontrol misi (default):
  /br/freeze  std_msgs/Bool  true = Freeze (pause semua aktuator), false = Resume
  /br/start   std_msgs/Bool  true = start switch ditekan (dipakai bila
                             parameter require_start=true; simulasi default false)
  /mission/state std_msgs/String  state FSM terbaru

Batas waktu pertandingan (180 detik, Rulebook 4.2.2) dihitung dengan jam
simulasi/robot; saat habis robot berhenti dan FSM masuk DONE.
"""
import math
import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, String
from tf2_ros import Buffer, TransformListener

from robot_bridge.mission_bt import (
    Action, Fallback, Retry, Sequence, run_tree,
)
from robot_bridge.mission_fsm import MissionFSM, State

ARM = ["front_deploy", "front_legs", "rear_leg_right", "rear_leg_left", "gripper_lift", "gripper_side_shift",
       "gripper_head_deploy", "main_clamp", "top_clamp_lift", "top_clamp", "top_clamp_flip"]
LEGS_SIAGA = [("arm", "front_legs", 0.33), ("arm", "rear_leg_right", 0.04), ("arm", "rear_leg_left", 0.04)]

MISSION = [
    # 1/14 Start: deploy kaki depan, posisi siaga
    ("arm", "front_deploy", 0.12), *LEGS_SIAGA, ("arm", "gripper_head_deploy", -0.23), ("arm", "top_clamp_lift", 0.24),
    ("arm", "main_clamp", 0.20), ("arm", "top_clamp", 0.15), ("wait", 2.0),
    # 2/14 Maju ke utara 8,45 m di lajur dalam
    ("drive", -4.35, -5.15, 90, 8.45, 0.5, 90),
    # 3/14 Geser ke tengah lebar ramp (sisa 180 mm tiap sisi)
    ("move", -3.50, 3.30, 90, 0.3),
    # 4/14 Naik ramp dengan mundur, berhenti di Transfer Area
    ("drive", -3.50, 3.30, -90, 4.45, 0.4, 90),
    # 5/14 Masuk L1 lewat bukaan barrier (geser ke timur)
    ("move", -2.20, -1.15, 90, 0.3),
    # 6/14 Putar menghadap L2
    ("move", -2.20, -1.15, 0, 0.3),
    # 7/14 Menuju titik naik: tengah sisi L2, jauh dari Building Spot dan Center Divider
    ("move", -2.20, 0.00, 0, 0.3),
    # 8/14 Sejajar dengan dinding: bumper 10 mm dari dinding L2
    ("move", -1.78, 0.00, 0, 0.1),
    # 9/14 Kaki menapak: kaki depan di lantai L2, kaki belakang di lantai L1
    ("arm", "front_legs", 0.30), ("arm", "rear_leg_right", 0.0), ("arm", "rear_leg_left", 0.0), ("wait", 1.5),
    # 10/14 Angkat badan 320 mm
    ("arm", "front_legs", -0.02), ("arm", "rear_leg_right", -0.32), ("arm", "rear_leg_left", -0.32), ("lift", 0.32), ("wait", 3.0),
    # 11/14 Maju di atas kaki 520 mm
    ("move", -1.26, 0.00, 0, 0.2),
    # 12/14 Turunkan ke L2 20 mm
    ("arm", "front_legs", 0.0), ("arm", "rear_leg_right", -0.30), ("arm", "rear_leg_left", -0.30), ("lift", 0.30), ("wait", 2.0),
    # 13/14 Tarik kaki
    *LEGS_SIAGA, ("lift", 0.0), ("wait", 2.0),
    # 14/14 Masuk ke L2: siap ke Building Spot atau Central Pillar
]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def mirror(s):
    m = lambda d: (180.0 - d + 180.0) % 360.0 - 180.0
    if s[0] in ("go", "move"):
        return (s[0], -s[1], s[2], m(s[3])) + tuple(s[4:])
    if s[0] == "drive":
        return ("drive", -s[1], s[2], m(s[3]), s[4], s[5], m(s[6]))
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
    return vx, vy, max(-1.0, min(1.0, 2.0 * wrap(f - yaw)))


def move_cmd(x, y, yaw, tx, ty, tyaw_deg, speed, tol=0.02):
    """(vx, vy, wz) badan menuju pose, atau None jika sudah sampai."""
    ex, ey, d = tx - x, ty - y, math.hypot(tx - x, ty - y)
    eyaw = wrap(math.radians(tyaw_deg) - yaw)
    if d < tol and abs(eyaw) < math.radians(3):
        return None
    v = 0.0 if d < 1e-6 else min(speed, max(0.04, 1.5 * d)) if d >= tol else 0.0
    vx, vy = body(v * ex / d if d > 1e-6 else 0.0, v * ey / d if d > 1e-6 else 0.0, yaw)
    return vx, vy, max(-1.0, min(1.0, 2.0 * eyaw))


class Mission(Node):
    def __init__(self):
        super().__init__("br_mission")
        side = self.declare_parameter("side", "red").value
        self.freeze_topic = self.declare_parameter("freeze_topic", "/br/freeze").value
        self.start_topic = self.declare_parameter("start_topic", "/br/start").value
        self.require_start = self.declare_parameter("require_start", False).value
        self.match_time_limit = float(self.declare_parameter("match_time_limit", 180.0).value)
        self.nav_goal_attempts = int(self.declare_parameter("nav_goal_attempts", 3).value)
        self.step_attempts = int(self.declare_parameter("step_attempts", 2).value)
        self.arm = {k: self.create_publisher(Float64, f"/br/{k}", 10) for k in ARM}
        self.lift = self.create_publisher(Float64, "/br/body_lift", 10)
        self.vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf = Buffer()
        self.tl = TransformListener(self.tf, self)
        self.steps = MISSION if side == "red" else [mirror(s) for s in MISSION]
        self.state_pub = self.create_publisher(String, "/mission/state", 10)
        self.fsm = MissionFSM(on_state=self.on_state)
        self.frozen = False
        self.start_requested = False
        self.t0 = None
        self.timed_out = False
        self.create_subscription(Bool, self.freeze_topic, self.on_freeze, 10)
        self.create_subscription(Bool, self.start_topic, self.on_start, 10)

    # ------------------------------------------------------------ callbacks
    def on_state(self, state):
        self.state_pub.publish(String(data=state))
        self.get_logger().info(f"state -> {state}")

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
                rclpy.spin_once(self, timeout_sec=0.05)
                last = self.now()
                continue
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
            rclpy.spin_once(self, timeout_sec=0.05)
        return rclpy.ok() and not self.timed_out

    def pose(self):
        t = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time()).transform
        q = t.rotation
        return t.translation.x, t.translation.y, math.atan2(
            2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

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
                rclpy.spin_once(self, timeout_sec=0.05)
                last = self.now()
                continue
            try:
                x, y, yaw = self.pose()
            except Exception:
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
        except Exception:
            d = 3.0
        return self.run_ctrl(
            lambda a, b, c: move_cmd(a, b, c, x, y, yaw_deg, speed),
            2.5 * d / speed + 12.0, "move")

    def drive(self, x0, y0, line_deg, dist, speed, face_deg):
        return self.run_ctrl(
            lambda a, b, c: drive_cmd(a, b, c, x0, y0, line_deg, dist, speed, face_deg),
            3.0 * dist / speed + 8.0, "drive")

    def _cancel_goal(self, handle):
        try:
            fut = handle.cancel_goal_async()
        except Exception:
            return
        # Beri waktu singkat agar server memproses pembatalan.
        spin_end = self.now() + 1.0
        while rclpy.ok() and not fut.done() and self.now() < spin_end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def _go_once(self, x, y, yaw_deg):
        """Satu percobaan NavigateToPose.

        Return True=sukses, False=gagal/timeout, None=goal dibatalkan karena
        FREEZE (agar pemanggil menunggu Resume tanpa menghitung percobaan).
        """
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
            rclpy.spin_once(self, timeout_sec=0.05)
        if not result_fut.done():
            return False
        result = result_fut.result()
        if result is None:
            return False
        return result.status == 4  # action_msgs/GoalStatus STATUS_SUCCEEDED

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
    m.t0 = m.now()
    if m.frozen:
        m.fsm.transition(State.PAUSED)
    if not m.check_timeout():
        m.pause(3.0)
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
