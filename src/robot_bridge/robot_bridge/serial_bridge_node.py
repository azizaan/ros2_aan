import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
import time

try:
    import serial
except ImportError:
    serial = None


class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('serial_bridge_node')

        # Parameter protokol/port (bisa dioverride lewat launch/--ros-args)
        self.port = str(self.declare_parameter('port', '/dev/ttyUSB0').value)
        self.baud = int(self.declare_parameter('baud', 115200).value)
        self.serial_timeout = float(
            self.declare_parameter('serial_timeout', 0.05).value)
        self.reconnect_period = float(
            self.declare_parameter('reconnect_period', 1.0).value)
        self.cmd_timeout = float(
            self.declare_parameter('cmd_timeout', 0.5).value)
        self.enable_joy = bool(
            self.declare_parameter('enable_joy', True).value)
        self.cmd_topic = str(self.declare_parameter('cmd_topic', '/cmd_vel').value)
        self.joy_topic = str(self.declare_parameter('joy_topic', '/joy').value)

        # 1. Subscriber perintah gerak dan tombol gamepad
        self.cmd_sub = self.create_subscription(
            Twist, self.cmd_topic, self.cmd_vel_callback, 10)
        self.joy_sub = self.create_subscription(
            Joy, self.joy_topic, self.joy_callback, 10)

        # Mapping indeks tombol Fantech WGPS
        self.button_map = {
            0: 'A',
            1: 'B',
            3: 'X',
            4: 'Y',
            6: 'LB',
            7: 'RB',
            8: 'LT',
            9: 'RT',
            10: 'SELECT',
            11: 'START',
        }
        self.prev_buttons = []

        self.ser = None
        self.last_connect_attempt = -1e9
        self.last_cmd_time = None
        self.last_warn = 0.0
        self._connect()
        # Watchdog: kirim STOP jika tidak ada /cmd_vel (robot aman saat teleop putus)
        self.create_timer(0.1, self.watchdog)

    def _connect(self):
        self.last_connect_attempt = time.monotonic()
        if serial is None:
            self.get_logger().warn(
                'pyserial belum terpasang, berjalan dalam mode simulasi log.')
            return False
        try:
            self.ser = serial.Serial(
                self.port, self.baud, timeout=self.serial_timeout)
            self.get_logger().info(
                f'Terhubung ke Serial {self.port} @ {self.baud}')
            return True
        except Exception as exc:
            self.ser = None
            now = time.monotonic()
            if now - self.last_warn > 5.0:
                self.get_logger().warn(
                    f'Gagal membuka {self.port}: {exc}; '
                    'berjalan dalam mode simulasi log.')
                self.last_warn = now
            return False

    def _ensure_serial(self):
        if self.ser is not None and self.ser.is_open:
            return True
        if time.monotonic() - self.last_connect_attempt >= self.reconnect_period:
            self._connect()
        return self.ser is not None and self.ser.is_open

    def send_packet(self, packet: str):
        if self._ensure_serial():
            try:
                self.ser.write(packet.encode('utf-8'))
            except Exception as exc:
                self.get_logger().warn(f'Gagal menulis serial: {exc}')
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
        self.get_logger().info(f'Kirim ke MCU -> {packet.strip()}')

    def cmd_vel_callback(self, msg: Twist):
        vx = msg.linear.x
        vy = msg.linear.y
        omega = msg.angular.z
        packet = f'CMD,{vx:.2f},{vy:.2f},{omega:.2f}\n'
        self.last_cmd_time = time.monotonic()
        self.send_packet(packet)

    def joy_callback(self, msg: Joy):
        if not self.enable_joy:
            return
        if len(self.prev_buttons) != len(msg.buttons):
            self.prev_buttons = [0] * len(msg.buttons)

        for idx, btn_name in self.button_map.items():
            if idx < len(msg.buttons):
                current_state = msg.buttons[idx]
                prev_state = self.prev_buttons[idx]
                # Kirim hanya saat tombol baru ditekan (transisi 0 ke 1)
                if current_state == 1 and prev_state == 0:
                    self.send_packet(f'ACT,{btn_name}\n')

        self.prev_buttons = list(msg.buttons)

    def watchdog(self):
        if self.cmd_timeout <= 0:
            return
        if self.last_cmd_time is None:
            return
        if time.monotonic() - self.last_cmd_time > self.cmd_timeout:
            self.last_cmd_time = None
            self.send_packet('CMD,0.00,0.00,0.00\n')

    def close(self):
        if self.ser and self.ser.is_open:
            try:
                self.ser.write(b'CMD,0.00,0.00,0.00\n')
                self.ser.close()
            except Exception:
                pass
        self.ser = None


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
