import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy

try:
    import serial
except ImportError:
    serial = None


class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('serial_bridge_node')

        # 1. Subscriber perintah gerak dari teleop_twist_joy
        self.cmd_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # 2. Subscriber input tombol mentah dari joy_node
        self.joy_sub = self.create_subscription(
            Joy,
            '/joy',
            self.joy_callback,
            10
        )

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
        port = '/dev/ttyUSB0'
        baud = 115200

        if serial is not None:
            try:
                self.ser = serial.Serial(port, baud, timeout=0.05)
                self.get_logger().info(f'Terhubung ke Serial {port} @ {baud}')
            except Exception:
                self.get_logger().warn(f'{port} tidak terdeteksi, berjalan dalam mode simulasi log.')
        else:
            self.get_logger().warn('pyserial belum terpasang, berjalan dalam mode simulasi log.')

    def send_packet(self, packet: str):
        if self.ser and self.ser.is_open:
            self.ser.write(packet.encode('utf-8'))
        self.get_logger().info(f'Kirim ke MCU -> {packet.strip()}')

    def cmd_vel_callback(self, msg: Twist):
        vx = msg.linear.x
        vy = msg.linear.y
        omega = msg.angular.z

        packet = f'CMD,{vx:.2f},{vy:.2f},{omega:.2f}\n'
        self.send_packet(packet)

    def joy_callback(self, msg: Joy):
        if len(self.prev_buttons) != len(msg.buttons):
            self.prev_buttons = [0] * len(msg.buttons)

        for idx, btn_name in self.button_map.items():
            if idx < len(msg.buttons):
                current_state = msg.buttons[idx]
                prev_state = self.prev_buttons[idx]

                # Kirim hanya saat tombol baru ditekan (transisi 0 ke 1)
                if current_state == 1 and prev_state == 0:
                    packet = f'ACT,{btn_name}\n'
                    self.send_packet(packet)

        self.prev_buttons = list(msg.buttons)


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser and node.ser.is_open:
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
