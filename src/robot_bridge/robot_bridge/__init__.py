import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

try:
    import serial
except ImportError:
    serial = None


class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('serial_bridge_node')
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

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

    def cmd_vel_callback(self, msg: Twist):
        vx = msg.linear.x
        vy = msg.linear.y
        omega = msg.angular.z

        packet = f'CMD,{vx:.2f},{vy:.2f},{omega:.2f}\n'

        if self.ser and self.ser.is_open:
            self.ser.write(packet.encode('utf-8'))

        self.get_logger().info(f'Kirim ke MCU -> {packet.strip()}')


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