import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import serial
import serial.tools.list_ports


class TestSerialNode(Node):
    def __init__(self):
        super().__init__('serial_node')

        self.ser = self.find_and_open_ch340_port()

        # Tạo subscriber để nhận dữ liệu kiểu char từ topic
        self.subscription = self.create_subscription(
            String,
            'input_topic',
            self.listener_callback,
            10
        )

    def find_and_open_ch340_port(self):
        ports = list(serial.tools.list_ports.comports())
        for port in ports:
            if port.vid == 0x1A86 and port.pid == 0x7523:
                try:
                    ser = serial.Serial(port.device, 9600, timeout=1)
                    self.get_logger().info(f'Đã kết nối với CH340 tại cổng: {port.device}')
                    return ser
                except Exception as e:
                    self.get_logger().warn(f'Không thể mở cổng {port.device}: {e}')
        self.get_logger().error('Không tìm thấy thiết bị CH340!')
        return None

    def listener_callback(self, msg):
        input_char = msg.data.strip()

        if len(input_char) != 1:
            self.get_logger().warn("Dữ liệu nhận được không phải là 1 ký tự.")
            return

        try:
            input_byte = input_char.encode('utf-8')
            if self.ser and self.ser.is_open:
                self.ser.write(input_byte)
                self.get_logger().info(f"Đã gửi ký tự: '{input_char}' -> byte: {input_byte}")
            else:
                self.get_logger().warn("Cổng serial không mở.")
        except Exception as e:
            self.get_logger().error(f"Lỗi khi gửi dữ liệu serial: {e}")

    def __del__(self):
        if self.ser and self.ser.is_open:
            self.ser.close()
            self.get_logger().info("Đã đóng cổng serial.")

def main(args=None):
    rclpy.init(args=args)
    node = TestSerialNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


