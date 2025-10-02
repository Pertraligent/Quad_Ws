import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class KeyboardInputNode(Node):
    def __init__(self):
        super().__init__('keyboard_input_node')
        self.publisher_ = self.create_publisher(String, 'input_topic', 10)
        
        # Dùng timer để liên tục nhận input từ bàn phím
        self.timer = self.create_timer(0.1, self.timer_callback)

    def timer_callback(self):
        input_data = input("Nhập ký tự (ví dụ: 1 hoặc 0): ").strip()

        if len(input_data) != 1:
            self.get_logger().warn("Vui lòng chỉ nhập một ký tự.")
            return

        msg = String()
        msg.data = input_data
        self.publisher_.publish(msg)
        self.get_logger().info(f"Đã gửi ký tự: {input_data}")

def main(args=None):
    rclpy.init(args=args)
    node = KeyboardInputNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
