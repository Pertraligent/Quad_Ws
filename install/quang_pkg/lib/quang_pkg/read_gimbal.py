#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import time
from shape_info.msg import GimbalAttitude 
import numpy as np
import serial
import struct


class GimbalPublisher(Node):
    def __init__(self):
        super().__init__('gimbal_publisher')
        self.gimbal_publisher = self.create_publisher(GimbalAttitude, 'gimbal_attitude', 10)
        PORT = '/dev/ttyACM0' 
        BAUD = 115200
        self.roll_offs = -19.5
        self.pitch_offs = 0.0
        self.ser = serial.Serial(PORT, BAUD, timeout=1)     

        # Publish ở 10 Hz (10 ảnh/giây)
        timer_period = 1.0 / 50.0  # 10 Hz
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.get_logger().info('Gimbal node is initialized')

    def timer_callback(self):
        try:
            self.ser.write(b'd')
            time.sleep(0.002) #delay 2ms
            data = self.ser.read(67)  # Đọc 12 byte dữ liệu
            if len(data) != 67:
                self.get_logger().info(f"Chưa đủ gói, nhận được {len(data)} byte")
                
            
            elif data[-1] != ord('o'):
                self.get_logger().info("Sai ký tự kết thúc")
                
            else:
                pitch, roll, yaw = self.decode_packet(data)
                gimbal_att = GimbalAttitude()
                gimbal_att.roll = round(roll - self.roll_offs, 2)
                gimbal_att.pitch = round(pitch - self.pitch_offs, 2)
                gimbal_att.yaw = round(yaw, 2) 
                self.gimbal_publisher.publish(gimbal_att)
                self.get_logger().info(f"gimbal data:  roll={gimbal_att.roll}, pitch={gimbal_att.pitch }, yaw={yaw}")
            
        except Exception as e:
            self.get_logger().error(f"Lỗi đọc dữ liệu từ gimbal: {e}")



    def decode_packet(self, data: bytes):
        # Giải mã 32 giá trị 16-bit: 64 byte đầu
        values = struct.unpack('<32h', data[:64])  # little-endian, 32 signed short

        # Các vị trí Roll, Pitch, Yaw (theo thứ tự bạn cung cấp)
        pitch = values[16] / 100.0
        roll  = values[17] / 100.0
        yaw   = values[18] / 100.0

        return pitch, roll, yaw

    def destroy_node(self):
        
        # self.stream.stop()
        super().destroy_node()
            

def main(args=None):
    rclpy.init(args=args)
    node = GimbalPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

#  libcamera-vid -n -t 0 --width 1640 --height 1232 --framerate 30 --codec mjpeg -o udp://127.0.0.1:5000
