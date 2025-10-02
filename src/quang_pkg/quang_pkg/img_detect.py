#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import cv2
from std_msgs.msg import Int16MultiArray
from threading import Thread
from picamera2 import Picamera2

class VideoStream:
    def __init__(self):
        self.picam2 = Picamera2()
        self.picam2.configure(
            self.picam2.create_preview_configuration(
                main={"format": "BGR888", "size": (640, 480)}  # format hợp với OpenCV
            )
        )
        self.picam2.start()
        self.frame = self.picam2.capture_array()
        self.stopped = False
        Thread(target=self.update, args=(), daemon=True).start()

    def update(self):
        while not self.stopped:
            self.frame = self.picam2.capture_array()

    def read(self):
        return True, self.frame

    def stop(self):
        self.stopped = True
        self.picam2.stop()


class LandingPadNode(Node):
    def __init__(self):
        super().__init__('landing_pad_detector')

        # Publisher chỉ gửi thông tin (không gửi ảnh)
        self.lpinfo_publisher = self.create_publisher(Int16MultiArray, '/lp_info', 10)
        self.msg = Int16MultiArray()

        self.stream = VideoStream()

        self.timer = self.create_timer(1/30.0, self.timer_callback)  # ~30 FPS
        self.get_logger().info('Landing pad detector node initialized')

    def timer_callback(self):
        ret, frame = self.stream.read()
        if not ret:
            self.get_logger().warn("Không đọc được frame")
            return

        h, w, _ = frame.shape
        center = self.detect(frame)

        if center is not None:
            cx, cy = center
            x = int(h/2 - cy)   # offset theo trục dọc
            y = int(cx - w/2)   # offset theo trục ngang

            cv2.circle(frame, (cx, cy), 5, (0, 255, 0), -1)
            cv2.putText(frame, f"{x}, {y}", (cx, cy),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 0), 2)

            self.msg.data = [1, x, y]  # 1 = tìm thấy pad
            self.lpinfo_publisher.publish(self.msg)
            self.get_logger().info(f"Landing pad coordinate: ({x}, {y})")
        else:
            self.msg.data = [0, 0, 0]  # 0 = không tìm thấy
            self.lpinfo_publisher.publish(self.msg)
            self.get_logger().info(f"Landing pad not found")

        # Nếu muốn debug trên màn hình
        # cv2.imshow("Landing Pad Detection", frame)
        # cv2.waitKey(1)

    def detect(self, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        lower_orange = (5, 100, 100)
        upper_orange = (20, 255, 255)
        mask = cv2.inRange(hsv, lower_orange, upper_orange)

        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_DILATE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None

        largest = max(contours, key=cv2.contourArea)
        if cv2.contourArea(largest) < 300:
            return None

        M = cv2.moments(largest)
        if M["m00"] != 0:
            cx = int(M["m10"] / M["m00"])
            cy = int(M["m01"] / M["m00"])
            return (cx, cy)
        return None

    def destroy_node(self):
        self.stream.stop()
        # cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LandingPadNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
