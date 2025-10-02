#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import cv2
import numpy as np
import itertools
from threading import Thread
from picamera2 import Picamera2, Preview
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from shape_info.msg import ShapeInfo  
from std_msgs.msg import Int8MultiArray


def calculate_distance(pointcenter, point1):
    dx = pointcenter[0] - point1[0]
    dy = point1[1] - pointcenter[1]
    return dx, dy

class VideoStream:
    def __init__(self):
        self.picam2 = Picamera2()
        self.picam2.configure(
            self.picam2.create_preview_configuration(
                main={"format": "RGB888", "size": (1640, 1232)}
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


class CircleShapeDetector:
    def __init__(self, color_to_id, shape_id_request, shape_ori_request):
        self.shape_id_request = shape_id_request
        self.shape_ori_request = shape_ori_request
        self.color_to_id = color_to_id

    def calculate_distance(self, pointcenter, point1):
        dx = pointcenter[0] - point1[0]
        dy = point1[1] - pointcenter[1]
        return dx, dy

    def detect(self, img):
        # gramma = 2.0
        # img_gramma = np.power(255.0, 1 - gramma)*np.power(img, gramma)
        # img = np.clip(img_gramma, 0, 255).astype(np.uint8)

        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

        yellow_single_mask = cv2.inRange(hsv, (15, 0, 0), (30, 255, 255))
        high_white_mask = cv2.inRange(hsv, (0, 0, 0), (255, 5, 255))
        yellow_mask = cv2.bitwise_or(yellow_single_mask, high_white_mask)

        red_mask1 = cv2.inRange(hsv, (0, 100, 0), (15, 255, 255))
        red_mask2 = cv2.inRange(hsv, (165, 100, 0), (180, 255, 255))
        red_mask = cv2.bitwise_or(red_mask1, red_mask2)

        blue_mask = cv2.inRange(hsv, (90, 150, 160), (150, 255, 255))

        masks = [("Yellow", yellow_mask), ("Red", red_mask), ("Blue", blue_mask)]

        detected_shapes = []
        h, w, _ = img.shape
        center = (w // 2, h // 2)
        
        color_name = masks[self.shape_id_request - 1][0]
        mask = masks[self.shape_id_request - 1][1]
        if self.shape_id_request == 1:
            area_limit = 500
        elif self.shape_id_request == 2:
            area_limit = 250
        elif self.shape_id_request == 3:
            area_limit = 150
        else:
            area_limit = 300
        
        # kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        # mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour)
            perimeter = cv2.arcLength(contour, True)
            if perimeter == 0:
                continue

            if area > area_limit:
                ellipse = cv2.fitEllipse(contour)
                (major, minor) = ellipse[1]
                if 0.6 <= minor / major <= 1.7 and (minor + major) < 200:
                    cx, cy = int(ellipse[0][0]), int(ellipse[0][1])
                    dx, dy = calculate_distance(center, (cx, cy))
                    if abs(dx) < 300 or abs(dy) < 300:
                        radius = int(np.sqrt(area / np.pi))
                        shape_info = {
                            'id': self.color_to_id[color_name],
                            'x': dy,
                            'y': dx,
                            'r': radius
                        }
                        detected_shapes.append(shape_info)
                    
        if detected_shapes:
            if (self.shape_ori_request == 1):
                best_shape = min(detected_shapes, key=lambda s: s['x'])
            elif (self.shape_ori_request == 2):
                best_shape = max(detected_shapes, key=lambda s: s['x'])
            elif (self.shape_ori_request == 3):
                best_shape = max(detected_shapes, key=lambda s: s['y'])
            elif (self.shape_ori_request == 4):
                best_shape = min(detected_shapes, key=lambda s: s['y'])
            else:
                best_shape = min(detected_shapes, key=lambda s: abs(s['x']) + abs(s['y']))
            return [best_shape]
        else:
            return detected_shapes

class TriangleShapeDetector:
    def __init__(self, color_to_id, shape_id_request, shape_ori_request):
        self.shape_id_request = shape_id_request
        self.shape_ori_request = shape_ori_request
        self.color_to_id = color_to_id

    def angle_between(self, p1, p2, p3):
        v1 = p1 - p2
        v2 = p3 - p2
        unit_v1 = v1 / np.linalg.norm(v1)
        unit_v2 = v2 / np.linalg.norm(v2)
        dot = np.dot(unit_v1, unit_v2)
        angle_rad = np.arccos(np.clip(dot, -1.0, 1.0))
        angle_deg = np.degrees(angle_rad)
        return angle_deg

    def is_equilateral_triangle(self, pts, tolerance=10, max_side_length=200):
        for i in range(len(pts)):
            pt1 = pts[i][0]
            pt2 = pts[(i+1)%len(pts)][0]
            length = np.linalg.norm(pt1 - pt2)
            if length > max_side_length:
                return False
            
        angles = []
        for i in range(len(pts)):
            p1 = pts[i - 1][0]
            p2 = pts[i][0]
            p3 = pts[(i + 1) % 3][0]
            angle = self.angle_between(p1, p2, p3)
            if angle < 40:
                return False
            angles.append(angle)

        for a, b, c in itertools.combinations(angles, 3):
            if (abs(a - 60) <= tolerance and abs(b - 60) <= tolerance and abs(c - 60) <= tolerance):
                return True
        return False

    def detect(self, img):
        # gramma = 0.8
        # img_gramma = np.power(255.0, 1.0 - gramma)*np.power(img, gramma)
        # img = np.clip(img_gramma, 0, 255).astype(np.uint8)

        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        white_mask = cv2.inRange(hsv, (0, 0, 0), (180, 10, 255))
        white_mask_edge = cv2.Canny(white_mask, 40, 150)
        contours, _ = cv2.findContours(white_mask_edge, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        h,w = img.shape[:2]
        center = (w // 2, h // 2)
        detected_shapes = []

        for contour in contours:
            length = cv2.arcLength(contour, False)
            approx = cv2.approxPolyDP(contour, 0.04 * length, False)
            
            area = cv2.contourArea(contour)
            
            if len(approx) >= 3 and length > 100:
                if self.is_equilateral_triangle(approx):
                    M = cv2.moments(contour)
                    if M["m00"] != 0:
                        cx = int(M["m10"] / M["m00"])
                        cy = int(M["m01"] / M["m00"])
                        dx, dy = calculate_distance(center, (cx, cy))

                        shape_info = {
                            'id': 4,
                            'x': dy,
                            'y': dx,
                            'r': 0
                        }
                        detected_shapes.append(shape_info)

        if detected_shapes:
            best_shape = min(detected_shapes, key=lambda s: abs(s['x']) + abs(s['y']))
            return [best_shape]
        else:
            return detected_shapes

# class TriangleShapeDetector:
#     def __init__(self, color_to_id, shape_id_request, shape_ori_request):
#         self.shape_id_request = shape_id_request
#         self.shape_ori_request = shape_ori_request
#         self.color_to_id = color_to_id

#     def detect(self, img):
#         hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
#         black_mask = cv2.inRange(hsv, (0, 0, 0), (180, 255, 80))

#         kernel1 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
#         eroded = cv2.erode(black_mask, kernel1, iterations=1)
#         kernel2 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (20, 20))
#         dilated = cv2.dilate(eroded, kernel2, iterations=1)

#         mask_edge = cv2.Canny(dilated, 40, 150)
#         contours, _ = cv2.findContours(mask_edge, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

#         h,w = img.shape[:2]
#         center = (w // 2, h // 2)
#         detected_shapes = []

#         for contour in contours:
#             approx = cv2.approxPolyDP(contour, 0.01 * cv2.arcLength(contour, True), True)
            
#             if cv2.arcLength(approx, True) > 200 and len(approx) >= 3:
#                 pts = contour[:, 0, :]
#                 mean_point = np.mean(pts, axis=0)
#                 cx, cy = mean_point.astype(int)
#                 dx, dy = calculate_distance(center, (cx, cy))

#                 if (dx**2 + dy**2)**(1/2) < 300:
#                     shape_info = {
#                         'id': int(4),
#                         'x': int(dy),
#                         'y': int(dx),
#                         'r': int(0)
#                     }
#                     detected_shapes.append(shape_info)

#         if detected_shapes:
#             best_shape = min(detected_shapes, key=lambda s: (s['x'])**2 + (s['y'])**2)
#             return [best_shape]
#         else:
#             return detected_shapes

class CameraPublisher(Node):
    def __init__(self):
        super().__init__('camera_publisher')

        # Không dùng OpenCL vì runtime không hỗ trợ
        cv2.setUseOptimized(False) 

        # Start camera stream
        self.stream = VideoStream()

        # ROS2 publisher
        # self.bridge = CvBridge()
        # self.image_publisher = self.create_publisher(Image, 'processed_image', 10)
        self.shape_info_publisher = self.create_publisher(ShapeInfo, 'shape_info', 10)
        self.subscription_shape_id = self.create_subscription(Int8MultiArray, '/request_shape_id', self.shapeid_callback, 10)
        # Color to ID
        self.shape_id_request = 0
        self.shape_ori_request = 0
        self.color_to_id = {"Yellow": 1, "Red": 2, "Blue": 3}
        self.circle_detector = CircleShapeDetector(self.color_to_id, self.shape_id_request, self.shape_ori_request)
        self.triangle_detector = TriangleShapeDetector(self.color_to_id, self.shape_id_request, self.shape_ori_request)

        
        # Timer
        timer_period = 1.0 / 25.0
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.get_logger().info('Shape node is initialized')

    def shapeid_callback(self, msg):
        self.circle_detector.shape_id_request = msg.data[0]
        self.circle_detector.shape_ori_request = msg.data[1]
        # self.get_logger().info('Received shape ID request: '
        #                      f'Shape ID: {self.circle_detector.shape_id_request}, Orientation: {self.circle_detector.shape_ori_request}')

    def timer_callback(self):
        ret, frame = self.stream.read()
        if not ret:
            self.get_logger().warn("Failed to read frame")
            return

        try:
            # raw_image_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            # self.image_publisher.publish(raw_image_msg)
            frame = cv2.resize(frame, (640, 480))
            published = False
            if (self.circle_detector.shape_id_request == 1 or self.circle_detector.shape_id_request == 2 or self.circle_detector.shape_id_request == 3):
                detected_shapes = self.circle_detector.detect(frame)
                for shape in detected_shapes:
                    shape_info = ShapeInfo(
                        shape_id=shape['id'],
                        x=shape['x'],
                        y=shape['y'],
                        r=shape['r']
                    )
                    self.shape_info_publisher.publish(shape_info)
                    self.get_logger().info(f"Detected Circle: {shape_info}")
                    published = True

            elif(self.circle_detector.shape_id_request == 4):
                detected_shapes = self.triangle_detector.detect(frame)
                for shape in detected_shapes:
                    shape_info = ShapeInfo(
                        shape_id=shape['id'],
                        x=shape['x'],
                        y=shape['y'],
                        r=shape['r']
                    )
                    self.shape_info_publisher.publish(shape_info)
                    self.get_logger().info(f"Detected Triangle: {shape_info}")
                    published = True

            if not published:
                shape_info = ShapeInfo(
                    shape_id=0,
                    x=0,
                    y=0,
                    r=0 #default
                )
                self.shape_info_publisher.publish(shape_info)
                self.get_logger().info(f"No shape detected")
        except Exception as e:
            self.get_logger().error(f"Error frame: {e}")

    def destroy_node(self):
        self.stream.stop()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = CameraPublisher() 
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
