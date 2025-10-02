import cv2
import numpy as np
from threading import Thread
import math
from picamera2 import Picamera2, Preview

def rotationVectorToEulerAngles(rvec):
    # Chuyển rvec sang ma trận xoay
    R, _ = cv2.Rodrigues(rvec)
    
    # sy = math.sqrt(R[0,0] * R[0,0] + R[1,0] * R[1,0])
    sy = np.sqrt(R[0, 0]**2 + R[1, 0]**2)
    singular = sy < 1e-6

    if not singular:
        x = math.atan2(R[2,1], R[2,2])
        y = math.atan2(-R[2,0], sy)
        z = math.atan2(R[1,0], R[0,0])
    else:
        x = math.atan2(-R[1,2], R[1,1])
        y = math.atan2(-R[2,0], sy)
        z = 0

    # Chuyển sang độ
    return np.degrees([x, y, z])  # roll, pitch, yaw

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

with np.load("camera_params.npz") as X:
    mtx, dist = X['mtx'], X['dist']
checkerboard_size = (8, 5)
square_size = 30  # kích thước ô vuông (mét, cm, tùy bạn đặt)
# Tạo object points 3D chuẩn (0,0,0), (1,0,0), (2,0,0), ... theo kích thước square_size
objp = np.zeros((checkerboard_size[0]*checkerboard_size[1], 3), np.float32)
objp[:, :2] = np.mgrid[0:checkerboard_size[0], 0:checkerboard_size[1]].T.reshape(-1, 2)
objp *= square_size

# Mở video capture
stream = VideoStream()

while True:
    # ret, frame = cap.read()
    ret, frame = stream.read()
    if not ret:
        print("Không đọc được frame, thoát")
        break

    h, w = frame.shape[:2]

    # Tính toán ma trận hiệu chỉnh
    newcameramtx, roi = cv2.getOptimalNewCameraMatrix(mtx, dist, (w,h), 0, (w,h))
    # Undistort
    undistorted_img = cv2.undistort(frame, mtx, dist, None, newcameramtx)
    # Cắt ảnh nếu cần
    # x, y, wr, hr = roi
    # undistorted_img = undistorted_img[y:y+hr, x:x+wr]
    undistorted_img = cv2.resize(undistorted_img, (640, 480))

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    # Tìm góc checkerboard
    ret1, corners = cv2.findChessboardCorners(gray, checkerboard_size, None)
    if ret1:
        # Làm mịn góc
        criteria = (cv2.TermCriteria_EPS + cv2.TermCriteria_MAX_ITER, 30, 0.001)
        corners2 = cv2.cornerSubPix(gray, corners, (11,11), (-1,-1), criteria)
        
        # Tính pose 
        retval, rvec, tvec = cv2.solvePnP(objp, corners2, mtx, dist)
        # Lấy góc quay dạng độ
        euler_angles = rotationVectorToEulerAngles(rvec)  # [roll, pitch, yaw]
        roll, pitch, yaw = euler_angles
        # print("Rotation vector:\n", rvec)
        # print("Translation vector:\n", tvec)
        text = f"Roll: {pitch:.1f} deg, Pitch: {roll:.1f} deg, Yaw: {yaw:.1f} deg"
        print(text)
        cv2.putText(undistorted_img, text, (10,30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,255), 2)
        # Vẽ các góc tìm được lên ảnh
    else:
        text = "No corners found"
        print(text)
    # print(f"Shape frame: {frame.shape}")
    # print(f"undistort frame: {undistorted_img.shape}")

    # scale = cv2.resize(frame, (640, 480))

    # cv2.imshow("raw", scale)
    # cv2.imshow("Pose Estimation", undistorted_img)
    
    # Nhấn 'q' để thoát
    key = cv2.waitKey(1) & 0xFF
    if key == ord('q'):
        break

# cap.release()
stream.stop()
cv2.destroyAllWindows()

#  libcamera-vid -n -t 0 --width 1640 --height 1232 --framerate 30 --codec mjpeg -o udp://127.0.0.1:5000
