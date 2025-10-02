import cv2
import numpy as np
import os
import time
from threading import Thread
from picamera2 import Picamera2, Preview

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

# Tạo thư mục nếu chưa có
os.makedirs("quang", exist_ok=True)

# Bắt đầu stream
stream = VideoStream()

i = 0
save_interval = 0.2  # 10 ảnh/giây
last_time = time.time()

print("Đang chạy... nhấn Ctrl+C để dừng.")

try:
    while True:
        ret, frame = stream.read()
        if not ret:
            print("Không đọc được frame.")
            continue
        frame = cv2.resize(frame, (800, 600))
        current_time = time.time()
        if current_time - last_time >= save_interval:
            filename = f"quang/img_{i:03d}.jpg"
            cv2.imwrite(filename, frame)
            print(f"Đã lưu {filename}")
            i += 1
            last_time = current_time

except KeyboardInterrupt:
    print("Đã dừng.")

finally:
    stream.stop()

#  libcamera-vid -n -t 0 --width 1640 --height 1232 --framerate 30 --codec mjpeg -o udp://127.0.0.1:5000
