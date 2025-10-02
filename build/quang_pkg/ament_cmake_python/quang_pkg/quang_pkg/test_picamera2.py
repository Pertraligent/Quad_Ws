from picamera2 import Picamera2
import cv2

# Khởi tạo camera
picam2 = Picamera2()

# Cấu hình để lấy ảnh gốc full từ cảm biến (không crop)
config = picam2.create_preview_configuration(
    main={"size": (640, 480)},  # max resolution for OV5647
    lores={"size": (640, 480)},   # thêm nếu cần thumbnail
    display="main"
)
picam2.configure(config)
picam2.start()

# Lặp để hiển thị ảnh full
while True:
    frame = picam2.capture_array()  # trả về ảnh 2592x1944
    # resized = cv2.resize(frame, (800, 600))  # để hiển thị mượt hơn
    cv2.imshow("Full Sensor Image (2592x1944)", frame)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cv2.destroyAllWindows()
