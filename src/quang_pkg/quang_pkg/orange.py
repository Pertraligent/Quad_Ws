import cv2
import glob
import os

def detect(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    lower_orange = (0, 100, 100)
    upper_orange = (25, 255, 255)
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


def main():
    folder_path = "quang"  # đổi sang thư mục của bạn
    image_files = sorted(glob.glob(os.path.join(folder_path, "*.jpg")))

    if not image_files:
        print("Không tìm thấy ảnh trong folder")
        return

    index = 0
    while True:
        path = image_files[index]
        frame = cv2.imread(path)

        if frame is None:
            print(f"Lỗi đọc ảnh: {path}")
            break

        result = detect(frame)
        display = frame.copy()

        if result is not None:
            cx, cy = result
            cv2.circle(display, (cx, cy), 5, (0, 0, 255), -1)

        cv2.imshow("Image Viewer", display)

        key = cv2.waitKey(0) & 0xFF   # 0 = chờ phím

        if key == ord('q'):      # phím q để thoát
            break
        elif key == 81 or key == 2424832:   # mũi tên trái
            index = (index - 1) % len(image_files)
        elif key == 83 or key == 2555904:   # mũi tên phải
            index = (index + 1) % len(image_files)

    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
