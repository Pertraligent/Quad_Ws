import cv2
import cv2.aruco as aruco

def main():
    # Đọc ảnh từ file
    image = cv2.imread("frame_0000.jpg")  # Thay tên file nếu cần

    if image is None:
        print("Không thể đọc ảnh. Kiểm tra tên file hoặc đường dẫn.")
        return
    height, width = image.shape[:2]
    center = (width // 2, height // 2)
    cv2.circle(image, center, 5, (0, 0, 255), -1)
    # Chuyển sang ảnh xám
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    # Khởi tạo dictionary và detector parameters
    aruco_dict = aruco.Dictionary_get(aruco.DICT_6X6_250)
    parameters = aruco.DetectorParameters_create()

    # Phát hiện marker
    corners, ids, _ = aruco.detectMarkers(gray, aruco_dict, parameters=parameters)

    # Vẽ marker nếu phát hiện
    if ids is not None:
        aruco.drawDetectedMarkers(image, corners, ids)
        print(f"Đã phát hiện các ID: {ids.flatten()}")

        # In và vẽ tọa độ góc đầu tiên (C0) của mỗi marker
        for marker_corners, marker_id in zip(corners, ids):
            corner = tuple(int(x) for x in marker_corners[0][0])
            cv2.circle(image, corner, 4, (0, 255, 0), -1)
            cv2.putText(image, f"ID {int(marker_id)} C0: {corner}", 
                        (corner[0] + 5, corner[1] - 5), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 0, 0), 1, cv2.LINE_AA)
    else:
        print("Không phát hiện được marker nào.")
    corner1 = tuple(map(int, corners[0][0][0]))
    corner2 = tuple(map(int, corners[1][0][0]))
    corner3 = tuple(map(int, corners[2][0][0]))
    corner4 = tuple(map(int, corners[3][0][0]))
    cv2.line(image, corner1, corner4, (255, 0, 0), 2)
    cv2.line(image, corner2, corner3, (255, 0, 0), 2)
    # Hiển thị ảnh
    cv2.imshow("Detected ArUco Markers", image)
    cv2.waitKey(0)
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
