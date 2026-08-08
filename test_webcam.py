# test_webcam.py — Test YOLO bang webcam laptop, khong can ESP32
import cv2
from ultralytics import YOLO

model = YOLO("yolov8n.pt")

OBSTACLE_CLASSES = {
    0: "nguoi", 1: "xe dap", 2: "o to", 3: "xe may",
    5: "xe buyt", 7: "xe tai", 24: "ba lo", 25: "o",
    26: "tui xach", 28: "vali", 39: "chai", 56: "ghe",
    57: "sofa", 58: "cay", 60: "ban", 62: "tivi",
    63: "laptop", 66: "ban phim", 73: "sach",
}

def get_warning(box, frame_w, frame_h):
    x1, y1, x2, y2 = box
    cx = (x1 + x2) / 2
    area_ratio = ((x2 - x1) * (y2 - y1)) / (frame_w * frame_h)

    if area_ratio < 0.04:
        return None

    if cx < frame_w * 0.35:
        pos = "trai"
    elif cx > frame_w * 0.65:
        pos = "phai"
    else:
        pos = "truoc"

    level = "gan" if area_ratio > 0.15 else "vua"
    return pos, level, area_ratio

cap = cv2.VideoCapture(0)
print("Nhan Q de thoat")

while True:
    ret, frame = cap.read()
    if not ret:
        break

    h, w = frame.shape[:2]
    results = model(frame, verbose=False, conf=0.45)[0]

    warnings = []
    for box in results.boxes:
        cls_id = int(box.cls[0])
        if cls_id not in OBSTACLE_CLASSES:
            continue

        x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
        result = get_warning((x1, y1, x2, y2), w, h)
        if result is None:
            continue

        pos, level, ratio = result
        label = OBSTACLE_CLASSES[cls_id]
        warnings.append(f"{label} | {pos} | {level} | {ratio:.2f}")

        color = (0, 0, 255) if level == "gan" else (0, 165, 255)
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
        cv2.putText(frame, f"{label} {pos}", (x1, y1 - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

    for i, w_text in enumerate(warnings):
        cv2.putText(frame, w_text, (10, 30 + i * 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    if warnings:
        print("[!]", " | ".join(warnings))

    cv2.imshow("Obstacle Detection Test", frame)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()