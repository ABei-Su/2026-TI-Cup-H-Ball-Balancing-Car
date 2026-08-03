"""MaixCAM2 low-latency target detector and target-center transmitter."""

from maix import app, camera, display, err, image, nn, pinmap, time, uart
import cv2
import numpy as np


MODEL = "/root/models/target_yolo11_320x256/target_yolo11_320x256.mud"
UART_DEVICE = "/dev/ttyS4"  # A21=TX, A22=RX
BAUD = 115200
CONF = 0.35
IOU = 0.45
EMA_NEW = 0.68


def refine_center(img, obj):
    """Fit several red ellipses in the YOLO ROI and return their common center."""
    arr = image.image2cv(img, ensure_bgr=False, copy=False)  # RGB, zero copy
    h, w = arr.shape[:2]
    pad_x, pad_y = int(obj.w * 0.12), int(obj.h * 0.12)
    x1, y1 = max(0, obj.x - pad_x), max(0, obj.y - pad_y)
    x2, y2 = min(w, obj.x + obj.w + pad_x), min(h, obj.y + obj.h + pad_y)
    roi_rgb = arr[y1:y2, x1:x2]
    fallback = (obj.x + obj.w // 2, obj.y + obj.h // 2)
    if roi_rgb.size == 0:
        return fallback, False
    hsv = cv2.cvtColor(roi_rgb, cv2.COLOR_RGB2HSV)
    mask = cv2.inRange(hsv, (0, 55, 45), (14, 255, 255)) | cv2.inRange(hsv, (165, 45, 40), (180, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    centers, weights = [], []
    area_roi = roi_rgb.shape[0] * roi_rgb.shape[1]
    for contour in contours:
        area = cv2.contourArea(contour)
        if len(contour) < 20 or area < max(12, area_roi * 0.001) or area > area_roi * 0.9:
            continue
        (cx, cy), (a, b), _ = cv2.fitEllipse(contour)
        if min(a, b) < 5 or max(a, b) / max(1.0, min(a, b)) > 3.2:
            continue
        centers.append((cx, cy))
        weights.append(max(a, b))
    if len(centers) >= 3:
        points = np.asarray(centers, dtype=np.float32)
        radius2 = np.square(np.asarray(weights, dtype=np.float32))
        radius2 /= max(1.0, float(radius2.max()))
        design = np.column_stack((np.ones_like(radius2), radius2))
        coeff = np.linalg.lstsq(design, points, rcond=None)[0]
        residual = np.linalg.norm(points - design @ coeff, axis=1)
        limit = max(2.0, float(np.median(residual)) * 2.5)
        keep = residual <= limit
        if int(keep.sum()) >= 3:
            coeff = np.linalg.lstsq(design[keep], points[keep], rcond=None)[0]
        center = coeff[0]
        if 0 <= center[0] < roi_rgb.shape[1] and 0 <= center[1] < roi_rgb.shape[0]:
            return (int(x1 + center[0]), int(y1 + center[1])), True
    if len(centers) >= 1:
        center = centers[int(np.argmin(weights))]
        return (int(x1 + center[0]), int(y1 + center[1])), True
    return fallback, False


def packet(found, seq, dx=0, dy=0, score=0):
    flags = 1 if found else 0
    payload = bytearray([flags, seq & 0xFF])
    payload.extend(int(dx).to_bytes(2, "little", signed=True))
    payload.extend(int(dy).to_bytes(2, "little", signed=True))
    payload.extend(int(score).to_bytes(2, "little", signed=False))
    check = sum(payload) & 0xFF
    return bytes([0xAA, 0x55]) + bytes(payload) + bytes([check, 0x0D])


detector = nn.YOLO11(model=MODEL, dual_buff=True)
cam = camera.Camera(detector.input_width(), detector.input_height(), detector.input_format())
disp = display.Display()
err.check_raise(pinmap.set_pin_function("A21", "UART4_TX"), "UART4 TX pin map failed")
err.check_raise(pinmap.set_pin_function("A22", "UART4_RX"), "UART4 RX pin map failed")
serial = uart.UART(UART_DEVICE, BAUD)
seq = 0
smooth = None

while not app.need_exit():
    t0 = time.ticks_ms()
    img = cam.read()
    objs = detector.detect(img, conf_th=CONF, iou_th=IOU)
    target = max(objs, key=lambda o: o.score) if objs else None
    if target is not None:
        center, refined = refine_center(img, target)
        now = np.asarray(center, dtype=np.float32)
        smooth = now if smooth is None else EMA_NEW * now + (1.0 - EMA_NEW) * smooth
        cx, cy = int(round(smooth[0])), int(round(smooth[1]))
        dx, dy = cx - img.width() // 2, cy - img.height() // 2
        img.draw_rect(target.x, target.y, target.w, target.h, image.COLOR_GREEN, thickness=2)
        img.draw_cross(cx, cy, image.COLOR_YELLOW if refined else image.COLOR_ORANGE, size=10, thickness=2)
        serial.write(packet(True, seq, dx, dy, int(target.score * 1000)))
    else:
        smooth = None
        serial.write(packet(False, seq))
    seq = (seq + 1) & 0xFF
    elapsed = max(1, time.ticks_ms() - t0)
    img.draw_string(2, 2, f"{elapsed}ms {1000/elapsed:.1f}FPS", image.COLOR_GREEN)
    disp.show(img)
