"""MaixCAM2 V15: 640x480 steel-ball detection with fail-safe UART.

Stable plausible >=55% steel balls are drawn for multi-ball observation. Only
one >=64% target that stays position/scale consistent for four current frames
is highlighted in yellow and sent as valid control.
"""

from maix import app, camera, display, err, image, nn, pinmap, time, uart
from control_core import MultiBallTracker, TargetTracker


MODEL = ("/root/models/steel_ball_yolo11_v15_640x480/"
         "steel_ball_yolo11_v15_640x480.mud")
UART_DEVICE = "/dev/ttyS4"       # A21=TX -> MCU RX, A22=RX <- MCU TX
BAUD = 115200
# Car-integration mode: UART4 on A21/A22, 115200 8N1.
UART_ENABLED = True

WIDTH = 640
HEIGHT = 480
CAMERA_FPS = 60
CAMERA_BUFFERS = 2

INFER_CONF = 0.35
DISPLAY_CONF = 0.55
CONTROL_CONF = 0.64
HOLD_CONF = 0.52
IOU = 0.50
CONFIRM_FRAMES = 4
MAX_MISSED_FRAMES = 2
POSITION_ALPHA = 0.45
SIZE_ALPHA = 0.35
DISPLAY_CONFIRM_HITS = 2
DISPLAY_MAX_MISSED = 1


def make_packet(found, seq, count=0, dx=0, dy=0, diameter=0, score=0):
    """AA 55 | flags seq count dx dy diameter score | checksum 0D."""
    flags = 1 if found else 0
    payload = bytearray([flags, seq & 0xFF, min(255, int(count))])
    payload.extend(int(dx).to_bytes(2, "little", signed=True))
    payload.extend(int(dy).to_bytes(2, "little", signed=True))
    payload.extend(int(diameter).to_bytes(2, "little", signed=False))
    payload.extend(int(score).to_bytes(2, "little", signed=False))
    return (bytes([0xAA, 0x55]) + bytes(payload) +
            bytes([sum(payload) & 0xFF, 0x0D]))


detector = nn.YOLO11(model=MODEL, dual_buff=True)
if detector.input_width() != WIDTH or detector.input_height() != HEIGHT:
    raise RuntimeError(
        f"V15 model must be {WIDTH}x{HEIGHT}, got "
        f"{detector.input_width()}x{detector.input_height()}")

disp = display.Display()
cam = camera.Camera(WIDTH, HEIGHT, detector.input_format(),
                    fps=CAMERA_FPS, buff_num=CAMERA_BUFFERS)
cam.skip_frames(15)

serial = None
if UART_ENABLED:
    err.check_raise(pinmap.set_pin_function("A21", "UART4_TX"),
                    "UART4 TX pin map failed")
    err.check_raise(pinmap.set_pin_function("A22", "UART4_RX"),
                    "UART4 RX pin map failed")
    serial = uart.UART(UART_DEVICE, BAUD)

seq = 0
tracker = TargetTracker(control_conf=CONTROL_CONF,
                        confirm_frames=CONFIRM_FRAMES,
                        hold_conf=HOLD_CONF,
                        max_missed_frames=MAX_MISSED_FRAMES,
                        position_alpha=POSITION_ALPHA,
                        size_alpha=SIZE_ALPHA)
display_tracker = MultiBallTracker(
    display_conf=DISPLAY_CONF,
    confirm_hits=DISPLAY_CONFIRM_HITS,
    max_missed_frames=DISPLAY_MAX_MISSED)
loop_ms = 16.7

while not app.need_exit():
    started = time.ticks_ms()
    frame = cam.read()
    raw = detector.detect(frame, conf_th=INFER_CONF, iou_th=IOU)
    target, verified, center, diameter, strong_count = tracker.update(
        raw, frame.width(), frame.height())

    # Show every reliable ball, while keeping the fail-safe controller locked
    # to only one verified target. This makes multi-ball detection observable
    # without allowing an unconfirmed box to drive the vehicle.
    visible = display_tracker.update(raw, frame.width(), frame.height())
    for obj in visible:
        frame.draw_rect(int(round(obj["x"])), int(round(obj["y"])),
                        int(round(obj["w"])), int(round(obj["h"])),
                        image.COLOR_GREEN, thickness=2)

    if verified:
        cx, cy = int(round(center[0])), int(round(center[1]))
        dx, dy = cx - WIDTH // 2, cy - HEIGHT // 2
        diameter = int(round(diameter))
        score = int(round(float(target.score) * 1000.0))
        # Draw the control target from the smoothed centre and diameter. Raw
        # green boxes remain available to show every current-frame detection.
        box_x = max(0, int(round(cx - diameter / 2)))
        box_y = max(0, int(round(cy - diameter / 2)))
        box_w = min(frame.width() - box_x, max(6, diameter))
        box_h = min(frame.height() - box_y, max(6, diameter))
        frame.draw_rect(box_x, box_y, box_w, box_h,
                        image.COLOR_YELLOW, thickness=3)
        frame.draw_cross(cx, cy, image.COLOR_RED, size=14, thickness=2)
        frame.draw_string(
            2, 24,
            f"BALLS={len(visible)} CTRL dx={dx} dy={dy} "
            f"D={diameter} C={score/10:.1f}%",
            image.COLOR_YELLOW)
        if serial is not None:
            serial.write(make_packet(
                True, seq, len(visible), dx, dy, diameter, score))
    else:
        if tracker.locked:
            state_text = (f"BALLS={len(visible)} HOLD "
                          f"{tracker.missed_frames}/{MAX_MISSED_FRAMES} "
                          "NO CTRL")
        else:
            state_text = (f"BALLS={len(visible)} SEARCH "
                          f"{tracker.candidate_hits}/{CONFIRM_FRAMES} "
                          f"CTRL>={int(CONTROL_CONF * 100)}%")
        frame.draw_string(2, 24, state_text, image.COLOR_RED)
        if serial is not None:
            serial.write(make_packet(False, seq))

    seq = (seq + 1) & 0xFF
    work_ms = max(1, time.ticks_ms() - started)
    average_fps = 1000.0 / loop_ms
    fps_color = image.COLOR_GREEN if average_fps >= 50.0 else image.COLOR_RED
    frame.draw_string(
        2, 2,
        f"BALL V15 640x480 W={work_ms}ms AVG={average_fps:.1f}FPS",
        fps_color)
    disp.show(frame)
    total_ms = max(1, time.ticks_ms() - started)
    loop_ms = 0.90 * loop_ms + 0.10 * total_ms
