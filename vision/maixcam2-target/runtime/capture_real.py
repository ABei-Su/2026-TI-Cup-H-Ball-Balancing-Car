"""Capture diverse real MaixCAM2 frames for fine-tuning and INT8 calibration."""

from maix import app, camera, display, image, time
import os


SAVE_DIR = "/root/target_capture"
INTERVAL_MS = 400
MAX_IMAGES = 800

os.makedirs(SAVE_DIR, exist_ok=True)
cam = camera.Camera(640, 480, image.Format.FMT_RGB888)
disp = display.Display()
last_save = time.ticks_ms() - INTERVAL_MS
count = 0

while not app.need_exit() and count < MAX_IMAGES:
    img = cam.read()
    now = time.ticks_ms()
    if now - last_save >= INTERVAL_MS:
        path = f"{SAVE_DIR}/target_{count:05d}.jpg"
        img.save(path)
        count += 1
        last_save = now
        print(path)
    img.draw_string(4, 4, f"CAPTURE {count}/{MAX_IMAGES}", image.COLOR_GREEN)
    img.draw_string(4, 28, "Move camera; include negative scenes", image.COLOR_YELLOW)
    disp.show(img)

print(f"Saved {count} images to {SAVE_DIR}")
