"""Manual M12 focus assistant: show a 1:1 centre crop at 1280x720/60."""

from maix import app, camera, display, image


cam = camera.Camera(1280, 720, image.Format.FMT_RGB888,
                    fps=60, buff_num=2)
disp = display.Display()

while not app.need_exit():
    full = cam.read()
    view = full.crop(320, 120, 640, 480)
    view.draw_rect(120, 90, 400, 300, image.COLOR_YELLOW, thickness=2)
    view.draw_cross(320, 240, image.COLOR_RED, size=16, thickness=2)
    view.draw_string(
        4, 4, "FOCUS: aim at race distance; rotate M12 lens",
        image.COLOR_GREEN)
    view.draw_string(
        4, 26, "Stop when ball edge + printed text are sharp",
        image.COLOR_YELLOW)
    disp.show(view)
