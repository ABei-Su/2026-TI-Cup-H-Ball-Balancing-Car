"""MaixCAM2 UART4 wiring test for A21/A22 at 115200 8N1."""

from maix import app, err, pinmap, time, uart


err.check_raise(pinmap.set_pin_function("A21", "UART4_TX"),
                "UART4 TX pin map failed")
err.check_raise(pinmap.set_pin_function("A22", "UART4_RX"),
                "UART4 RX pin map failed")
serial = uart.UART("/dev/ttyS4", 115200)

sequence = 0
while not app.need_exit():
    message = f"MC2_UART4_TEST,{sequence}\r\n"
    serial.write_str(message)
    print("TX:", message.strip())
    received = serial.read()
    if received:
        print("RX:", received)
    sequence = (sequence + 1) & 0xFFFF
    time.sleep_ms(200)
