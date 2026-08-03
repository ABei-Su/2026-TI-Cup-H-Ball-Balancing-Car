# GANV No-MCU 8-channel grayscale sensor

This project now uses the no-MCU analog-multiplexer sensor. The line PID,
square-corner state machine, encoders, ICM42688, OLED and corner alerts are
unchanged. Only the sensor acquisition layer is replaced by one ADC input and
three address outputs.

## Wiring

| Sensor | MSPM0G3507 | Purpose |
|---|---|---|
| +5V | 5V | Stable, low-noise 5 V supply |
| GND | GND | Common ground |
| OUT | PA15 | ADC1 channel 0; left header |
| AD0 | PA14 | Multiplexer address bit 0; left header |
| AD1 | PA16 | Multiplexer address bit 1; left header |
| AD2 | PA17 | Multiplexer address bit 2; left header |
| EN | Leave open | Internal pull-down enables the board; HIGH disables it |
| ERR | Leave open initially | Optional diagnostic output |

All four signal wires are now on the left header in two adjacent labelled rows.
Remove any old sensor wires from PA27 through PA30 and from PB0, PB1, PB6 and
PB7. AD2 AD1 AD0 = 000..111 selects CH1 through CH8. White normally
produces a higher ADC value and black produces a lower ADC value.

## First calibration and test

1. Install the sensor at its final height. Start around 15 to 25 mm and keep
   all eight detectors at the same height.
2. Lift the driven wheels, flash `Debug/MSPM0G3507_8CH_LINE_FOLLOWER.out`, and
   open the UART at 115200, 8N1.
3. Put all eight detectors over the same white surface and send:

   ```text
   graycal white
   ```

4. Put all eight detectors over one sufficiently wide black surface and send:

   ```text
   graycal black
   ```

5. Send `grayraw`. It must report `GRAY ADC=OK` and print eight analog values,
   normalized values, white/black references, and hysteresis thresholds. Every
   channel's white value must be clearly greater than its black value.
6. Move a black line under S1 through S8 one at a time and send `sensor` after
   each move. The matching `S1..S8` character must be `1`; white channels must
   be `0`. If left and right are reversed, change only
   `LINE_SENSOR_S1_IS_RIGHT`; do not reverse the PID sign.
7. Put the car on the line and begin with `race 1`.

## Notes

- `graycal` is stored in RAM. Repeat white and black calibration after reset or
  power cycling.
- Save the `WHITE_S1_S8` and `BLACK_S1_S8` lines printed by `grayraw`. These can
  later be copied into the firmware for persistent power-on calibration.
- Recalibrate after changing sensor height, track material or ambient lighting.
- ADC=TIMEOUT means the OUT/PA15 path or the newly generated ADC firmware must
  be checked.
- Keep motor wiring away from OUT and add local supply decoupling near the
  sensor to reduce ADC noise.
