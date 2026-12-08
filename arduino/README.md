# Arduino firmware

For a minimal **I2C** detent sketch, open
[closed_loop_i2c/closed_loop_i2c.ino](closed_loop_i2c/closed_loop_i2c.ino).
It boots with the driver disabled. Send `C` with the shaft free to align and
start detents. In Serial Monitor, use 115200 baud and Newline. Send `?` for
ranges, a letter alone to read its value, or a letter and number to set it.
Reset restores the firmware defaults and disables the driver.
See the [detent tuning checklist](closed_loop_i2c/TUNING.md) for the saved
profile and live adjustments to try.

| Commands | What they tune |
| --- | --- |
| `M0`, `M1`, `M2` | Detents, return spring, or free rotation. Changing mode centers it here. |
| `N12` or `S30` | Clicks per turn or degrees between clicks. Both set spacing and recenter. |
| `K7.5`, `D0.015` | Spring strength (V/rad) and damping (V per rad/s). |
| `B0.017`, `H0.55` | Spring deadband in radians and fraction of a step before snapping. |
| `P1.57` | Center in shaft radians. Detent mode uses this as the starting center. |
| `F0.02` | Speed filter time constant in seconds. |
| `V1.4`, `L1.4` | Movement and motor output caps from 0 to 1.4 V. Both default to 1.4 V. The lower cap governs movement. |
| `A0.4`, then `C` | Set alignment voltage, then calibrate with the shaft free. Calibration recenters the knob. |
| `T1` / `T0`, `X` | Start or stop calibration telemetry, or disable the driver. |
| `R` | Show recovered and failed encoder reads since boot. |

The encoder retries a failed I²C read once. If the retry also fails, the driver
disables and needs a fresh `C` before detents can resume.


Open **closed_loop_ssi/closed_loop_ssi.ino** for the MT6701 SSI detent knob.
[Wiring, build/upload commands and first test](closed_loop_ssi/README.md).

1. Assemble the case and check the documented wiring and magnet alignment.
2. Upload; open Serial Monitor at 115200 baud with newline endings.
3. Use `O1` to verify smooth angle tracking by hand, then `O0`.
4. Send `A` for fresh motor alignment, then `H` for eight detents per turn.
5. `Z` releases torque; `X` disables the driver.

`libraries/` holds the local dependencies. `tests/ssi/` covers the decoder
and detent math. Older sketches, logs and tools are in `../private/arduino/`.
The driver stays disabled at boot; testing on the finished case is still required.

The [flick scroll wheel](flick_scroll_i2c/README.md) adds 24-click scrolling,
motor-assisted coasting, and a USB scroll bridge for macOS.

## Live tuning over WiFi

[knob_wifi/knob_wifi.ino](knob_wifi/knob_wifi.ino) is `closed_loop.ino` with every
haptic setting adjustable from a laptop page, plus spring, free and flywheel
modes, three detent shapes and end stops. The FOC loop stays on core 1; WiFi
and UDP run in a task on core 0 and never block it.

1. `cp knob_wifi/secrets.h.example knob_wifi/secrets.h` and fill in the WiFi name and password.
2. `arduino-cli compile --fqbn esp32:esp32:esp32 --libraries libraries knob_wifi`, then upload
   with the shaft free. Serial (115200) prints the IP, `knob.local` and the FOC loop rate every 5 s.
3. `cd ../web && uv run uvicorn server:app --host 0.0.0.0` and open http://localhost:8000.
   Set `KNOB_HOST=<ip>` if `knob.local` doesn't resolve.

The knob also dials out to the hosted copy of the page at https://knob.rcdis.co/
(`SERVER_HOST` in the sketch; set it to `""` for UDP only). That needs the
WebSockets library: `ARDUINO_DIRECTORIES_USER=$PWD arduino-cli lib install WebSockets`
from this folder. Run only one server at a time: the knob obeys whichever sent last.

`[ STOP ]` or the spacebar disables the driver (`X`); `ENABLE` turns it back on.
Settings are saved to `web/params.json`. The knob keeps its last settings if the
laptop goes away. You can poke it by hand: `echo "P k=5 n=12" | nc -u -w1 knob.local 4210`.
