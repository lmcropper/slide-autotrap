# Automated particle-trap controller

This project controls a Keyestudio 5 V 28BYJ-48 stepper/ULN2003 assembly and a Thorlabs CS165CU color camera. The Python GUI watches the trap region for a saturated red object, records confirmed traps, advances the soot-coated slide, and returns to its estimated starting position only after operator confirmation.

## Experiment sequence

Starting a batch makes the current motor position software home, then:

1. Move the slide forward by one bounded search rotation (default: 2048 full steps).
2. If a red candidate appears, keep moving for another 0.25 turns by default so slide glare leaves the trap region, then stop and require the candidate to remain present for 500 ms.
3. Save one lossless trap-region PNG, its binary mask, and an event row when the trap is confirmed.
4. Keep the motor stopped until red is absent for 250 ms or the 30 s hold limit expires.
5. Advance again. After a timeout, red is ignored until the old particle clears. Even a single clear camera frame is latched during this re-arm move, so a new particle trapped immediately afterward is treated as a new candidate rather than a duplicate.
6. Stop when either 25 traps are confirmed or 25 search rotations have begun.
7. Ask the operator before issuing `RETURN_HOME`.

If one bounded rotation completes without a trap, the next rotation begins automatically until the batch limit is reached. Camera loss, stale frames, an Arduino reset, a serial error, an image-write failure, or the Emergency Stop button aborts the run and stops the motor.

The **Travel after detection (turns)** setting controls the glare-clearance move. Its default value of `0.25` is one quarter of **Steps per search rotation** and follows the configured movement direction.

## Motor wiring and firmware

Connect in this exact order:

| Arduino Uno | ULN2003 |
| --- | --- |
| Pin 8 | IN1 |
| Pin 9 | IN2 |
| Pin 10 | IN3 |
| Pin 11 | IN4 |

Connect Arduino ground and motor-supply ground together. Power the ULN2003/motor from a suitable regulated 5 V supply; never power the motor from an Arduino I/O pin. The firmware uses a two-coil full-step pattern for better low-speed torque.

Build and upload from this directory:

```powershell
pio run
pio run --target upload
```

The firmware communicates at 115200 baud with newline-terminated commands:

- `SET_HOME`, `FORWARD`, `BACKWARD`, `STOP`, `HOLD`, `RESUME`, `RETURN_HOME`
- `MOVE_REL n` for a bounded signed relative move
- `SPEED_FWD n` and `SPEED_REV n` for 1-700 full steps/s
- `STATUS`

## Thorlabs CS165CU SDK

Install ThorCam with the USB camera drivers, then locate `Scientific Camera Interfaces.zip`. On a typical 64-bit installation it is under:

```text
C:\Program Files\Thorlabs\Scientific Imaging\Scientific Camera Support
```

Install the Python package bundled in `SDK\Python Toolkit` into the same Python environment used for this project:

```powershell
python -m pip install path\to\thorlabs_tsi_camera_python_sdk_package.zip
```

Copy the native 64-bit DLLs from `SDK\Native Toolkit\dlls\Native_64_lib` into `dlls\64_lib`, or set `THORLABS_TSI_DLL_PATH` to that native-DLL directory. Python and the DLLs must have matching 32/64-bit architecture. Thorlabs does not distribute this SDK package through normal PyPI, so it is intentionally absent from `requirements.txt`.

The integration follows Thorlabs' [Python SDK setup](https://github.com/Thorlabs/Camera_Examples/tree/main/Python), [continuous polling example](https://github.com/Thorlabs/Camera_Examples/blob/main/Python/grab_frames_polling_continuous.py), and [Bayer-to-BGR OpenCV example](https://github.com/Thorlabs/Camera_Examples/blob/main/Python/opencv_mp4_writer_example.py).

## Python setup and launch

Python 3.10 or newer is recommended. On Windows, use a standard Python installation with the optional Tcl/Tk component enabled; the GUI requires it.

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python stepper_gui.py
```

You can verify Tcl/Tk before launching with `python -m tkinter`, which should open a small test window. If it reports that `init.tcl` is missing, modify/reinstall Python and enable **Tcl/Tk and IDLE**.

Connect the Arduino and camera, tune the red-mask thresholds against the live preview, choose an output directory, move the motor to the desired starting position, and press **Set Home & Start Detection / Trapping**. Starting deliberately overwrites software home with the current position. Use **Stop Detection / Trapping** to abort the loop and stop the motor at any time.

The default 2048 steps/revolution is only nominal for a geared 28BYJ-48. Calibrate `Steps per search rotation` for the actual gearbox, coupling, and slide geometry. A practical initial speed is 100-400 full steps/s.

## Recorded data

Every run creates a unique UTC-stamped directory:

```text
session_<timestamp>_<id>/
  config.json
  events.csv
  images/
    trap_001_<timestamp>.png
    trap_001_<timestamp>_mask.png
```

The CSV includes UTC and monotonic timing, state/event, trap and advance counts, frame number, red-mask measurements, estimated motor position, and image path. Image and mask files are written atomically before a trap is counted.

## Important limitations

- Home and position are open-loop estimates. Motor stalls, backlash, manual movement, or an Arduino reset invalidate them. Add a physical index/limit switch for true re-homing.
- `HOLD` keeps two motor coils energized during verification and the particle hold interval to resist drift. The coils are de-energized while waiting for operator confirmation and by Emergency Stop; monitor driver/motor temperature during holds.
- Firmware releases an unattended `HOLD` after 35 s and stops manual continuous forward/backward motion after 60 s. Automated searches use bounded relative moves.
- The red threshold assumes fixed visible illumination. Lock the optical setup and exposure, then validate using representative particles before unattended use.
- The CS165CU has an IR-blocking filter. Detection needs visible-red scattering/illumination; it will not directly see a typical near-IR trapping beam without appropriate optics.
- The native camera SDK and real hardware are required for end-to-end validation.

Run the hardware-independent controller tests with:

```powershell
python -m unittest discover -s test -p "test_*.py" -v
```
