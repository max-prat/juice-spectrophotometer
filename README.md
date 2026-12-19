# Juice spectrophotometer

A low-cost spectrophotometer that identifies a fruit juice (apple, blackcurrant, orange or
pineapple) from one absorbance scan and estimates how concentrated it is. It uses an Arduino
Nano 33 BLE Sense Rev2 with an AS7343 12-channel spectral sensor (405–855 nm) measuring the light
transmitted through the cuvette.

## What is in this repository

| Path | What it is |
|---|---|
| `software/firmware/spectro_session/spectro_session.ino` | Arduino sketch: controls the LEDs and the sensor, and answers commands over USB serial |
| `software/spectro_session.py` | The program you run on your computer: takes the blank and sample scans, then shows the spectrum, juice ID and concentration |
| `software/juice_classifier.py` | Juice identification and concentration rules (used by `spectro_session.py`) |
| `software/juice_model.json` | The trained juice model (made by the notebook) |
| `software/session_log.py`, `led_hysteresis.py`, `led_thermal.py` | Helpers for logging and for the LED test menus |
| `software/juice_classification.ipynb` | Builds and validates the model from the calibration data; re-run it to retrain |
| `software/calibration_data/` | The calibration scans the model is trained on, one folder per batch |
| `hardware/` | 3D-printed enclosure and optical block (OpenSCAD sources, ready-to-print STLs, assembly drawing) and wiring diagrams in `hardware/wiring/` |
| `requirements.txt` | Python packages needed |

## Hardware

![Assembly, Rev E.2](hardware/assembly_revE2.png)

### Printed parts

Ready-to-print files are in `hardware/stl/`. The OpenSCAD sources are in `hardware/`, and all
shared dimensions are in `params.scad`.

| Part | STL | Qty | Notes |
|---|---|---|---|
| Optical block | `block.stl` | 1 | upright as modelled; holds the cuvette, both LEDs and the sensor |
| Cap | `cap.stl` | 1 | upside down (hood top on the bed); lifts straight off and blocks room light |
| Base plate | `base.stl` | 1 | flat; the block sits on its pad, and a half-size breadboard drops into its tray |
| Sensor cover | `sensor_cover.stl` | 2 | flat; one locates the AS7343 board on its 3 mm aperture with its pegs, the other closes the unused side port so no room light gets in |
| LED clamp plate | `led_clamp.stl` | 1 | flat; holds both LEDs in their bores |
| Nut-trap test | `nut_trap_test.stl` | 1 | print first, to check the M3 nuts fit their traps |
| Sensor alignment gauge | `sensor_alignment_gauge.stl` | 1 | optional; checks the sensor window is centred on the aperture |

Print settings: PLA, matte black for the block, cap, covers and LED clamp (so stray light
is absorbed); 0.2 mm layers, 0.4 mm nozzle, no supports, brim recommended.

Bought parts:
- 10 × M3 hex nuts and 10 × M3×10 cap-head screws: 4 hold the block to the base, 4 hold the
  sensor covers, 2 hold the LED clamp. Each nut is slid into a trap in the block, then pulled
  into its seat with a screw.
- White LED (Nichia NSPW570DS) and near-UV LED (VCC VAOL-5GUV0T4).
- One Pimoroni AS7343 board, an Arduino Nano 33 BLE Sense Rev2 and a 30-row half-size
  breadboard.
- Cuvettes with a 10 mm path length.

`assembly.scad` is a preview of the whole assembly only; don't print it. It shows the block
turned 90° from how it is used. In the current build (drawing above) the LEDs face the back,
the transmission sensor faces the front, and the side facing the breadboard is closed with the second sensor cover. The four
base screws are symmetric, so the block fits the base either way round. The block still has a
slot for a diffuser that is no longer used: leave it empty.

### Wiring

Breadboard layout (the Nano and the resistors on a 30-row half-size breadboard; the LEDs and
sensors sit in the printed block and are wired back to it):

![Breadboard wiring](hardware/wiring/breadboard.png)

White LED, driven directly from pin D3:

![White LED circuit](hardware/wiring/white_led_circuit.png)

UV LED, powered from 5 V (VUSB) and switched by a BC547B transistor from pin D2, since its
forward voltage is too close to the 3.3 V a Nano pin can supply:

![UV LED circuit](hardware/wiring/uv_led_circuit.png)

Summary of the connections:

| Part | Connection |
|---|---|
| AS7343 (transmission) | 3.3V, GND, SDA → A1, SCL → A0 |
| White LED | D3 → 10 Ω → LED → GND (current limited mainly by the pin itself, ≈ 2–2.5 mA) |
| UV LED | 5V (VUSB) → 100 Ω → UV LED → BC547B collector; emitter → GND; D2 → 1 kΩ → base |

The breadboard diagram and the assembly drawing still show a second AS7343 (#2, "90° scatter",
on A4/A5). It was used in early tests and is no longer part of the device: leave it out. The
calibration data in `software/calibration_data/` was recorded with it connected, so most of those
files have extra scatter columns (`scat_*`, `ODs_*`); the notebook ignores them.

The cuvette path length is 1 cm.

The hardware files are licensed under CERN-OHL-S-2.0 (see the header of `params.scad`).

## Setup

1. **Firmware.** In the Arduino IDE:
   - install the **Arduino Mbed OS Nano Boards** board package;
   - install the **SparkFun AS7343** library from the Library Manager;
   - open `software/firmware/spectro_session/spectro_session.ino` and upload it to the Nano 33 BLE Sense Rev2.

   Close the Serial Monitor afterwards: the Python program needs the port.
2. **Python.** With Python 3:
   ```bash
   pip install -r requirements.txt
   ```

## Measuring a juice

```bash
cd software
python spectro_session.py /dev/cu.usbmodemXXXX      # macOS; on Windows use e.g. COM3
```

Pick **1) Single measurement** and follow the prompts:

1. Put the **blank** in: a cuvette of the liquid you diluted the juice with (e.g. water). The
   sensor sets its exposure and takes a dark reading and a blank reading. You can reuse the same
   blank for several samples.
2. Put the **sample** in, give it a name, and wait about 20 s.

Example output:

```
   Juice ID: most like APPLE (71 %, 6.0 deg from its reference shape) - uncertain
   Concentration: 0.0941 +/- 0.0511 relative (x neat apple juice, if it is apple; ...)
   ! LOW CONCENTRATION LIMIT: A below the channel LOQ (10 x blank SD) at 600 nm (1 of 8 channels); ...
```

How to read it:

- **Juice ID.** The juice whose absorbance shape is closest to the sample's, with a
  probability. It is *confident*, *uncertain* (another juice fits almost as well, which is
  then named) or *provisional* (the sample is too concentrated to be sure).
- **Concentration** is relative to the juice as it was in the cuvette: 1 = neat juice,
  0.1 = 1 part juice in 10. If you diluted the sample before measuring, multiply by your
  dilution factor.
- **Dilute and remeasure.** The sample is too concentrated: no concentration is given. Dilute it
  (e.g. 1:10) and measure again. Orange and pineapple are calibrated up to 0.1, apple and
  blackcurrant up to 1.0.
- **LOW CONCENTRATION LIMIT.** The sample is so dilute that at least one channel is below its
  limit of quantification (10 × the blank noise). The value is still shown, but treat it as
  approximate; a less diluted sample gives a more reliable reading.
- **Not detected.** Every channel is below its limit of quantification: the cuvette reads like
  a blank, so no juice and no concentration are given.

Each session is saved in its own folder, `session_<date>_<time>/`, in the folder you ran the
program from. It contains the scans (`.csv`), a plot (`.png`) and a full log (`.log`).
`device_health.csv` keeps one row per blank across all sessions to warn you about a dimming LED
or a failing channel.

The other menu items are instrument tests: a concentration series (calibration of any
dye or juice), LED brightness hysteresis, LED warm-up / cool-down, and blank drift.

## How the model works

On each channel, Beer–Lambert gives A = ε·l·c. Over the 8 channels used (405, 425, 450, 475,
515, 550, 555, 600 nm), the absorbance of a juice is therefore a vector whose **direction**
depends only on the juice and whose **length** grows with concentration.

- Each juice has a unit *characteristic vector*, the average direction of its calibration scans.
- A sample is labelled with the juice whose vector is at the smallest angle to it.
- Its concentration comes from its length along that vector, through a straight-line
  calibration.

The notebook explains every step and every number, including how the channels and training
ranges were chosen.

### Validation

Every calibration scan was classified by a model rebuilt without it (leave-one-out). Leaving
out a whole batch at a time gives the same result.

| juice | accuracy | scans |
|---|---|---|
| apple | 100 % | 30 |
| blackcurrant | 97 % | 30 |
| orange | 80 % | 15 |
| pineapple | 80 % | 15 |
| **overall** | **92 %** | **90** |

The only mix-up between juices is orange ↔ pineapple, whose spectra are similar. Every
wrong call was flagged *uncertain*.

### Limits

- The model was trained on one carton of each juice, so a different brand may not match
  as closely.
- Concentration is only calibrated up to 0.1 for orange and pineapple and up to 1.0 for apple
  and blackcurrant. Apple and blackcurrant have no calibration scans below 0.1.

## Retraining with your own data

1. Measure a dilution series with menu **2) Concentration series**.
2. Copy that session's `.csv` files into a new folder in `software/calibration_data/`.
3. In the first code cell of `software/juice_classification.ipynb`, add the folder to `JUICES` (and to
   `COLOURS` and `TRAIN_MAX` if it is a new juice).
4. Run the notebook from top to bottom. It writes a new `juice_model.json` next to
   `spectro_session.py`.
5. Restart `spectro_session.py` to load the new model.
