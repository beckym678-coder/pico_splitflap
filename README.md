# Splitflap Display — MicroPython Driver

MicroPython driver for a 6-module splitflap display controlled by a Raspberry Pi Pico.

## Hardware

| Component | Details |
|-----------|---------|
| Controller | Raspberry Pi Pico |
| Shift registers | 3x 74HC595 daisy-chained (24 output bits, 4 bits per module) |
| Motors | 28BYJ-48 stepper motors, 12V DC |
| Motor drivers | ULN2003 driver boards (one per module) |
| Position sensors | Hall effect sensors, active LOW with PULL_UP (one per module) |
| Flaps per module | 40 |

## Pin Definitions

| Signal | GPIO |
|--------|------|
| SR_DATA | 10 |
| SR_LATCH | 9 |
| SR_CLOCK | 8 |
| HALL_0 | 21 |
| HALL_1 | 20 |
| HALL_2 | 19 |
| HALL_3 | 18 |
| HALL_4 | 17 |
| HALL_5 | 16 |

## Shift Register Bit Mapping

- Bit 0 = IN1, Bit 1 = IN2, Bit 2 = IN3, Bit 3 = IN4
- Module 0 = MSBs (bits 23–20), Module 5 = LSBs (bits 3–0)

## Step Sequence

4-step full-step sequence (verified for 28BYJ-48 with ULN2003):

```python
STEPS = [
    0b1100,  # IN1 + IN2
    0b0110,  # IN2 + IN3
    0b0011,  # IN3 + IN4
    0b1001,  # IN4 + IN1
]
```

## Calibrated Constants

```python
STEPS_PER_REV         = 2048   # measured steps per full revolution
FLAPS_PER_MODULE      = 40
DEBOUNCE_STEPS        = 5      # steps to confirm hall sensor edge
HOME_PARK_FLAP        = 3      # park position after homing (never park at 0)
MODULE_STEPS_PER_FLAP = [52, 52, 52, 52, 52, 52]  # calibrate per motor
MODULE_HOME_OFFSET    = [0, 0, 0, 0, 0, 0]        # tune per module if needed
```

> **Note:** `STEPS_PER_FLAP` can vary between motors. Always run
> `calibrate_steps_per_rev()` when swapping a motor. Module 0 measured at 52.

## Flap Character Map

```
Flap  0-2:  blank
Flap  3-28: A–Z
Flap 29-38: 1–0
Flap 39:    blank
```

## Homing Behaviour

Homing uses the **falling edge** of the hall sensor (magnet leaving) as the
reference point, not the rising edge. This gives a cleaner, more consistent
trigger point.

After finding the falling edge, the motor always advances to `HOME_PARK_FLAP`
(default: flap 3) so it is never left parked inside the sensor trigger window,
which would cause the next homing cycle to fail.

## Key Design Decisions

- **Forward-only motion** — `goto_flap` never steps backwards. All navigation
  is forward-only, with the hall sensor used to correct accumulated error each
  revolution.
- **Per-module step counts** — `MODULE_STEPS_PER_FLAP` stores individual
  calibration values since motors can vary. `52 × 40 = 2080` steps per
  revolution vs the measured 2048 means ~32 steps of cumulative error per
  revolution, corrected each time the motor passes home.
- **Persistent step index** — `MODULE_STEP_IDX` tracks the step sequence
  position per module across `goto_flap` calls to prevent a backwards-step
  artifact from sequence resets.
- **Two-phase homing** — `home_motor` uses an independent exit timeout and a
  fresh search timeout so an already-triggered sensor never starves the edge
  search of its budget.

## Usage

```python
from splitflap import *

# Home module 0
home_motor(0, HALL_0)

# Display a character
current_flap = HOME_PARK_FLAP
current_flap = display_char(0, 'A', current_flap, HALL_0)
current_flap = display_char(0, 'Z', current_flap, HALL_0)
```

## Test Functions

| Function | Purpose |
|----------|---------|
| `test_bare_steps(module)` | Raw step loop — isolates hardware from software issues |
| `test_single_motor(module)` | Full revolution then flap-by-flap advance |
| `test_manual_char_advance(module, hall_pin)` | Interactive: Enter=advance, letter=jump, h=home, q=quit |
| `test_homing(module, hall_pin)` | 3-attempt homing reliability check |
| `test_hall_sensor(hall_pin)` | Live sensor monitor |
| `test_stutter_diagnosis(module, hall_pin)` | Timing analysis across 3 revolutions |
| `test_walking_bits(module)` | Single-bit output test for diagnosing solder joint issues |
| `calibrate_steps_per_rev(module, hall_pin)` | Measure steps/rev using hall sensor over 5 runs |

## Troubleshooting

**Motor stutters or steps backwards in bare step test**
Check power supply ground connections first. An intermittent ground causes
exactly this symptom across all modules and motors. Verify continuity between
Pico GND and motor driver GND with a multimeter.

**Homing times out**
Usually caused by parking inside the sensor window on the previous move.
Ensure `HOME_PARK_FLAP >= 3`. Also check that the hall sensor LED indicates
a clean trigger when the magnet passes.

**Wrong flap displayed**
Run `calibrate_steps_per_rev()` for that module — the motor may have a
different step count than expected. Set `MODULE_STEPS_PER_FLAP[module]`
to the measured value.

**Inconsistent calibration results**
Use the hall sensor calibration (`calibrate_steps_per_rev`) rather than
manual tape marking. Manual visual calibration is unreliable due to the
coarse step increments needed to overcome gearbox stiction.
