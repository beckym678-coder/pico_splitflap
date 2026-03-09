# splitflap.py
# MicroPython driver for 6-module splitflap display
#
# Hardware:
#   - Raspberry Pi Pico
#   - 3x daisy-chained 74HC595 shift registers (24 output bits, 4 bits per module)
#   - 28BYJ-48 stepper motors (12V DC) with ULN2003 driver boards
#   - 6x hall sensors (active LOW with PULL_UP) for position feedback
#
# Bit mapping: Bit0=IN1, Bit1=IN2, Bit2=IN3, Bit3=IN4 (sequential)
# Shift register order: Module 0 = MSBs (bits 23-20), Module 5 = LSBs (bits 3-0)

from machine import Pin
import time

# ── Pin Definitions ──────────────────────────────────────────────────────────
SR_DATA  = Pin(10, Pin.OUT)
SR_LATCH = Pin(9,  Pin.OUT)
SR_CLOCK = Pin(8,  Pin.OUT)

HALL_0 = Pin(21, Pin.IN, Pin.PULL_UP)
HALL_1 = Pin(20, Pin.IN, Pin.PULL_UP)
HALL_2 = Pin(19, Pin.IN, Pin.PULL_UP)
HALL_3 = Pin(18, Pin.IN, Pin.PULL_UP)
HALL_4 = Pin(17, Pin.IN, Pin.PULL_UP)
HALL_5 = Pin(16, Pin.IN, Pin.PULL_UP)

HALL_PINS = [HALL_0, HALL_1, HALL_2, HALL_3, HALL_4, HALL_5]

# ── Motor Step Sequence (4-step full-step, verified for 28BYJ-48) ─────────────
STEPS = [
    0b1100,  # IN1 + IN2
    0b0110,  # IN2 + IN3
    0b0011,  # IN3 + IN4
    0b1001,  # IN4 + IN1
]

# ── Calibrated Constants ──────────────────────────────────────────────────────
STEPS_PER_REV    = 2048        # measured steps for one full revolution
FLAPS_PER_MODULE = 40          # physical flaps per spool
DEBOUNCE_STEPS   = 5           # steps to confirm hall sensor edge
HOME_PARK_FLAP   = 3           # never park at flap 0 — keeps motor clear of sensor window

# Per-module steps per flap — calibrate each module individually using
# the hall sensor calibration test. Module 0 measured at 52.
# NOTE: motors can vary — always re-calibrate when swapping motors.
MODULE_STEPS_PER_FLAP = [52, 52, 52, 52, 52, 52]

# Per-module home offset in steps — tune if hall sensor triggers at
# wrong flap position. Positive = shift forward, negative = shift back.
MODULE_HOME_OFFSET = [0, 0, 0, 0, 0, 0]

# Persistent step sequence index per module — prevents backwards step
# artifact when step sequence resets between goto_flap calls.
# NOTE: 52 steps % 4 = 0, so idx will always return to same value per flap,
# but this is kept for correctness when step counts change.
MODULE_STEP_IDX = [0, 0, 0, 0, 0, 0]

# ── Flap Character Map ────────────────────────────────────────────────────────
# Flaps 0-2 = blank, Flap 3=A ... Flap 28=Z, Flap 29=1 ... Flap 38=0, Flap 39=blank
FLAP_CHARS = '   ABCDEFGHIJKLMNOPQRSTUVWXYZ1234567890 '
assert len(FLAP_CHARS) == 40, "FLAP_CHARS must have exactly 40 characters"

# Build reverse lookup — first occurrence wins, so blank maps to flap 0
CHAR_TO_FLAP = {}
for _idx, _char in enumerate(FLAP_CHARS):
    if _char not in CHAR_TO_FLAP:
        CHAR_TO_FLAP[_char] = _idx


# ── Shift Register ────────────────────────────────────────────────────────────
def sr_write(data_24bit: int):
    """Write 24 bits to the daisy-chained shift registers."""
    SR_LATCH.low()
    for i in range(23, -1, -1):
        SR_CLOCK.low()
        SR_DATA.value((data_24bit >> i) & 1)
        SR_CLOCK.high()
    SR_LATCH.high()
    SR_LATCH.low()


def set_module(module: int, pattern: int):
    """Write a 4-bit coil pattern to a specific module (0-5)."""
    shift = (5 - module) * 4
    sr_write((pattern & 0xF) << shift)


# ── Hall Sensor ───────────────────────────────────────────────────────────────
def hall_triggered(pin: Pin) -> bool:
    """Return True if hall sensor is triggered (active LOW with PULL_UP)."""
    return not pin.value()


# ── Character / Flap Helpers ──────────────────────────────────────────────────
def char_to_flap(char: str) -> int:
    """Convert a character to its flap index."""
    return CHAR_TO_FLAP.get(char.upper(), 0)


def flap_to_char(flap: int) -> str:
    """Convert a flap index to its character."""
    return FLAP_CHARS[flap % FLAPS_PER_MODULE]


# ── Core Motor Functions ──────────────────────────────────────────────────────
def home_motor(module: int, hall_pin: Pin, delay_ms: int = 2) -> bool:
    """
    Home a module using the hall sensor falling edge as reference.

    Phase 1: If already inside trigger window, step out first (EXIT_TIMEOUT=200).
    Phase 2: Fresh SEARCH_TIMEOUT budget to find confirmed falling edge.
    After confirmed edge: apply MODULE_HOME_OFFSET, then advance to HOME_PARK_FLAP
    so the motor never parks inside the sensor window.

    Returns True on success, False on timeout.
    """
    print(f"  Homing module {module}...")
    idx = MODULE_STEP_IDX[module]

    # Phase 1: exit trigger window if already inside it
    if hall_triggered(hall_pin):
        print(f"  Starting inside trigger window — stepping out first...")
        EXIT_TIMEOUT = 200
        for step in range(EXIT_TIMEOUT):
            set_module(module, STEPS[idx % 4])
            time.sleep_ms(delay_ms)
            idx = (idx + 1) % 4
            if not hall_triggered(hall_pin):
                print(f"  Exited trigger window after {step + 1} steps")
                break
        else:
            print(f"  ⚠ Could not exit trigger window — check magnet and sensor")
            set_module(module, 0)
            MODULE_STEP_IDX[module] = idx % 4
            return False

    # Phase 2: find next falling edge — fresh independent budget
    SEARCH_TIMEOUT = STEPS_PER_REV + 256
    hall_was_high = False
    print(f"  Starting edge search, timeout={SEARCH_TIMEOUT} steps, "
          f"hall state={hall_triggered(hall_pin)}")

    for step in range(SEARCH_TIMEOUT):
        set_module(module, STEPS[idx % 4])
        time.sleep_ms(delay_ms)
        idx = (idx + 1) % 4

        currently_triggered = hall_triggered(hall_pin)

        if currently_triggered:
            hall_was_high = True
            if step % 100 == 0:
                print(f"  Sensor triggered at step {step}")

        if hall_was_high and not currently_triggered:
            confirmed = True
            for _ in range(DEBOUNCE_STEPS):
                set_module(module, STEPS[idx % 4])
                time.sleep_ms(delay_ms)
                idx = (idx + 1) % 4
                if hall_triggered(hall_pin):
                    confirmed = False
                    hall_was_high = True
                    break
            if confirmed:
                print(f"  ✓ Falling edge found after {step + 1} steps")

                # Apply per-module offset
                offset = MODULE_HOME_OFFSET[module]
                if offset != 0:
                    print(f"  Applying home offset: {offset} steps...")
                    for _ in range(abs(offset)):
                        set_module(module, STEPS[idx % 4])
                        time.sleep_ms(delay_ms)
                        idx = (idx + 1) % 4

                # Advance to park flap — never leave motor at flap 0
                park_steps = HOME_PARK_FLAP * MODULE_STEPS_PER_FLAP[module]
                print(f"  Advancing to park flap {HOME_PARK_FLAP}...")
                for _ in range(park_steps):
                    set_module(module, STEPS[idx % 4])
                    time.sleep_ms(delay_ms)
                    idx = (idx + 1) % 4

                print(f"  ✓ Home complete")
                MODULE_STEP_IDX[module] = idx % 4
                set_module(module, 0)
                return True

    print(f"  ✗ Homing timed out")
    MODULE_STEP_IDX[module] = idx % 4
    set_module(module, 0)
    return False


def goto_flap(module: int, current_flap: int, target_flap: int,
              hall_pin: Pin = None, delay_ms: int = 2) -> int:
    """
    Advance forward only to target flap.

    If hall_pin is provided and we cross home (flap 0), uses the hall sensor
    falling edge as an exact reference point, then steps to target from there.
    Never parks at flap 0 — always advances to at least HOME_PARK_FLAP.

    Returns the new current flap position.
    """
    if target_flap == current_flap:
        return current_flap

    flaps_forward = (target_flap - current_flap) % FLAPS_PER_MODULE
    crosses_home  = (current_flap + flaps_forward) >= FLAPS_PER_MODULE
    steps_per_flap = MODULE_STEPS_PER_FLAP[module]

    print(f"  Module {module}: '{flap_to_char(current_flap)}' → "
          f"'{flap_to_char(target_flap)}' "
          f"(flap {current_flap} → {target_flap})")

    idx = MODULE_STEP_IDX[module]

    if crosses_home and hall_pin is not None:
        # ── Phase 1: step until confirmed falling edge ────────────────
        max_steps = STEPS_PER_REV + 256
        hall_was_high = hall_triggered(hall_pin)
        phase1_steps = 0
        found_home = False

        for step in range(max_steps):
            set_module(module, STEPS[idx % 4])
            time.sleep_ms(delay_ms)
            idx = (idx + 1) % 4
            phase1_steps += 1

            currently_triggered = hall_triggered(hall_pin)

            if hall_was_high and not currently_triggered:
                confirmed = True
                for _ in range(DEBOUNCE_STEPS):
                    set_module(module, STEPS[idx % 4])
                    time.sleep_ms(delay_ms)
                    idx = (idx + 1) % 4
                    phase1_steps += 1
                    if hall_triggered(hall_pin):
                        confirmed = False
                        hall_was_high = True
                        break
                if confirmed:
                    print(f"    ↓ Hall falling edge confirmed after "
                          f"{phase1_steps} steps — resetting to flap 0")
                    found_home = True
                    break

            hall_was_high = currently_triggered

        if not found_home:
            print(f"  ⚠ Warning: hall sensor edge not detected — "
                  f"falling back to step count")
            remaining = target_flap * steps_per_flap
            for _ in range(remaining):
                set_module(module, STEPS[idx % 4])
                time.sleep_ms(delay_ms)
                idx = (idx + 1) % 4
            MODULE_STEP_IDX[module] = idx % 4
            set_module(module, 0)
            return target_flap

        # ── Phase 2: step from confirmed flap 0 to target ─────────────
        # Never park at flap 0 — always advance to at least HOME_PARK_FLAP
        park_flap = max(target_flap, HOME_PARK_FLAP)
        remaining_steps = (park_flap * steps_per_flap) + MODULE_HOME_OFFSET[module]

        if remaining_steps > 0:
            print(f"    Stepping {remaining_steps} steps to flap {park_flap}...")
            for _ in range(remaining_steps):
                set_module(module, STEPS[idx % 4])
                time.sleep_ms(delay_ms)
                idx = (idx + 1) % 4

        MODULE_STEP_IDX[module] = idx % 4
        set_module(module, 0)
        return target_flap  # return intended target, not park_flap

    else:
        # ── No home crossing — pure step count ────────────────────────
        steps = flaps_forward * steps_per_flap
        for _ in range(steps):
            set_module(module, STEPS[idx % 4])
            time.sleep_ms(delay_ms)
            idx = (idx + 1) % 4

        MODULE_STEP_IDX[module] = idx % 4
        set_module(module, 0)
        return target_flap


def display_char(module: int, char: str, current_flap: int,
                 hall_pin: Pin = None, delay_ms: int = 2) -> int:
    """Display a character on a module. Returns new flap position."""
    target = char_to_flap(char)
    return goto_flap(module, current_flap, target, hall_pin, delay_ms)


def steps_to_flap(current_flap: int, target_flap: int) -> int:
    """Calculate forward steps needed to reach target flap."""
    if target_flap == current_flap:
        return 0
    return ((target_flap - current_flap) % FLAPS_PER_MODULE)


# ── Test Functions ────────────────────────────────────────────────────────────
def test_single_motor(module: int = 0, delay_ms: int = 2):
    """Raw step test — one full revolution then flap-by-flap advance."""
    print(f"\n[TEST] Single motor — Module {module}")
    print("Phase 1: one full revolution (2048 steps)\n")

    idx = 0
    for _ in range(STEPS_PER_REV):
        set_module(module, STEPS[idx % 4])
        time.sleep_ms(delay_ms)
        idx = (idx + 1) % 4
    set_module(module, 0)

    print("Phase 2: flap by flap\n")
    current_flap = 0
    for i in range(FLAPS_PER_MODULE):
        target = (i + 1) % FLAPS_PER_MODULE
        current_flap = goto_flap(module, current_flap, target, delay_ms=delay_ms)
        print(f"  Flap {target:2d} ({flap_to_char(target)})")
        time.sleep_ms(200)


def test_manual_char_advance(module: int = 0, hall_pin: Pin = None,
                              delay_ms: int = 2):
    """
    Interactive test — advance flap by flap or jump to a character.
    Enter = advance one flap
    Letter/digit = jump to that character
    h = re-home
    q = quit
    """
    print(f"\n[TEST] Manual character advance — Module {module}")
    print("Enter = next flap | letter/digit = jump to char | h = home | q = quit\n")

    current_flap = 0

    if hall_pin is not None:
        if not home_motor(module, hall_pin, delay_ms):
            print("Homing failed — starting at flap 0")

    while True:
        user = input(f"  [{flap_to_char(current_flap)} / flap {current_flap}] > ").strip()

        if user == 'q':
            set_module(module, 0)
            break
        elif user == 'h' and hall_pin is not None:
            home_motor(module, hall_pin, delay_ms)
            current_flap = HOME_PARK_FLAP
        elif user == '':
            target = (current_flap + 1) % FLAPS_PER_MODULE
            current_flap = goto_flap(module, current_flap, target,
                                      hall_pin, delay_ms)
            print(f"  → flap {current_flap} ({flap_to_char(current_flap)})")
        elif len(user) == 1 and user.upper() in CHAR_TO_FLAP:
            current_flap = display_char(module, user, current_flap,
                                         hall_pin, delay_ms)
            print(f"  → flap {current_flap} ({flap_to_char(current_flap)})")
        else:
            print(f"  Unknown input: '{user}'")


def test_homing(module: int = 0, hall_pin: Pin = None, delay_ms: int = 2):
    """Test homing reliability — attempt 3 consecutive homes."""
    print(f"\n[TEST] Homing reliability — Module {module}")

    if hall_pin is None:
        print("No hall pin provided")
        return

    for attempt in range(3):
        print(f"\nAttempt {attempt + 1}/3:")
        success = home_motor(module, hall_pin, delay_ms)
        if not success:
            print(f"  ✗ Attempt {attempt + 1} failed")
            return
        time.sleep_ms(500)

    print("\n✓ All 3 homing attempts succeeded")


def test_hall_sensor(hall_pin: Pin = HALL_0, duration_s: int = 10):
    """Live hall sensor monitor — watch for triggers over duration_s seconds."""
    print(f"\n[TEST] Hall sensor monitor ({duration_s}s)")
    print("Move magnet past sensor — watching for triggers...\n")

    end = time.time() + duration_s
    last_state = hall_triggered(hall_pin)
    transitions = 0

    while time.time() < end:
        state = hall_triggered(hall_pin)
        if state != last_state:
            transitions += 1
            label = "TRIGGERED" if state else "released"
            print(f"  [{transitions}] Sensor {label}")
            last_state = state
        time.sleep_ms(10)

    print(f"\nDone. {transitions} transitions detected.")


def test_stutter_diagnosis(module: int = 0, hall_pin: Pin = HALL_0,
                            delay_ms: int = 2, runs: int = 3):
    """
    Timing analysis across multiple revolutions.
    Flags any flap that takes >1.5x expected time as a stutter.
    Home-crossing flaps (target=0) are excluded as they legitimately
    take longer due to hall sensor detection.
    """
    print(f"\n[TEST] Stutter diagnosis — Module {module}")
    print(f"Running {runs} full revolutions, logging step timing\n")

    steps_per_flap = MODULE_STEPS_PER_FLAP[module]

    for run in range(runs):
        print(f"Revolution {run + 1}/{runs}:")

        if not home_motor(module, hall_pin, delay_ms):
            print("Homing failed")
            return

        current_flap = 0
        stutter_flaps = []

        for flap in range(FLAPS_PER_MODULE):
            target = (flap + 1) % FLAPS_PER_MODULE

            start = time.ticks_ms()
            current_flap = goto_flap(module, current_flap, target,
                                      hall_pin, delay_ms)
            elapsed = time.ticks_diff(time.ticks_ms(), start)

            expected = steps_per_flap * delay_ms
            ratio = elapsed / expected

            # Home crossing flaps legitimately take longer — exclude from check
            is_home_crossing = (target == 0)

            if ratio > 1.5 and not is_home_crossing:
                stutter_flaps.append(target)
                print(f"  *** Flap {target:2d} ({flap_to_char(target)}): "
                      f"{elapsed}ms vs expected {expected}ms "
                      f"— SLOW x{ratio:.1f}")
            else:
                print(f"  Flap {target:2d} ({flap_to_char(target)}): "
                      f"{elapsed}ms ✓")

        if stutter_flaps:
            print(f"\n  Slow flaps this run: {stutter_flaps}")
        else:
            print(f"\n  No stutters detected this run ✓")
        print()

    print("Diagnosis complete.")
    print("If slow flaps repeat at same positions across runs → mechanical")
    print("If slow flaps are random across runs → software/electrical")


def test_bare_steps(module: int = 0, revolutions: int = 4, delay_ms: int = 2):
    """
    Bare minimum step test — no flap logic, no hall sensor.
    Use this to isolate hardware issues from software issues.
    Watch for any visible backwards step or pause.
    """
    total_steps = STEPS_PER_REV * revolutions
    print(f"\n[TEST] Bare step test — Module {module}")
    print(f"{revolutions} revolutions = {total_steps} steps")
    print("Watch for any backwards step or pause\n")

    idx = 0
    for _ in range(total_steps):
        set_module(module, STEPS[idx % 4])
        time.sleep_ms(delay_ms)
        idx = (idx + 1) % 4
    set_module(module, 0)
    print("Done.")


def calibrate_steps_per_rev(module: int = 0, hall_pin: Pin = HALL_0,
                              runs: int = 5, delay_ms: int = 2):
    """
    Measure steps per revolution using hall sensor falling edge.
    Runs consecutive revolutions and averages the results.
    A spread under 50 between min/max indicates a reliable measurement.
    """
    print(f"\n[CALIBRATION] Steps per revolution — Module {module}")
    print(f"Measuring over {runs} consecutive revolutions\n")

    idx = 0

    def _find_falling_edge(timeout: int = 4096) -> int:
        nonlocal idx
        hall_was_high = False
        for step in range(timeout):
            set_module(module, STEPS[idx % 4])
            time.sleep_ms(delay_ms)
            idx = (idx + 1) % 4

            currently_triggered = hall_triggered(hall_pin)
            if currently_triggered:
                hall_was_high = True

            if hall_was_high and not currently_triggered:
                confirmed = True
                for _ in range(DEBOUNCE_STEPS):
                    set_module(module, STEPS[idx % 4])
                    time.sleep_ms(delay_ms)
                    idx = (idx + 1) % 4
                    if hall_triggered(hall_pin):
                        confirmed = False
                        hall_was_high = True
                        break
                if confirmed:
                    return step + 1
        return -1

    # Exit window if needed
    if hall_triggered(hall_pin):
        for _ in range(200):
            set_module(module, STEPS[idx % 4])
            time.sleep_ms(delay_ms)
            idx = (idx + 1) % 4
            if not hall_triggered(hall_pin):
                break

    results = []
    for run in range(runs):
        steps = _find_falling_edge()
        if steps == -1:
            print(f"  Revolution {run + 1}: TIMED OUT")
        else:
            results.append(steps)
            print(f"  Revolution {run + 1}: {steps} steps")

    set_module(module, 0)

    if results:
        avg   = round(sum(results) / len(results))
        rounded = round(avg / 4) * 4
        print(f"\nResults:          {results}")
        print(f"Average:          {avg}")
        print(f"Rounded to x4:    {rounded}")
        print(f"Steps per flap:   {rounded // 40}")
        print(f"Remainder:        {rounded % 40}")
        print(f"Spread (max-min): {max(results) - min(results)}")
        print(f"\nSet MODULE_STEPS_PER_FLAP[{module}] = {rounded // 40}")


def test_walking_bits(module: int = 0, hold_ms: int = 500):
    """
    Walk a single bit through all 4 coil outputs.
    Use with 4 LEDs on the module outputs to diagnose solder joint issues.
    Watch for any LED that flickers, is dim, or fails to light.
    """
    print(f"\n[TEST] Walking bit test — Module {module}")
    print("Each LED should light cleanly and solidly in sequence")
    print("Flickering or dim = marginal solder joint on that pin")
    print("Press Ctrl+C to stop\n")

    try:
        while True:
            for bit in range(4):
                pattern = 1 << bit
                print(f"  Bit {bit} (pattern {pattern:04b}) — IN{bit + 1}")
                set_module(module, pattern)
                time.sleep_ms(hold_ms)
            set_module(module, 0)
            time.sleep_ms(200)
    except KeyboardInterrupt:
        set_module(module, 0)
        print("\nStopped.")
