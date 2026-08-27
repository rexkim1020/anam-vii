# ANAM-VII — Second-Stage Flight Software

MicroPython flight software for the second stage of **ANAM-VII**, a two-stage sounding rocket
built by **GOROCKET**, the Korea University rocketry team.

Two revisions flew during the 2026 test campaign, and both are here as they were flown. Rev 1 is
a single-file superloop; Rev 2 is a modular rewrite built around the root-cause analysis of the
Rev 1 launch-pad anomaly.

Hardware, schematics, PCB layout and the flight-data analysis live in
**[anam-vii-avionics](https://github.com/rexkim1020/anam-vii-avionics)**.

Target: Raspberry Pi Pico (RP2040), MicroPython.

---

## Layout

```
rev1/
  main.py        single-file flight logic, June 2026
  bmp280.py      minimal BMP280 driver
  sdcard.py      SD card SPI driver

rev2/
  boot.py        forces actuators to a safe state before main.py runs
  config.py      all pin assignments and flight timing constants
  hal.py         hardware abstraction — isolates the optocoupler inversion
  main.py        flight state machine, single-core superloop
  wt901.py       WT901 IMU parser + gyro-integrated tilt estimate
  bmp581.py      BMP581 barometer driver
  storage.py     SD logging + brownout state recovery
  sdcard.py      SD card SPI driver
  tools/
    servo_test.py    interactive per-servo angle testing
    tilt_test.py     live tilt readout for threshold checking
    buzzer_test.py   buzzer path isolation
```

---

## Rev 1 — June 2026

A single `main.py` holding pin setup, sensor parsing, logging and flight sequencing in one
superloop, with a five-stage counter (`STAGE = 1..5`).

Launch detection is the part that matters, because it is what failed:

```python
if umb_safety.value() == 1:   # STAGE 1 -> 2
if umb_launch.value() == 1:   # STAGE 2 -> 3, treated as launch
```

**One pin reading high is sufficient to declare launch.** There is no debounce, no altitude
condition, and no corroboration from any other sensor. Second-stage ignition is then gated only
on time:

```python
cond_ignite_1 = stage3_burnout_detected and (now - burnout_time) >= 1000
cond_ignite_2 = time_since_launch >= 8000
```

No altitude gate at all. Ignition drive is active-high — `relay_ignite.value(1)` fires.

During pad installation the safety-pin umbilical went open-circuit. The firmware took that as
launch and ran the sequence, and the second stage lit on the rail. The full hardware and
firmware analysis is in the
[avionics repository](https://github.com/rexkim1020/anam-vii-avionics).

Logging only begins at `STAGE >= 2`, so nothing from the pad is recorded.

---

## Rev 2 — July 2026

Rewritten as separate modules so that the parts that are easy to get wrong are isolated in one
place each.

### `boot.py` — the earliest thing that runs

Rev 2 drives its servos and igniter through 6N137 optocouplers, which invert. A Pico pin left in
its power-on high-impedance state lets the optocoupler output go high, which turns the ignition
relay **on**. `boot.py` runs before `main.py` and pins every actuator line to its safe level
immediately.

It cannot cover the gap between power-up and `boot.py` executing. That window is handled
procedurally instead: the ignition switch (J3) stays off until initialisation has completed.

### `hal.py` — the inversion lives here and nowhere else

Every optocoupler-inverted line is wrapped so the flight logic reads as intent:

```python
igniter.on()      # drives GP27 low
servo_para.release()
```

`Servo._write_us()` inverts the pulse before it reaches the PWM peripheral, because the standard
positive servo pulse arrives at the servo only if the GPIO emits its complement. Keeping this in
one file is deliberate: an inversion mistake in the flight logic would be a firing hazard.

### `config.py` — every number in one place

Pin map, servo angles, and all flight timing. Values are named rather than inlined, so the
state machine reads as logic and tuning happens in one file.

### `main.py` — the state machine

Single-core superloop. `_thread` was avoided after dual-core allocation and GC together proved
capable of hanging the interpreter; each loop iteration is wrapped in `try/except` so no single
fault stops the vehicle logic.

| Mode | State | Leaves when |
|---|---|---|
| 0 | On pad, both umbilicals connected | either umbilical releases |
| 1 | One umbilical released | both released and held for `UMB_DEBOUNCE_MS` (1 s) → `launch_t0` set, tilt zeroed |
| 2 | Ascending, waiting to ignite stage 2 | ignition conditions met, or an abort fires |
| 3 | Post-ignition, waiting for recovery | parachute commanded, then `SERVO_SETTLE_MS` |
| 4 | Descending under parachute | CanSat release window, recovery beacon |

Reconnecting both umbilicals in Mode 1 returns to Mode 0, so an aborted test does not leave the
vehicle armed.

**Ignition** requires altitude above `IGNITE_ALT_GATE_M` **and** a healthy barometer, plus
either detected burnout + 1 s, or a 3 s backup timer from `launch_t0`.

**Aborts** available from Mode 2 without ignition: tilt beyond 45° held 300 ms (armed only 2 s
after launch), barometer failure at launch + 15 s, and an unconditional backstop at launch + 20 s.
A tilt-triggered parachute suppresses CanSat release — an uncontrolled attitude is not a state
to eject a second body into.

### `wt901.py` — checksum-validated, gyro-integrated tilt

Frames are rejected unless the WitMotion checksum matches. Rev 1 did not check, and a corrupted
frame decoding as a false −1 g reading is exactly the kind of input that fires an igniter.

Tilt is integrated from the two lateral gyro axes rather than derived from the accelerometer,
because accelerometer-based attitude is meaningless under thrust or in freefall. It is zeroed at
`launch_t0`.

### `storage.py` — logging, and state that survives a brownout

CSV logging at 50 Hz. The SD card is explicitly not flight-critical: failures are swallowed and
flagged, and the vehicle flies without it.

Flight state is also written to two alternating slots, each with a sequence number and checksum,
into pre-allocated fixed-size files opened `r+b` and overwritten in place so that FAT metadata is
never touched. On boot the valid slot with the highest sequence number is adopted, so a brownout
mid-flight does not restart the vehicle in Mode 0.

---

## Flight results

Rev 1 ignited its second stage on the launch pad during setup.

Rev 2 flew on 31 July 2026. The avionics met its requirements — no false trigger on the pad,
correct mode sequencing, ignition command issued, parachute deployed, continuous logging through
an off-nominal descent. The vehicle itself did not: propellant condition left it far short of its
intended trajectory, the stages did not separate cleanly, and it descended under a still-venting
motor.

The recovered flight log, the profile plot and the analysis — including two findings that came
out of the data, that the burnout detector never fired and that the attitude estimate updates far
more slowly than the log rate — are in the
[avionics repository](https://github.com/rexkim1020/anam-vii-avionics).

---

## Known limitations

**The burnout threshold is set for a regime this vehicle did not enter.** `BURNOUT_ACCEL_G` is
−1.0 g on the axial axis, but a coasting vehicle in near-freefall reads close to zero. Axial
acceleration reached a minimum of −0.53 g across the entire Rev 2 flight, so burnout was never
detected and every burnout-gated path fell through to its backup timer.

**The altitude gate depends on remembering to restore it.** `IGNITE_ALT_GATE_M` is lowered to 0
for bench testing and must be set back to 10 m before flight, enforced only by a comment. That
is the same class of single-point dependency that caused the Rev 1 anomaly, and it should become
a separate bench configuration or a startup assertion.

**Loop timing is not deterministic.** Median logging interval is 21 ms, but SD writes and garbage
collection stretch it past 50 ms nineteen times and to 177 ms once. Any hold-based criterion —
including the 300 ms tilt abort — therefore rests on very few fresh samples.

---

## Notes

Student competition hardware, not a qualified flight system. The ignition and arming paths should
be treated as a starting point for your own review, not as a validated reference.

The second-stage avionics and this firmware were my responsibility. Propulsion, structures and
recovery hardware belonged to other sections of GOROCKET.
