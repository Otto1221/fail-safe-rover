# Fail-safe drive-by-wire rover

ECE 3140 final project, Fall 2026. Donglin Liu (dl2358) and Siai Li (sl3635).

[Project website](https://pages.github.coecis.cornell.edu/sl3635/3140-final-project/) · [Video demonstration](https://www.youtube.com/watch?v=s10Qe0E6vfw)

In a drive-by-wire vehicle nothing mechanical connects the controls to the wheels. Every command is data, so the vehicle has to cope when that data stops arriving, arrives corrupted, or the computer handling it freezes. This rover is a small version of that problem. A laptop is the joystick, an NXP FRDM-KL46Z drives two wheel servos and reads an ultrasonic sensor, and the board stops the rover on its own whenever something goes wrong. The laptop never makes a safety decision.

![The rover, labelled](docs/system.png)

## How it works

The laptop sends a CMD frame (speed, steering, and the ARM / E-STOP / CLEAR buttons) 50 times a second over USB serial. That stream is also the heartbeat: if no valid CMD arrives for 100 ms, the rover stops. The rover answers with a STATUS frame 10 times a second, and the laptop only displays what STATUS says.

Everything runs from one main loop on the KL46Z, timed by a 1 ms SysTick:

| Task | How often | What it does |
|---|---|---|
| link | every pass | drains the UART0 receive ring buffer, parses frames, keeps the latest valid CMD |
| sensor | every pass | pings the ultrasonic sensor every 50 ms and collects the echo (TPM2 input capture) |
| safety | 5 ms | the state machine below |
| control | 20 ms | sets the servo pulses (TPM1 PWM, 50 Hz), or holds them at the stop pulse |
| telemetry | 100 ms | sends STATUS and the debug echo frames |

Each task checks in with a small supervisor when it runs. The COP watchdog (256 ms timeout) is only serviced when all five have checked in, so one stuck task is enough to reset the chip.

### Safety states

| State | Wheels | How it gets out |
|---|---|---|
| DISARMED | held at the stop pulse | ARM seen off and then on, with speed and steering near 0 → DRIVING |
| DRIVING | follow the laptop | ARM off → DISARMED |
| OBSTACLE_TURN | spin in place for 3 s (about 180°) | back to DRIVING when the spin ends |
| SAFE_STOP | held at the stop pulse | 0.5 s of good link → DISARMED (then ARM off and on again) |
| LATCHED_FAULT | held at the stop pulse | only CLEAR from the laptop → DISARMED |

The rover never re-arms by itself. After any stop it has to see ARM go off and then on again, so a laptop that is still holding ARM can't make it lurch away when the link comes back.

### Faults

| Code | Cause | Result | Red LED |
|---|---|---|---|
| F01 | no valid CMD for 100 ms | SAFE_STOP | 1 blink |
| F02 | more than 5 bad-CRC frames in 1 s | SAFE_STOP | 2 blinks |
| F03 | sequence number gap | logged only | |
| F04 | obstacle closer than 10 cm while driving forward | OBSTACLE_TURN | |
| F05 | the last reset came from the watchdog | LATCHED_FAULT at boot | 5 blinks |
| F06 | UART hardware error | logged only | |
| F08 | ultrasonic heard no echo (nothing in range) | logged only | |
| F09 | E-STOP pressed | LATCHED_FAULT | 9 blinks |

A single corrupted frame is counted and dropped, even if it claims to be an E-STOP: nothing in a frame with a bad CRC can be trusted. The fault log holds the last 16 faults in RAM that the startup code doesn't clear (the laptop reads the newest four), with a magic number to tell real entries from leftover garbage, so F05 is still there after the watchdog reset. The green LED blips once a second in DISARMED, stays on in DRIVING, and blinks fast in OBSTACLE_TURN.

## Results

The [saved board run](tests/results.md) records five automated passes and one skipped manual test. The firmware estimates neutral PWM timing from its timer counter. The serial-gap and watchdog-silence measurements use the laptop clock.

| Test | Result |
|---|---|
| Link: STATUS at 10 Hz, no CRC errors | 100 STATUS in 10 s, 0 CRC errors either side |
| Heartbeat loss | stopped in 20 of 20 runs; wheels at the stop pulse 20 to 24 ms after the 100 ms deadline |
| Bad CRC | 10 corrupted E-STOP frames counted and ignored; 10 in 0.1 s while driving → SAFE_STOP, F02 |
| Sequence gap | counted once, F03 logged, no stop |
| Watchdog | 3 of 3 hangs reset the chip and came back in LATCHED_FAULT with F05; ARM ignored until CLEAR |
| Obstacle turn | shown separately in the [manual demonstration at 1:21](https://www.youtube.com/watch?v=s10Qe0E6vfw&t=81s). Run with `--manual` to capture a new board result |

## Hardware

- NXP FRDM-KL46Z (MKL46Z256VLL4, Cortex-M0+ at 48 MHz), powered and connected over its "SDA" mini-USB port
- 2 × Feetech FB5311M-360 continuous-rotation servos, powered by their own 4×AA pack (about 6 V)
- HC-SR04 style ultrasonic sensor, 5 V, with a 1 kΩ / 2 kΩ divider on the echo line
- breadboard with a common ground

![Hardware schematic](hardware/schematic.png)

| Signal | Header pin | KL46Z pin | Used as |
|---|---|---|---|
| left servo signal (white) | J1 pin 8 (D3) | PTA12 | TPM1_CH0, 50 Hz PWM |
| right servo signal (white) | J2 pin 2 (D8) | PTA13 | TPM1_CH1, 50 Hz PWM |
| ultrasonic echo, through the divider | J4 pin 6 (A2) | PTB2 | TPM2_CH0 input capture |
| ultrasonic trigger | J4 pin 8 (A3) | PTB3 | GPIO, 10 µs pulse |
| ultrasonic VCC | J3 pin 10 | P5V_USB | 5 V from USB |
| ground | J2 pin 14 | GND | common ground |
| laptop link | mini-USB "SDA" | PTA1 / PTA2 | UART0 via OpenSDA, 115200 baud |
| LEDs (on board) | | PTD5 green, PTE29 red | active low |

Wiring rules we stuck to:

- The +6 V servo rail never touches a board pin.
- Nothing above 3.3 V goes into a KL46Z pin. That's what the echo divider is for (5 V × 2/3 ≈ 3.3 V).
- J3 pin 16 (VIN) is not used; the board runs on USB.
- Switch the servo pack off while flashing, until the new firmware is holding the servos at their stop pulse.

## Building and flashing

The firmware is register-level C with no vendor drivers. It builds as the MCUXpresso project `kl46_rover` (MCUXpresso IDE 25.6): install the FRDM-KL46Z SDK (tested with 2.4.1), import the repository root as an existing project, and build the Debug configuration. The output is `Debug/kl46_rover.axf`.

The project defines `DISABLE_WDOG=0`. Without it, NXP's `SystemInit` writes 0 to `SIM->COPC` to switch the watchdog off, and since that register can only be written once per reset, our own watchdog setup would be silently ignored. Keep that define if you ever recreate the project.

Use MCUXpresso’s P&E OpenSDA debug/flash configuration, or use the helper below on macOS with the IDE at `/Applications/MCUXpressoIDE_25.6.136`:

```sh
tools/flash.sh                 # programs Debug/kl46_rover.axf and starts it
```

## Laptop tools

Python 3.9 or newer:

```sh
python3 -m venv .venv
.venv/bin/pip install -r tools/requirements.txt
```

Drive it with the dashboard:

```sh
.venv/bin/python tools/remote.py              # full screen
.venv/bin/python tools/remote.py --level 30   # start at 30 % speed
.venv/bin/python tools/remote.py --window     # normal window
```

| Key | Does |
|---|---|
| arrow keys | hold to drive; let go for speed 0 |
| A | arm / disarm. After a stop, one press is enough: the remote waits for DISARMED and sends ARM off, then on |
| Space | E-STOP (LATCHED_FAULT, F09) |
| C | clear a latched fault |
| H | pause or resume the heartbeat, to test link loss (F01) |
| X | send one E-STOP frame with a broken CRC (the rover must ignore it) |
| B | send 10 bad-CRC frames in 0.1 s (F02) |
| G | skip 5 sequence numbers (F03) |
| W | make the rover hang on purpose (watchdog reset, F05) |
| F | read the fault log again |
| - / = | speed level down / up |
| Q or Esc | quit |

If the dashboard window freezes for 0.25 s, the remote stops sending the heartbeat instead of repeating the last command, so the rover stops by itself. If the USB cable is pulled, the remote keeps running and reconnects when it's plugged back in.

The other scripts in `tools/` are the checks we ran after each build step: `link_check.py` (frames both ways, CRC and sequence counters), `servo_cal.py` (spin test and stop-pulse calibration), `safety_check.py` (state machine over the real link), and `watchdog_check.py` (hang, reset, F05 latch). `protocol.py --selftest` checks the laptop's encoder against the same vectors as the C tests.

## Tests

Host tests compile the board's pure-C modules (protocol, ring buffer, safety state machine with fake hardware) on the laptop, with the address and undefined-behaviour sanitizers on:

```sh
make -C host_tests
```

On-board tests drive the real rover over USB. Tests 1 to 5 only use speed 0 or a 3 µs nudge off the stop pulse, so the wheels don't visibly move. Test 6 drives the wheels, so put the rover on a box first.

```sh
.venv/bin/python -m pytest tests -v              # tests 1-5
.venv/bin/python -m pytest tests -v --manual     # also test 6 (obstacle turn, needs a hand)
```

Options: `--port /dev/cu.usbmodem...`, `--loss-runs N` (heartbeat-loss repeats, default 20). A full run rewrites `tests/results.md`.

## Link protocol

```
0xAA | ID_hi | ID_lo | LEN (0..8) | SEQ | DATA[LEN] | CRC16_hi | CRC16_lo
```

11-bit CAN-style IDs, an 8-bit sequence number, and CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over ID through DATA. Multi-byte fields are big-endian. The parser resyncs on the next 0xAA after garbage.

| ID | Direction | Rate | Payload |
|---|---|---|---|
| 0x100 CMD | laptop → rover | 50 Hz | int8 speed, int8 steer (−100..100), uint8 flags (bit 0 ARM, bit 1 E-STOP, bit 2 CLEAR) |
| 0x200 STATUS | rover → laptop | 10 Hz | uint8 state, uint8 fault, uint16 distance_mm, uint16 crc_errors, uint16 seq_errors |
| 0x210 LATENCY | rover → laptop | each SAFE_STOP | uint16 time from the stop condition to neutral PWM (ms), uint16 time since the last CMD (ms) |
| 0x300 / 0x301 | both | on request | fault log request / reply (up to 4 codes, newest first) |
| 0x700 INJ_HANG | laptop → rover | tests only | none: the rover hangs so the watchdog has to act |
| 0x701 SET_NEUTRAL | laptop → rover | calibration | uint8 side, uint16 pulse_us |
| 0x7F0 to 0x7F2 | rover → laptop | debug | CMD echo, servo pulses, ultrasonic counters |

## Repository layout

```
source/rover/      rover firmware: main loop, link, safety, servo, ultrasonic, watchdog
source/common/     shared C: clock, UART0, ring buffer, frame parser, CRC, fault log, config.h
source/common/sched/  the course's lab scheduler (not used by the rover's main loop)
host_tests/        C unit tests that run on the laptop
tests/             on-board pytest suite and results.md
tools/             laptop side: remote, link library, protocol, step checks, flash script
hardware/          schematic
docs/              project website
```

`board/`, `CMSIS/`, `drivers/`, `startup/` and `utilities/` are the MCUXpresso SDK files the project was created with.

## Things that caught us out

- The watchdog register can be written once, and NXP's startup code was using that one write to turn the watchdog off. See `DISABLE_WDOG=0` above.
- The moment the code decides to stop isn't the moment the wheels get the stop pulse. The servo timer only takes a new pulse width at the start of its next 20 ms period. The firmware reads the timer counter and adds what's left of the current period before it reports the stop time.
- Pulling the USB cable doesn't test link loss. The board runs on USB power, so pulling it just turns everything off. The remote's H key stops the heartbeat while the board stays powered.
- Both halves passed their tests and the whole thing still felt broken once. After a heartbeat pause, pressing A did nothing, because the key press never reached the rover and it was waiting to see ARM go off first. The firmware was right; we fixed the remote.
- The turn-around is timed, not measured. There's no wheel or heading sensor, so 180° is 3 s of spinning (1.5 s measured about 90° on our floor). Weak batteries make it turn less.

## Changes from the proposal

We proposed two boards talking over CAN. To make the deadline we cut it to one board and a USB serial link to the laptop. We kept the CAN-style message format (11-bit IDs, short payloads, sequence numbers, CRC), so swapping the transport later wouldn't change the safety logic.
