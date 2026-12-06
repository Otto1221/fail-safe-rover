# ECE 3140 Final Project: Fail-Safe Drive-by-Wire Rover (one-board version)

Team: Donglin Liu (dl2358), Siai Li (sl3635). **Due Sun Dec 6, 2026. Code not started as of Sat Dec 5, 2:30 pm.** Check the exact submission time on Canvas.
Split: Donglin = protocol, link, safety logic, watchdog. Siai = servos, ultrasonic, chassis, video. Both = tests and website.

## How to work with me (read first)
- I'm new to embedded. When you touch a peripheral register, add a one-line comment on what the bits do and which reference-manual section it comes from.
- Work in small steps. After each step, tell me exactly what to flash, what to wire, and what I should see (LED, serial output, wheel motion). Do not write the whole project at once.
- We have about one day. **Always get the current step working before adding anything.** If a step takes more than its time box, tell me and propose a cut.
- Register-level C on the KL46Z with CMSIS `MKL46Z4.h` and the MCUXpresso startup/system files. No NXP SDK peripheral drivers (fsl_*) unless I say the course allows them. Graded work is the computation on the board.
- If you are not sure about a pin, register, or bit, say so and tell me where to check (KL46 reference manual, FRDM-KL46Z schematic). Do not guess silently.

## The system
```
 LAPTOP (Python: tools/remote.py)              ROVER (one FRDM-KL46Z)
 arrow keys -> speed, steer                     2 Feetech servos via TPM PWM (50 Hz)
 A = arm, Space = e-stop, C = clear fault       ultrasonic via TPM input capture
 sends CMD frame at 50 Hz (= heartbeat)         protocol parser, CRC-16, sequence check
 shows STATUS from rover                        heartbeat timeout -> fail-safe stop
 pytest runs fault-injection tests              COP watchdog, fault log, LED fault display
        |________ USB serial (OpenSDA = UART0, 115200 8N1) ________|
```
The laptop is only the input device, like the remote board would have been. **All decisions (safety, timing, control, fault handling) happen on the KL46Z. Never move logic to the laptop.**

## Course requirements (Lecture 18) and how we meet them
No formal rubric published. If one appears on Canvas/Ed, add it here and re-check every line.

| Requirement | How we meet it |
|---|---|
| Graded on compute done on the KL46Z | Protocol parsing, CRC, safety state machine, PWM, input capture, distance math, watchdog supervisor, fault log all run on the board |
| Networking with other devices allowed | Board talks to the laptop over a framed serial protocol |
| Use ideas from class | Interrupts, circular buffers, ISR critical sections (no locks in ISRs), our lab scheduler and locks, watchdog |
| 3+ weeks / 2-3 labs of work | Yes |
| Code in team COE/CIS GitHub repo | This repo |
| Website from the repo | `docs/index.md` via GitHub Pages: design, block diagram, results table, video, changes list |
| Video (official spec, Dec 5) | **3 to 5 minutes.** Must contain: title and names of all team members; brief introduction and system overview; functionality (show that it works); brief discussion of the implementation (show *how* it works, including tricky details). Post as an unlisted YouTube video, embed it on the website, keep it watchable until June. Our demos: link loss (H) -> rover stops; obstacle turn-around; watchdog reset recovery; bad CRC / SEQ gap |

### Changes from our submitted proposal (put these on the website)
- **One board, laptop as the remote**, instead of two KL46Z boards on a bus. Reduces integration risk given our timeline. The board still enforces every safety rule; the laptop only sends speed and steer.
- **USB serial instead of CAN.** The protocol keeps CAN-style 11-bit IDs and 8-byte payloads, so it can move to MCP2515 CAN later without changes above the driver.
- **Ultrasonic instead of VL53L0X ToF** (a stated fallback). VL53L0X stays a stretch goal.
- **INA219 overcurrent shutoff dropped** (no sensor).
- **CAN bus-off recovery replaced** by serial error detection (UART framing/overrun/noise flags, CRC, sequence gaps) and resync after reconnect.
- **Continuous-rotation servos instead of DC motors + TB6612.**
- **Tilt control and remote LCD dropped** (no remote board). Fault codes shown with LED blink patterns, segment LCD if time.
- **Stop timing measured on the board** (ms timestamps) instead of with a logic analyzer.

## Existing lab code to reuse
Find these on my laptop and **copy** them into `common/sched/` (never move or edit the originals):
- `3140.s` (course assembly: context switch / PIT handler). Do not rewrite.
- `3140_concurrency.h` (course process/lock API). Keep the API.
- Our scheduler `.c` file (process create/select, PIT preemption, cleanup) and our lock files (spin + blocking locks, FIFO wait queue).
- Search by name, and by content (`process_create`, `process_select`, `lock_acquire`, `PIT_IRQHandler`). Look in the MCUXpresso workspace (often `~/Documents/MCUXpressoIDE_*/workspace/`), `~/Documents`, `~/Downloads`, `~/Desktop`, and folders with `3140`, `lab4`, `lab5` or `ECE` in the name.
- Several labs may have copies. Show me the candidates with paths and modified dates and wait for me to pick (the latest lab with locks and the FIFO wait queue).
- Then read them and summarize: which interrupts/timers they own (PIT? SysTick?), the process/lock API, and how a task is created. Plan around that.

## Hardware
| Item | Notes |
|---|---|
| FRDM-KL46Z | MKL46Z256VLL4, Cortex-M0+, 48 MHz, no FPU |
| 2× Feetech FB5311M-360 feedback servos + wheels | 4 wires. 3-pin plug: **black GND, red V+ (servo 4×AA pack, ~6 V), white = PWM signal** to a TPM pin. Separate 1-pin **orange = position feedback output**: leave unconnected for now (stretch: wheel odometry, but measure its voltage first). Confirm continuous rotation in step 2 |
| Ultrasonic (HC-SR04 style) | VCC, Trig, Echo, GND. Echo through 1k/2k divider to a 3.3 V pin unless it runs at 3.3 V VCC |
| VL53L0X V2 | Stretch only |
| 4×AA packs | Servo pack to servos only. Board on USB (it's tethered anyway) or a 4×AA pack into VIN. **All grounds common.** |

**Pin map we wired (verify the ALT mux in the KL46 reference manual before configuring; if one is wrong, tell me which wire to move):**
| Signal | Header pin (Arduino name) | KL46Z pin | Function |
|---|---|---|---|
| Left servo signal (white wire) | J1 pin 8 (D3) | PTA12 | TPM1_CH0 (ALT3), PWM 50 Hz |
| Right servo signal (white wire) | J2 pin 2 (D8) | PTA13 | TPM1_CH1 (ALT3), PWM 50 Hz |
| Ultrasonic Echo (via 1k/2k divider) | J4 pin 6 (A2) | PTB2 | TPM2_CH0 (ALT3), input capture |
| Ultrasonic Trig | J4 pin 8 (A3) | PTB3 | GPIO output |
| Ultrasonic VCC | J3 pin 10 | P5V_USB | board must be on USB |
| GND to breadboard | J3 pin 12/14 or J2 pin 14 | GND | common ground |
| Laptop link | mini-USB marked "SDA" | PTA1/PTA2 | UART0 via OpenSDA |
The course's green "ECE3140" LED shield sits on J3. Either take 5V/GND from its 5V/GND holes, or remove it while building.

### Full wiring (as built; also use this for the website block diagram)
Header numbering: hold the board LCD-up, USB-down. Even pins are the outer column (board edge) of each header; pin 1 is the square pad.
```
 SERVO 4xAA PACK (~6 V)
   red  ──────────────► breadboard + rail
   black ─────────────► breadboard − rail

 LEFT SERVO (3-pin plug)            RIGHT SERVO (3-pin plug)
   red   ─► + rail                    red   ─► + rail
   black ─► − rail                    black ─► − rail
   white ─► J1 pin 8  (PTA12)         white ─► J2 pin 2  (PTA13)
   orange (1-pin) ─► NOT CONNECTED    orange (1-pin) ─► NOT CONNECTED

 ULTRASONIC SENSOR
   VCC  ─► J3 pin 10 (P5V_USB, 5 V from USB)
   GND  ─► − rail
   Trig ─► J4 pin 8  (PTB3)
   Echo ─► [1 kΩ] ─► node X ─► [2 kΩ] ─► − rail
                     node X ─► J4 pin 6 (PTB2)      (5 V × 2/3 ≈ 3.3 V)

 FRDM-KL46Z
   GND  J2 pin 14 (or J3 pin 12/14) ─► − rail      (common ground: REQUIRED)
   mini-USB "SDA" ─► laptop (power + UART0 link)
```
Rules:
- Servo + rail (6 V) never touches any board pin. Servo power comes only from the 4×AA pack.
- Nothing above 3.3 V on any KL46Z I/O pin (that's why Echo has the divider).
- Do not use J3 pin 16 (P5-9V_VIN) for anything in this build.
- Turn the servo pack off while flashing, until code that holds the servos at neutral is running.

FRDM-KL46Z facts to verify against the schematic:
- UART0 = OpenSDA USB serial (PTA1 RX, PTA2 TX). This is our link to the laptop.
- LEDs: green PTD5, red PTE29 (active low). Buttons: SW1 PTC3, SW3 PTC12.
- Check the SystemInit clock config before setting UART baud and TPM prescalers.

## Link protocol (common/protocol)
Binary frames over UART0, 115200 8N1:
```
0xAA | ID_hi | ID_lo | LEN (0..8) | SEQ | DATA[LEN] | CRC16_hi | CRC16_lo
```
- 11-bit ID. CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over ID..DATA.
- SEQ increments per sender, wraps at 255. A gap is a sequence error.
- Byte-at-a-time parser state machine. On bad LEN or CRC: drop, count, resync by hunting for the next 0xAA.
- **No ASCII on this port.** Everything, including debug and test commands, is a frame (the laptop decodes and prints).

| ID | Dir | Rate | Payload |
|---|---|---|---|
| 0x100 CMD | laptop -> rover | 50 Hz | int8 speed (-100..100), int8 steer (-100..100), uint8 flags (bit0 ARM, bit1 ESTOP, bit2 CLEAR_FAULT) |
| 0x200 STATUS | rover -> laptop | 10 Hz | uint8 state, uint8 active_fault, uint16 distance_mm, uint16 crc_errors, uint16 seq_errors |
| 0x210 LATENCY | rover -> laptop | on each SAFE_STOP | uint16 stop_latency_ms |
| 0x300 FAULT_REQ / 0x301 FAULT_RESP | both | on request | up to 4 fault codes, newest first |
| 0x700 INJ_HANG | laptop -> rover | test only | none (rover task spins forever to test the watchdog) |
| 0x701 SET_NEUTRAL | laptop -> rover | calibration | uint8 side (0 L, 1 R), uint16 pulse_us |

CMD frames are the heartbeat. No valid CMD for 100 ms = link loss.
Fault injection for heartbeat loss, bad CRC and sequence gaps is done **by the laptop** (stop sending, corrupt a CRC, skip SEQ). The rover just has to detect it.

## Rover safety state machine (rover/safety)
States: BOOT, DISARMED, DRIVING, OBSTACLE_TURN, SAFE_STOP, LATCHED_FAULT.
- BOOT -> DISARMED after init, servos at neutral.
- DISARMED -> DRIVING when heartbeat valid AND ARM AND commanded speed near 0 (no lurch).
- DRIVING -> OBSTACLE_TURN when distance < 100 mm while moving forward (replaced the 200 mm obstacle hold, Dec 5): F04, the rover spins in place for TURN_MS (~180 degrees, calibrated by time; operator speed/steer ignored), then back to DRIVING. Heartbeat loss, ESTOP and ARM-off still stop it mid-turn.
- any -> SAFE_STOP on heartbeat timeout (100 ms): servos neutral immediately, log F01, send LATENCY.
- SAFE_STOP -> DISARMED after 500 ms of valid heartbeat. Must re-arm.
- any -> LATCHED_FAULT on ESTOP or a watchdog-reset boot. Leave only with CLEAR_FAULT or the reset button.

Fault codes: F01 HB_TIMEOUT, F02 CRC_ERRORS (>5 in 1 s), F03 SEQ_GAP, F04 OBSTACLE, F05 WATCHDOG_RESET, F06 UART_HW_ERROR, F08 ULTRASONIC_TIMEOUT, F09 ESTOP.
Fault log: ring of 16 {code, ms timestamp} in a `.noinit` RAM section with a magic word, so it survives a watchdog reset. On boot read `RCM->SRS0`; if WDOG is set, log F05 and enter LATCHED_FAULT.
Fault display: red LED blinks the fault number (e.g. F03 = 3 blinks, pause, repeat). Green LED = DRIVING. Segment LCD only if time.

## Watchdog (COP)
- `SIM->COPC` is write-once after reset. MCUXpresso `SystemInit` may already write it (`DISABLE_WDOG`). Make sure our init is the first and only write. Use the ~256 ms timeout.
- Service: write 0x55 then 0xAA to `SIM->SRVCOP`.
- Supervisor: each task sets its bit in `alive_mask` every run. The safety task services COP only when all bits are set, then clears the mask.

## Timing and peripherals
- PIT belongs to the lab scheduler (`3140.s`). Both PIT channels share one IRQ, so don't add a separate PIT handler. Use **SysTick** for the 1 kHz `ms_ticks` (LPTMR if `3140.s` already uses SysTick).
- UART0 RX: interrupt-driven into a ring buffer. TX: ring buffer drained by interrupt or polled in a task.
- Servo PWM: TPM at 1 MHz tick, MOD 19999 (20 ms), CnV = pulse in µs. Calibrate each servo's stop point (`SERVO_L_NEUTRAL_US`, `SERVO_R_NEUTRAL_US`). Right servo mirrored.
- Mixing: left = speed + steer, right = speed - steer, clamp ±100, pulse = neutral ± value × span / 100.
- Ultrasonic: trigger GPIO 10 µs at 20 Hz. Echo on another TPM channel, input capture both edges, 1 MHz, MOD 0xFFFF. distance_mm = echo_us × 1715 / 10000. Timeout 30 ms -> F08.

## Tasks and concurrency
Tasks: safety (5 ms: heartbeat age, obstacle, state, COP service), link_rx (drain RX ring, parse, latest_cmd), control (20 ms: servos), sensor (50 ms: ultrasonic), telemetry (100 ms: STATUS).
- ISR <-> task data (RX ring, echo timestamps): `__disable_irq()/__enable_irq()` around the task-side access. No locks in ISRs.
- Task <-> task data (latest_cmd, TX ring): our lab lock.
- **First** run the tasks from a SysTick-timed loop so the demo works. **Then** move them onto our lab scheduler. Fixed priorities + priority inheritance are a stretch: only if the core demo, tests and video are done. If the scheduler port breaks late, ship the timed loop and say so honestly on the website.

## Laptop tools
- `tools/protocol.py`: frame encode/decode + CRC, same as the C version.
- `tools/remote.py`: tkinter window. Arrow keys = speed/steer, A = arm, Space = e-stop, C = clear fault. Sends CMD at 50 Hz from a thread. Shows decoded STATUS, faults and latency.
- `host_tests/` (gcc on laptop, no hardware): CRC vectors, encode/decode round trip, parser resync after garbage, ring buffer wrap/full/empty.
- `tests/test_rover.py` (pytest + pyserial, `--port`):
  1. Link: STATUS arriving, 0 CRC errors over 10 s.
  2. Heartbeat loss: stop sending CMD while driving -> SAFE_STOP, F01, latency < 100 ms. Repeat 20×, report min/mean/max.
  3. Bad CRC: send 10 corrupted frames -> crc_errors += 10, rover never acts on them.
  4. Sequence gap: skip SEQ by 5 -> seq_errors increments, F03 logged.
  5. Watchdog: INJ_HANG -> reset, boots into LATCHED_FAULT with F05.
  6. Obstacle (manual prompt: drive forward, hand < 100 mm away) -> OBSTACLE_TURN, then DRIVING after the spin.
  Write results to `tests/results.md` as a table for the website.

## Repo layout
```
common/  ring_buffer.{c,h}  crc16.{c,h}  protocol.{c,h}  uart0.{c,h}  fault.{c,h}  timebase.{c,h}  config.h  sched/
rover/   main.c  servo.{c,h}  ultrasonic.{c,h}  safety.{c,h}  watchdog.{c,h}  tasks.c
tools/   protocol.py  remote.py
host_tests/  test_protocol.c  test_ring_buffer.c  Makefile
tests/   test_rover.py  conftest.py  results.md
docs/    index.md
```

## Plan (time boxes, Sat Dec 5 -> Sun Dec 6)
| When | Step | Done when |
|---|---|---|
| Sat 2:30-3:30 | 0. Find and summarize lab files. MCUXpresso project builds and blinks an LED | LED blinks |
| Sat 3:30-5:30 | 1. SysTick timebase, UART0 ring buffers, CRC + protocol in C and Python, host tests pass | Laptop sends a CMD, board echoes a STATUS |
| Sat 5:30-7:00 | 2. Servo PWM + neutral calibration (Siai can wire chassis in parallel) | Wheels stop at neutral, spin both ways |
| Sat 7:00-9:00 | 3. remote.py driving + safety state machine + heartbeat timeout + latency | Drive with arrows; pull USB, rover stops |
| Sat 9:00-10:30 | 4. Ultrasonic + obstacle turn-around | Hand < 10 cm in front while driving forward: rover spins ~180 degrees |
| Sat 10:30-12:00 | 5. Watchdog supervisor, fault log in `.noinit`, reset cause, LED fault blinks | INJ_HANG -> reset -> F05 latched |
| Sun morning | 6. pytest suite + results.md. Move tasks onto the lab scheduler if time | All tests pass, results table filled |
| Sun midday | 7. Record video (the three clips above) | Video uploaded |
| Sun afternoon | 8. Website: design, block diagram, results, video, changes list. Walk through the requirements table | Submitted |
Stretch, only after step 8 is safe: priority scheduler + inheritance, segment LCD, VL53L0X, CAN transport.
