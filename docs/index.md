# Fail-Safe Drive-by-Wire Rover

*An Embedded Drive-by-Wire Rover Prototype*

ECE 3140 final project, Fall 2026. Donglin Liu (dl2358) and Siai Li (sl3635).

<!-- Replace bracketed prompts with details from the final build before submitting. -->

## Introduction

In a drive-by-wire system, electronic commands tell a controller how to operate a vehicle. Our project explores this idea on a small rover, with the goal of bringing it to a safe state if valid commands stop arriving.

We built the rover-side firmware foundation on an NXP FRDM-KL46Z development board. It provides a millisecond timebase, LED status indicators, and a serial console for checking whether the board is running and responding. Creating the console gave us a way to check communication and timing separately during bring-up.

[Summarize what the final rover demonstrated and one specific lesson from integrating or testing it.]

## System Overview

The laptop sends diagnostic commands through the development board’s OpenSDA USB-to-serial interface to the KL46Z microcontroller’s UART0 port. The firmware reads each command, looks up the requested operation, and sends a reply back over the same connection. The SysTick interrupt maintains a millisecond counter. The `GET MS` command reports that counter, and the main loop uses it to time the green status LED.

[Describe the final driving path in order, from the operator input through the controller to steering or propulsion. Identify where the system detects stale commands and what it does in response, if those features were implemented.]

<!-- Optional block diagram. Save the image in docs/ alongside index.md and uncomment.
![Block diagram showing the connections between the operator, controller, and rover hardware](system-diagram.png)
-->

## Video

The project demonstration video will be added here.

<!-- Replace the sentence above with an embed when the video is ready.
<iframe width="100%" height="400" src="PASTE_EMBED_URL_HERE" title="Drive-by-Wire Rover Demo" loading="lazy" allowfullscreen></iframe>
-->

## System Description

**Startup and status.** The firmware configures the KL46Z core clock to run at 48 MHz before initializing SysTick and UART0. The red LED stays on if clock initialization fails. Once the firmware enters the main loop, it toggles the green LED every 500 ms as a visible indication that the loop is running.

**Timebase.** SysTick generates one interrupt per millisecond. The firmware uses this counter for elapsed-time measurements and LED timing. Using SysTick keeps that timebase independent of the periodic interrupt timer used by the course scheduler.

**Serial console.** The main loop polls UART0 at 115200 baud with 8 data bits, no parity, and 1 stop bit. `PING` checks whether the firmware responds, `GET MS` reads the millisecond counter, and `ECHO` exercises the command and reply path. These commands let us exercise the firmware from a standard serial terminal.

**Rover control.** [Describe the final input, communication link, and actuator outputs. Explain one design decision, such as why you chose the command format or how you defined the behavior when commands stop arriving.]

**Hardware schematic.** [If the final build uses additional hardware, include a schematic here with the actual signal pins, power rails, and ground connections.]

<!-- Put the schematic in docs/ alongside index.md and uncomment when ready.
![Wiring schematic of the rover’s external hardware](schematic.png)
-->

## Testing

For a bench check, connect the board to a laptop, open a serial terminal at 115200 baud (8N1), and reset the board. Use the table below to compare what the firmware is designed to do with what you observed. Record the setup and measured values where applicable.

| Check | Procedure | Expected behavior | Observed result |
| --- | --- | --- | --- |
| Startup | Reset the board and watch the green LED. | The LED toggles every 500 ms after startup. | [Record observation.] |
| Serial connection | Send `PING`. | The console returns `OK PONG`. | [Record response.] |
| Millisecond counter | Send `GET MS` twice, roughly one second apart. | The second reading increases by roughly 1,000 ms. | [Record both readings and the difference.] |
| Command handling | Send `ECHO TEST`, then send an unsupported command such as `BOGUS`. | The console returns `OK TEST` and reports the unsupported command. | [Record both responses.] |
| Driving and fault response, if implemented | [Describe the operator inputs tested and how you simulated a loss of commands.] | [State what motion or safe state you expected and any timing requirement.] | [Record observed motion, stop time, or other measurements.] |

[Summarize which tests passed, what the results establish, and any limitation you observed.]

## Resources

- Cornell ECE 3140 / CS 3420 (Fall 2026) course-provided scheduling support files.
- [NXP KL46 Sub-Family Reference Manual, listed under KL4x documentation](https://www.nxp.com/products/KL4x) for clock configuration, pin multiplexing, and the UART0 peripheral.
- [NXP FRDM-KL46Z Board Schematic](https://www.nxp.com/downloads/en/schematics/FRDM-KL46Z_SCH.pdf) for the board’s OpenSDA serial connections.
- [Arm Cortex-M0+ Devices Generic User Guide](https://documentation-service.arm.com/static/5f04abc8dbdee951c1cdc9f7#page=100) for the SysTick timer registers.
- [NXP MCUXpresso SDK](https://github.com/nxp-mcuxpresso/legacy-mcux-sdk) and [Arm CMSIS](https://github.com/ARM-software/CMSIS_5) for vendor support files and Cortex-M0+ register definitions.

<!-- Add links to other libraries, codebases, or component documents used in the final build. -->

## Work Distribution

- **Donglin Liu** — [Describe the components Donglin designed, implemented, or tested.]
- **Siai Li** — [Describe the components Siai designed, implemented, or tested.]
- **Joint work** — [Explain how you coordinated integration and testing. Describe one difficulty you encountered, how you handled it, and what changed.]

## AI Usage

We used ChatGPT to help structure and draft this website template. [Describe any other generative AI use, including what it was used for and what the team verified, following the course’s instructions for disclosure.]
