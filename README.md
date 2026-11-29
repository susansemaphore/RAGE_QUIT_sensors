### RAGE_QUIT Sensors Project

## Hardware

- Arduino Pro Micro
- Accelerometer and gyroscope sensor module (e.g., MPU6050)
- Jumper wires (for now)
- USB cable to connect the Arduino Pro Micro to the computer for both power and serial communication

Arduino Pro Micro (5V)              GY-87 10DOF Module
 ┌──────────────────────┐            ┌────────────────────┐
 │                  VCC ├───────────►│ VCC_IN             │
 │                  GND ├───────────►│ GND                │
 │              2 (SDA) ├───────────►│ SDA                │
 │              3 (SCL) ├───────────►│ SCL                │
 └──────────────────────┘            │ 3.3V (Do Not Use)  │
                                     └────────────────────┘

## Software Overview
This project involves using accelerometer and gyroscope sensors to detect and respond to various physical interactions with a table, such as holding, twitching, and flipping motions. The system calibrates itself on startup, continuously monitors sensor data, and transitions between different states based on the detected movements.

The main states include:
- **STATE_CALIBRATING**: The system collects initial sensor data to establish baseline readings.
- **STATE_SCENARIO_SELECT**: The idle state where the system waits for user interaction.
- **STATE_SENSING**: Active monitoring of table movements to detect potential twitches or flips.
- **STATE_TWITCH**: A brief, small movement detected within a defined time window.
- **STATE_HOLD**: The table is held at an elevated angle for a specified duration.
- **STATE_FLIPPING**: A significant movement indicating a table flip.
- **STATE_COOLDOWN**: A temporary state after a flip to prevent immediate re-triggering.
- **STATE_HOLD**: The table is held at an elevated angle for a specified duration, used to confirm intentional holds before transitioning to other states.
- **STATE_SCENARIO_SELECT**: The idle state where the system waits for user interaction, allowing the user to scroll through scenarios or make selections.
- **STATE_SENSING**: The system is actively monitoring the table for movements that could indicate a twitch or flip, transitioning to the appropriate state based on detected motion.   

## Sensor ranges
The MPU6050 is set to **±4 g** and **±500 °/s** at startup (the chip's defaults are ±2 g and ±250 °/s). On the defaults, impacts clipped at 2.000 g and strong flips already reached ~247 °/s, so every hard flip would have read the same. All thresholds are in g and °/s, so they mean the same as before.

The chip's low-pass filter is set to **20 Hz** (its default, 260 Hz, is far above the 50 readings a second, so vibration noise folded into every reading). Lifts and flips are only a few Hz, so they read the same, just steadier.

## Serial messages (Arduino → PC)
USB serial, **115200 baud**, one message per line. The Pro Micro only sends while the PC has **DTR** switched on (in C#/Unity: `SerialPort.DtrEnable = true`); without it nothing arrives.

| Line | Meaning |
|---|---|
| `*** STATE: STATE_CALIBRATING ***` | Learning "at rest" for 2 s (at power-up, or after `CAL`). Keep the table still. |
| `STATUS:CALIBRATION_MOVED (…)` | The table moved during calibration, so it starts again (another `STATE_CALIBRATING` follows). |
| `STATUS:SCENARIO_SELECT (…)` | Idle, table at rest. Now sent on **every** return to idle (after a twitch, a dropped lift, a hold or a round). |
| `*** STATE: STATE_SENSING ***` | The table started moving. Followed by a `t_ms,ax,az,gx,gy,gz` header and one CSV row per 20 ms sample while sensing/flipping. |
| `STATUS:HOLD_START 820` | The table has been held in the hold angle, steady (turning under 30 °/s), for 0.15 s; the number is the ms left until the hold completes. Sent again whenever the timer restarts. Not sent at the top of a quick lift, or while the table only swings through the hold angle. |
| `STATUS:HOLD_CANCEL` | After a `HOLD_START`, the table left the hold angle or moved more than 0.10 g, before the hold completed. |
| `*** STATE: STATE_HOLD ***` | Hold completed (selection): held within 0.10 g of one angle in the hold band for 1 s. |
| `*** STATE: STATE_TWITCH ***` | Quick lift-and-drop (back at rest within 400 ms). |
| `*** STATE: STATE_FLIPPING ***` then `STARTED ROUND` | After 400 ms, not holding, and either tipped past the hold angle (0.35 g) or turned faster than 80 °/s: a flip. A gentle lift stays in SENSING, so it can still become a hold. |
| `*** STATE: STATE_COOLDOWN ***` then `ENDED ROUND` | After a flip, the table has settled for 400 ms below the hold angle or near the calibrated rest. That spot becomes the new rest. |
| `STATUS:REHOMED (…)` | The table sat settled for 10 s far from the calibrated rest, so the sensor must have moved in its mount: that angle is the new calibrated rest. |
| `PONG RAGE_QUIT` | Reply to `PING`. |

## Staying in step with the table's rest
The sensor isn't perfectly calibrated and the table never lands in exactly the same spot, so "at rest" keeps itself up to date instead of relying only on the 2 s at power-up. There are two rest angles: the **calibrated rest** from power-up (or `CAL`), and the **current rest** that twitches and holds are measured from.

- **Relearned on every set-down.** After a lift, twitch, hold or flip, the table is back at rest once it has **settled** (gyro under 6 °/s and not creeping more than 0.02 g, about 1°) for 400 ms either below the hold angle or within 0.10 g of the calibrated rest. That spot becomes the current rest, as long as it's within 0.10 g of the calibrated rest.
- **Never stuck.** A settled table near the calibrated rest counts as back at rest in every state, and is never a hold. Before, the current rest could end up at a lifted angle, and putting the table down then looked like a hold that never ended: the Arduino sat in HOLD sending nothing.
- **The sensor moved?** Settled for 10 s far from the calibrated rest means the sensor has shifted in its mount, so that angle becomes the new calibrated rest (`STATUS:REHOMED`). Or unplug and replug (or send `CAL`) with the table still.
- **Follows slow drift while idle.** Every 500 ms, if the table's average pose hasn't changed (under 0.01 g), the current rest moves to it and the gyro's zero absorbs whatever it still reads (at most 0.5 °/s per step). The gyro zero drifts as the chip warms up after power-on.
- **Calibration waits for a still table.** If the readings wander during the 2 s (over 0.05 g or 5 °/s), it says `STATUS:CALIBRATION_MOVED` and starts again.

## Holds and flips
- **A gentle lift gets as long as it needs.** It only becomes a FLIP (where holds are off) after 400 ms if it isn't holding and has tipped past the hold angle (0.35 g) or turned faster than 80 °/s. Before, anything still moving after 400 ms was a flip, so a lift that took longer than that to reach the hold angle could never become a hold.
- **A hold has to stay put.** It completes after 1 s within 0.10 g (about 6°) of one angle in the hold band (0.12–0.35 g). Moving further starts it again, so a slow flip swinging back through the hold angle doesn't select anything.
- **`HOLD_START` waits for a steady hold** (turning under 30 °/s for 0.15 s), so the top of a quick lift doesn't flash the game's hold bar.
- **A little more lenient:** "still" is under 6 °/s (was 4), and a hold may wobble 0.10 g (was 0.08).

The constants are at the top of the sketch: `REST_TOL_G`, `REST_FROM_HOME_G`, `GYRO_STILL_DPS`, `HOLD_STABLE_TOL_G`, `HOLD_STEADY_DPS`, `HOLD_ANNOUNCE_MS`, `FLIP_SPEED_DPS`, `SETTLE_DRIFT_G`, `SETTLE_HOLD_MS`, `REHOME_MS`, `STEADY_ACCEL_G`, `BIAS_STEP_MAX_DPS` and the `CALIB_MAX_…` pair.

## Commands (PC → Arduino)
Send one per line (ending in a newline), not case-sensitive:

| Command | What it does |
|---|---|
| `PING` | Replies `PONG RAGE_QUIT`. Lets the game find the right serial port by trying each one. |
| `CAL` | Recalibrates "at rest" (2 s, keep the table still) without unplugging the Arduino. |

## Notes
- This project ONLY detects state changes based on the sensor data; the game works out flip power from the CSV rows.
- Please find the correct serial port to read the data from the Arduino Pro Micro (or send `PING` to each port and use the one that answers).