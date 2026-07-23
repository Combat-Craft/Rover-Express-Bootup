# Rover Express Boot

Rover Express is a standalone, boot-time drive system for transporting the
rover without starting ROS 2, `ros2_control`, networking, or the normal rover
software stack.

One Python process reads a Linux-compatible gamepad, controls the Jetson GPIO
motor relays, and sends velocity commands directly to the six Phidgets BLDC
motor channels.

> **Safety:** Perform the first test with the rover securely lifted so that no
> wheel can touch the floor. Keep the physical emergency stop accessible. This
> software is an additional control layer, not a replacement for a hardware
> emergency stop.

## Contents

- [Controls](#controls)
- [How the system works](#how-the-system-works)
- [Safety behavior](#safety-behavior)
- [Hardware mapping](#hardware-mapping)
- [Requirements](#requirements)
- [Installation](#installation)
- [First commissioning test](#first-commissioning-test)
- [Normal operation](#normal-operation)
- [Service management](#service-management)
- [Troubleshooting](#troubleshooting)
- [Configuration](#configuration)
- [Testing](#testing)
- [Project files](#project-files)

## Controls

| Input | Action |
| --- | --- |
| Left stick vertical | Forward/reverse throttle |
| Right stick horizontal | Left/right steering |
| Hold `L2` / `LT` | Dead-man enable; movement is allowed only while held |
| Hold `R2` / `RT` | Turbo mode; raises the limit from 75% to 100% |
| Hold `Options + Share` or `Start + Back` for 2 seconds | Stop the rover and terminate Rover Express |

`L2` on the PS4 controller, or `LT` on the Logitech F310, is the only movement
gate. Holding it immediately applies the current stick commands; releasing it
commands zero velocity. Pressing `R2` / `RT` by itself does not move the rover
because the dead-man control must still be held.

> **Important:** There is no neutral-stick arming step. If a stick is displaced
> when `L2` is pressed, the rover responds immediately.

## How the system works

### Boot sequence

The installed `rover-express.service` is started by `systemd` during boot:

1. The Python process configures every motor relay as an active-high GPIO output.
2. All six relays are explicitly forced OFF.
3. The process scans `/dev/input/event*` for a compatible gamepad.
4. If no controller appears within 30 seconds, the process cleans up and exits.
5. When a controller is found, all six motor relays are turned ON.
6. The process waits 2 seconds for motor power to settle.
7. Each Phidgets BLDC channel is attached and configured independently.
8. The attached motor set is checked for a valid differential-drive topology.
9. Drive commands become available through the dead-man trigger.

The service uses `Restart=no`. If startup times out, the manual exit chord is
used, or the process exits normally, it remains stopped. Start it explicitly
with `systemctl start rover-express.service` or reboot the Jetson.

### Controller detection

Input is read with Python `evdev`, not a fixed `/dev/input/js0` path. This lets
the program discover controllers even when Linux assigns a different event
number after a reboot or reconnection.

Rover Express has explicit profiles for:

- PS4 controller: left stick `ABS_Y`, right stick horizontal `ABS_Z` on the
  Jetson's Sony driver, `BTN_TL` for physical `L2`, `BTN_TR` for physical
  `R2`, and `BTN_SELECT` + `BTN_START` for exit.
- Logitech G F310: left stick `ABS_Y`, right stick horizontal `ABS_RX`, `ABS_Z`
  for `LT`, `ABS_RZ` for `RT`, and `BTN_SELECT` + `BTN_START` for exit.
  Digital `BTN_TL2` / `BTN_TR2` trigger reports are also accepted.

On startup and after a controller disconnect, the program scans `/dev/input`
again, chooses the matching profile for the newly connected controller, and
then reruns relay power-up, motor attachment, and topology validation.

### Differential-drive mixing

The normalized joystick inputs are mixed as:

```text
left_command  = throttle + steering
right_command = throttle - steering
```

If either side exceeds full scale, both commands are normalized together so
the steering ratio is preserved. Before mixing, steering uses an exponential
response curve and a 55% authority limit to provide finer control around the
stick center. During a moving curve, the inside wheels may slow to zero but do
not reverse. With throttle near neutral, in-place turns remain available but
are limited to 40% motor duty to reduce tire scrub and drivetrain stress.

Ordinary drive commands are slew-limited to 1.5 duty cycle/s. Releasing the
dead-man trigger, controller loss, motor loss, and shutdown bypass this
smoothing and command a stop immediately. The resulting straight-line command
is limited to:

- Normal mode: `-0.75` to `+0.75`
- Turbo while holding `R2` / `RT`: `-1.0` to `+1.0`

The six independently controlled motors also use axle-specific steering
distribution. Before sending commands to individual motors, the mixed command
is split back into throttle and steering components. Straight forward/reverse
throttle stays the same on all attached wheels. The steering component stays
full strength on the four corner wheels and is reduced on the middle wheels,
so the corners do more of the turning work during this experiment. Middle
motors use zero braking strength during an active maneuver so their reduced
steering command can freewheel more easily. This distribution activates only
when both middle motors are attached; a degraded topology retains equal axle
commands and full braking behavior.

An 8% joystick deadzone removes small stick drift. Commands are updated at
50 Hz.

### Motor initialization

Each motor is addressed through VINT hub serial `765818`, channel `0`, and its
configured hub port. A motor receives up to four attachment attempts:

- 2-second timeout per attempt
- 1-second delay between attempts
- failure of one motor does not block the remaining motors
- the relay for an unavailable motor is switched OFF

After attachment, the channel is initialized with:

| Setting | Value |
| --- | ---: |
| Target velocity | `0.0` |
| Acceleration | `5.0` duty cycle/s, clamped to device limits |
| Stall velocity | `0.0` |
| Target braking strength | `1.0` |
| Phidgets failsafe | `500 ms`, clamped to device limits |
| Failsafe braking | Enabled where supported |

The script intentionally leaves current limits at their Phidgets device
defaults because no current-limit values were defined in the supplied ROS
hardware configuration.

### Motor topology

The rover can drive with 2, 3, 4, 5, or 6 attached motors. A configuration is
valid only when it contains:

- at least one attached left-side motor, and
- at least one attached right-side motor.

Matching front/middle/rear pairs are not required. A configuration containing
only left motors or only right motors is rejected because differential steering
would not be possible.

## Safety behavior

### Dead-man control

Velocity commands are zero unless the dead-man trigger is currently held.

### Controller disconnect

When the active controller disconnects:

1. Zero velocity and maximum configured braking are commanded for 1 second.
2. All six relays are turned OFF.
3. Every Phidgets channel is closed.
4. The process scans for a controller reconnection for up to 30 seconds.

If a controller reconnects, the complete relay power-up, motor attachment, and
topology validation sequence runs again. If no controller reconnects within 30
seconds, the process exits and remains stopped.

### Runtime motor loss

If a Phidgets detach event occurs or a motor command fails:

1. All remaining motors receive a zero-velocity braking command.
2. The failed motor channel is closed.
3. Its individual relay is turned OFF.
4. The remaining motor topology is validated again.

Driving may resume if at least one motor remains on each side. Rover Express
terminates if the remaining topology is invalid. If the dead-man trigger
remains held, current stick commands resume after validation.

### Process failure and shutdown

The Phidgets hardware failsafe is refreshed during normal command updates.
Where supported, a failure to refresh it within approximately 500 ms places the
channel into its failsafe state with braking enabled.

The installed DCC1100 firmware does not support the optional
`setFailsafeBrakingEnabled` API. Its native 500 ms failsafe is still enabled,
but a total process freeze may coast rather than actively brake. Normal
controller disconnects, signals, and shutdowns use explicit zero-velocity
braking before relay cutoff.

The same cleanup path is used for:

- `Options + Share` manual exit
- controller startup or reconnection timeout
- `SIGINT` and `SIGTERM`
- `systemctl stop`
- Python exceptions
- normal process termination

Cleanup commands braking and zero velocity, turns all relays OFF, closes every
Phidgets channel, and releases the GPIO resources.

## Hardware mapping

Relay pins use Jetson GPIO **BOARD numbering** and are active-high on the
current rover:

- GPIO HIGH: relay ON
- GPIO LOW: relay OFF

| Motor | Side | VINT hub port | Channel | BOARD relay pin | Direction |
| --- | --- | ---: | ---: | ---: | ---: |
| Front left | Left | 0 | 0 | 32 | `-1` |
| Middle left | Left | 1 | 0 | 33 | `-1` |
| Rear left | Left | 2 | 0 | 31 | `-1` |
| Rear right | Right | 3 | 0 | 7 | `+1` |
| Middle right | Right | 4 | 0 | 15 | `+1` |
| Front right | Right | 5 | 0 | 29 | `+1` |

The opposite direction signs account for the mirrored left/right drivetrain
installation so a positive mixed command moves both sides forward.

## Requirements

### Hardware

- NVIDIA Jetson running Jetson Linux
- Phidgets VINT hub with serial number `765818`
- Six Phidgets BLDC motor controllers, or a valid subset with both sides present
- Six active-high motor relay control signals connected to the BOARD pins above
- PS4 controller or Logitech G F310
- Accessible physical emergency stop

### Software

- Python 3
- Phidget22 Linux libraries and udev rules
- Python `Phidget22` package
- Python `evdev` package
- `Jetson.GPIO`
- `systemd`

`requirements.txt` contains the pip-installable Python dependencies. The
Jetson image normally supplies `Jetson.GPIO`; Phidgets system libraries and
udev rules must be installed separately according to the Phidgets Linux setup.
The service sets `JETSON_MODEL_NAME=JETSON_ORIN_NANO` because Jetson.GPIO 2.1.7
does not recognize the Orin Nano Super device-tree suffix automatically.

## Installation

Run the following from the Jetson.

### 1. Enter the project

```bash
cd /home/tasc/RoverExpressBootup
```

### 2. Install Python dependencies

```bash
python3 -m pip install --user -r requirements.txt
```

Confirm the imports:

```bash
python3 -c "import evdev; from Phidget22.Devices.BLDCMotor import BLDCMotor; print('Dependencies OK')"
```

### 3. Give the service account hardware access

```bash
sudo usermod -aG gpio,input tasc
```

The group change takes effect after logging out or rebooting. Verify it after
that:

```bash
id tasc
```

The output should include both `gpio` and `input`.

### 4. Disable the previous ROS boot service

Do not run the old boot system and Rover Express at the same time:

```bash
sudo systemctl disable --now rover-boot.service
```

If the old service does not exist, `systemctl` may report that the unit was not
found; that is harmless.

### 5. Install the executable and service

```bash
sudo install -m 0755 rover_express.py /usr/local/bin/rover-express
sudo install -m 0644 rover-express.service \
  /etc/systemd/system/rover-express.service
sudo systemctl daemon-reload
```

Do not enable boot startup until the lifted-wheel commissioning test below has
passed.

## First commissioning test

### 1. Make the rover mechanically safe

Before applying motor power:

1. Lift and securely support the rover.
2. Confirm that all six wheels can rotate without touching the floor.
3. Keep people, cables, and tools away from the wheels.
4. Keep the physical emergency stop within reach.
5. Do not hold `L2` / `LT` during startup.

### 2. Check controller compatibility

Connect the controller and run:

```bash
python3 rover_express.py --list-controllers
```

Expected output resembles:

```text
/dev/input/event5: Wireless Controller (compatible: PS4 controller)
/dev/input/event6: Logitech Gamepad F310 (compatible: Logitech F310)
```

If the controller is listed as `not compatible`, see
[Controller is not detected](#controller-is-not-detected).

### 3. Verify the controller mapping

This diagnostic does not initialize GPIO, relays, or motors:

```bash
python3 rover_express.py --monitor-controller
```

At rest, both numeric values should be near zero. Verify that only the intended
control changes each field:

- left stick vertical changes `throttle`,
- right stick horizontal changes `steering`,
- physical `L2` / `LT` changes `deadman`, and
- physical `R2` / `RT` changes `turbo`.

Press `Ctrl-C` when finished. Do not proceed to a powered test if a trigger
changes `steering` or a centered stick reports a large nonzero value.

### 4. Run the unit tests

```bash
python3 -m unittest discover -s tests -v
```

All tests should report `ok`.

### 5. Start the installed service manually

Open one terminal for logs:

```bash
journalctl -fu rover-express.service
```

In another terminal:

```bash
sudo systemctl start rover-express.service
```

The log should show:

1. All relays initialized OFF.
2. The controller name and event path.
3. Relays turning ON.
4. An attachment result for each motor.
5. A valid left/right motor inventory.
6. The `Drive ready: hold L2/LT to move` instruction.

### 6. Verify controls at low risk

Start with both sticks centered and `L2` / `LT` released:

1. Confirm no wheel moves.
2. Hold `L2` / `LT` and apply a small forward command.
3. Confirm every attached wheel rotates in the physical forward direction.
4. Test reverse.
5. Test gentle left and right steering.
6. Release `L2` / `LT` and confirm all wheels stop.
7. Test `R2` / `RT` only after direction and stopping behavior are correct.

If a wheel rotates backward relative to its side, stop the service and correct
that motor's `direction_sign` in `MOTOR_CONFIGS`.

### 7. Verify disconnect recovery

While the sticks are centered and `L2` / `LT` is released:

1. Disconnect or power off the controller.
2. Confirm the logs show braking followed by all relays OFF.
3. Reconnect within 30 seconds.
4. Confirm the relays and motors are initialized again.
5. Confirm the rover does not move while `L2` / `LT` is released.

### 8. Verify manual termination

Hold `Options + Share` for two seconds. Confirm:

- wheels stop,
- all relays turn OFF,
- the service becomes inactive, and
- it does not restart automatically.

Check status:

```bash
systemctl status rover-express.service
```

### 9. Enable automatic boot

Only after all commissioning checks pass:

```bash
sudo systemctl enable rover-express.service
sudo reboot
```

After reboot, inspect the current boot log:

```bash
journalctl -u rover-express.service -b
```

## Normal operation

### Starting at boot

1. Power on the rover.
2. Connect or power on the controller within 30 seconds.
3. Wait for relay power-up and motor initialization.
4. Hold `L2` / `LT` to drive.
5. Hold `R2` / `RT` with the dead-man trigger only when full-speed turbo is needed.

If no controller is connected within 30 seconds of service startup, Rover
Express exits. Connecting a controller later does not restart it automatically.
Start it manually:

```bash
sudo systemctl start rover-express.service
```

### Ending a transport session

Use the controller shutdown chord:

1. Stop and center the rover.
2. Release `L2` / `LT`.
3. Hold `Options + Share` for two seconds.
4. Confirm the relays switch OFF.

The process remains stopped until explicitly started again or until the next
boot.

## Service management

| Task | Command |
| --- | --- |
| Start now | `sudo systemctl start rover-express.service` |
| Stop safely | `sudo systemctl stop rover-express.service` |
| Restart now | `sudo systemctl restart rover-express.service` |
| Show status | `systemctl status rover-express.service` |
| Follow live logs | `journalctl -fu rover-express.service` |
| Show current boot logs | `journalctl -u rover-express.service -b` |
| Enable at boot | `sudo systemctl enable rover-express.service` |
| Disable at boot | `sudo systemctl disable rover-express.service` |
| Install changed files | Repeat the two `sudo install` commands |

After changing `rover-express.service`, also run:

```bash
sudo systemctl daemon-reload
```

After changing only `rover_express.py`, reinstall the executable and restart
the service:

```bash
sudo install -m 0755 rover_express.py /usr/local/bin/rover-express
sudo systemctl restart rover-express.service
```

## Troubleshooting

### Controller is not detected

List all input devices:

```bash
python3 rover_express.py --list-controllers
```

Check the service account groups:

```bash
id tasc
```

Confirm `input` is present. If it was just added, reboot or log out and back in.
You can also inspect Linux input devices:

```bash
ls -l /dev/input/event*
```

If a gamepad is present but reported as `not compatible`, it does not expose
one or more event codes expected by the script. The command prints the exact
missing axes and buttons for the closest known profile. Use `evtest` to inspect
its mapping, then update the entries in `CONTROLLER_PROFILES`.

### Jetson GPIO permission error

Check membership:

```bash
id tasc
```

Add the user and reboot if `gpio` is missing:

```bash
sudo usermod -aG gpio tasc
sudo reboot
```

Also confirm the Jetson GPIO device exists:

```bash
ls -l /dev/gpiochip*
```

### Phidgets module import fails

Test the Python package:

```bash
python3 -c "from Phidget22.Devices.BLDCMotor import BLDCMotor; print('Phidget22 OK')"
```

If this fails, install `requirements.txt`. If imports work but attachment fails,
verify that the Phidgets Linux libraries and udev rules are installed and that
hub serial `765818` is visible.

### One or more motors do not attach

Inspect the log:

```bash
journalctl -u rover-express.service -b
```

With the rover lifted and the service stopped, run the non-driving Phidgets
inventory diagnostic:

```bash
python3 rover_express.py --diagnose-hardware
```

This powers all six relays, enumerates available Phidgets channels, opens each
BLDC channel with a longer diagnostic timeout, commands zero velocity, prints
the detected and missing hub ports, and then switches every relay OFF.

Each motor reports its name, hub port, and attachment attempt. Check:

- motor relay and power wiring,
- VINT cable seating,
- the expected hub port,
- hub serial `765818`,
- Phidgets permissions,
- whether another process already owns the channel.

An unavailable motor is skipped and its relay is turned OFF. Driving is still
allowed when at least one left and one right motor attach.

### Service exits with invalid topology

The attached set contains no motor on one side of the rover. Restore at least
one left-side and one right-side motor, then start the service again.

### Rover does not move

Check all of the following:

- controller was connected before the 30-second timeout,
- motor inventory is valid,
- the dead-man trigger is currently held,
- relay power-up and motor attachment appear in the logs.

### Rover moves in the wrong direction

Stop the service immediately:

```bash
sudo systemctl stop rover-express.service
```

With the rover lifted, verify the affected wheel and adjust its
`direction_sign` in `MOTOR_CONFIGS`. A sign must be either `1.0` or `-1.0`.
Reinstall the script and repeat the lifted-wheel test.

### Service timed out and will not restart

This is intentional because `Restart=no` prevents an unattended process from
reappearing after a safety timeout. Start it explicitly:

```bash
sudo systemctl start rover-express.service
```

## Configuration

The main tuning values are grouped near the top of `rover_express.py`.

### Timing and hardware

| Constant | Default | Purpose |
| --- | ---: | --- |
| `VINT_HUB_SERIAL` | `765818` | Phidgets hub serial number |
| `CONTROLLER_WAIT_SECONDS` | `30.0` | Initial controller timeout |
| `CONTROLLER_RECONNECT_SECONDS` | `30.0` | Reconnection timeout |
| `RELAY_SETTLE_SECONDS` | `10.0` | Delay after relay power-on |
| `BRAKE_BEFORE_POWER_OFF_SECONDS` | `1.0` | Braking period before relay cutoff |
| `MOTOR_ATTACH_ATTEMPTS` | `5` | Attachment attempts per motor |
| `MOTOR_ATTACH_TIMEOUT_MS` | `2000` | Timeout for each attempt |
| `PHIDGET_FAILSAFE_MS` | `500` | Device-native watchdog timeout |
| `CONTROL_HZ` | `50.0` | Joystick command frequency |

### Drive behavior

| Constant | Default | Purpose |
| --- | ---: | --- |
| `NORMAL_SPEED_LIMIT` | `0.75` | Standard maximum duty cycle |
| `TURBO_SPEED_LIMIT` | `1.0` | Maximum while holding `R2` / `RT` |
| `JOYSTICK_DEADZONE` | `0.08` | Stick drift suppression |
| `STEERING_EXPO` | `1.7` | Steering response shaping near center |
| `STEERING_LIMIT` | `0.55` | Maximum shaped steering before speed limit |
| `PIVOT_THROTTLE_THRESHOLD` | `0.10` | Throttle band treated as intentional pivot |
| `PIVOT_SPEED_LIMIT` | `0.40` | Maximum speed during neutral-throttle pivot |
| `COMMAND_SLEW_RATE` | `1.5` | Maximum command change per second |
| `CORNER_STEERING_SCALE` | `1.0` | Steering component scale for front/rear wheels |
| `MIDDLE_STEERING_SCALE` | `0.55` | Steering component scale for middle wheels |
| `DRIVE_COAST_BRAKING_STRENGTH` | `0.0` | Coast braking used on unloaded middle wheels during maneuvers |
| `EXIT_CHORD_HOLD_SECONDS` | `2.0` | Manual exit hold duration |
| `MOTOR_ACCELERATION` | `5.0` | BLDC acceleration setting |
| `STALL_VELOCITY` | `0.0` | Stall protection setting |
| `TARGET_BRAKING_STRENGTH` | `1.0` | Stop and failsafe braking target |

After changing configuration:

1. Run the unit tests.
2. Reinstall `/usr/local/bin/rover-express`.
3. Repeat the lifted-wheel commissioning checks.

## Testing

The test suite does not require rover hardware:

```bash
cd /home/tasc/RoverExpressBootup
python3 -m unittest discover -s tests -v
```

It covers:

- joystick normalization and deadzone behavior,
- normal/turbo mixing and softened steering response,
- pivot limiting, inside-wheel reversal prevention, and command slew limiting,
- 2-, 3-, and 5-motor topology examples,
- rejection of one-sided motor configurations,
- confirmed hub-port direction signs,
- `L2`-only movement gating,
- corner-heavy, middle-light steering command distribution,
- two-second shutdown chord timing,
- motor direction application, and
- zero-velocity braking commands.

Compile-check the Python files with:

```bash
python3 -m py_compile rover_express.py tests/test_rover_express.py
```

These tests validate software behavior but cannot verify physical wheel
direction, relay wiring, controller-specific mappings, or motor response.
Those require the supervised lifted-wheel commissioning test.

## Project files

| File | Purpose |
| --- | --- |
| `rover_express.py` | Standalone controller, relay, motor, watchdog, and cleanup logic |
| `rover-express.service` | Boot-time `systemd` unit |
| `requirements.txt` | Python dependencies |
| `tests/test_rover_express.py` | Hardware-independent unit tests |
| `API Documentation - Phidgets.pdf` | Supplied Phidgets BLDC API reference |
| `README.md` | Installation, operation, and maintenance guide |
