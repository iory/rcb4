# rcb4

![PyPI](https://img.shields.io/pypi/v/rcb4.svg)
[![Build Status](https://github.com/iory/rcb4/actions/workflows/test.yml/badge.svg?branch=main)](https://github.com/iory/rcb4/actions)

## Prerequisite

Linux users have to install `udev <https://en.wikipedia.org/wiki/Udev>`_ rules for rcb4 supported boards/devices. The latest version of the rules may be found at
https://github.com/iory/rcb4/tree/main/rcb4/assets/system/99-rcb4-udev.rules

This file must be placed at ``/etc/udev/rules.d/99-rcb4-udev.rules`` (preferred location) or ``/lib/udev/rules.d/99-rcb4-udev.rules`` (required on some broken systems).

Please open the system Terminal and type

```bash
curl -fsSL https://raw.githubusercontent.com/iory/rcb4/main/rcb4/assets/system/99-rcb4-udev.rules | sudo tee /etc/udev/rules.d/99-rcb4-udev.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
```

Or you can manually download and copy the file to a destination folder

```bash
sudo cp 99-rcb4-udev.rules /etc/udev/rules.d/99-rcb4-udev.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
```

Ubuntu/Debian users may need to add own “username” to the “dialout” group if they are not “root”, doing this issuing

```
sudo usermod -a -G dialout $USER
sudo usermod -a -G plugdev $USER
```

## Install

```bash
pip install rcb4
```

## Move servos from Python (RCB-4 / RCB-4mini)

Connect the board through a [Kondo Dual USB Adapter HS](https://kondo-robot.com/product/02116)
in serial mode (LED green). No HeartToHeart4 project is needed.

### First, from the terminal

```bash
rcb4-shell                 # or: rcb4-shell --port /dev/ttyUSB0
```

It finds the adapter, connects, prints every servo that answered and opens Python
(IPython if it is installed) with the board as `ri`:

```
 ICS  ID  SIO   angle[deg]  target[deg]  torque  moving
  32  16  1-4          0.0            -     off      no
  34  17  1-4          0.0            -     off      no
```

```python
ri.hold()                                    # torque on, where each servo is now -> [32, 34]
ri.angle_vector([15, -15], [32, 34], time=1.0)   # ICS 32 to 15 deg, ICS 34 to -15 deg, in 1 s
ri.wait_interpolation()                      # wait until the move has arrived -> True
ri.print_servos()
ri.neutral(time=1.0)                         # every servo to 0 deg
ri.wait_interpolation()
ri.free()                                    # torque off
```

### In a script

```python
from rcb4.rcb4interface import RCB4Interface

ri = RCB4Interface()
ri.auto_open()            # or ri.open(port="/dev/ttyUSB0")
ids = ri.search_servo_ids()
print(ids, ri.angle_vector())

ri.hold(ids)
ri.angle_vector([30] * len(ids), ids, time=2.0)
ri.wait_interpolation()
ri.free(ids)
```

| Call | What it does |
|------|--------------|
| `search_servo_ids()` | ICS numbers of the servos found at connect |
| `angle_vector()` / `angle_vector(servo_ids=ids)` | current angles [deg] |
| `angle_vector(av, ids, time=t)` | move to `av` [deg] in `t` s (or `velocity=` output cycles) |
| `wait_interpolation(ids, timeout=None)` | wait until the moves have arrived; False on timeout |
| `interpolating_servo_ids(ids)` | the ones still moving |
| `reference_angle_vector(ids)` | the targets, in servo units |
| `hold(ids)` / `free(ids)` | torque on (in place) / off |
| `neutral(ids, time=t)` | to 0 deg |
| `send_stretch(value, ids)` | holding stiffness, 1-127 (one value, or one per servo) |
| `print_servos(ids)` | a table of angle, target, torque and moving |

Things to know:

- **Servos are named by ICS number** = 2 x servo ID + port: even numbers are on
  SIO1-4, odd numbers on SIO5-8. `print_servos()` shows both.
- **A free servo does not move.** `angle_vector` skips it and says so; `hold()` it
  first.
- `angle_vector(av, ...)`, `neutral`, `hold` and `free` return the ICS numbers they
  commanded (`[]` when every servo was free), and raise `serial.SerialException`
  if the board does not acknowledge.
- Every reply's checksum is checked: a reply corrupted on the line raises
  `rcb4.protocol.framing.ChecksumError` instead of being used.
- **`angle_vector(av, ...)` returns at once**: the board moves the servos over
  `time`. Call `wait_interpolation()` before the next move, or the next one
  replaces it. A servo that is blocked (gripping, at a stop) counts as arrived; compare
  `angle_vector()` with the target to find it.
- `time` is rounded to output cycles of 15 ms and can be at most 3.8 s (255 cycles);
  `velocity=` gives the cycles directly (127 = 1.9 s).
- **Servos are found once, at connect.** One plugged in later is not seen until
  you connect again.
- `open()` runs the board flat by default (see [rcb4-rom](#rcb-4-board-rom-rcb4-rom)):
  any project in its ROM is ignored, so the zeros are the servos' own.

## Write firmware

Connect st-link and run the following command.

```bash
rcb4-write-firmware
```

## Change Servo ID (ics-manager)

The `ics-manager` command allows you to change servo IDs and configure servo parameters.

### Requirements

- [Kondo Dual USB Adapter HS](https://kondo-robot.com/product/02116)
- ICS servo (KRS series, etc.)

### Setup

1. **Set the Dual USB Adapter to ICS mode**

   Switch the mode selector on the Dual USB Adapter to ICS mode. When properly set, the LED will light up red.

   ![Dual USB Adapter in ICS mode (red LED)](docs/dual-usb-ics-red-blink.jpg)

2. **Connect only ONE servo at a time**

   ⚠️ **Important**: Connect only one servo when changing IDs. If multiple servos are connected, all of them will have their IDs changed simultaneously, which can cause conflicts.

### Platform Support

- **Linux**: Works out of the box after installing udev rules (see Prerequisite section)
- **macOS**: Supported via pyftdi (automatically installed)

### Usage

```bash
ics-manager
```

The interactive interface allows you to:
- View current servo ID
- Change servo ID using arrow keys (←→) and Enter to confirm
- Adjust servo angle, speed, and stretch parameters
- Toggle rotation mode (for continuous rotation servos)
- Toggle reverse mode (invert the rotation direction)
- Toggle free mode (disable servo holding torque)
- Reset servo position

#### Keyboard Controls

| Key | Action |
|-----|--------|
| ↑↓ | Navigate between options |
| ←→ | Adjust selected value |
| Enter | Confirm servo ID change |
| z | Reset servo to zero position |
| r | Toggle rotation mode |
| v | Toggle reverse mode (frees the servo first) |
| f | Toggle free mode |
| d | Reset to default EEPROM parameters |
| q | Quit |

## Separate servos that share an ID (ics-separate)

Several ICS servos with the same ID on one line cannot be told apart, and the ICS ID command has no address, so normally each has to be unplugged and renumbered alone. `ics-separate` gives every servo its own ID while all stay connected.

```bash
ics-separate            # asks before writing
ics-separate --count 8  # also checks that 8 servos were found
```

```
IDs answering: 9; shared: 9
  ID 9, awake 1170.00 ms in: some (now ID 0) -- one servo each: 0
  ID 9, awake 1222.50 ms in: some (now ID 1)
  ID 1, awake 1196.25 ms in: some (now ID 2)
  ID 9, awake 1248.75 ms in: some (now ID 3) -- one servo each: 3, 9
  ...
8 servos now have their own IDs: 0, 1, 2, 3, 4, 5, 6, 9 (55.2 s)
```

| Option | Meaning |
|--------|---------|
| `--port` | Serial device of the adapter (default: the first Dual USB Adapter) |
| `--baudrate` | Baud rate of the servos (default: the one they answer at) |
| `--count` | Number of servos on the line; the result is checked against it |
| `--max-rounds` | Restart cycles before giving up |
| `--park` | Older method for servos at 115200 bps; they end up at 1.25 Mbps |
| `-y` | Do not ask before writing |

### What to expect

- **Only IDs change.** Nothing else in the EEPROM is written, so every servo keeps its own factory calibration. Servos that already have their own ID keep it.
- **New IDs are the lowest free ones**, in no particular order. Which servo got which ID has to be found out afterwards, for example by moving one at a time with `ics-manager`.
- **The servos restart** several times and lose torque while they do. Do this with nothing loaded on the horns.
- **Use the Dual USB Adapter in ICS mode on Linux.** The timing has to be good to a few tens of microseconds; it was measured with the adapter's low-latency mode, which the code sets.

### How it works

A servo that is left with an unfinished command restarts when a time limit of its own runs out (0.935 to 1.105 s on the servos measured, the same every time for each servo) and hears nothing for 150 ms. Only the servos of the ID the command was addressed to do that. So the servos of a shared ID wake up one after the other, always in the same order. An ID write sent at a moment in between is taken only by those already awake: the group is split in two. Halving the time again and again splits it down to single servos.

Servos of other IDs would take that ID write too. They are kept out of its reach by handing each of them the first two bytes of an EEPROM write: a servo holding those takes whatever follows for data, not for a command, and restarts by itself a second later.

### If it stops

- **"the line is disturbed"**: switch the servo power off and on, then run the command again. Servos already separated keep their new IDs. During the last 65 ms before it hears again, a restarting servo looks at the line every 10 ms, and traffic at such a moment puts it in a state that garbles everything on the line until its power is cycled. The command sends only five bytes in that time, so this is rare, but it cannot be ruled out. On a USB hub with per-port power switching, `uhubctl -l <hub> -p <port> -a off` and `on` for the adapter's port had the same effect.
- **"wake up within 50 us of each other"**: two servos restart too close together to be told apart. Unplug one of them.
- **Do not interrupt it by sending other commands** on the same line. A servo waiting for EEPROM data would take them for data.

### What was tested

Eight KRS servos at 1.25 Mbps, all given one ID and separated again: 20 times out of 20, in 55 s and 9 restart cycles each, with every calibration unchanged. The two closest servos woke up 0.5 ms apart. Other baud rates and other servo types are untested. The measurements behind the timings are written down at the top of `rcb4/ics_separate.py`.

## RCB-4 board ROM (rcb4-rom)

A HeartToHeart4 project in an RCB-4 / RCB-4mini's ROM moves the servos at power-up
(hold, home position, startup motion) and sets trim and mixing that shift what the
servos are driven to. `RCB4Interface.open()` undoes all of that in RAM at every
connect (`flat=True`, the default). `rcb4-rom` makes it persistent, so the board
powers up without commanding any servo:

```bash
rcb4-rom show                  # what the board does at power-up
rcb4-rom flat-startup          # backs the ROM up to rcb4-rom-<date>.bin, then writes it
rcb4-rom restore rcb4-rom-<date>.bin   # put the project back
rcb4-rom backup rom.bin
```

`flat-startup` turns the ROM program off in the startup config (the startup routine
then stops right after writing it, before holding or moving any servo) and makes every
servo record start free, with no trim and no mixing. The green LED is lit from power-up
(`--no-led` to leave it off). The COM and ICS baud rates and the
ICS table are kept. Pass `--port` to pick the adapter.

`rcb4-rom`, like `RCB4Interface.open`, talks to the board at 625000 baud (switched in RAM,
so the board powers up at its ROM setting again). Not 1.25 Mbit/s: one RCB-4mini lost 459
of 1024 ROM reads at 1.25 M and none at 625 k, and at 625 k a control cycle that reads every
servo record and writes 22 targets still takes 17 ms (58.8 Hz), about the board's 15 ms
output cycle. `--baud 1250000` is faster on a board whose link holds at that rate;
`--baud 115200` is slower.

`rcb4-rom set-baud 1250000` makes the board power up at 1250000 baud on COM, for
firmware that talks to it at a fixed rate. It backs the ROM up first, like `flat-startup`,
and changes only the COM baud bits of the startup config (also in the config writes of a
`--blink` program), the same setting HeartToHeart4's "save all to ROM" stores. It needs a
HeartToHeart4 project in ROM; a ROM without one has no startup config to set it in.
`rcb4-rom show` prints the COM baud rate at power-up.

`rcb4-rom flat-startup --blink 3` also blinks the green LED 3 times (0.3 s on, 0.3 s
off) at power-up and then leaves it on, so a flat board can be told by eye (at most 3
blinks fit in place of the startup code it replaces). The ROM program runs during the
blinks, about 2 s; `rcb4-rom show` reports the blink count.

A board without a HeartToHeart4 project (its ROM erased, reading 0xFF) has no config word
or servo records to edit. `flat-startup` writes a small startup program at ROM address 0
instead, where the board starts its ROM program at power-up: it turns vector jumps and the
interpolation-end message off, blinks with `--blink`, sets the green LED and turns the ROM
program off. It changes those bits of the power-up config with AND / OR, so the baud rates
stay the firmware's, and the ICS table stays unassigned.

## Contributing

### Automatic Formatting
This repository uses `ruff` for both linting and formatting which is configured in `pyproject.toml`, you can run with:

```
pip install ruff
ruff format
ruff check --fix .
```

### Clang-Format
To install `clang-format`, you can use the following command:

```
pip install clang-format
```

Once installed, you can format your files using a `.clang-format` configuration file. To format a file, run:

```
clang-format -i <filename>
```

Replace `<filename>` with the name of the file you want to format. The `-i` option tells `clang-format` to edit the file in place.

## For JSK Users

### Worm Gear Module Calibration Tool

`armh7-tools` provides a comprehensive solution for calibrating and managing worm gear modules connected via the `ARMH7Interface`.
It facilitates the calibration of worm gears, reading of calibrated sensor data, and real-time display of sensor and worm gear values.
Designed for flexibility, it supports operations like calibration data update and in-place modification of YAML configuration files.

#### YAML Configuration Format

The calibration tool requires an input YAML file for worm gear modules configuration. 
This file contains a list of worm gears with their associated parameters: `worm_id`, `servo_id`, `sensor_id`,
and initial magnetic encoder value `magenc_init`.
Each worm gear is represented by a line in the YAML file with its parameters encapsulated in curly braces and prefixed by a dash, indicating a list item in YAML syntax.

```
 - {worm_id: 0, servo_id: 0, sensor_id: 38, magenc_init: 6502}
 - {worm_id: 1, servo_id: 2, sensor_id: 40, magenc_init: 3039}
 - {worm_id: 3, servo_id: 6, sensor_id: 44, magenc_init: 9502}
```

#### Reading Worm Gear Modules's calibration data

```
armh7-tools read-calib [--device DEVICE] output_file_path
```

`--device`, `-d`: Specify the device port. (Default: None)
`output_file_path`: Path to output the YAML file with calibration data.


##### Example

```
armh7-tools read-calib ./worm_calib.yaml
```

#### Calibrate Worm Gear Modules

```
armh7-tools calibrate [--device DEVICE] file_path [--inplace] [--update] [--output OUTPUT]
```

`--device`, `-d`: Specify the device port. (Default: None)
`file_path`: Path to the input YAML file containing worm gear configurations.
`--inplace`, `-i`: Overwrite the input YAML file with calibration results. (Optional)
`--update`, `-u`: Ignore and overwrite the current magenc_init values in the input YAML. (Optional)
`--output`, `-o`: Specify a path to save the calibrated data if not overwriting in-place. (Optional)

##### Example

When the `update` option is specified, the current posture of the robot will be modified, 
and upon pressing the Enter key, the angle at that moment will be set as the zero point. 
Consequently, the `magenc_init` value will be updated and written to the board, 

```
armh7-tools calibrate ./worm_calib.yaml --update
```

#### Print Sensor Values

This command displays real-time sensor values in a table format.

```
armh7-tools print-sensor
+------|----------|--------------|--------------|--------------|--------------|----------|----------|----------|----------+
|   ID |   Magenc |   Proximity1 |   Proximity2 |   Proximity3 |   Proximity4 |   Force1 |   Force2 |   Force3 |   Force4 |
|------|----------|--------------|--------------|--------------|--------------|----------|----------|----------|----------|
|   19 |     7365 |            0 |            0 |            0 |            0 |     1240 |     1167 |     1083 |     1037 |
|   20 |     3042 |            0 |            0 |            0 |            0 |     1209 |     1106 |     1075 |     1025 |
|   21 |    13800 |            0 |            0 |            0 |            0 |     1230 |     1106 |     1064 |     1003 |
|   22 |     9512 |            0 |            0 |            0 |            0 |     1222 |     1144 |     1123 |     1085 |
|   23 |    14182 |            0 |            0 |            0 |            0 |     1238 |     1179 |     1083 |     1040 |
+------|----------|--------------|--------------|--------------|--------------|----------|----------|----------|----------+
```

#### Print Worm Values

Displays real-time worm gear values in a table format.

```
armh7-tools print-worm
+------------|-------------|---------------|------------------|-----------------+
|   servo_id |   sensor_id |   magenc_init |   magenc_present |   present_angle |
|------------|-------------|---------------|------------------|-----------------|
|          0 |          38 |          6502 |             7368 |      -19.0283   |
|          2 |          40 |          3039 |             3039 |       -0        |
|          6 |          44 |          9502 |             9513 |       -0.241699 |
|          8 |          46 |          9783 |            14170 |      -96.394    |
+------------|-------------|---------------|------------------|-----------------+
```
