# Milestone 3: find the box, pick it up, rotate it

The robot finds a box by the April tag on its face, drives up to it, squares
it up, moves sideways so the claw lines up, and picks it up. Tipping the box
over (rotating it) is the next goal and is not written yet.

This page is the starting point for the team: what exists, how to run it,
every command, and what does not work yet.
[CLAW.md](CLAW.md) has the detailed claw reference and edge cases.
[TESTING_LOG.md](TESTING_LOG.md) records every test and tuning step, for the report.

- [What is programmed](#what-is-programmed)
- [Getting started](#getting-started)
- [Running the robot](#running-the-robot)
- [Every command](#every-command)
- [Writing your own program](#writing-your-own-program)
- [Tuning numbers](#tuning-numbers)
- [Limitations and open work](#limitations-and-open-work)

## What is programmed

The sketch is in [tme441-milestone-3](tme441-milestone-3/). It is the
Milestone 2 dead-reckoning sketch with the claw added.

| File | What it holds |
|---|---|
| `tme441-milestone-3.ino` | Startup, the stop check, and `runProgram()`, the part you edit |
| `claw_settings.h` | **Every claw number**: limits, flip, speeds, grab position, pins |
| `claw.ino` | Claw motors, pick up / drop / flip / sidestep |
| `claw_calibration.ino` | The Serial Monitor commands |
| `navigation.ino` | Finding the tag, driving to it, nudging the box square |
| `camera.ino` | Reading the HuskyLens |
| `driving.ino`, `motor_control.h` | Straight moves, turns, wheel speed control |
| `odometry.ino` | Position tracking from the wheel encoders |

### The claw

Side view, robot front on the left:

```
                                       [counterweight]
    ________________ arm ________________/
   |                      \
   | L-shaped tip         (A) servo: swings the arm
   |              (o)------+-------.
  (O) gripper     front     \  tilting assembly, pulled UP by rubber bands
      tire        tire       \________(B) stepper winch: winds a string
  .........                               that pulls the assembly DOWN
  :  box  :
```

| | Arm (motor A) | Assembly (motor B) |
|---|---|---|
| Motor | Hobby servo | 28BYJ-48 stepper on a ULN2003 board |
| Words | open / close | up / down |
| Unit | Percent: 0 % = fully closed, 100 % = 180 degrees open | Revolutions above fully down |
| Limit | 0 to 100 % | 0 to the "up" setting (0.7 rev on our robot) |

Both are measured from **fully down**, because that is the limit that
matters: hardest grip, and nothing gets broken. There are no sensors on the
claw. The robot remembers where it last sent each motor and stores that in
the Mega's EEPROM, so it still knows after power-off. Everything else (how
far "open" and "up" go, directions, flip numbers, speeds) is a number in
`claw_settings.h`.

### What the robot does when it runs

1. Waits 5 seconds after power-on.
2. Moves the claw to home: assembly up, arm open.
3. Turns in steps until the camera sees tag 10, then centres on it.
4. Drives straight in using the ultrasonic sensor and stops 5.5 cm from the box.
5. **Nudge:** pushes the box 3 cm so it turns flat against the robot.
6. Backs off 35 cm, finds the tag again, centres, and drives back to 5.5 cm.
7. **Sidestep:** back 16 cm, turn 90 degrees right, drive 5.5 cm, turn 90
   degrees left, lower the assembly, drive 16.5 cm in.
8. **Pick up:** closes the arm and lifts the assembly with the box.
9. Puts the box straight back down and lets go.
10. Backs up (`FLIP_STEP_BACK_CM`) and **flips** the box: arm and assembly
    move together while the robot backs up a little more.

If any step fails (tag not found, a wheel stalls, no ultrasonic echo) the
robot stops where it is. It does not retry.

## Getting started

### 1. Software

- Install the **Arduino IDE 2**. It includes the Servo and EEPROM libraries.
- In the IDE's Library Manager install **Encoder** (by Paul Stoffregen).
- Install the **HUSKYLENS** library from DFRobot (download the zip from
  DFRobot's HUSKYLENSArduino GitHub page and use
  Sketch > Include Library > Add .ZIP Library). It is not in this repo.
- Get the code: clone the repo and switch to the branch `MS3-Ali`.

### 2. Wiring (Arduino Mega 2560)

| Part | Pins |
|---|---|
| Right drive motor | direction 12 and 11, speed 10 |
| Left drive motor | direction 7 and 8, speed 9 |
| Right encoder | 21, 20 |
| Left encoder | 18, 19 |
| Ultrasonic sensor | trigger 22, echo 23 |
| HuskyLens camera | Serial3 (pins 14 and 15), 9600 baud |
| Arm servo signal | 6 |
| Stepper board IN1 to IN4 | 24, 25, 26, 27 |

The HuskyLens must already have learned the box's tag, and must report it as
**ID 10**. Check the ID on the camera's own screen. To use a different tag,
change `BLOCK_TAG_ID` in `tme441-milestone-3.ino`.

### 3. Upload

Close every Serial Monitor first: an upload cannot share the USB port.

- **Arduino IDE:** File > Open > `tme441-milestone-3.ino`. Tools > Board >
  Arduino Mega or Mega 2560. Tools > Port > the Mega. Click Upload.
- **VS Code:** Ctrl+Shift+P > Run Task > **Arduino: Upload a sketch** >
  Milestone 3. This task is in `.vscode/tasks.json` at the top of the repo.
  It assumes Windows, the Arduino IDE installed in its default place, and the
  robot on COM4; edit the file if yours differ.

Do **not** use the Arduino Maker Workshop extension's own Upload button
unless the Milestone 3 folder is the folder you opened. It uploads whichever
sketch folder the workspace points at, which has been Milestone 2.

Keep the wheels off the table when you upload. The program starts by itself
5 seconds after the upload finishes.

### 4. Serial Monitor

9600 baud, any line ending. Opening the monitor restarts the board. The
first line tells you what is running:

```
MILESTONE 3. Program starts in 5 s.
Send anything now to calibrate the claw instead.
```

If you see `HuskyLens Connected!` with no `MILESTONE 3` line above it, the
board is running the Milestone 2 sketch.

### 5. Set up the claw (new board, or the claw was rebuilt)

The numbers for our robot are already in `claw_settings.h`. Do this for a
new Mega, after mechanical changes, or if the remembered position is wrong.

1. Open the Serial Monitor and send any key within 5 seconds.
2. `release`, then lower the arm fully by hand. Lower the assembly with
   `nudge -0.1` (repeat) or `force -0.1` until it is at the bottom. Do not
   force the assembly by hand: the stepper's gearbox can strip.
3. `lock`. Both motors now read 0.
4. `nudge 0.05`. The assembly should rise slightly. If it pulls down
   instead, change `ASSY_INVERTED` in `claw_settings.h`, upload, and redo
   steps 2 and 3.
5. `test arm`. Keep clear the first time. If the arm swings the wrong way,
   change `ARM_INVERTED` in `claw_settings.h`, upload, and redo steps 2 and 3.
6. Try how far each should go up with `assy 0.7` and `arm 40`, checking
   with `test assy` and `test arm`. Put the values you like into
   `ASSY_UP_REVS` and `ARM_OPEN_PERCENT` in `claw_settings.h`.
7. Put the box in place and run `test grab`.

## Running the robot

**Before every run**

1. Send a key during the 5 second wait to open the command menu.
2. `fall`, and check by eye that the arm and assembly really are fully down.
3. `pos` should read arm 0 % and assembly 0.00 rev. If not, `zero` while
   both are truly down.
4. `rise` so the claw is up and out of the way.

**Tethered (USB connected)**

- Type `run` to start the program.
- Type `stop` (or anything) at any time. The wheels brake, the claw stops,
  and the command menu opens.
- `run` after a stop starts the program again from the beginning.

**Untethered**

- Place the robot about half a metre from the box, facing roughly at the
  face with tag 10. Leave 20 cm of clear floor behind and to the right.
- Switch the power on. It starts after 5 seconds.
- The power switch is the only stop.

## Every command

Typed in the Serial Monitor. Available after sending a key during the
startup wait, after a stop, or after the program finishes.

### Move

| Command | What it does |
|---|---|
| `open` | Arm to its open setting |
| `close` | Arm to 0 % (fully closed) |
| `open 50` or `close 50` | Arm to 50 %. Either word works. Kept inside 0 to 100. |
| `up` | Assembly to its up setting |
| `down` | Assembly to 0 rev (fully down) |
| `up 0.5` or `down 0.5` | Assembly to 0.5 rev above fully down. Either word works. Stops at the up setting. |
| `rise` | Assembly up, then arm open |
| `fall` | Assembly down, then arm closed |
| `sync 0 0.7 3` | Arm to 0 % **and** assembly to 0.7 rev at the same time, both arriving after 3 s. Leave the seconds out for as fast as possible. |
| `pickup` | Arm open, assembly down, arm closed as hard as it can, assembly up |
| `drop` | Assembly down (if it is not already), then arm fully open |

### Flip (tip the box over)

The flip is one combined move: the arm and the assembly start together and
each goes from its start to its end position over its own time. Part-way
through the arm's move, the robot also backs up a little. **The wheels move.**

| Command | What it does |
|---|---|
| `flip` | Go to the flip start position, then do the flip |
| `flip start` | Go to the flip start position only (arm first, then assembly) |
| `flip test` | `pickup`, `drop`, drive back `fstep` cm, then `flip`. **The wheels move.** |

### Set (lasts until the next restart)

These change a number for quick tries. To keep a value, put it in
`claw_settings.h` and upload. `pos` prints the current values.

| Command | Number in `claw_settings.h` |
|---|---|
| `flip arm start 30` | `FLIP_ARM_START`: arm position when the flip begins [%] |
| `flip arm end 0` | `FLIP_ARM_END`: arm position when the flip ends [%] |
| `flip arm time 2` | `FLIP_ARM_TIME`: how long the arm takes [s] |
| `flip assy start 0` | `FLIP_ASSY_START`: assembly height when the flip begins [rev] |
| `flip assy end 0.5` | `FLIP_ASSY_END`: assembly height when the flip ends [rev] |
| `flip assy time 2` | `FLIP_ASSY_TIME`: how long the assembly takes [s] |
| `flip back at 70` | `FLIP_BACK_AT`: how far through the arm's move the robot starts backing up [%] |
| `fstep 12` | `FLIP_STEP_BACK_CM`: how far `flip test` backs up between the drop and the flip [cm] |
| `fturn 5` | `FLIP_STEP_TURN_DEG`: after that step back, turn this much counter-clockwise to undo the drift [deg]; negative = clockwise |
| `flip back cm 2` | `FLIP_BACK_CM`: how far the robot backs up during the flip [cm]; 0 = stay put |
| `arm 40` | `ARM_OPEN_PERCENT`: where "open" puts the arm |
| `assy 0.7` | `ASSY_UP_REVS`: where "up" puts the assembly, and the highest allowed |

A time of 0, or one too short for the motor, runs that motor as fast as it
safely can. The assembly never goes above `ASSY_UP_REVS`.

### Position

| Command | What it does |
|---|---|
| `pos` | Print positions and the current settings |
| `zero` | Both positions become 0. Nothing moves. |
| `release` | Both motors off. The arm can then be moved by hand; the assembly cannot. |
| `lock` | Both positions become 0 and the servo switches on at 0 % |
| `nudge 0.05` | Assembly 0.05 rev up from where it is; negative = down. Max 0.25 per command. Stops at 0, but can pass the up setting. |
| `force -0.05` | Same as `nudge` but ignores both limits. Recovery only. |

### Test and run

| Command | What it does |
|---|---|
| `test arm` | close, open, wait 2 s, close |
| `test assy` | down, up, wait 2 s, down |
| `test grab` | `pickup`, wait 5 s, `drop` |
| `run` | Leave the menu and start the program. **The wheels move.** |
| `stop` (or anything) | While the program runs: brake and open this menu |
| anything else | Prints "Not a command." and the command list |

What happens in the awkward cases (locking when the arm is not down, a
power cut mid-move, going past a limit) is in [CLAW.md](CLAW.md).

## Writing your own program

Edit `runProgram()` near the top of `tme441-milestone-3.ino`. It currently is:

```cpp
void runProgram() {
  if (!driveToBox(BLOCK_TAG_ID)) return;
  if (!moveToGrabPosition()) return;
  flipTest();  // Pick up, put down, step back, flip.
}
```

| Function | What it does |
|---|---|
| `driveToBox(id)` | Find the tag, stop 5.5 cm away, nudge the box square, back off, re-centre, stop 5.5 cm away again. `false` on failure. |
| `driveToTag(id, stop_cm)` | Find the tag, centre on it, drive straight in and stop `stop_cm` away. Returns 1 on success. |
| `moveToGrabPosition()` | The sidestep. Ends with the assembly down and the claw over the box. `false` on failure. |
| `pickUp()` | Arm open, assembly down, arm closed, assembly up |
| `drop()` | Assembly down, arm open |
| `syncMove(arm_percent, arm_seconds, assy_revs, assy_seconds)` | Arm and assembly start together and each arrives after its own time. A time too short for a motor is stretched to its fastest safe one. |
| `flipBlock()` | Go to the flip start position, then `syncMove` to the flip end. Numbers are the `FLIP_...` values in `claw_settings.h`. |
| `flipStart()` | Go to the flip start position only |
| `flipTest()` | `pickUp()`, `drop()`, back up `FLIP_STEP_BACK_CM`, `flipBlock()`. `false` if the step back fails. |
| `clawHome()` | Assembly up, arm open |
| `armUp()`, `armDown()`, `armTo(percent, speed)` | Move the arm |
| `assyUp()`, `assyDown()`, `assyTo(revs)` | Move the assembly |
| `driveDistance(cm)` | Straight; negative = backward. `false` on failure. |
| `rotateCCW(deg)` | Turn in place; negative = clockwise. `false` on failure. |
| `returnToStart()` | Drive back to where the robot was switched on |

## Tuning numbers

| Number | File | Now | Change it when |
|---|---|---|---|
| `BLOCK_TAG_ID` | main sketch | 10 | Approaching a different tag |
| `START_DELAY_MS` | main sketch | 5000 | The startup wait is too short or long |
| `BOX_STOP_CM` | `navigation.ino` | 5.5 | The stop distance from the box is wrong |
| `NUDGE_PUSH_CM` | `navigation.ino` | 3 | The box does not turn fully square |
| `NUDGE_REPEATS` | `navigation.ino` | 1 | One push is not enough |
| `NUDGE_BACK_CM` | `navigation.ino` | 35 | The camera cannot find the tag after backing off |
| `BUMPER_LEAD_CM` | `navigation.ino` | 0 | Something other than the sensor face touches the box first |
| `CAMERA_BLIND_MIN_CM`, `CAMERA_BLIND_MAX_CM` | `navigation.ino` | 7.5, 17.5 | The distances at which the camera sees the top tag change |
| `GRAB_SHIFT_RIGHT_CM` | `claw_settings.h` | 5.5 | The claw ends up left or right of the box |
| `GRAB_FORWARD_CM` | `claw_settings.h` | 0.5 | The claw ends up too near or too far |
| `GRAB_BACK_CM` | `claw_settings.h` | 16 | The robot clips the box while turning |
| `ARM_OPEN_SPEED_PERCENT_S`, `ARM_CLOSE_SPEED_PERCENT_S` | `claw_settings.h` | 50, 50 | The arm is too slow, or skips gear teeth |
| `ARM_MAX_SPEED_PERCENT_S` | `claw_settings.h` | 150 | The arm's top speed in a `sync` or `flip` move |
| `ASSY_MAX_REVS_S` | `claw_settings.h` | 0.20 | The assembly is too slow, or the stepper stalls |
| `ARM_OPEN_PERCENT`, `ASSY_UP_REVS` | `claw_settings.h` | 100, 0.7 | How far "open" and "up" go |
| `FLIP_ARM_...`, `FLIP_ASSY_...` | `claw_settings.h` | 55, 0, 2 and 0, 0.5, 0.5 | The flip start, end, and time for each motor. The assembly runs flat out: its time is shorter than the stepper can manage. |
| `FLIP_STEP_BACK_CM`, `FLIP_STEP_TURN_DEG` | `claw_settings.h` | 11, 2 | Where the robot stands for the flip: back-up after the drop, then a small counter-clockwise turn to undo drift |
| `FLIP_BACK_AT`, `FLIP_BACK_CM` | `claw_settings.h` | 60, 5 | The back-up during the flip: when it starts (% of the arm's move) and how far |
| `ARM_INVERTED`, `ASSY_INVERTED` | `claw_settings.h` | false, true | A motor moves the wrong way |

Edit a number, save, and upload. Uploading does not lose the claw's
remembered position.

## Limitations and open work

### Not built yet

- **Tipping the box (goal 2) works from the grab position.** `flip test`
  (pick up, put down, step back, flip) has been tuned on the robot and the
  numbers are in `claw_settings.h`. It has not yet been run as part of the
  full program after driving to the box, and it flips once, not to a chosen
  face.
- **Detecting a failed tip and retrying (goal 3).** Nothing is written.
- **Drop-off location.** The program just backs up 20 cm and lets go.
- **Beeper.** Planned: a beep one second before the arm moves, with single,
  double, and triple beeps meaning different things. Needs a buzzer.

### Squaring the box

- **A box at about 45 degrees jams.** The only thing that touches the box
  during the nudge is the ultrasonic sensor, which is narrow. A corner
  catches on it and the box does not turn. There is no retry.
- **No check that the nudge worked.** The robot pushes once and assumes the
  box is now square.
- **Probably needs hardware.** A flat bar across the front of the robot, low
  down and wider than the box, would turn the box reliably from any angle.
  `BUMPER_LEAD_CM` is ready for that.
- **Wasted second approach.** After the nudge the robot backs off 35 cm,
  drives back in to 5.5 cm, and then the sidestep immediately backs up
  16 cm again. The sidestep could start from the backed-off position.
- **Camera squaring was tried and removed.** The camera only reports a box
  around the tag, so it can tell that the tag looks narrow but not which
  side the robot is on, and it is too coarse near head-on.

### Camera

- **Two faces visible at an angle.** When the box is turned, the camera
  sees two faces and so two tags. The code only follows tag 10 and ignores
  the other one. If tag 10 is not on a visible face the robot never finds
  the box. The second tag could be used to work out which way the box is
  turned; that is not written.
- **Top tag.** Between 7.5 and 17.5 cm the camera can also see the tag on
  top of the box. The robot backs out of that band before looking, but the
  check relies on the ultrasonic sensor pointing at the box.
- **The camera cannot see the box at 5 cm.** The requirement is to work
  from 5 to 50 cm, so a start that close has to be handled with the
  ultrasonic sensor instead (for example, back away until the camera can
  see the tag). Not written. The blind-band check above only covers 7.5 to
  17.5 cm.
- **Camera range and centre constants** in `camera.ino` are still the
  provisional values from Milestone 2.

### Claw

- **No position sensors.** A power cut during a move, a stalled or skipping
  stepper, or moving the arm by hand all leave the remembered position
  wrong. Fix: put both fully down and `zero`.
- **Arm 0 % is the servo's own end stop.** If the arm hits something before
  the servo reaches that end, the servo keeps pushing. That is the intended
  grip, but it draws a lot of current and can reset the Mega if the servo
  shares the Arduino's 5 V supply.
- **The stepper is unpowered when stopped** and relies on its gearbox to
  hold. `ASSY_HOLD_WHEN_STOPPED` in `claw_settings.h` changes that.

### Driving and control

- **No retries.** Any failure stops the program.
- **The sidestep is dead reckoning.** It relies on the wheel encoders
  through two 90 degree turns, with distances tuned by hand on one floor.
- **Stop needs the USB cable.** Untethered, only the power switch stops it.
  After a stop, `run` restarts from the beginning, not from where it was.
- **Opening the Serial Monitor restarts the board.**

### Tested and not tested

| Tested on the robot | Written but not confirmed on the robot |
|---|---|
| Claw calibration and every claw command | The `stop` command |
| `test grab` picks the box up | Lowering the assembly before the final drive-in |
| Drive to the tag and stop | The 0.5 cm closer grab position |
| Nudge (works below about 45 degrees) | Backing out of the camera's blind band |
| Sidestep position, "pretty good" at 5.5 cm | The full program ending in a flip |
| `flip test` from the grab position, with the settings file | |
