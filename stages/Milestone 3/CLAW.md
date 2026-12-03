# Claw reference

How the claw is measured, every calibration command, every function you can
call from a program, and what happens in the awkward cases.

Code: [claw.ino](tme441-milestone-3/claw.ino) (motors, settings, programs) and
[claw_calibration.ino](tme441-milestone-3/claw_calibration.ino) (Serial Monitor commands).

## The two motors

| | Arm (motor A) | Assembly (motor B) |
|---|---|---|
| Motor | Hobby servo, pin 6 | 28BYJ-48 stepper on a ULN2003 board, pins 24-27 |
| What it does | Swings the arm with the gripper tire | Winch: winds a string that pulls the whole assembly down against the rubber bands |
| Unit | Percent | Revolutions of the stepper's output shaft |
| Zero | 0 % = fully closed (down) | 0 rev = fully down |
| Maximum | 100 % = 180 degrees up | The `assy` setting (0.7 rev at the moment) |
| Words | open / close | up / down |

Both are measured from fully down, because down is the limit that matters:
it gives the hardest grip and it is where parts could break.

Neither motor has a sensor. The robot only *remembers* where it last sent
each motor. That memory, the two "how far up" settings, and the two direction
flips are stored in the Mega's EEPROM, so they survive power-off and uploads.

## Calibration commands

After power-on or reset the robot prints `MILESTONE 3. Program starts in 5 s.`
and waits. Send anything from the Serial Monitor (9600 baud, any line ending)
during that wait to open calibration instead of running the program. The
wheels never move in calibration; `run` leaves it and starts the program. Every command ends by saving and printing
the positions.

**Stopping a running program:** send anything (for example `stop`) while the
program is running. The wheels brake, the claw stops where it is, and
calibration opens so you can type any command. `run` then restarts the
program from the beginning, after the 5 s wait. This needs the USB cable
connected; untethered, use the power switch.

### Move

| Command | What it does | Limits |
|---|---|---|
| `open` | Arm to its open setting | |
| `close` | Arm to 0 % | |
| `open 50` or `close 50` | Arm to 50 %. The two words do the same thing. | Kept inside 0-100 %. Ignores the open setting. |
| `up` | Assembly to its up setting | |
| `down` | Assembly to 0 rev | |
| `up 0.5` or `down 0.5` | Assembly to 0.5 rev above fully down. The two words do the same thing. | Kept inside 0 to the up setting. Asking for more prints a note and stops at the setting. |
| `rise` | Assembly up, then arm open | |
| `fall` | Assembly down, then arm closed | |
| `nudge 0.05` | Assembly 0.05 rev up from where it is (`-` = down) | At most 0.25 rev per command. Stops at 0. **Can go above the up setting.** |
| `force -0.05` | Same as `nudge` | At most 0.25 rev per command. **Ignores both limits.** Recovery only. |
| `release` | Both motors off | |
| `lock` | Both positions become 0, and the servo switches on at 0 % | |
| `pos` or `show` | Print positions and settings | |
| `run` | Leave calibration and start the program. **The wheels move.** | |

### Set up

| Command | What it does |
|---|---|
| `zero` | Both positions become 0. Nothing moves; the servo is switched off. |
| `arm 40` | "Open" now means 40 %. Nothing moves. |
| `assy 0.7` | "Up" now means 0.7 rev, and that is also the highest the assembly is allowed to go. Accepts 0 to 10. Nothing moves. |
| `flip arm` | Reverses the arm direction. Nothing moves. |
| `flip assy` | Reverses the assembly direction. Nothing moves. Put the assembly fully down and `zero` afterwards. |

### Test

| Command | Steps |
|---|---|
| `test arm` | close, open, wait 2 s, close |
| `test assy` | down, up, wait 2 s, down |
| `test grab` | 1. assembly up 2. arm open 3. assembly down 4. wait 5 s 5. arm closed (grip) 6. assembly up (lift) 7. wait 5 s 8. assembly down 9. arm open (let go) 10. assembly up |

Anything else you type prints the command list.

## Cases worth knowing

### Does a test depend on where things start?

No. Every step is "go to this position", not "move by this much", so the
sequence is the same from any starting point. A step whose motor is already
there finishes immediately (arm steps still pause 0.4 s).

One consequence: if you start `test grab` while already holding a box
(assembly down, arm closed), steps 1 and 2 lift the box and then open the
arm, dropping it.

### `release` and `lock`

- `release` cuts power to both motors. The remembered positions do not change.
- The **servo** arm then moves by hand. The **stepper** does not: its gearbox
  still resists, and forcing it can strip the gears. Lower the assembly with
  `down` or `nudge` before releasing.
- `lock` means "where everything is right now is fully down".
  - **Arm not actually at fully down:** the servo switches on at 0 %, which
    is its own end stop, so the arm snaps there at full servo speed.
  - **Assembly not actually at fully down:** it does not move, but its zero
    is now too high. `down` will stop short of the real bottom and `up` will
    go higher than before. Fix: `nudge` it to the real bottom, then `zero`.
- A move command after `release` without `lock` switches the servo back on
  at its remembered position. If you moved the arm by hand, it jumps back.

### `zero` compared with `lock`

Both set both positions to 0. `zero` moves nothing and leaves the servo off;
`lock` also switches the servo on so it holds at 0 %.

### Going past a limit

- Below 0: every command stops at 0, except `force`.
- Above the up setting: `up N` stops at the setting. `nudge` and `force` can
  pass it; the next `up` or `down` brings the assembly back inside the range.
- Lowering `assy` below the current position moves nothing until the next
  `up` or `down`.

### After a `flip`

- `flip arm`: the same servo angle now has the opposite meaning, so the
  remembered position is mirrored (30 % becomes 70 %) and the arm stays put.
- `flip assy`: the remembered position no longer means anything. Put the
  assembly fully down and type `zero`.

### Power, resets, and stalls

- **Restart or new upload:** nothing moves during the startup wait or in calibration. The servo
  stays off until the first arm command, then switches on at the remembered
  position, so it should not jump.
- **Power cut in the middle of a move:** positions are saved at the *end* of
  each move, so the memory holds the position from before the move. Put both
  fully down and `zero`.
- **Assembly blocked or skipping steps:** the steps are still counted, so the
  remembered position ends up wrong. Put it fully down and `zero`.
- **Stepper when stopped:** unpowered, held by its gearbox. Set
  `ASSY_HOLD_WHEN_STOPPED` to `true` in `claw.ino` if the rubber bands drag it.

### Recovering a lost position

1. `release`, then lower the arm by hand.
2. Bring the assembly to the real bottom with `nudge -0.1` (use
   `force -0.1` if the robot thinks it is already at 0).
3. `lock`.

## Functions for your own program

After the 5 s startup wait (or `run`), the robot starts the camera, moves
the claw to home (assembly up, arm open), and runs `runProgram()` in
[tme441-milestone-3.ino](tme441-milestone-3/tme441-milestone-3.ino).

| Function | What it does |
|---|---|
| `clawHome()` | Assembly up, then arm open. Use before driving. |
| `armUp()` / `armDown()` | Arm to its open setting / to 0 % |
| `armTo(percent, speed)` | Arm to any position, 0-100 %, at `speed` percent per second |
| `assyUp()` / `assyDown()` | Assembly to its up setting / to 0 rev |
| `assyTo(revs)` | Assembly to any height from 0 to the up setting |
| `grabBlock()` | arm open, assembly down, arm closed, assembly up |
| `releaseBlock()` | assembly down, arm open, assembly up |
| `moveToGrabPosition()` | From "centred on the box, sensor 5.5 cm away": claw home, back up 16 cm, turn 90 right, drive 5.5 cm, turn 90 left, lower the assembly (arm still open), drive 16.5 cm in. Ends 5.5 cm to the right, same heading, assembly down. Returns `false` if a move fails. |
| `driveToBox(id)` | Find the tag and stop 5.5 cm away, push the box 3 cm so it turns square to the robot, back off 35 cm, then centre on the tag again and stop 5.5 cm away. Returns `false` on failure. Settings are at the top of `navigation.ino`. |
| `driveToTag(id, stop_cm)` | Find the tag, centre on it, drive straight at it and stop `stop_cm` away. Returns 1 on success. |
| `driveDistance(cm)` / `rotateCCW(deg)` | Straight move (negative = backward) / turn in place (negative = clockwise) |

## Settings in `claw.ino`

| Setting | Now | Meaning |
|---|---|---|
| `ARM_SERVO_PIN`, `ASSY_PINS` | 6; 24-27 | Wiring |
| `ARM_OPEN_SPEED_PERCENT_S` | 50 | Arm speed going up |
| `ARM_CLOSE_SPEED_PERCENT_S` | 50 | Arm speed coming down; too fast skips gear teeth |
| `ASSY_MAX_REVS_S` | 0.20 | Assembly cruise speed |
| `ASSY_START_REVS_S` | 0.07 | Assembly speed at the start and end of a move |
| `ASSY_RAMP_REVS` | 0.05 | Distance spent speeding up and slowing down |
| `ASSY_HOLD_WHEN_STOPPED` | false | Keep the stepper powered when stopped |
| `GRAB_BACK_CM` | 16 | How far the sidestep backs up before turning |
| `GRAB_SHIFT_RIGHT_CM` | 5.5 | How far the sidestep moves the robot to the right |
| `GRAB_FORWARD_CM` | 0.5 | Finish closer to (+) or further from (-) the box |
| `DEFAULT_*` | | Used only on a board that has never been calibrated |

The open setting, up setting, and direction flips are not in the code: set
them with `arm`, `assy`, and `flip` in calibration mode.
