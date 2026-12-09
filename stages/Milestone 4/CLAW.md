# Claw reference: the awkward cases

The command tables, the functions, and the getting-started steps are in
[README.md](README.md). This page explains how the claw keeps track of
itself and what happens when things do not go to plan.

Code: [claw_settings.h](tme441-milestone-3/claw_settings.h) (every number),
[claw.ino](tme441-milestone-3/claw.ino) (motors and moves), and
[claw_calibration.ino](tme441-milestone-3/claw_calibration.ino) (commands).

## How the claw knows where it is

| | Arm (motor A) | Assembly (motor B) |
|---|---|---|
| Motor | Hobby servo, pin 6 | 28BYJ-48 stepper on a ULN2003 board, pins 24-27 |
| Unit | Percent | Revolutions of the stepper's output shaft |
| Zero | 0 % = fully closed (down) | 0 rev = fully down |
| Maximum | 100 % = 180 degrees open | `ASSY_UP_REVS` |

Neither motor has a sensor. The robot only *remembers* where it last sent
each motor, and saves that to the Mega's EEPROM after every move. Nothing
else is stored on the Mega: all settings are numbers in `claw_settings.h`.

- The **servo** always knows its own absolute angle. 0 % is the servo's own
  end stop, whatever position the arm happens to be meshed at.
- The **stepper** only counts steps from wherever it was called zero.

## Where a number comes from

1. At power-on, every setting has the value written in `claw_settings.h`.
2. A SET command (`arm`, `assy`, `flip arm ...`, `flip assy ...`) changes
   it for now.
3. A restart, reset, or opening the Serial Monitor puts it back to the
   value in the file.

So tune with commands, read the result with `pos`, and type the numbers you
want to keep into `claw_settings.h`.

## Does a move depend on where things start?

No. Every step is "go to this position", not "move by this much". A step
whose motor is already there finishes immediately (arm steps still pause
0.4 s). `pickup`, `drop`, `flip`, and the tests all behave the same from any
starting point.

Two consequences:

- `pickup` while already holding a box opens the arm first, dropping it.
- `flip` always moves to the flip start position first, arm then assembly.

## `release` and `lock`

- `release` cuts power to both motors. The remembered positions do not change.
- The **servo** arm then moves by hand. The **stepper** does not: its gearbox
  still resists, and forcing it can strip the gears. Lower the assembly with
  `down` or `nudge` instead.
- `lock` means "where everything is right now is fully down".
  - **Arm not actually at the servo's end stop:** the servo switches on at
    0 % and snaps there at full speed. `lock` cannot move the arm's zero.
    If the arm reaches its mechanical bottom before the servo reaches its
    end, the servo stalls against it: that overheats the servo and can
    reset the Mega. Fix it mechanically: with the servo at `close`, re-mesh
    the gears so the arm sits at its fully-down position.
  - **Assembly not actually at fully down:** it does not move, but its zero
    is now too high. `down` will stop short of the real bottom and `up` will
    go higher than before. Fix: `nudge` it to the real bottom, then `zero`.
- A move command after `release` without `lock` switches the servo back on
  at its remembered position. If you moved the arm by hand, it jumps back.

`zero` sets both positions to 0 like `lock`, but leaves the servo off.

## Going past a limit

- Below 0: every command stops at 0, except `force`.
- Above the up setting: `up N`, `sync`, and `flip` stop at the setting.
  `nudge` and `force` can pass it; the next `up` or `down` brings the
  assembly back inside the range.
- Lowering `assy` below the current position moves nothing until the next
  `up` or `down`.

## Times in `sync` and `flip`

- Each motor ramps up and down (`SYNC_RAMP`), so its steady speed is about 1.2 times its average.
- A time too short for a motor is stretched to that motor's fastest safe
  time: `ARM_MAX_SPEED_PERCENT_S` for the arm, `ASSY_MAX_REVS_S` for the
  assembly. A time of 0 therefore means "as fast as possible".
- In `flip` the two motors start together but can have different times, so
  one can finish before the other.

## Power, resets, and stalls

- **Restart or new upload:** nothing moves during the startup wait or in
  the command menu. The servo stays off until the first arm command, then
  switches on at the remembered position, so it should not jump.
- **Power cut in the middle of a move:** positions are saved at the *end* of
  each move, so the memory holds the position from before the move. Put both
  fully down and `zero`.
- **Assembly blocked or skipping steps:** the steps are still counted, so the
  remembered position ends up wrong. Put it fully down and `zero`.
- **Stepper when stopped:** unpowered, held by its gearbox. Set
  `ASSY_HOLD_WHEN_STOPPED` to `true` in `claw_settings.h` if the rubber
  bands drag it.
- **Changing `ARM_INVERTED` or `ASSY_INVERTED`:** the remembered position no
  longer means anything. Put both fully down and `zero`.

## Recovering a lost position

1. `release`, then lower the arm by hand.
2. Bring the assembly to the real bottom with `nudge -0.1` (use
   `force -0.1` if the robot thinks it is already at 0).
3. `lock`.
