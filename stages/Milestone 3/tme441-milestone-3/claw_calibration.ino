/*
 * claw_calibration.ino - Set up the claw from the Serial Monitor (9600 baud).
 *
 * Opens when anything is sent during the 5 s startup wait. Every change is
 * saved to EEPROM straight away, so it is still there after a restart or a
 * new upload. The wheels never move here; "run" leaves and starts the program.
 * It also opens when anything is sent while the program is running (a stop).
 *
 * Procedure:
 *   1. Put the arm AND the assembly fully down by hand, then type:  zero
 *   2. Check directions with small moves:  nudge 0.05   and   test arm
 *      Wrong way? Type  flip assy  or  flip arm.
 *   3. Set how far each one goes up:  assy 0.7   and   arm 40
 *   4. Check with:  test assy,  test arm,  test grab
 *
 * Words: the ARM opens and closes, the ASSEMBLY goes up and down, and
 * rise / fall move both.
 */

void printClawHelp() {
  Serial.println(F("--- Claw calibration ---"));
  Serial.println(F("MOVE"));
  Serial.println(F("  open / close   arm fully open / fully closed"));
  Serial.println(F("  open 50        arm to 50 %   (0 = closed, 100 = 180 deg; close 50 is the same)"));
  Serial.println(F("  up / down      assembly fully up / fully down"));
  Serial.println(F("  up 0.5         assembly to 0.5 rev above fully down (down 0.5 is the same)"));
  Serial.println(F("  rise / fall    both fully up / both fully down"));
  Serial.println(F("  nudge 0.05     assembly 0.05 rev up (- = down), stops at 0"));
  Serial.println(F("  force -0.05    same, but ignores the limits (recovery only)"));
  Serial.println(F("  release        switch both motors off so they can be moved by hand"));
  Serial.println(F("  lock           motors back on; where they are now becomes 0 (fully down)"));
  Serial.println(F("  pos            print the positions"));
  Serial.println(F("SET UP"));
  Serial.println(F("  zero           both motors are fully DOWN right now"));
  Serial.println(F("  arm 40         'open' means 40 %"));
  Serial.println(F("  assy 0.7       'up' means 0.7 rev - also the highest allowed"));
  Serial.println(F("  flip arm / flip assy   reverse a direction"));
  Serial.println(F("TEST"));
  Serial.println(F("  test arm       close -> open -> wait 2 s -> close"));
  Serial.println(F("  test assy      down -> up -> wait 2 s -> down"));
  Serial.println(F("  test grab      pick up, hold 5 s, put down, let go, up"));
  Serial.println(F("  show           print the saved settings"));
  Serial.println(F("  run            leave calibration and start the program (WHEELS MOVE)"));
}

void printClawStatus() {
  Serial.print(F("ARM  at ")); Serial.print(claw.arm_percent, 0);
  Serial.print(F(" %, opens to ")); Serial.print(claw.arm_up_percent, 0);
  Serial.println(claw.arm_reversed ? F(" %, flipped") : F(" %"));
  Serial.print(F("ASSY at ")); Serial.print((float)claw.assy_steps / ASSY_STEPS_PER_REV);
  Serial.print(F(" rev, rises to ")); Serial.print(claw.assy_up_revs);
  Serial.println(claw.assy_reversed ? F(" rev, flipped") : F(" rev"));
}

// Returns only when "run" is typed.
void clawCalibration() {
  printClawHelp();
  printClawStatus();
  while (true) {
    if (!Serial.available()) { delay(10); continue; }
    String line = Serial.readStringUntil('\n');
    line.trim();
    line.toLowerCase();
    if (line.length() == 0) continue;
    const float value = line.substring(line.lastIndexOf(' ') + 1).toFloat();

    if (line == "run") return;
    if (line == "release") {
      arm_servo.detach();
      assyCoilsOff();
      Serial.println(F("Motors off. Set both fully down by hand, then type: lock"));
    } else if (line == "lock") {
      claw.arm_percent = 0.0f;
      claw.assy_steps = 0;
      armTo(0.0f, ARM_CLOSE_SPEED_PERCENT_S);  // Servo switches on at 0 %.
    } else if (line == "zero") {
      arm_servo.detach();  // Forget where the servo was driven to.
      claw.arm_percent = 0.0f;
      claw.assy_steps = 0;
    } else if (line == "flip arm") {
      // Same servo angle, opposite meaning: 30 % one way is 70 % the other.
      claw.arm_reversed = !claw.arm_reversed;
      claw.arm_percent = 100.0f - claw.arm_percent;
    } else if (line == "flip assy") {
      claw.assy_reversed = !claw.assy_reversed;
      Serial.println(F("Put the assembly fully down again and type: zero"));
    } else if (line.startsWith("arm ")) {
      claw.arm_up_percent = constrain(value, 0.0f, 100.0f);
    } else if (line.startsWith("assy ")) {
      claw.assy_up_revs = constrain(value, 0.0f, ASSY_MAX_UP_REVS);
    } else if (line.startsWith("nudge ")) {
      // Never below fully down; may go above the up setting to explore.
      const long steps = (long)(constrain(value, -0.25f, 0.25f) * ASSY_STEPS_PER_REV);
      assyJog(max(steps, -claw.assy_steps));
    } else if (line.startsWith("force ")) {
      assyJog((long)(constrain(value, -0.25f, 0.25f) * ASSY_STEPS_PER_REV));
    } else if (line == "test arm") {
      armDown(); armUp(); odometryDelay(2000); armDown();
    } else if (line == "test assy") {
      assyDown(); assyUp(); odometryDelay(2000); assyDown();
    } else if (line == "test grab") {
      assyUp(); armUp();        // Start with everything up.
      assyDown();
      odometryDelay(5000);
      armDown();                // Grip.
      assyUp();                 // Lift.
      odometryDelay(5000);
      assyDown();               // Put down.
      armUp();                  // Let go.
      assyUp();
    } else if (line == "open") {
      armUp();
    } else if (line.startsWith("open ") || line.startsWith("close ")) {
      armTo(value, ARM_OPEN_SPEED_PERCENT_S);
    } else if (line == "close") {
      armDown();
    } else if (line == "up") {
      assyUp();
    } else if (line.startsWith("up ") || line.startsWith("down ")) {
      if (value > claw.assy_up_revs) {
        Serial.println(F("Above the up limit. Raise it first, e.g.: assy 0.9"));
      }
      assyTo(value);
    } else if (line == "down") {
      assyDown();
    } else if (line == "rise") {
      clawHome();
    } else if (line == "fall") {
      assyDown(); armDown();
    } else if (line != "show" && line != "pos") {
      printClawHelp();
    }
    saveClaw();
    printClawStatus();
  }
}
