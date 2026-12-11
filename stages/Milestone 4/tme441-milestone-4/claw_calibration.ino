/*
 * claw_calibration.ino - Drive and tune the claw from the Serial Monitor (9600 baud).
 *
 * Opens when anything is sent during the 5 s startup wait, when anything is
 * sent while the program is running (a stop), or after the program finishes.
 * The wheels stay still here, except that "flip" backs up FLIP_BACK_CM and
 * "run" leaves and starts the program.
 *
 * Numbers live in claw_settings.h. The SET commands below change a number
 * until the next restart only, for quick tries; `pos` prints the current
 * values so they can be copied into claw_settings.h to keep them.
 *
 * Words: the ARM opens and closes, the ASSEMBLY goes up and down, and
 * rise / fall move both.
 */

// Print the commands available in the calibration menu.
void printClawHelp() {
  Serial.println(F("--- Claw commands ---"));
  Serial.println(F("MOVE"));
  Serial.println(F("  open / close     arm fully open / fully closed"));
  Serial.println(F("  open 50          arm to 50 %  (0 = closed, 100 = 180 deg)"));
  Serial.println(F("  up / down        assembly fully up / fully down"));
  Serial.println(F("  up 0.5           assembly to 0.5 rev above fully down"));
  Serial.println(F("  rise / fall      both fully up / both fully down"));
  Serial.println(F("  sync 0 0.7 3     arm to 0 % AND assembly to 0.7 rev together, in 3 s"));
  Serial.println(F("  pickup           arm open, assembly down, grip, assembly up"));
  Serial.println(F("  drop             assembly down, arm open"));
  Serial.println(F("FLIP"));
  Serial.println(F("  flip             go to the flip start, then flip (WHEELS BACK UP)"));
  Serial.println(F("  flip start       go to the flip start only"));
  Serial.println(F("  flip test        pickup, drop, then flip twice and push (WHEELS MOVE)"));
  Serial.println(F("SET (until restart; edit claw_settings.h to keep)"));
  Serial.println(F("  flip arm start 30    flip arm end 0    flip arm time 2"));
  Serial.println(F("  flip assy start 0    flip assy end 0.5 flip assy time 2"));
  Serial.println(F("  flip back at 70      flip back cm 2    (back up 2 cm at 70 % of the arm move)"));
  Serial.println(F("  fstep 12         flip test steps back 12 cm before the flip"));
  Serial.println(F("  fturn 5          then turns 5 deg CCW (negative = CW)"));
  Serial.println(F("  arm 40           'open' means 40 %"));
  Serial.println(F("  assy 0.7         'up' means 0.7 rev - also the highest allowed"));
  Serial.println(F("POSITION"));
  Serial.println(F("  pos              print positions and settings"));
  Serial.println(F("  zero             both motors are fully DOWN right now"));
  Serial.println(F("  release          both motors off, to move the arm by hand"));
  Serial.println(F("  lock             motors on; where they are now becomes 0"));
  Serial.println(F("  nudge 0.05       assembly 0.05 rev up (- = down), stops at 0"));
  Serial.println(F("  force -0.05      same, ignoring the limits (recovery only)"));
  Serial.println(F("TEST"));
  Serial.println(F("  test arm         close -> open -> wait 2 s -> close"));
  Serial.println(F("  test assy        down -> up -> wait 2 s -> down"));
  Serial.println(F("  test grab        pickup, hold 5 s, drop"));
  Serial.println(F("  tags             show camera IDs, estimated range, and sonar"));
  Serial.println(F("  run              start the program (WHEELS MOVE)"));
}

// Print the current arm and assembly positions and the live settings.
void printClawStatus() {
  Serial.print(F("ARM  at ")); Serial.print(claw.arm_percent, 0);
  Serial.print(F(" %, opens to ")); Serial.print(ARM_OPEN_PERCENT, 0);
  Serial.println(F(" %"));
  Serial.print(F("ASSY at ")); Serial.print((float)claw.assy_steps / ASSY_STEPS_PER_REV);
  Serial.print(F(" rev, rises to ")); Serial.print(ASSY_UP_REVS);
  Serial.println(F(" rev"));
  Serial.print(F("FLIP arm ")); Serial.print(FLIP_ARM_START, 0);
  Serial.print(F(" -> ")); Serial.print(FLIP_ARM_END, 0);
  Serial.print(F(" % in ")); Serial.print(FLIP_ARM_TIME);
  Serial.print(F(" s | assy ")); Serial.print(FLIP_ASSY_START);
  Serial.print(F(" -> ")); Serial.print(FLIP_ASSY_END);
  Serial.print(F(" rev in ")); Serial.print(FLIP_ASSY_TIME);
  Serial.print(F(" s | back ")); Serial.print(FLIP_BACK_CM);
  Serial.print(F(" cm at ")); Serial.print(FLIP_BACK_AT, 0);
  Serial.print(F(" % | fstep ")); Serial.print(FLIP_STEP_BACK_CM);
  Serial.print(F(" cm | fturn ")); Serial.print(FLIP_STEP_TURN_DEG);
  Serial.println(F(" deg"));
}

// The n-th word of a command as a number; word 0 is the command itself.
// A missing word gives -1.
float commandNumber(const String &line, int n) {
  int start = 0;
  for (int i = 0; i < n; i++) {
    start = line.indexOf(' ', start) + 1;
    if (start == 0) return -1.0f;
  }
  return line.substring(start).toFloat();
}

// "flip arm start 30" and friends. Returns false if the words are not understood.
bool setFlipNumber(const String &line) {
  const float value = commandNumber(line, 3);
  if (value < 0.0f) return false;
  if (line.startsWith("flip back at ")) { FLIP_BACK_AT = constrain(value, 0.0f, 100.0f); return true; }
  if (line.startsWith("flip back cm ")) { FLIP_BACK_CM = constrain(value, 0.0f, 20.0f); return true; }
  if (line.startsWith("flip back ")) return false;
  const bool arm = line.startsWith("flip arm ");
  const float most = arm ? 100.0f : ASSY_MAX_UP_REVS;
  if (line.indexOf(" start ") > 0) {
    (arm ? FLIP_ARM_START : FLIP_ASSY_START) = constrain(value, 0.0f, most);
  } else if (line.indexOf(" end ") > 0) {
    (arm ? FLIP_ARM_END : FLIP_ASSY_END) = constrain(value, 0.0f, most);
  } else if (line.indexOf(" time ") > 0) {
    (arm ? FLIP_ARM_TIME : FLIP_ASSY_TIME) = value;
  } else {
    return false;
  }
  return true;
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
    Serial.print(F("> ")); Serial.println(line);
    if (line == "run") return;
    if (line == "tags") {
      printTagDiagnostics();
      continue;
    }
    const float value = commandNumber(line, 1);

    // --- Flip ---
    if (line == "flip") {
      flipBlock();
    } else if (line == "flip start") {
      flipStart();
    } else if (line == "flip test") {
      if (!flipTest()) Serial.println(F("Flip test stopped after a failed movement."));
    } else if (line.startsWith("fturn ")) {
      FLIP_STEP_TURN_DEG = constrain(line.substring(6).toFloat(), -45.0f, 45.0f);
    } else if (line.startsWith("fstep ")) {
      FLIP_STEP_BACK_CM = constrain(value, 0.0f, 50.0f);
    } else if (line.startsWith("flip arm ") || line.startsWith("flip assy ") ||
               line.startsWith("flip back ")) {
      if (!setFlipNumber(line)) {
        Serial.println(F("Use: flip arm|assy start|end|time <number>"));
        Serial.println(F("     flip back at|cm <number>"));
      }

    // --- Move ---
    } else if (line == "open") {
      armUp();
    } else if (line == "close") {
      armDown();
    } else if (line.startsWith("open ") || line.startsWith("close ")) {
      armTo(value, ARM_OPEN_SPEED_PERCENT_S);
    } else if (line == "up") {
      assyUp();
    } else if (line == "down") {
      assyDown();
    } else if (line.startsWith("up ") || line.startsWith("down ")) {
      if (value > ASSY_UP_REVS) {
        Serial.println(F("Above the up limit. Raise it first, e.g.: assy 0.9"));
      }
      assyTo(value);
    } else if (line == "pickup") {
      pickUp();
    } else if (line == "drop") {
      drop();
    } else if (line == "rise") {
      clawHome();
    } else if (line == "fall") {
      assyDown(); armDown();
    } else if (line.startsWith("sync ")) {
      // sync <arm %> <assembly rev> <seconds>; seconds left out = as fast as possible.
      if (commandNumber(line, 2) < 0.0f) {
        Serial.println(F("Use: sync <arm %> <assembly rev> <seconds>"));
      } else {
        const float seconds = max(0.0f, commandNumber(line, 3));
        syncMove(value, seconds, commandNumber(line, 2), seconds);
      }

    // --- Set (until restart) ---
    } else if (line.startsWith("arm ")) {
      ARM_OPEN_PERCENT = constrain(value, 0.0f, 100.0f);
    } else if (line.startsWith("assy ")) {
      ASSY_UP_REVS = constrain(value, 0.0f, ASSY_MAX_UP_REVS);

    // --- Position ---
    } else if (line == "zero") {
      arm_servo.detach();  // Forget where the servo was driven to.
      claw.arm_percent = 0.0f;
      claw.assy_steps = 0;
    } else if (line == "release") {
      arm_servo.detach();
      assyCoilsOff();
      Serial.println(F("Motors off. Set both fully down, then type: lock"));
    } else if (line == "lock") {
      claw.arm_percent = 0.0f;
      claw.assy_steps = 0;
      armOn();  // Servo switches on at 0 %, its own end stop.
    } else if (line.startsWith("nudge ")) {
      // Never below fully down; may go above the up setting to explore.
      const long steps = (long)(constrain(value, -0.25f, 0.25f) * ASSY_STEPS_PER_REV);
      assyJog(max(steps, -claw.assy_steps));
    } else if (line.startsWith("force ")) {
      assyJog((long)(constrain(value, -0.25f, 0.25f) * ASSY_STEPS_PER_REV));

    // --- Test ---
    } else if (line == "test arm") {
      armDown(); armUp(); odometryDelay(2000); armDown();
    } else if (line == "test assy") {
      assyDown(); assyUp(); odometryDelay(2000); assyDown();
    } else if (line == "test grab") {
      pickUp(); odometryDelay(5000); drop();
    } else if (line != "pos" && line != "show") {
      Serial.println(F("Not a command."));
      printClawHelp();
    }
    saveClaw();
    printClawStatus();
  }
}
