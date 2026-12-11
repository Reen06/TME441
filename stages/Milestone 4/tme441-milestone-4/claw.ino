/*
 * claw.ino - Block gripper: ARM servo (motor A) + ASSEMBLY stepper winch (motor B).
 *
 * Side view, robot front on the left:
 *
 *                                        [counterweight]
 *     ________________ arm ________________/
 *    |                      \
 *    | L-shaped tip         (A) servo: swings the arm
 *    |              (o)------+-------.
 *   (O) gripper     front     \  tilting assembly ("assy"), pulled UP by rubber
 *       tire        tire       \________(B) bands; the stepper winch winds a
 *   .........                               string that pulls it DOWN
 *   :  box  :
 *
 * Both motors are measured from their FULLY DOWN position, because down is the
 * limit that matters (hardest grip, and nothing gets broken):
 *
 *   Arm:       0 % = fully down ... 100 % = 180 degrees up (servo maximum)
 *   Assembly:  0 rev = fully down ... ASSY_UP_REVS = fully up
 *
 * Neither motor can be commanded below 0 or above its "up" setting.
 *
 * Every number (limits, flip, speeds, pins) is in claw_settings.h.
 * Only the current position of each motor is stored in EEPROM, so the robot
 * still knows where the claw is after power-off.
 *
 *   clawHome()            assembly up, arm open - use before driving
 *   pickUp()              arm open -> assy down -> arm closed (grip) -> assy up
 *   drop()                assy down -> arm open
 *   syncMove()            arm and assembly move at the same time
 *   flipBlock()           tip the box over: go to the flip start, then syncMove to the end
 *   flipDroppedBlock()    back up and run the configured flips after drop()
 *   flipTest()            pickUp -> drop -> flipDroppedBlock
 *   moveToGrabPosition()  sidestep, check the selected tag, then lower the claw
 */

// Remembered across power-off: where each motor is right now.
struct ClawMemory {
  unsigned int magic;  // Marks the EEPROM as holding valid claw data.
  float arm_percent;
  long assy_steps;
};
const unsigned int CLAW_MAGIC = 0xC1A4;
ClawMemory claw;
Servo arm_servo;

// Save the current claw position to EEPROM, writing only changed bytes.
void saveClaw() { EEPROM.put(0, claw); }

// Load the saved claw position. Assume both motors are down on a new board.
void loadClaw() {
  EEPROM.get(0, claw);
  if (claw.magic == CLAW_MAGIC) return;
  claw = {CLAW_MAGIC, 0.0f, 0};  // Nothing saved yet: assume both fully down.
}

// --- Motor B: assembly winch ---
// Switch off power to the winch coils.
void assyCoilsOff() {
  for (int i = 0; i < 4; i++) digitalWrite(ASSY_PINS[i], LOW);
}

// One step: +1 = up, -1 = down. No limit check and no timing.
// Full-step drive: two neighbouring coils on, advancing one coil per step.
void assyStep(int direction) {
  claw.assy_steps += direction;
  const long turn = ASSY_INVERTED ? -claw.assy_steps : claw.assy_steps;
  const int phase = (int)(((turn % 4) + 4) % 4);
  for (int i = 0; i < 4; i++) {
    digitalWrite(ASSY_PINS[i], (i == phase || i == (phase + 1) % 4) ? HIGH : LOW);
  }
}

// Raw move by a signed step count with a speed ramp: positive = up.
// No limit check - everything except calibration should use assyTo().
void assyJog(long steps) {
  const int direction = (steps < 0) ? -1 : 1;
  const long total = abs(steps);
  const float ramp_steps = ASSY_RAMP_REVS * ASSY_STEPS_PER_REV;
  for (long done = 0; done < total; done++) {
    checkStop();
    assyStep(direction);

    // Ramp up from the start and down toward the end, like driving.ino.
    const float ramp = min(1.0f, min(done, total - done) / ramp_steps);
    const float revs_s = ASSY_START_REVS_S + ramp * (ASSY_MAX_REVS_S - ASSY_START_REVS_S);
    delayMicroseconds((unsigned int)(1000000.0f / (revs_s * ASSY_STEPS_PER_REV)));
  }
  if (!ASSY_HOLD_WHEN_STOPPED) assyCoilsOff();
  saveClaw();
  updateOdometry();
}

// Go to a height in revolutions above fully down, kept inside 0..ASSY_UP_REVS.
void assyTo(float revs) {
  revs = constrain(revs, 0.0f, ASSY_UP_REVS);
  assyJog((long)(revs * ASSY_STEPS_PER_REV) - claw.assy_steps);
}

// Raise the assembly to the configured upper position.
void assyUp() { assyTo(ASSY_UP_REVS); }

// Lower the assembly to its calibrated zero.
void assyDown() { assyTo(0.0f); }

// --- Motor A: arm servo ---
// Servo angle for an arm position; 0 % and 100 % are the two ends of the servo.
int armDegrees(float percent) {
  const float degrees = 1.8f * constrain(percent, 0.0f, 100.0f);
  return (int)((ARM_INVERTED ? degrees : 180.0f - degrees) + 0.5f);
}

// Arm position for a servo angle: the reverse of armDegrees().
float armPercent(int degrees) {
  return (ARM_INVERTED ? degrees : 180 - degrees) / 1.8f;
}

// Switch the servo on at its remembered position, so it should not jump.
void armOn() {
  if (arm_servo.attached()) return;
  arm_servo.write(armDegrees(claw.arm_percent));
  arm_servo.attach(ARM_SERVO_PIN);
}

// Sweep to a position in percent, kept inside 0..100.
void armTo(float percent, float speed_percent_s) {
  percent = constrain(percent, 0.0f, 100.0f);
  const int target = armDegrees(percent);
  int degrees = armDegrees(claw.arm_percent);
  armOn();
  while (degrees != target) {
    checkStop();
    degrees += (target > degrees) ? 1 : -1;
    arm_servo.write(degrees);
    claw.arm_percent = armPercent(degrees);
    delay((unsigned long)(1000.0f / (1.8f * speed_percent_s)));
  }
  claw.arm_percent = percent;
  saveClaw();
  odometryDelay(CLAW_SETTLE_MS);
}

// Open the arm to the configured position.
void armUp() { armTo(ARM_OPEN_PERCENT, ARM_OPEN_SPEED_PERCENT_S); }

// Close the arm to its calibrated zero to grip a block.
void armDown() { armTo(0.0f, ARM_CLOSE_SPEED_PERCENT_S); }

// --- Both motors at once ---
// Smooth 0 -> 1 curve for a move: speed ramps up over the first SYNC_RAMP of
// the time, holds steady, and ramps down over the last SYNC_RAMP.
// The steady speed is 1 / (1 - SYNC_RAMP) times the average speed.
float easedProgress(float time_part) {
  const float scale = 1.0f / (2.0f * SYNC_RAMP * (1.0f - SYNC_RAMP));
  if (time_part < SYNC_RAMP) return scale * time_part * time_part;
  if (time_part > 1.0f - SYNC_RAMP) {
    return 1.0f - scale * (1.0f - time_part) * (1.0f - time_part);
  }
  return (time_part - SYNC_RAMP / 2.0f) / (1.0f - SYNC_RAMP);
}

/*
 * Move the arm and the assembly at the same time. Both start together; each
 * takes its own time to arrive, and each starts and finishes gently (speed
 * ramps up and down). Targets are kept inside the usual limits. A time too
 * short for a motor's top speed is stretched to its fastest safe time, so
 * 0 means "as fast as possible".
 *
 *   syncMove(0, 2, 0.7, 3);  // arm down in 2 s while the assembly rises in 3 s
 */
void syncMove(float arm_percent, float arm_seconds, float assy_revs, float assy_seconds) {
  syncMoveBack(arm_percent, arm_seconds, assy_revs, assy_seconds, 0.0f, 0.0f);
}

// Move the arm to arm_percent in arm_seconds and the assembly to assy_revs
// in assy_seconds. Back up back_cm starting at back_at percent arm progress.
// Returns false if the wheels fail to cover the requested backing distance.
bool syncMoveBack(float arm_percent, float arm_seconds, float assy_revs,
                  float assy_seconds, float back_at, float back_cm) {
  arm_percent = constrain(arm_percent, 0.0f, 100.0f);
  assy_revs = constrain(assy_revs, 0.0f, ASSY_UP_REVS);
  const int arm_start = armDegrees(claw.arm_percent);
  const int arm_change = armDegrees(arm_percent) - arm_start;
  const long assy_start = claw.assy_steps;
  const long assy_change = (long)(assy_revs * ASSY_STEPS_PER_REV) - assy_start;

  // Never ask a motor for more than its top speed: stretch the time instead.
  const float peak = 1.0f / (1.0f - SYNC_RAMP);  // Steady speed / average speed.
  arm_seconds = max(arm_seconds, peak * abs(arm_change) / (1.8f * ARM_MAX_SPEED_PERCENT_S));
  assy_seconds = max(assy_seconds,
                     peak * abs(assy_change) / (ASSY_MAX_REVS_S * ASSY_STEPS_PER_REV));

  armOn();
  int arm_now = arm_start;
  bool backing = false;              // Wheels are moving right now.
  bool back_done = (back_cm <= 0.0f);
  bool back_ok = back_done;
  long back_start_l = 0;
  long back_start_r = 0;
  unsigned long back_start_ms = 0;
  const unsigned long start_us = micros();
  while (true) {
    checkStop();
    const float elapsed_s = (micros() - start_us) / 1000000.0f;

    // Each motor follows the eased 0 -> 1 curve over its own time.
    float arm_part = (arm_seconds <= 0.0f) ? 1.0f : min(1.0f, elapsed_s / arm_seconds);
    float assy_part = (assy_seconds <= 0.0f) ? 1.0f : min(1.0f, elapsed_s / assy_seconds);
    const bool time_up = (arm_part >= 1.0f && assy_part >= 1.0f);
    arm_part = easedProgress(arm_part);
    assy_part = easedProgress(assy_part);

    // Back the robot up once the arm is far enough through its move.
    if (!back_done && !backing && arm_part * 100.0f >= back_at) {
      backing = true;
      back_start_l = enc_l.read();
      back_start_r = enc_r.read();
      back_start_ms = millis();
      resetPID();
    }
    if (backing) {
      // Done when the distance is covered, or give up if the wheels are stuck.
      back_ok = -wheelTravelCM(back_start_l, back_start_r) >= back_cm;
      if (back_ok || millis() - back_start_ms >= FLIP_BACK_TIMEOUT_MS) {
        driveAtSpeed(0.0f);  // Brake.
        backing = false;
        back_done = true;
      } else {
        driveAtSpeed(-FLIP_BACK_SPEED_CM_S);
      }
    }

    const int arm_target = arm_start + (int)round(arm_part * arm_change);
    if (arm_target != arm_now) {
      arm_now = arm_target;
      arm_servo.write(arm_now);
      claw.arm_percent = armPercent(arm_now);
    }

    const long assy_target = assy_start + (long)round(assy_part * assy_change);
    if (claw.assy_steps != assy_target) {
      assyStep((assy_target > claw.assy_steps) ? 1 : -1);
    } else if (time_up && !backing) {
      break;
    }
  }
  stopDriving();
  claw.arm_percent = arm_percent;
  if (!ASSY_HOLD_WHEN_STOPPED) assyCoilsOff();
  saveClaw();
  odometryDelay(CLAW_SETTLE_MS);
  return back_ok;
}

// --- Flip: tip the box over (numbers in claw_settings.h) ---
// Go to the flip start position: arm first, then the assembly.
void flipStart() {
  Serial.println(F("Flip: going to the start position."));
  armTo(FLIP_ARM_START, ARM_OPEN_SPEED_PERCENT_S);
  assyTo(FLIP_ASSY_START);
}

// From the start position, both motors move to their end positions at the
// same time. Returns true if the robot covers the backing distance.
bool flipBlock() {
  flipStart();
  Serial.println(F("Flip: moving both motors."));
  const bool back_ok = syncMoveBack(FLIP_ARM_END, FLIP_ARM_TIME, FLIP_ASSY_END, FLIP_ASSY_TIME,
                                    FLIP_BACK_AT, FLIP_BACK_CM);
  Serial.println(back_ok ? F("Flip: motion complete.") : F("Flip: backing distance not reached."));
  return back_ok;
}

// Retreat, centre the sensor on the cube, and approach to the estimated
// first-flip clearance. Restore the claw offset before running the next flip.
// Use field_y_correction_cm for the tape check when keep_inside_playpen is true.
bool lineUpNextFlip(float heading_rad, bool keep_inside_playpen, float field_y_correction_cm) {
  clawHome();
  Serial.print(F("Flip: backing up [cm]: ")); Serial.println(FLIP_REAPPROACH_BACK_CM);
  if (!faceHeading(heading_rad) || !driveDistance(-FLIP_REAPPROACH_BACK_CM) ||
      !sidestepRight(-GRAB_SHIFT_RIGHT_CM, heading_rad)) return false;

  const float stop_cm = CARRY_BLOCK_FORWARD_CM + FLIP_STEP_BACK_CM -
                        SENSOR_AHEAD_OF_AXLE_CM - BLOCK_HALF_WIDTH_CM;
  const float max_travel_cm = FLIP_REAPPROACH_BACK_CM + FLIP_BACK_CM +
                              FLIP_CUBE_FORWARD_CM + BLOCK_HALF_WIDTH_CM;
  Serial.print(F("Flip: ultrasonic approach target [cm]: ")); Serial.println(stop_cm);
  return approachBox(stop_cm, max_travel_cm, keep_inside_playpen, field_y_correction_cm) &&
      sidestepRight(GRAB_SHIFT_RIGHT_CM, heading_rad);
}

// Tip a released block FLIPS_PER_DROP times and reacquire it between flips.
// Push and back away with the claw in its final flip position. Return false
// if a movement fails. Pass keep_inside_playpen and field_y_correction_cm
// to the sonar approach for the tape check.
bool flipDroppedBlock(bool keep_inside_playpen, float field_y_correction_cm) {
  if (!driveDistance(-FLIP_STEP_BACK_CM)) return false;
  if (FLIP_STEP_TURN_DEG != 0.0f && !rotateCCW(FLIP_STEP_TURN_DEG)) return false;

  const float flip_heading = robot_theta;
  for (int flip = 1; flip <= FLIPS_PER_DROP; ++flip) {
    if (flip > 1 && !lineUpNextFlip(flip_heading, keep_inside_playpen, field_y_correction_cm)) {
      Serial.println(F("ERROR: Could not reposition for the next flip."));
      return false;
    }
    Serial.print(F("Drop flip ")); Serial.print(flip);
    Serial.print(F(" of ")); Serial.println(FLIPS_PER_DROP);
    if (!flipBlock()) return false;
  }

  const float push = FLIP_FINAL_PUSH_CM;
  const float back = FLIP_FINAL_BACK_CM;
  Serial.print(F("Flip: final claw push [cm]: ")); Serial.println(push);
  Serial.print(F("Flip: backup [cm]: ")); Serial.println(back);
  return moveWheels(push, push, FLIP_BACK_SPEED_CM_S) &&
      moveWheels(-back, -back, FLIP_BACK_SPEED_CM_S);
}

// Pick up the box from the grab position, drop it, then run the normal
// post-drop flip sequence. Return false if a flip movement fails.
bool flipTest() {
  initOdometry();
  pickUp();
  drop();
  return flipDroppedBlock(false);
}

// --- Setup ---
// Loads the remembered positions and prepares the pins; nothing moves yet.
void initClaw() {
  loadClaw();
  for (int i = 0; i < 4; i++) pinMode(ASSY_PINS[i], OUTPUT);
  assyCoilsOff();
}

// Home state: everything up, clear of the box. Use this before driving.
void clawHome() {
  assyUp();
  armUp();
}

// --- Programs ---
// Move 16 cm right from the backed-up view, then turn toward the measured
// cube position. Return false if the sidestep or turn fails.
bool moveRightTowardGrabView(const TagPose &pose) {
  updateOdometry();
  const PointCM target = tagFieldPosition(pose, BLOCK_HALF_WIDTH_CM);
  const float right_heading = robot_theta - PI / 2.0f;
  const float room = distanceToEdge(robot_x, robot_y, right_heading, PICKUP_AXLE_INSET_CM);
  if (room < GRAB_TWO_FACE_SHIFT_RIGHT_CM + 1.0f) {
    Serial.println(F("ERROR: No room for the rightward pickup adjustment."));
    return false;
  }

  Serial.print(F("Pickup: multiple faces after backup, moving right [cm]: "));
  Serial.println(GRAB_TWO_FACE_SHIFT_RIGHT_CM);
  if (!faceHeading(right_heading) || !driveDistance(GRAB_TWO_FACE_SHIFT_RIGHT_CM)) return false;
  updateOdometry();
  return faceHeading(atan2(target.y - robot_y, target.x - robot_x));
}

/*
 * Start: robot centred on the box at the BOX_STOP_CM ultrasonic clearance.
 * Check tag_id after backing up and again after aligning the claw. If the
 * view needs adjustment, reposition and reapproach the same cube.
 * Return false if a move or camera check fails or the retries are exhausted.
 */
bool moveToGrabPosition(int tag_id) {
  clawHome();
  for (int attempt = 0; attempt < MAX_GRAB_VIEW_ATTEMPTS; ++attempt) {
    const float heading = robot_theta;
    if (!driveDistance(-GRAB_BACK_CM)) return false;

    BlockView view;
    TagPose pose;
    if (!readGrabView(tag_id, view, pose)) return false;
    if (view.visible_faces != 1) {
      if (attempt + 1 == MAX_GRAB_VIEW_ATTEMPTS) break;
      if (view.visible_faces > 1 && !moveRightTowardGrabView(pose)) return false;
      if (!driveToBox(tag_id)) return false;
      continue;
    }

    if (!sidestepRight(GRAB_SHIFT_RIGHT_CM, heading) || !readGrabView(tag_id, view, pose)) return false;
    if (view.visible_faces == 1) {
      Serial.println(F("Pickup: one face confirmed before lowering claw."));
      assyDown();
      return driveDistance(GRAB_BACK_CM + GRAB_FORWARD_CM);
    }
    if (attempt + 1 == MAX_GRAB_VIEW_ATTEMPTS) break;

    // Undo the claw offset and move the camera toward the more frontal tag.
    const float shift = view.preferred_side * GRAB_VIEW_RETRY_STEP_CM - GRAB_SHIFT_RIGHT_CM;
    const float shift_heading = heading + (shift < 0.0f ? PI / 2.0f : -PI / 2.0f);
    updateOdometry();
    if (distanceToEdge(robot_x, robot_y, shift_heading, PICKUP_AXLE_INSET_CM) < fabs(shift) + 1.0f) {
      Serial.println(F("ERROR: No room to adjust the claw view before pickup."));
      return false;
    }
    Serial.print(F("Pickup: adjusting before lowering, faces visible: "));
    Serial.println(view.visible_faces);
    if (!sidestepRight(shift, heading) || !driveToBox(tag_id)) return false;
  }
  Serial.println(F("ERROR: Could not verify one face before lowering the claw."));
  return false;
}

// Pick the box up. The robot must already be in the grab position.
// Ends with the arm closed as hard as it can and the assembly up.
void pickUp() {
  armUp();     // Start: arm fully open, clear of the box...
  assyDown();  // ...and the assembly fully down.
  armDown();   // Hook over the box and squeeze.
  assyUp();    // Unwind; the rubber bands lift assembly and box.
}

// Put the box down and let go. Ends with the assembly down and the arm open.
void drop() {
  assyDown();
  armUp();
}
