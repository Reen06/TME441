/* navigation.ino
*  Functions for navigating the robot to April tags using the HuskyLens camera
*
*  Starter author: Matthew Ford
*/

const unsigned long APPROACH_TIMEOUT_MS = 120000UL;
const float HEADING_TOLERANCE_DEG = 2.0f;
const float ALIGNMENT_GAIN = 0.70f;
const float MAX_ALIGNMENT_TURN_DEG = 10.0f;
const int CENTERED_READINGS_REQUIRED = 3;
const unsigned long ALIGNMENT_TIMEOUT_MS = 30000UL;
const unsigned long ALIGNMENT_SETTLE_MS = 150UL;
const float REACQUIRE_OFFSETS_DEG[] = {0.0f, 12.5f, 25.0f, -12.5f, -25.0f};
const int REACQUIRE_VIEWS = sizeof(REACQUIRE_OFFSETS_DEG) / sizeof(REACQUIRE_OFFSETS_DEG[0]);
const float BOX_STOP_CM = 5.5f;             // Final stop: sensor to box face.

// Inside this clearance the side tag may disappear or the top tag may dominate.
const float CAMERA_BLIND_MAX_CM = 17.5f;
const float CAMERA_BLIND_MARGIN_CM = 3.0f;  // Extra distance when backing out of the band.
const float PICKUP_SIDE_STEP_CM = 5.0f;
const int MAX_PICKUP_SIDE_STEPS = 16;

const float FINAL_APPROACH_CM = 15.0f;
const float APPROACH_SPEED_CM_S = 20.0f; // Maximum continuous forward speed.
const float FINAL_SPEED_CM_S = 5.0f;    // Slow speed near the target.
const float SLOWDOWN_RANGE_CM = 40.0f;
const unsigned long RANGE_SAMPLE_INTERVAL_MS = 60UL;
const unsigned long RANGE_REPORT_INTERVAL_MS = 250UL;
const float MAX_APPROACH_TRAVEL_CM = 250.0f;  // Maximum encoder-measured wheel travel per tag

// Aim at tag_id and record the view with the most faces in three consecutive
// centred frames. Return false on camera, alignment, or movement failure.
bool alignToBlockCenter(int tag_id, BlockView &centered_view) {
  const unsigned long start_time = millis();
  int centered_readings = 0;
  centered_view = {};
  int next_reacquire_view = 0;
  float last_heading = robot_theta;
  while (millis() - start_time < ALIGNMENT_TIMEOUT_MS) {
    BlockView view;
    const TagPose pose = rangeAndHeadingToTag(tag_id, &view);
    if (pose.status < 0) {
      Serial.print(F("ERROR: Camera read or range estimate failed for pickup tag "));
      Serial.println(tag_id);
      return false;
    }
    if (pose.status == 0) {
      centered_readings = 0;
      centered_view = {};
      if (next_reacquire_view == REACQUIRE_VIEWS) {
        Serial.print(F("ERROR: Lost pickup tag "));
        Serial.println(tag_id);
        return false;
      }
      if (next_reacquire_view == 0) {
        Serial.print(F("Rechecking bearings for pickup tag "));
        Serial.println(tag_id);
      }
      const float offset = REACQUIRE_OFFSETS_DEG[next_reacquire_view++];
      if (!faceHeading(last_heading + offset * PI / 180.0f)) {
        Serial.println(F("ERROR: Could not turn to look for pickup tag."));
        return false;
      }
    } else {
      next_reacquire_view = 0;
      last_heading = robot_theta + pose.heading * PI / 180.0f;
      if (abs(pose.heading) <= HEADING_TOLERANCE_DEG) {
        if (view.visible_faces > centered_view.visible_faces) centered_view = view;
        if (++centered_readings >= CENTERED_READINGS_REQUIRED) return true;
      } else {
        centered_readings = 0;
        centered_view = {};
        const float correction = constrain(ALIGNMENT_GAIN * pose.heading,
                                           -MAX_ALIGNMENT_TURN_DEG, MAX_ALIGNMENT_TURN_DEG);
        const float arc_cm = PI * TRACK_WIDTH_CM * correction / 360.0f;
        if (!moveWheels(-arc_cm, arc_cm, MIN_MOTION_SPEED_CM_S)) return false;
      }
    }
    odometryDelay(ALIGNMENT_SETTLE_MS);
  }
  Serial.print(F("ERROR: Alignment timed out for pickup tag "));
  Serial.println(tag_id);
  return false;
}

// Return whether a pickup sidestep in direction (+1 right, -1 left) fits
// inside the tape, allowing 1 cm for braking.
bool roomForPickupSidestep(int direction, float heading_rad) {
  const float travel_heading = heading_rad - direction * PI / 2.0f;
  return distanceToEdge(robot_x, robot_y, travel_heading, PICKUP_AXLE_INSET_CM) >=
      PICKUP_SIDE_STEP_CM + 1.0f;
}

// Move toward a more frontal view of tag_id until a single face is centred.
// Try the opposite side once if the chosen direction reaches the tape.
bool alignToSingleFace(int tag_id) {
  int direction = 0;
  bool tried_opposite_side = false;
  for (int step = 0; step <= MAX_PICKUP_SIDE_STEPS; ++step) {
    BlockView view;
    if (!alignToBlockCenter(tag_id, view)) return false;
    if (view.visible_faces == 1) {
      Serial.println(F("Pickup: one centred face confirmed."));
      return true;
    }
    if (step == MAX_PICKUP_SIDE_STEPS) break;

    updateOdometry();
    const float heading = robot_theta;
    if (direction == 0) direction = view.preferred_side;
    if (!roomForPickupSidestep(direction, heading)) {
      direction = -direction;
      if (tried_opposite_side || !roomForPickupSidestep(direction, heading)) {
        Serial.println(F("ERROR: No room to line up with one cube face."));
        return false;
      }
      tried_opposite_side = true;
    }

    Serial.print(F("Pickup: faces visible: ")); Serial.print(view.visible_faces);
    Serial.print(F(", sidestep [cm, + right]: ")); Serial.println(direction * PICKUP_SIDE_STEP_CM);
    if (!sidestepRight(direction * PICKUP_SIDE_STEP_CM, heading)) return false;
  }
  Serial.println(F("ERROR: Could not centre on just one cube face."));
  return false;
}

// Check tag_id while stopped before pickup. Report the view and measured pose
// of the first reading that needs realignment, or the last single-face view.
// Return false if the camera request or range estimate fails.
bool readGrabView(int tag_id, BlockView &view, TagPose &pose) {
  for (int reading = 0; reading < CENTERED_READINGS_REQUIRED; ++reading) {
    pose = rangeAndHeadingToTag(tag_id, &view);
    if (pose.status < 0) {
      Serial.println(F("ERROR: Camera could not verify the tag before lowering the claw."));
      return false;
    }
    if (view.visible_faces != 1) return true;
    if (reading + 1 < CENTERED_READINGS_REQUIRED) odometryDelay(ALIGNMENT_SETTLE_MS);
  }
  return true;
}

// Drive toward an aligned block until the sonar reads stop_cm. Limit wheel
// travel to max_travel_cm and enforce the tape boundary in field coordinates
// when keep_inside_playpen is true. Add field_y_correction_cm to the axle's
// estimated Y for the tape check. Return false on a limit, stall or bad echo.
bool approachBox(float stop_cm, float max_travel_cm, bool keep_inside_playpen,
                 float field_y_correction_cm) {
  const float ticks_per_cm = ENCODER_TICKS_PER_WHEEL_REV / (PI * WHEEL_DIAMETER_CM);
  const long start_l = enc_l.read();
  const long start_r = enc_r.read();
  long furthest_l = 0;
  long furthest_r = 0;
  resetPID();
  const unsigned long start_time = millis();
  unsigned long last_progress_l_ms = start_time;
  unsigned long last_progress_r_ms = start_time;
  unsigned long last_range_ms = start_time - RANGE_SAMPLE_INTERVAL_MS;
  unsigned long last_report_ms = start_time - RANGE_REPORT_INTERVAL_MS;
  unsigned long last_speed_ms = start_time;
  float measured = -1.0f;
  float commanded_speed = FINAL_SPEED_CM_S;
  float desired_speed = FINAL_SPEED_CM_S;

  while (millis() - start_time < APPROACH_TIMEOUT_MS) {
    updateOdometry();
    unsigned long now_ms = millis();

    // Read ultrasonic clearance approximately every 60 ms while moving.
    // Stop immediately on an invalid echo rather than driving without range data.
    if (now_ms - last_range_ms >= RANGE_SAMPLE_INTERVAL_MS) {
      last_range_ms = now_ms;
      measured = ultrasonicRangeCM();
      if (measured < 2.0f) {
        stopDriving();
        Serial.println(F("ERROR: No valid ultrasonic echo."));
        return false;
      }
      if (measured <= stop_cm) {
        stopDriving();
        Serial.print(F("Arrival confirmed at "));
        Serial.print(measured); Serial.println(F(" cm"));
        odometryDelay(BRAKE_SETTLE_MS);
        return true;
      }
      // Allow for pose error at the starting corner while keeping the axle
      // from driving outward across the tape during an approach.
      if (keep_inside_playpen &&
          distanceToEdge(robot_x, robot_y + field_y_correction_cm, robot_theta,
                         -PICKUP_AXLE_INSET_CM) <= PICKUP_AXLE_INSET_CM) {
        stopDriving();
        Serial.println(F("ERROR: Reached the playpen limit before the box."));
        return false;
      }

      // Reduce speed smoothly from 20 cm/s at 40 cm to 5 cm/s at 15 cm.
      float fraction = constrain((measured - FINAL_APPROACH_CM) /
          (SLOWDOWN_RANGE_CM - FINAL_APPROACH_CM), 0.0f, 1.0f);
      desired_speed = FINAL_SPEED_CM_S +
          fraction * (APPROACH_SPEED_CM_S - FINAL_SPEED_CM_S);
      if (now_ms - last_report_ms >= RANGE_REPORT_INTERVAL_MS) {
        last_report_ms = now_ms;
        Serial.print(F("Ultrasonic distance: ")); Serial.println(measured);
      }
    }

    // Require progress from both encoders and bound the total travel.
    now_ms = millis();
    const long progress_l = enc_l.read() - start_l;
    const long progress_r = enc_r.read() - start_r;
    if (progress_l > furthest_l) {
      furthest_l = progress_l;
      last_progress_l_ms = now_ms;
    }
    if (progress_r > furthest_r) {
      furthest_r = progress_r;
      last_progress_r_ms = now_ms;
    }
    if (abs(progress_l) / ticks_per_cm >= max_travel_cm ||
        abs(progress_r) / ticks_per_cm >= max_travel_cm ||
        now_ms - last_progress_l_ms >= NO_PROGRESS_TIMEOUT_MS ||
        now_ms - last_progress_r_ms >= NO_PROGRESS_TIMEOUT_MS) {
      stopDriving();
      Serial.println(F("ERROR: Approach travel limit or encoder stall."));
      return false;
    }

    // Ramp up gradually and reduce speed promptly as the range closes.
    float dt = (now_ms - last_speed_ms) / 1000.0f;
    last_speed_ms = now_ms;
    commanded_speed = min(desired_speed,
                          commanded_speed + SLEW_ACCEL_CM_S2 * dt);
    long speed_ticks = max(1L, (long)(commanded_speed * ticks_per_cm));
    updatePID(speed_ticks, speed_ticks, false);
    delay(1);
  }

  stopDriving();
  Serial.println(F("ERROR: Approach timeout."));
  return false;
}

// Approach for pickup with the normal travel and field limits.
bool approachBox(float stop_cm) {
  return approachBox(stop_cm, MAX_APPROACH_TRAVEL_CM, true);
}

// Return the distance in cm the axle at (x, y) can back up from heading_rad,
// with 1 cm reserved for braking.
float backingRoomFrom(float x, float y, float heading_rad) {
  const float room = distanceToEdge(x, y, heading_rad + PI, PICKUP_AXLE_INSET_CM);
  return max(0.0f, room - 1.0f);
}

// Line up with one face of the selected cube and approach to pickup clearance.
// Return false if the tag alignment or the ultrasonic approach fails.
bool driveToBox(int tag_id) {
  const float clearance = ultrasonicRangeCM();
  if (clearance > 0.0f && clearance <= CAMERA_BLIND_MAX_CM) {
    const float desired = CAMERA_BLIND_MAX_CM + CAMERA_BLIND_MARGIN_CM - clearance;
    updateOdometry();
    const float room = backingRoomFrom(robot_x, robot_y, robot_theta);
    const float backoff = min(desired, room);
    if (backoff >= 1.0f && !driveDistance(-backoff)) return false;
  }

  Serial.print(F("Centering on cube tag ")); Serial.println(tag_id);
  return alignToSingleFace(tag_id) && approachBox(BOX_STOP_CM);
}
