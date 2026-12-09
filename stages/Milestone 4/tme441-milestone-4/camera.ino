/* camera.ino
*  Functions for communicating with the HuskyLens camera
*
*  Starter author: Matthew Ford
*/

// --- Camera calibration: replace provisional values using measurements ---
const float CAMERA_CENTER_X = 160.0f;  // pixels, nominal frame center
const float CAMERA_FOCAL_X = 250.0f;   // pixels, provisional; measure on your robot
const float RANGE_SCALE = 3489.0f;     // cm * pixels, instructor's initial fit
const float RANGE_OFFSET = -3.0f;      // cm, instructor's initial fit

// Connect the HuskyLens and select Tag Recognition. Return false if startup fails.
bool initTagCamera() {
  static bool ready = false;
  if (ready) return true;

  const unsigned long start_time = millis();
  while (!cam.begin(Serial3)) {
    Serial.println(F("Begin failed! Check HuskyLens Serial 9600 and wiring."));
    if (millis() - start_time >= 10000UL) return false;
    delay(100);
  }
  Serial.println(F("HuskyLens Connected!"));
  if (!cam.writeAlgorithm(ALGORITHM_TAG_RECOGNITION)) {
    Serial.println(F("Cannot set tag recognition mode."));
    return false;
  }
  delay(1000);
  ready = true;
  return true;
}

// Return the horizontal bearing in radians for an image column in pixels.
float pixelBearing(float x_px) {
  return atan((CAMERA_CENTER_X - x_px) / CAMERA_FOCAL_X);
}

// Print the camera result's bounding box and learned ID for calibration.
void printTag(const HUSKYLENSResult &result) {
  Serial.print(F("xCenter=")); Serial.print(result.xCenter);
  Serial.print(F(", yCenter=")); Serial.print(result.yCenter);
  Serial.print(F(", width=")); Serial.print(result.width);
  Serial.print(F(", height=")); Serial.print(result.height);
  Serial.print(F(", ID=")); Serial.println(result.ID);
}

// Convert one camera bounding box to a slant range [cm] and heading [deg].
// Returns status -1 if the dimensions or calibration yield an invalid range.
TagPose measureTag(const HUSKYLENSResult &result) {
  if (result.height <= 0 || CAMERA_FOCAL_X <= 0.0f || RANGE_SCALE <= 0.0f) {
    return {-1, result.ID, 0.0f, 0.0f};
  }
  const float forward_range = RANGE_SCALE / result.height + RANGE_OFFSET;
  if (forward_range <= 0.0f) return {-1, result.ID, 0.0f, 0.0f};

  const float heading_rad = pixelBearing(result.xCenter);
  return {1, result.ID, forward_range / cos(heading_rad), heading_rad * 180.0f / PI};
}

// Print one stationary camera frame, including unlearned tags, and show which
// IDs and range estimates pass the initial pickup filters.
void printTagDiagnostics() {
  if (!initTagCamera()) return;
  Serial.print(F("Front ultrasonic clearance [cm]: "));
  const float clearance = ultrasonicRangeCM();
  if (clearance > 0.0f) Serial.println(clearance);
  else Serial.println(F("no echo"));

  if (!cam.requestBlocks()) {
    Serial.println(F("ERROR: Arduino did not receive a HuskyLens frame."));
    return;
  }
  if (!cam.available()) Serial.println(F("Arduino received a frame with no tags."));
  while (cam.available()) {
    const HUSKYLENSResult result = cam.read();
    printTag(result);
    const TagPose pose = measureTag(result);
    if (pose.status == 1) {
      Serial.print(F("Camera range estimate [cm]: ")); Serial.println(pose.range);
    }
    if (result.ID <= 0) Serial.println(F("Unlearned tag. Teach it in Learn Multiple mode."));
    else if (isCornerTag(result.ID)) Serial.println(F("Reserved corner ID."));
    else if (pose.status != 1) Serial.println(F("Invalid tag size or range."));
    else if (pose.range > TAG_SEARCH_RANGE_CM) Serial.println(F("Camera estimate exceeds pickup range."));
    else Serial.println(F("Pickup ID and range accepted."));
  }
}

// Read the closest tag face with the specified learned ID. Status 0 means it
// is absent and status -1 indicates a failed camera request or measurement.
TagPose rangeAndHeadingToTag(int tag_id) {
  checkStop();
  if (!cam.requestBlocks(tag_id)) return {-1, tag_id, 0.0f, 0.0f};
  TagPose best = {0, tag_id, 0.0f, 0.0f};
  HUSKYLENSResult best_result;
  while (cam.available()) {
    const HUSKYLENSResult result = cam.read();
    if (result.ID != tag_id) continue;
    const TagPose pose = measureTag(result);
    if (pose.status < 0) {
      if (best.status == 0) best = pose;
    } else if (best.status <= 0 || pose.range < best.range) {
      best = pose;
      best_result = result;
    }
  }
  if (CALIBRATION_MODE && best.status == 1) {
    printTag(best_result);
    Serial.print(F("range_cm=")); Serial.print(best.range);
    Serial.print(F(", heading_deg=")); Serial.println(best.heading);
  }
  return best;
}

// Read the closest learned tag estimated to be in the arena. removed_ids
// contains the removed_count completed IDs. Status follows TagPose.
TagPose findPlaypenTag(const int *removed_ids, int removed_count) {
  updateOdometry();
  if (!cam.requestBlocksLearned()) return {-1, 0, 0.0f, 0.0f};
  TagPose best = {0, 0, 0.0f, 0.0f};
  while (cam.available()) {
    const HUSKYLENSResult result = cam.read();
    bool removed = false;
    for (int i = 0; i < removed_count; ++i) {
      if (result.ID == removed_ids[i]) removed = true;
    }
    if (result.ID <= 0 || removed || result.ID == carried_tag_id || isCornerTag(result.ID)) continue;

    const TagPose pose = measureTag(result);
    if (pose.status != 1 || pose.range > TAG_SEARCH_RANGE_CM) continue;

    const float heading = robot_theta + pose.heading * PI / 180.0f;
    const float x = robot_x + SENSOR_AHEAD_OF_AXLE_CM * cos(robot_theta) +
                    pose.range * cos(heading);
    const float y = robot_y + SENSOR_AHEAD_OF_AXLE_CM * sin(robot_theta) +
                    pose.range * sin(heading);
    if (!insidePlaypen(x, y, -TAG_EDGE_TOLERANCE_CM)) continue;
    if (ORGANIZE_BLOCKS) {
      rememberBlock(result.ID, x + BLOCK_HALF_WIDTH_CM * cos(heading),
                    y + BLOCK_HALF_WIDTH_CM * sin(heading), pose.range);
    }
    if (best.status == 0 || pose.range < best.range) best = pose;
  }
  // Approach the preferred cube only when it is the closest one in view.
  if (preferred_tag_id != 0 && best.id != preferred_tag_id) return {0, 0, 0.0f, 0.0f};
  return best;
}
