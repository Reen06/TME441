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
const unsigned long TAG_REPORT_INTERVAL_MS = 1000UL;

struct TagReport {
  int id;
  unsigned long time_ms;
  const __FlashStringHelper *status;
};

// Report a visible tag during a stopped scan and throttle repeated sightings.
// A negative range omits the estimate.
void logVisibleTag(int id, float range_cm, const __FlashStringHelper *status) {
  const int report_count = MAX_BLOCKS + 1;  // Cubes and the shared unlearned ID.
  static TagReport reports[report_count] = {};
  static int next_slot = 0;

  const unsigned long now = millis();
  int slot = next_slot;
  bool known = false;
  for (int i = 0; i < report_count; ++i) {
    if (reports[i].status != nullptr && reports[i].id == id) {
      slot = i;
      known = true;
      break;
    }
  }
  if (known && reports[slot].status == status &&
      now - reports[slot].time_ms < TAG_REPORT_INTERVAL_MS) return;

  reports[slot] = {id, now, status};
  if (!known) next_slot = (next_slot + 1) % report_count;
  Serial.print(F("Tag ID ")); Serial.print(id); Serial.print(F(" seen"));
  if (range_cm > 0.0f) {
    Serial.print(F(", est ")); Serial.print(range_cm, 1); Serial.print(F(" cm"));
  }
  Serial.print(F(" | ")); Serial.println(status);
}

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
  Serial.print(F("Pickup search limit [cm]: ")); Serial.println(TAG_SEARCH_RANGE_CM);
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

// Return the first eligible cube in camera report order while mapping the frame.
// Skip the removed_count completed IDs in removed_ids. Status follows TagPose.
TagPose findPlaypenTag(const int *removed_ids, int removed_count) {
  updateOdometry();
  if (!cam.requestBlocks()) {
    Serial.println(F("ERROR: HuskyLens block request failed."));
    return {-1, 0, 0.0f, 0.0f};
  }
  TagPose first = {0, 0, 0.0f, 0.0f};
  while (cam.available()) {
    const HUSKYLENSResult result = cam.read();
    if (isCornerTag(result.ID)) continue;
    if (result.ID <= 0) {
      logVisibleTag(result.ID, -1.0f, F("unlearned tag"));
      continue;
    }
    bool removed = false;
    for (int i = 0; i < removed_count; ++i) {
      if (result.ID == removed_ids[i]) removed = true;
    }
    if (removed || result.ID == carried_tag_id) {
      logVisibleTag(result.ID, -1.0f, F("handled cube"));
      continue;
    }

    const TagPose pose = measureTag(result);
    if (pose.status != 1) {
      logVisibleTag(result.ID, -1.0f, F("invalid range estimate"));
      continue;
    }
    if (pose.range > TAG_SEARCH_RANGE_CM) {
      logVisibleTag(result.ID, pose.range, F("beyond pickup range"));
      continue;
    }

    const float heading = robot_theta + pose.heading * PI / 180.0f;
    const float x = robot_x + SENSOR_AHEAD_OF_AXLE_CM * cos(robot_theta) +
                    pose.range * cos(heading);
    const float y = robot_y + SENSOR_AHEAD_OF_AXLE_CM * sin(robot_theta) +
                    pose.range * sin(heading);
    const PointCM centre = {x + BLOCK_HALF_WIDTH_CM * cos(heading),
                            y + BLOCK_HALF_WIDTH_CM * sin(heading)};
    if (ORGANIZE_BLOCKS && centre.y <= -BLOCK_HALF_WIDTH_CM && insideReturnArea(centre)) {
      forgetBlock(result.ID);
      reserveReturnSlots(centre);
      logVisibleTag(result.ID, pose.range, F("already in return area"));
      continue;
    }
    if (!insidePlaypen(x, y, -TAG_EDGE_TOLERANCE_CM)) {
      logVisibleTag(result.ID, pose.range, F("estimated outside field"));
      continue;
    }
    logVisibleTag(result.ID, pose.range, F("pickup candidate"));
    if (ORGANIZE_BLOCKS) {
      rememberBlock(result.ID, centre.x, centre.y, pose.range);
    }
    if (first.status == 0) first = pose;
  }
  return first;
}
