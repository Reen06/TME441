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

// Read the closest face with tag_id. For pickup, use the middle of the
// matching faces' combined image bounds for heading. When block_view is set,
// report the face count and which side contains the most square tag image.
// Range is to the nearest face. Status 0 means absent and -1 means an error.
TagPose rangeAndHeadingToTag(int tag_id, BlockView *block_view) {
  if (block_view) *block_view = {};
  checkStop();
  if (!cam.requestBlocks(tag_id)) return {-1, tag_id, 0.0f, 0.0f};
  TagPose best = {0, tag_id, 0.0f, 0.0f};
  HUSKYLENSResult best_result;
  float left_edge = INFINITY;
  float right_edge = -INFINITY;
  float best_shape_error = INFINITY;
  float frontal_x = CAMERA_CENTER_X;
  while (cam.available()) {
    const HUSKYLENSResult result = cam.read();
    if (result.ID != tag_id) continue;
    const TagPose pose = measureTag(result);
    if (pose.status < 0) {
      if (best.status == 0) best = pose;
      continue;
    }
    if (block_view) {
      ++block_view->visible_faces;
      const float width = max(0.0f, static_cast<float>(result.width));
      const float height = result.height;
      const float half_width = 0.5f * width;
      left_edge = min(left_edge, result.xCenter - half_width);
      right_edge = max(right_edge, result.xCenter + half_width);
      const float shape_error = fabs(width - height) / max(width, height);
      if (shape_error < best_shape_error ||
          (shape_error == best_shape_error && result.xCenter < frontal_x)) {
        best_shape_error = shape_error;
        frontal_x = result.xCenter;
      }
    }
    if (best.status <= 0 || pose.range < best.range) {
      best = pose;
      best_result = result;
    }
  }
  if (block_view && best.status == 1) {
    const float center_x = 0.5f * (left_edge + right_edge);
    best.heading = pixelBearing(center_x) * 180.0f / PI;
    block_view->preferred_side = frontal_x > center_x ? 1 : -1;
  }
  if (CALIBRATION_MODE && best.status == 1) {
    printTag(best_result);
    Serial.print(F("range_cm=")); Serial.print(best.range);
    Serial.print(F(", heading_deg=")); Serial.println(best.heading);
  }
  return best;
}

// Project the tag face, or a point beyond it, into field coordinates in cm.
PointCM tagFieldPosition(const TagPose &tag, float beyond_face_cm) {
  const float heading = robot_theta + tag.heading * PI / 180.0f;
  const float distance = tag.range + beyond_face_cm;
  return {robot_x + SENSOR_AHEAD_OF_AXLE_CM * cos(robot_theta) + distance * cos(heading),
          robot_y + SENSOR_AHEAD_OF_AXLE_CM * sin(robot_theta) + distance * sin(heading)};
}

// Return the first eligible cube in camera report order while mapping the frame.
// Skip the removed_count completed IDs. If range_recheck is supplied, record
// an earlier out-of-field estimate for the caller to verify. Status follows TagPose.
TagPose findPlaypenTag(const int *removed_ids, int removed_count, TagPose *range_recheck) {
  if (range_recheck) *range_recheck = {};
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

    const PointCM face = tagFieldPosition(pose, 0.0f);
    const PointCM centre = tagFieldPosition(pose, BLOCK_HALF_WIDTH_CM);
    if (ORGANIZE_BLOCKS && centre.y <= -BLOCK_HALF_WIDTH_CM && insideReturnArea(centre)) {
      forgetBlock(result.ID);
      reserveReturnSlots(centre);
      logVisibleTag(result.ID, pose.range, F("already in return area"));
      continue;
    }
    if (!insidePlaypen(face.x, face.y, -TAG_EDGE_TOLERANCE_CM)) {
      if (range_recheck && range_recheck->status == 0 && first.status == 0) {
        *range_recheck = pose;
        logVisibleTag(result.ID, pose.range, F("estimated outside field, checking range"));
      } else {
        logVisibleTag(result.ID, pose.range, F("estimated outside field"));
      }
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
