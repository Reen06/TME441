/* Estimate a field pose from the bearings to three surveyed corner tags. */

const int LOCALIZATION_SCAN_STEP_DEG = 20;
const int LOCALIZATION_VIEWS = 360 / LOCALIZATION_SCAN_STEP_DEG;
const float LOCALIZATION_MAX_ERROR_DEG = 2.5f;
const unsigned long LOCALIZATION_SETTLE_MS = 175UL;

struct CornerSight {
  PointCM camera;  // Lens position in the local encoder frame [cm].
  PointCM ray;     // Unit vector to the tag in that same frame.
  float image_bearing;  // Absolute angle off the optical axis [rad].
  bool seen;
};

struct FieldPoseFit {
  PointCM origin;
  float heading;
  float error;
};

bool collectCornerSightings(CornerSight *sights);
FieldPoseFit scoreFieldOrigin(const CornerSight *sights, PointCM origin);
FieldPoseFit estimateFieldPose(const CornerSight *sights);

// Return the coordinate index for a learned tag ID, or -1 for a block.
int cornerIndex(int tag_id) {
  for (int i = 0; i < CORNER_TAG_COUNT; ++i) {
    if (CORNER_TAG_IDS[i] == tag_id) return i;
  }
  return -1;
}

// Return whether tag_id identifies a fixed localization landmark.
bool isCornerTag(int tag_id) {
  return cornerIndex(tag_id) >= 0;
}

// Rotate in place and record the most centred view of each landmark in sights.
// Return false on a camera/motion fault or when one or more tags stay hidden.
bool collectCornerSightings(CornerSight *sights) {
  int seen_count = 0;
  const float heading_start = robot_theta;
  for (int view = 0; view < 2 * LOCALIZATION_VIEWS; ++view) {
    const float heading = heading_start + view * LOCALIZATION_SCAN_STEP_DEG * PI / 180.0f;
    if (!faceHeading(heading)) {
      Serial.println(F("ERROR: Corner scan turn failed."));
      return false;
    }
    odometryDelay(LOCALIZATION_SETTLE_MS);
    if (!cam.requestBlocks()) {
      Serial.println(F("ERROR: Camera request failed during corner scan."));
      return false;
    }

    const float c = cos(robot_theta);
    const float s = sin(robot_theta);
    const PointCM camera = {
      robot_x + CAMERA_FORWARD_OF_AXLE_CM * c - CAMERA_LEFT_OF_AXLE_CM * s,
      robot_y + CAMERA_FORWARD_OF_AXLE_CM * s + CAMERA_LEFT_OF_AXLE_CM * c
    };
    while (cam.available()) {
      const HUSKYLENSResult tag = cam.read();
      const int index = cornerIndex(tag.ID);
      if (index < 0) {
        logVisibleTag(tag.ID, -1.0f, tag.ID <= 0 ? F("unlearned tag") : F("waiting for corner tags"));
        continue;
      }
      if (tag.width <= 0 || tag.height <= 0 ||
          tag.xCenter - tag.width / 2 <= 0 || tag.xCenter + tag.width / 2 >= 319) continue;
      const float image_bearing = pixelBearing(tag.xCenter);
      CornerSight &sight = sights[index];
      if (sight.seen && fabs(image_bearing) >= sight.image_bearing) continue;
      if (!sight.seen) {
        ++seen_count;
        Serial.print(F("Corner tag acquired: ")); Serial.println(tag.ID);
      }
      const float angle = robot_theta + CAMERA_YAW_DEG * PI / 180.0f + image_bearing;
      sight = {camera, {cos(angle), sin(angle)}, fabs(image_bearing), true};
    }
    if (seen_count == CORNER_TAG_COUNT && view >= LOCALIZATION_VIEWS - 1) return true;
  }
  return false;
}

// Score a candidate field position for the origin of the local encoder frame.
// A correct origin yields the same rotation from every observed landmark ray.
FieldPoseFit scoreFieldOrigin(const CornerSight *sights, PointCM origin) {
  float rotation[CORNER_TAG_COUNT];
  for (int i = 0; i < CORNER_TAG_COUNT; ++i) {
    const CornerSight &sight = sights[i];
    const float dx = CORNER_TAGS[i].x - origin.x;
    const float dy = CORNER_TAGS[i].y - origin.y;

    // The observed ray meets a circle about the local origin. Its radius is
    // the candidate's distance to the surveyed tag. Use the far intersection
    // because each surveyed tag is farther away than the lens offset.
    const float cross = sight.camera.x * sight.ray.y - sight.camera.y * sight.ray.x;
    const float discriminant = dx * dx + dy * dy - cross * cross;
    if (discriminant <= 0.0f) return {origin, 0.0f, INFINITY};
    const float dot = sight.camera.x * sight.ray.x + sight.camera.y * sight.ray.y;
    const float distance = sqrt(discriminant) - dot;
    if (distance <= 0.0f) return {origin, 0.0f, INFINITY};
    const float local_x = sight.camera.x + distance * sight.ray.x;
    const float local_y = sight.camera.y + distance * sight.ray.y;
    rotation[i] = atan2(local_x * dy - local_y * dx, local_x * dx + local_y * dy);
  }

  float angle_sum = 0.0f;
  for (int i = 1; i < CORNER_TAG_COUNT; ++i) {
    angle_sum += wrapRadians(rotation[i] - rotation[0]);
  }
  const float heading = wrapRadians(rotation[0] + angle_sum / CORNER_TAG_COUNT);
  float error_squared = 0.0f;
  for (int i = 0; i < CORNER_TAG_COUNT; ++i) {
    const float error = wrapRadians(rotation[i] - heading);
    error_squared += error * error;
  }
  return {origin, heading, error_squared};
}

// Fit the field position and heading with a coarse grid and two local refinements.
FieldPoseFit estimateFieldPose(const CornerSight *sights) {
  FieldPoseFit best = {{0.0f, 0.0f}, 0.0f, INFINITY};
  float x_min = 0.0f;
  float y_min = 0.0f;
  float x_max = PLAYPEN_SIZE_CM;
  float y_max = PLAYPEN_SIZE_CM;
  const float increments[] = {10.0f, 2.0f, 0.4f};
  for (float increment : increments) {
    for (float x = x_min; x <= x_max + 0.01f; x += increment) {
      checkStop();
      for (float y = y_min; y <= y_max + 0.01f; y += increment) {
        const FieldPoseFit candidate = scoreFieldOrigin(sights, {x, y});
        if (candidate.error < best.error) best = candidate;
      }
    }
    const float radius = increment * 2.0f;
    x_min = max(0.0f, best.origin.x - radius);
    y_min = max(0.0f, best.origin.y - radius);
    x_max = min(PLAYPEN_SIZE_CM, best.origin.x + radius);
    y_max = min(PLAYPEN_SIZE_CM, best.origin.y + radius);
  }
  return best;
}

// Locate the robot from the corner tags and align its odometry with the field.
// Return false and leave the robot stopped when the landmarks give no good fit.
bool localizeFromCorners() {
  Serial.println(F("Localizing from corner tags."));
  CornerSight sights[CORNER_TAG_COUNT] = {};
  if (!collectCornerSightings(sights)) {
    Serial.println(F("ERROR: Could not scan all three corner tags."));
    for (int i = 0; i < CORNER_TAG_COUNT; ++i) {
      if (!sights[i].seen) {
        Serial.print(F("Missing learned corner ID: "));
        Serial.println(CORNER_TAG_IDS[i]);
      }
    }
    return false;
  }

  const FieldPoseFit fit = estimateFieldPose(sights);
  const float error = sqrt(fit.error / CORNER_TAG_COUNT) * 180.0f / PI;
  if (!isfinite(error) || error > LOCALIZATION_MAX_ERROR_DEG) {
    Serial.println(F("ERROR: Corner tag bearings disagree."));
    return false;
  }

  updateOdometry();
  const float c = cos(fit.heading);
  const float s = sin(fit.heading);
  const float x = fit.origin.x + c * robot_x - s * robot_y;
  const float y = fit.origin.y + s * robot_x + c * robot_y;
  setOdometry(x, y, fit.heading + robot_theta);
  Serial.print(F("Corner bearing fit RMS [deg]: ")); Serial.println(error);
  return true;
}
