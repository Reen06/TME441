/* Milestone 4 search, block removal, and return to the starting corner. */

// The default 25 cm spacing gives the camera closer views of small tags and
// alternate angles for cubes close to a station, including near the corners.
const int SEARCH_GRID_SIZE = 5;
const int SEARCH_STATIONS = SEARCH_GRID_SIZE * SEARCH_GRID_SIZE;
const int SCAN_STEP_DEG = 30;
const float WAYPOINT_TOL_CM = 2.0f;
const float SEARCH_STEP_CM = 16.0f;
const float SEARCH_CLEARANCE_CM = 22.0f;
const float SEARCH_SPEED_CM_S = 10.0f;
const int MAX_STATION_STEPS = 18;
const unsigned long SCAN_SETTLE_MS = 150UL;
const float TAG_RECHECK_SONAR_MAX_CM = 50.0f;  // Observed cube tag detection range.
const float TAG_RECHECK_BEARING_TOL_DEG = 8.0f;

// Test whether a point in cm is within the square with the given inset.
// A negative inset allows tolerance in the estimate of a tag's location.
bool insidePlaypen(float x, float y, float inset_cm) {
  const float far_edge = PLAYPEN_SIZE_CM - inset_cm;
  return x >= inset_cm && y >= inset_cm && x <= far_edge && y <= far_edge;
}

// Distance [cm] along a ray from (x, y) at heading_rad to the inset square's
// edge. Returns zero if the position is already outside that square.
float distanceToEdge(float x, float y, float heading_rad, float inset_cm) {
  if (!insidePlaypen(x, y, inset_cm)) return 0.0f;

  const float dx = cos(heading_rad);
  const float dy = sin(heading_rad);
  const float far_edge = PLAYPEN_SIZE_CM - inset_cm;
  float along_x = INFINITY;
  float along_y = INFINITY;
  if (abs(dx) > 0.0001f) along_x = ((dx > 0.0f ? far_edge : inset_cm) - x) / dx;
  if (abs(dy) > 0.0001f) along_y = ((dy > 0.0f ? far_edge : inset_cm) - y) / dy;
  return min(along_x, along_y);
}

// Find the shortest perpendicular route from (x, y) in cm to a tape edge.
// If a pickup leaves the axle beyond that edge, its travel distance is zero.
DropRoute nearestEdge(float x, float y) {
  DropRoute route = {PI, x};  // Left edge, outward along -X.
  if (PLAYPEN_SIZE_CM - x < route.distance) route = {0.0f, PLAYPEN_SIZE_CM - x};
  if (y < route.distance) route = {-PI / 2.0f, y};
  if (PLAYPEN_SIZE_CM - y < route.distance) route = {PI / 2.0f, PLAYPEN_SIZE_CM - y};
  route.distance = max(0.0f, route.distance);
  return route;
}

// Look for a pickup target and verify an out-of-field estimate by turning
// toward its tag and comparing with the front sonar. Restore the starting
// heading if the recheck fails so the search can continue its original leg.
TagPose findSearchTag(const int *removed_ids, int removed_count) {
  TagPose recheck;
  const TagPose candidate = findPlaypenTag(removed_ids, removed_count, &recheck);
  if (recheck.status != 1) return candidate;

  const int tag_id = recheck.id;
  const float original_range = recheck.range;
  const float starting_heading = robot_theta;
  for (int turn = 0; turn < 2; ++turn) {
    if (!faceHeading(robot_theta + recheck.heading * PI / 180.0f)) {
      return {-1, tag_id, 0.0f, 0.0f};
    }
    odometryDelay(SCAN_SETTLE_MS);
    BlockView view;
    recheck = rangeAndHeadingToTag(tag_id, &view);
    if (recheck.status < 0) return recheck;
    if (recheck.status == 0 || fabs(recheck.heading) <= TAG_RECHECK_BEARING_TOL_DEG) break;
  }

  if (recheck.status == 1 && fabs(recheck.heading) <= TAG_RECHECK_BEARING_TOL_DEG) {
    const float clearance = ultrasonicRangeCM();
    if (clearance > 0.0f && clearance <= TAG_RECHECK_SONAR_MAX_CM) {
      recheck.range = clearance / cos(recheck.heading * PI / 180.0f);
      const PointCM face = tagFieldPosition(recheck, 0.0f);
      const PointCM centre = tagFieldPosition(recheck, BLOCK_HALF_WIDTH_CM);
      if (insidePlaypen(face.x, face.y, 0.0f) && insidePlaypen(centre.x, centre.y, 0.0f)) {
        if (ORGANIZE_BLOCKS) rememberBlock(tag_id, centre.x, centre.y, recheck.range);
        logVisibleTag(tag_id, recheck.range, F("pickup candidate, range confirmed by sonar"));
        return recheck;
      }
    }
  }

  logVisibleTag(tag_id, original_range, F("range recheck could not confirm cube inside field"));
  if (!faceHeading(starting_heading)) return {-1, tag_id, 0.0f, 0.0f};
  return candidate;
}

// Scan for tags from the current pose. Record a completed turn in last_scan
// so a blocked leg does not trigger another full turn from the same spot.
// In map_only mode, keep scanning after a tag is found.
SearchResult scanForBlocks(const int *removed_ids, int removed_count, TagPose &tag,
                           bool map_only, PointCM &last_scan) {
  if (hypot(robot_x - last_scan.x, robot_y - last_scan.y) <= WAYPOINT_TOL_CM) return SEARCH_CLEAR;
  const float initial_heading = robot_theta;
  for (int angle = 0; angle < 360; angle += SCAN_STEP_DEG) {
    if (!faceHeading(initial_heading + angle * PI / 180.0f)) return SEARCH_FAULT;
    odometryDelay(SCAN_SETTLE_MS);
    tag = map_only ? findPlaypenTag(removed_ids, removed_count) : findSearchTag(removed_ids, removed_count);
    if (tag.status < 0) return SEARCH_FAULT;
    if (tag.status > 0 && !map_only) return SEARCH_FOUND;
  }
  last_scan = {robot_x, robot_y};
  return SEARCH_CLEAR;
}

// Travel in short legs toward (x, y) [cm], checking the camera and sonar.
// Scan from the destination or when an obstacle blocks the route. Return
// the outcome and write any new detection to tag.
SearchResult searchStation(float x, float y, const int *removed_ids, int removed_count,
                           TagPose &tag, PointCM &last_scan) {
  for (int step = 0; step < MAX_STATION_STEPS; ++step) {
    updateOdometry();
    if (insidePlaypen(robot_x, robot_y, SEARCH_FOOTPRINT_CM)) search_boundary_active = true;
    const float dx = x - robot_x;
    const float dy = y - robot_y;
    if (hypot(dx, dy) <= WAYPOINT_TOL_CM) {
      return scanForBlocks(removed_ids, removed_count, tag, false, last_scan);
    }

    if (!faceHeading(atan2(dy, dx))) return SEARCH_FAULT;
    odometryDelay(SCAN_SETTLE_MS);
    tag = findSearchTag(removed_ids, removed_count);
    if (tag.status < 0) return SEARCH_FAULT;
    if (tag.status > 0) return SEARCH_FOUND;

    float travel = min(SEARCH_STEP_CM, hypot(x - robot_x, y - robot_y));
    const float clearance = ultrasonicRangeCM();
    const bool obstacle_ahead = clearance > 0.0f && !sonarEchoInReturnArea(clearance);
    if (obstacle_ahead) travel = min(travel, clearance - SEARCH_CLEARANCE_CM);
    if (search_boundary_active) {
      const float room = distanceToEdge(robot_x, robot_y, robot_theta, SEARCH_FOOTPRINT_CM);
      travel = min(travel, room - WAYPOINT_TOL_CM);
    }
    if (travel < 1.0f) {
      if (obstacle_ahead && clearance < SEARCH_CLEARANCE_CM + 1.0f) {
        Serial.print(F("Search leg blocked. Sonar clearance [cm]: ")); Serial.println(clearance);
      }
      // At the corner, keep the initial turn pointed into the playpen.
      if (!search_boundary_active) return SEARCH_BLOCKED;
      const SearchResult scan = scanForBlocks(removed_ids, removed_count, tag, false, last_scan);
      return scan == SEARCH_CLEAR ? SEARCH_BLOCKED : scan;
    }
    if (!moveWheels(travel, travel, SEARCH_SPEED_CM_S)) return SEARCH_FAULT;
  }
  return SEARCH_BLOCKED;
}

// Return the field coordinates for a station in serpentine search order.
PointCM stationPoint(int station) {
  const int row = station / SEARCH_GRID_SIZE;
  const int step = station % SEARCH_GRID_SIZE;
  const int col = row % 2 == 0 ? step : SEARCH_GRID_SIZE - 1 - step;
  const float spacing = (PLAYPEN_SIZE_CM - 2.0f * SEARCH_WAYPOINT_INSET_CM) / (SEARCH_GRID_SIZE - 1);
  return {SEARCH_WAYPOINT_INSET_CM + col * spacing, SEARCH_WAYPOINT_INSET_CM + row * spacing};
}

// Move to the nearest point inside the search inset after a drop. Returns
// true once there is enough room for the next full turn.
bool reenterSearchArea() {
  const float high = PLAYPEN_SIZE_CM - SEARCH_WAYPOINT_INSET_CM;
  const float x = constrain(robot_x, SEARCH_WAYPOINT_INSET_CM, high);
  const float y = constrain(robot_y, SEARCH_WAYPOINT_INSET_CM, high);
  const float heading = atan2(y - robot_y, x - robot_x);
  if (hypot(x - robot_x, y - robot_y) > WAYPOINT_TOL_CM) {
    if (!faceHeading(heading)) return false;
    const float distance = hypot(x - robot_x, y - robot_y);
    if (!moveWheels(distance, distance, SEARCH_SPEED_CM_S)) return false;
  }
  return insidePlaypen(robot_x, robot_y, SEARCH_FOOTPRINT_CM);
}

// Use the selected tag's cube centre as a pickup waypoint, then deliver and
// flip the cube. Return false if the pickup, delivery, or flips fail.
bool removeBlock(const TagPose &tag, const int *removed_ids, int removed_count) {
  const PointCM waypoint = tagFieldPosition(tag, BLOCK_HALF_WIDTH_CM);
  Serial.print(F("Pickup waypoint [cm]: X=")); Serial.print(waypoint.x);
  Serial.print(F(", Y=")); Serial.println(waypoint.y);
  Serial.print(F("Picking up tag ")); Serial.println(tag.id);
  const float pickup_heading = atan2(waypoint.y - robot_y, waypoint.x - robot_x);
  if (!faceHeading(pickup_heading)) return false;

  // Gather nearby obstacle positions before the first carry when there is
  // space to turn. Keep the selected cube's bearing for the approach.
  if (ORGANIZE_BLOCKS && removed_count == 0 &&
      insidePlaypen(robot_x, robot_y, SEARCH_FOOTPRINT_CM)) {
    const float clearance = ultrasonicRangeCM();
    const float turn_clearance = SEARCH_FOOTPRINT_CM - SENSOR_AHEAD_OF_AXLE_CM;
    if (clearance >= turn_clearance && tag.range >= turn_clearance) {
      Serial.println(F("Checking nearby obstacles before pickup."));
      TagPose observation = {};
      PointCM last_scan = {-PLAYPEN_SIZE_CM, -PLAYPEN_SIZE_CM};
      search_boundary_active = true;
      const SearchResult result = scanForBlocks(removed_ids, removed_count, observation, true, last_scan);
      search_boundary_active = false;
      if (result == SEARCH_FAULT || !faceHeading(pickup_heading)) return false;
    }
  }
  if (!driveToBox(tag.id)) return false;
  if (!moveToGrabPosition(tag.id)) {
    Serial.println(F("ERROR: Could not line up the claw after reaching the block."));
    return false;
  }
  pickUp();
  updateOdometry();
  Serial.println(F("Pickup motion complete."));

  if (ORGANIZE_BLOCKS) {
    carried_tag_id = tag.id;
    forgetBlock(tag.id);
    if (!deliverToReturnArea(removed_ids, removed_count)) return false;
    carried_tag_id = 0;
  } else {
    const DropRoute route = nearestEdge(robot_x, robot_y);
    Serial.print(F("Nearest edge distance [cm]: ")); Serial.println(route.distance);
    if (!faceHeading(route.heading)) return false;
    // Release with the axle at the tape and the entire cube beyond it.
    const float distance = distanceToEdge(robot_x, robot_y, route.heading, 0.0f);
    if (!moveWheels(distance, distance, SEARCH_SPEED_CM_S)) return false;
    drop();
    if (!flipDroppedBlock()) return false;
  }
  clawHome();
  return true;
}

// Return the search station closest to the current position.
int nearestSearchStation() {
  int nearest = 0;
  float closest_distance = INFINITY;
  for (int station = 0; station < SEARCH_STATIONS; ++station) {
    const PointCM point = stationPoint(station);
    const float distance = hypot(point.x - robot_x, point.y - robot_y);
    if (distance < closest_distance) {
      nearest = station;
      closest_distance = distance;
    }
  }
  return nearest;
}

// Look from other positions after an empty in-place scan. Restart at the
// nearest station and stop as soon as a new cube is detected.
SearchResult searchAdditionalPositions(const int *removed_ids, int removed_count,
                                      TagPose &tag, PointCM &last_scan) {
  bool visited[SEARCH_STATIONS] = {};
  int remaining = SEARCH_STATIONS;
  int blocked_in_a_row = 0;
  int station = nearestSearchStation();

  while (remaining > 0) {
    if (!visited[station]) {
      const PointCM point = stationPoint(station);
      Serial.print(F("Search position: ")); Serial.println(station + 1);

      const SearchResult result = searchStation(point.x, point.y, removed_ids, removed_count,
                                                tag, last_scan);
      search_boundary_active = false;
      if (result == SEARCH_FAULT || result == SEARCH_FOUND) return result;
      if (result == SEARCH_CLEAR) {
        visited[station] = true;
        --remaining;
        blocked_in_a_row = 0;
      } else if (!insidePlaypen(robot_x, robot_y, SEARCH_FOOTPRINT_CM)) {
        Serial.println(F("ERROR: Robot could not enter the search area."));
        return SEARCH_BLOCKED;
      } else {
        ++blocked_in_a_row;
      }
      if (remaining > 0 && blocked_in_a_row >= remaining) {
        Serial.println(F("ERROR: Remaining search positions are blocked."));
        return SEARCH_BLOCKED;
      }
    }
    station = (station + 1) % SEARCH_STATIONS;
  }
  return SEARCH_CLEAR;
}

// Search from the launch or post-delivery pose before moving to any other
// viewing position. Regain turning clearance after a drop near the tape.
SearchResult findNextBlock(const int *removed_ids, int removed_count, TagPose &tag) {
  updateOdometry();
  if (removed_count > 0 && !insidePlaypen(robot_x, robot_y, SEARCH_FOOTPRINT_CM) &&
      !reenterSearchArea()) {
    Serial.println(F("ERROR: Could not regain turning clearance after delivery."));
    return SEARCH_FAULT;
  }

  Serial.println(F("Searching from current position."));
  PointCM last_scan = {-PLAYPEN_SIZE_CM, -PLAYPEN_SIZE_CM};
  search_boundary_active = insidePlaypen(robot_x, robot_y, SEARCH_FOOTPRINT_CM);
  if (search_boundary_active || LOCALIZE_AT_START) {
    const SearchResult result = scanForBlocks(removed_ids, removed_count, tag, false, last_scan);
    search_boundary_active = false;
    if (result != SEARCH_CLEAR) return result;
  } else {
    // At a fixed corner start, inspect the direction the robot already faces.
    tag = findSearchTag(removed_ids, removed_count);
    if (tag.status < 0) return SEARCH_FAULT;
    if (tag.status > 0) return SEARCH_FOUND;
  }

  Serial.println(F("No cube visible. Checking other search positions."));
  return searchAdditionalPositions(removed_ids, removed_count, tag, last_scan);
}

// Find and deliver four distinct cubes. Count each after both flips and the
// final push, then return to (0, 0). Return false on a search or delivery failure.
bool runPlaypen() {
  int removed_ids[MAX_BLOCKS] = {};
  for (int removed_count = 0; removed_count < MAX_BLOCKS; ++removed_count) {
    TagPose tag = {};
    const SearchResult result = findNextBlock(removed_ids, removed_count, tag);
    if (result == SEARCH_FAULT) {
      Serial.println(F("ERROR: Search movement or camera request failed."));
      return false;
    }
    if (result != SEARCH_FOUND) {
      Serial.print(F("ERROR: Search ended after delivering ")); Serial.print(removed_count);
      Serial.print(F(" of ")); Serial.println(MAX_BLOCKS);
      return false;
    }
    if (!removeBlock(tag, removed_ids, removed_count)) {
      Serial.println(F("ERROR: Block removal interrupted."));
      return false;
    }
    removed_ids[removed_count] = tag.id;
    Serial.print(F("Blocks removed: ")); Serial.println(removed_count + 1);
  }

  if (returnToStart()) return true;
  Serial.println(F("ERROR: Could not return to the starting pose."));
  return false;
}
