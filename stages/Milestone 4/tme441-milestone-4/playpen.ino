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

// Scan for tags from the current pose. Record a completed turn in last_scan
// so a blocked leg does not trigger another full turn from the same spot.
SearchResult scanForBlocks(const int *removed_ids, int removed_count, TagPose &tag,
                           bool survey_only, PointCM &last_scan) {
  if (hypot(robot_x - last_scan.x, robot_y - last_scan.y) <= WAYPOINT_TOL_CM) return SEARCH_CLEAR;
  const float initial_heading = robot_theta;
  for (int angle = 0; angle < 360; angle += SCAN_STEP_DEG) {
    if (!faceHeading(initial_heading + angle * PI / 180.0f)) return SEARCH_FAULT;
    odometryDelay(SCAN_SETTLE_MS);
    tag = findPlaypenTag(removed_ids, removed_count);
    if (tag.status < 0) return SEARCH_FAULT;
    if (tag.status > 0 && !survey_only) return SEARCH_FOUND;
  }
  last_scan = {robot_x, robot_y};
  return SEARCH_CLEAR;
}

// Travel in short legs toward (x, y) [cm], checking the camera and sonar.
// Scan from the destination or when an obstacle blocks the route. Return
// the outcome and write any new detection to tag.
SearchResult searchStation(float x, float y, const int *removed_ids, int removed_count,
                           TagPose &tag, bool survey_only, PointCM &last_scan) {
  for (int step = 0; step < MAX_STATION_STEPS; ++step) {
    updateOdometry();
    if (insidePlaypen(robot_x, robot_y, SEARCH_FOOTPRINT_CM)) search_boundary_active = true;
    const float dx = x - robot_x;
    const float dy = y - robot_y;
    if (hypot(dx, dy) <= WAYPOINT_TOL_CM) {
      return scanForBlocks(removed_ids, removed_count, tag, survey_only, last_scan);
    }

    if (!faceHeading(atan2(dy, dx))) return SEARCH_FAULT;
    odometryDelay(SCAN_SETTLE_MS);
    tag = findPlaypenTag(removed_ids, removed_count);
    if (tag.status < 0) return SEARCH_FAULT;
    if (tag.status > 0 && !survey_only) return SEARCH_FOUND;

    float travel = min(SEARCH_STEP_CM, hypot(x - robot_x, y - robot_y));
    const float clearance = ultrasonicRangeCM();
    if (clearance > 0.0f) travel = min(travel, clearance - SEARCH_CLEARANCE_CM);
    if (search_boundary_active) {
      const float room = distanceToEdge(robot_x, robot_y, robot_theta, SEARCH_FOOTPRINT_CM);
      travel = min(travel, room - WAYPOINT_TOL_CM);
    }
    if (travel < 1.0f) {
      if (clearance > 0.0f && clearance < SEARCH_CLEARANCE_CM + 1.0f) {
        Serial.print(F("Search leg blocked. Sonar clearance [cm]: ")); Serial.println(clearance);
      }
      // At the corner, keep the initial turn pointed into the playpen.
      if (!search_boundary_active) return SEARCH_BLOCKED;
      const SearchResult scan = scanForBlocks(removed_ids, removed_count, tag, survey_only, last_scan);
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

// Map cubes before organized delivery. Record completed stations in visited
// and remaining so a survey with zero detections is not repeated from scratch.
bool surveyPlaypen(bool *visited, int &remaining) {
  Serial.println(F("Mapping cubes for return-area delivery."));
  PointCM last_scan = {-PLAYPEN_SIZE_CM, -PLAYPEN_SIZE_CM};
  for (int station = 0; station < SEARCH_STATIONS && mappedBlockCount() < MAX_BLOCKS; ++station) {
    const PointCM point = stationPoint(station);
    Serial.print(F("Survey waypoint ")); Serial.print(station + 1);
    Serial.print(F(" of ")); Serial.println(SEARCH_STATIONS);
    TagPose tag = {};
    const SearchResult result = searchStation(point.x, point.y, nullptr, 0, tag, true, last_scan);
    search_boundary_active = false;
    if (result == SEARCH_FAULT) return false;
    if (result == SEARCH_CLEAR) {
      visited[station] = true;
      --remaining;
    } else if (result == SEARCH_BLOCKED) {
      Serial.println(F("Survey route blocked."));
      if (!insidePlaypen(robot_x, robot_y, SEARCH_FOOTPRINT_CM)) break;
    }
  }
  Serial.print(F("Survey complete. Cubes mapped: ")); Serial.println(mappedBlockCount());
  return true;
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

// Pick up the selected tag and deliver it to the closest edge or return area.
// Returns false if a drive, flip, or re-entry step fails.
bool removeBlock(const TagPose &tag, const int *removed_ids, int removed_count) {
  Serial.print(F("Picking up tag ")); Serial.println(tag.id);
  if (!faceHeading(robot_theta + tag.heading * PI / 180.0f)) return false;
  if (!driveToBox(tag.id) || !moveToGrabPosition()) return false;
  pickUp();
  updateOdometry();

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
  return reenterSearchArea();
}

// Search a serpentine grid, restarting coverage after each removal. Return
// to the origin once four blocks are removed or the whole grid is clear.
// Returns true if two to four blocks were removed and the home move succeeds.
bool runPlaypen() {
  int removed_ids[MAX_BLOCKS] = {};
  bool visited[SEARCH_STATIONS] = {};
  int removed_count = 0;
  int remaining = SEARCH_STATIONS;
  int blocked_in_a_row = 0;
  int station = 0;
  PointCM last_scan = {-PLAYPEN_SIZE_CM, -PLAYPEN_SIZE_CM};

  if (ORGANIZE_BLOCKS) {
    if (!surveyPlaypen(visited, remaining)) {
      Serial.println(F("ERROR: Initial cube survey failed."));
      return false;
    }
    preferred_tag_id = blockClosestToReturnLanes();
    if (preferred_tag_id != 0) {
      Serial.print(F("Preferred pickup tag: ")); Serial.println(preferred_tag_id);
      // The survey was passive. Revisit waypoints to reacquire the selected cube.
      for (int i = 0; i < SEARCH_STATIONS; ++i) visited[i] = false;
      remaining = SEARCH_STATIONS;
    }
  }

  while (remaining > 0 && removed_count < MAX_BLOCKS) {
    if (!visited[station]) {
      const PointCM point = stationPoint(station);
      Serial.print(F("Search waypoint: ")); Serial.println(station + 1);

      TagPose tag = {};
      const SearchResult result = searchStation(point.x, point.y, removed_ids, removed_count,
                                                tag, false, last_scan);
      search_boundary_active = false;
      if (result == SEARCH_FAULT) {
        Serial.println(F("ERROR: Search movement or camera request failed."));
        return false;
      }
      if (result == SEARCH_FOUND) {
        if (!removeBlock(tag, removed_ids, removed_count)) {
          Serial.println(F("ERROR: Block removal interrupted."));
          return false;
        }
        removed_ids[removed_count++] = tag.id;
        Serial.print(F("Blocks removed: ")); Serial.println(removed_count);
        if (ORGANIZE_BLOCKS) preferred_tag_id = blockClosestToReturnLanes();
        for (int i = 0; i < SEARCH_STATIONS; ++i) visited[i] = false;
        remaining = SEARCH_STATIONS;
        blocked_in_a_row = 0;
        last_scan = {-PLAYPEN_SIZE_CM, -PLAYPEN_SIZE_CM};
        continue;
      }
      if (result == SEARCH_CLEAR) {
        visited[station] = true;
        --remaining;
        blocked_in_a_row = 0;
      } else if (!insidePlaypen(robot_x, robot_y, SEARCH_FOOTPRINT_CM)) {
        Serial.println(F("ERROR: Robot could not enter the search area."));
        return false;
      } else {
        ++blocked_in_a_row;
      }
      if (preferred_tag_id != 0 && (remaining == 0 || blocked_in_a_row >= remaining)) {
        // A previously seen tag can be occluded. Search for any remaining cube.
        preferred_tag_id = 0;
        for (int i = 0; i < SEARCH_STATIONS; ++i) visited[i] = false;
        remaining = SEARCH_STATIONS;
        blocked_in_a_row = 0;
        last_scan = {-PLAYPEN_SIZE_CM, -PLAYPEN_SIZE_CM};
      } else if (remaining > 0 && blocked_in_a_row >= remaining) {
        Serial.println(F("ERROR: Remaining search waypoints are blocked."));
        return false;
      }
    }
    station = (station + 1) % SEARCH_STATIONS;
  }

  const bool home = returnToStart();
  if (removed_count < MIN_BLOCKS) Serial.println(F("Fewer than two blocks were found."));
  if (!home) Serial.println(F("ERROR: Could not return to the starting pose."));
  return home && removed_count >= MIN_BLOCKS;
}
