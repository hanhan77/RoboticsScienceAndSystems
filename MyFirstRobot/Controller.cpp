#include "Controller.h"

namespace {
void sendControllerNote(RobotWifiAP_c &server, const char* text) {
  server.sendLine(text);
  Serial.println(text);
}
}

const unsigned long Controller_c::UPDATE_INTERVAL_MS;
const unsigned long Controller_c::TELEMETRY_INTERVAL_MS;
const unsigned long Controller_c::PATTERN_CONFIRM_MS;
const unsigned long Controller_c::DEAD_END_PAUSE_MS;
const unsigned long Controller_c::WHITE_FORWARD_MS;
const unsigned long Controller_c::LINE_REACQUIRE_CONFIRM_MS;
const unsigned long Controller_c::RECOVERY_TIMEOUT_MS;
const uint8_t Controller_c::MAX_RECOVERY_ATTEMPTS;
const unsigned long Controller_c::TURN_TIMEOUT_MS;
const unsigned long Controller_c::VALIDATION_TIMEOUT_MS;
const uint16_t Controller_c::LINE_THRESHOLD;
constexpr float Controller_c::BASE_PWM;
constexpr float Controller_c::LINE_POSITION_GAIN;
constexpr float Controller_c::TURN_PWM;
constexpr float Controller_c::LEFT_TURN_CUTOFF_RAD;
constexpr float Controller_c::U_TURN_CUTOFF_RAD;
constexpr float Controller_c::JUNCTION_CENTRE_ADVANCE_MM;
constexpr float Controller_c::DEAD_END_ARM_DISTANCE_MM;
constexpr float Controller_c::RETURN_JUNCTION_ARM_DISTANCE_MM;
constexpr float Controller_c::RETURN_CROSS_DISTANCE_MM;
constexpr float Controller_c::ODOMETRY_WHEEL_RADIUS_MM;
constexpr float Controller_c::ODOMETRY_WHEEL_SEPARATION_MM;
constexpr float Controller_c::ODOMETRY_COUNTS_PER_REVOLUTION;

Controller_c::Controller_c()
  : odometry(ODOMETRY_WHEEL_RADIUS_MM,
             ODOMETRY_WHEEL_SEPARATION_MM,
             ODOMETRY_COUNTS_PER_REVOLUTION),
    update_timer(UPDATE_INTERVAL_MS),
    telemetry_timer(TELEMETRY_INTERVAL_MS),
    serial_header_sent(false),
    wifi_header_sent(false) {
  reset();
}

void Controller_c::reset() {
  signal = 0;
  mode = WAITING;
  route_phase = STEP3_TO_JUNCTION;
  recovery_start_ms = 0;
  white_start_ms = 0;
  validation_start_ms = 0;
  pattern_candidate_ms = 0;
  dead_end_detected_ms = 0;
  turn_start_ms = 0;
  turn_completed_ms = 0;
  uturn_completed_ms = 0;
  uturn_reacquired_ms = 0;
  line_reacquired_ms = 0;
  line_reacquire_candidate_ms = 0;
  white_timer_active = false;
  returning_from_dead_end = false;
  line_reacquisition_pending = false;
  last_turn = -1.0f;
  action_start_x = 0.0f;
  action_start_y = 0.0f;
  phase_start_x = 0.0f;
  phase_start_y = 0.0f;
  turn_start_heading = 0.0f;
  turn_start_x = 0.0f;
  turn_start_y = 0.0f;
  turn_end_heading = 0.0f;
  turn_end_x = 0.0f;
  turn_end_y = 0.0f;
  turn_90_degrees = 0.0f;
  uturn_stop_degrees = 0.0f;
  recovery_attempts = 0;
  wheel_balance.reset();
  odometry.reset();
}

uint8_t Controller_c::getSignal() const {
  return signal;
}

void Controller_c::setSignal(uint8_t requested_signal) {
  if (requested_signal == 0) {
    reset();
    return;
  }

  if (signal == 0) {
    signal = 1;
    mode = FOLLOWING_LINE;
    route_phase = STEP3_TO_JUNCTION;
    recovery_start_ms = 0;
    white_timer_active = false;
    returning_from_dead_end = false;
    line_reacquisition_pending = false;
    pattern_candidate_ms = 0;
    line_reacquire_candidate_ms = 0;
    last_turn = -1.0f;
    recovery_attempts = 0;
    wheel_balance.reset();
    validation_start_ms = millis();
    // Route-relative frame: +x follows Step 3 toward the junction.
    odometry.reset(0.0f, 0.0f, 0.0f);
  }
}

void Controller_c::update(Robot_c &robot, RobotWifiAP_c &server) {
  unsigned long now = robot.getMillis();
  if (!update_timer.isReady(now)) return;
  update_timer.resetTimer(now);

  const bool surfaceUpdated = robot.getSurfaceSensors();
  const bool encodersUpdated = robot.getEncoders();
  const bool odometryUpdated = encodersUpdated
    && odometry.update(robot.getLeftEncoderCount(), robot.getRightEncoderCount());
  robot.getPose();

  int command = -1;
  if (Serial.available() > 0) command = Serial.read();
  else if (server.available() > 0) command = server.read();

  if (command == 'x') {
    commandMotors(robot, server, now, 0, 0);
    setSignal(0);
    sendControllerNote(server, "# stop_command_received");
  } else if (command == 'a') {
    startAutomaticValidation(robot, server, now);
  }

  if (signal == 0 && robot.isButtonPressed()) {
    startAutomaticValidation(robot, server, now);
  }

  if (signal == 1) {
    if (!surfaceUpdated || !odometryUpdated) {
      stopWithEvent(robot, server,
        !surfaceUpdated ? "surface_read_failed" : "encoder_read_failed", now);
    } else {
      runValidation(robot, server, now);
    }
  }

  if (telemetry_timer.isReady(now)) {
    telemetry_timer.resetTimer(now);
    publishTelemetry(robot, server, now);
  }
}

bool Controller_c::lineDetected(const Robot_c &robot) const {
  for (uint8_t index = 0; index < 5; index++) {
    if (robot.surface.reading[index] >= LINE_THRESHOLD) return true;
  }
  return false;
}

bool Controller_c::centreLineDetected(const Robot_c &robot) const {
  return robot.surface.reading[2] >= LINE_THRESHOLD;
}

bool Controller_c::step3JunctionPatternDetected(const Robot_c &robot) const {
  return robot.surface.reading[0] >= LINE_THRESHOLD
    && robot.surface.reading[2] >= LINE_THRESHOLD;
}

bool Controller_c::pairedMarkerPatternDetected(const Robot_c &robot) const {
  return robot.surface.reading[0] >= LINE_THRESHOLD
    && robot.surface.reading[1] < LINE_THRESHOLD
    && robot.surface.reading[2] < LINE_THRESHOLD
    && robot.surface.reading[3] < LINE_THRESHOLD
    && robot.surface.reading[4] >= LINE_THRESHOLD;
}

// Returning south from Step 2, the Step 3 branch is on the robot's right.
bool Controller_c::returnJunctionPatternDetected(const Robot_c &robot) const {
  return robot.surface.reading[2] >= LINE_THRESHOLD
    && robot.surface.reading[4] >= LINE_THRESHOLD;
}

float Controller_c::distanceFrom(float x, float y) const {
  float dx = odometry.pose.x - x;
  float dy = odometry.pose.y - y;
  return sqrtf(dx * dx + dy * dy);
}

bool Controller_c::patternConfirmed(bool detected, unsigned long now) {
  if (!detected) {
    pattern_candidate_ms = 0;
    return false;
  }
  if (pattern_candidate_ms == 0) pattern_candidate_ms = now;
  return now - pattern_candidate_ms >= PATTERN_CONFIRM_MS;
}

bool Controller_c::startAutomaticValidation(Robot_c &robot,
    RobotWifiAP_c &server, unsigned long now) {
  if (signal != 0) return false;

  setSignal(1);
  validation_start_ms = now;
  odometry.update(robot.getLeftEncoderCount(), robot.getRightEncoderCount());
  phase_start_x = odometry.pose.x;
  phase_start_y = odometry.pose.y;
  publishEvent(server, "validation_started", now);

  char note[240];
  snprintf(note, sizeof(note),
    "# validation_parameters base_pwm=%.0f turn_pwm=%.0f threshold=%u "
    "pattern_confirm_ms=%lu junction_advance_mm=%.1f "
    "dead_end_arm_mm=%.1f return_cross_mm=%.1f route=step3_left_step2_uturn",
    BASE_PWM, TURN_PWM, LINE_THRESHOLD, PATTERN_CONFIRM_MS,
    JUNCTION_CENTRE_ADVANCE_MM, DEAD_END_ARM_DISTANCE_MM,
    RETURN_CROSS_DISTANCE_MM);
  sendControllerNote(server, note);
  return true;
}

bool Controller_c::beginTurn(Robot_c &robot, RobotWifiAP_c &server,
    unsigned long now, Mode turn_mode, const char* event_name) {
  if (turn_mode != TURNING_LEFT_90 && turn_mode != TURNING_RIGHT_90
      && turn_mode != TURNING_180) return false;
  if (mode == TURNING_LEFT_90 || mode == TURNING_RIGHT_90
      || mode == TURNING_180) return false;

  if (!commandMotors(robot, server, now, 0, 0)) return false;
  wheel_balance.reset();
  turn_start_heading = odometry.pose.theta;
  turn_start_x = odometry.pose.x;
  turn_start_y = odometry.pose.y;
  turn_start_ms = now;
  mode = turn_mode;
  pattern_candidate_ms = 0;
  const bool clockwise = turn_mode == TURNING_RIGHT_90;
  beginWheelBalance(robot, now, static_cast<int>(TURN_PWM),
    clockwise ? 1 : -1, clockwise ? -1 : 1);
  publishEvent(server, event_name, now);
  return true;
}

void Controller_c::runActiveTurn(Robot_c &robot, RobotWifiAP_c &server,
    unsigned long now) {
  const bool clockwise = mode == TURNING_RIGHT_90;
  const float targetMagnitude = mode == TURNING_180
    ? U_TURN_CUTOFF_RAD : LEFT_TURN_CUTOFF_RAD;
  const float direction = clockwise ? -1.0f : 1.0f;
  const float turned = direction * (odometry.pose.theta - turn_start_heading);

  if (turned >= targetMagnitude) {
    commandMotors(robot, server, now, 0, 0);
    wheel_balance.reset();
    turn_completed_ms = now;

    if (mode == TURNING_LEFT_90) {
      turn_90_degrees = turned * RAD_TO_DEG;
      route_phase = STEP2_TO_DEAD_END;
      phase_start_x = odometry.pose.x;
      phase_start_y = odometry.pose.y;
      line_reacquisition_pending = true;
      line_reacquire_candidate_ms = 0;
      white_timer_active = false;
      mode = FOLLOWING_LINE;

      char note[128];
      snprintf(note, sizeof(note),
        "# left_turn_result odom_turn_at_stop_deg=%.2f "
        "cutoff_target_deg=%.2f cutoff_residual_deg=%.2f",
        turn_90_degrees, LEFT_TURN_CUTOFF_RAD * RAD_TO_DEG,
        turn_90_degrees - LEFT_TURN_CUTOFF_RAD * RAD_TO_DEG);
      sendControllerNote(server, note);
      publishEvent(server, "left_turn_completed", now);
      return;
    }

    if (mode == TURNING_RIGHT_90) {
      route_phase = RETURN_TO_START;
      line_reacquisition_pending = true;
      line_reacquire_candidate_ms = 0;
      white_timer_active = false;
      mode = FOLLOWING_LINE;
      publishEvent(server, "return_right_turn_completed", now);
      return;
    }

    turn_end_heading = odometry.pose.theta;
    turn_end_x = odometry.pose.x;
    turn_end_y = odometry.pose.y;
    float turn_degrees = turned * RAD_TO_DEG;
    uturn_stop_degrees = turn_degrees;
    uturn_completed_ms = now;
    float drift_x = turn_end_x - turn_start_x;
    float drift_y = turn_end_y - turn_start_y;
    char note[176];
    snprintf(note, sizeof(note),
      "# turn_result odom_turn_at_stop_deg=%.2f "
      "cutoff_target_deg=%.2f cutoff_residual_deg=%.2f "
      "centre_drift_mm=%.3f",
      turn_degrees, U_TURN_CUTOFF_RAD * RAD_TO_DEG,
      turn_degrees - U_TURN_CUTOFF_RAD * RAD_TO_DEG,
      sqrtf(drift_x * drift_x + drift_y * drift_y));
    sendControllerNote(server, note);

    returning_from_dead_end = true;
    route_phase = RETURN_FROM_STEP2;
    phase_start_x = odometry.pose.x;
    phase_start_y = odometry.pose.y;
    line_reacquisition_pending = true;
    line_reacquire_candidate_ms = 0;
    white_timer_active = false;
    mode = FOLLOWING_LINE;
    publishEvent(server, "turn_completed", now);
    return;
  }

  if (now - turn_start_ms >= TURN_TIMEOUT_MS) {
    stopWithEvent(robot, server, "turn_timeout", now);
    return;
  }

  applyWheelBalance(robot, server, now,
    clockwise ? 1 : -1, clockwise ? -1 : 1);
}

void Controller_c::runValidation(Robot_c &robot, RobotWifiAP_c &server,
    unsigned long now) {
  if (mode == STOPPED || mode == VALIDATION_COMPLETE) {
    commandMotors(robot, server, now, 0, 0);
    wheel_balance.reset();
    return;
  }

  if (now - validation_start_ms >= VALIDATION_TIMEOUT_MS) {
    stopWithEvent(robot, server, "validation_timeout", now);
    return;
  }

  if (mode == CENTRING_STEP3_JUNCTION) {
    if (distanceFrom(action_start_x, action_start_y)
        >= JUNCTION_CENTRE_ADVANCE_MM) {
      beginTurn(robot, server, now, TURNING_LEFT_90, "left_turn_started");
    } else {
      driveStraight(robot, server, now);
    }
    return;
  }

  if (mode == DEAD_END_STOP) {
    commandMotors(robot, server, now, 0, 0);
    wheel_balance.reset();
    if (now - dead_end_detected_ms >= DEAD_END_PAUSE_MS) {
      beginTurn(robot, server, now, TURNING_180, "turn_started");
    }
    return;
  }

  if (mode == CENTRING_RETURN_JUNCTION) {
    if (distanceFrom(action_start_x, action_start_y)
        >= JUNCTION_CENTRE_ADVANCE_MM) {
      beginTurn(robot, server, now, TURNING_RIGHT_90,
        "return_right_turn_started");
    } else {
      driveStraight(robot, server, now);
    }
    return;
  }

  if (mode == TURNING_LEFT_90 || mode == TURNING_RIGHT_90
      || mode == TURNING_180) {
    runActiveTurn(robot, server, now);
    return;
  }

  if (mode == RETURNING_TO_START) {
    driveStraight(robot, server, now);
    if (line_reacquisition_pending
        || distanceFrom(phase_start_x, phase_start_y)
          < RETURN_CROSS_DISTANCE_MM) return;

    commandMotors(robot, server, now, 0, 0);
    wheel_balance.reset();
    returning_from_dead_end = false;
    route_phase = ROUTE_COMPLETE;
    mode = VALIDATION_COMPLETE;
    publishEvent(server, "validation_completed", now);

    const float drift_x = turn_end_x - turn_start_x;
    const float drift_y = turn_end_y - turn_start_y;
    char note[300];
    snprintf(note, sizeof(note),
      "# validation_result elapsed_ms=%lu left_turn_stop_deg=%.2f "
      "uturn_stop_deg=%.2f uturn_cutoff_target_deg=%.2f "
      "uturn_centre_drift_mm=%.3f reacquisition_ms=%lu "
      "final_x_mm=%.2f final_y_mm=%.2f return_distance_mm=%.2f",
      now - validation_start_ms, turn_90_degrees, uturn_stop_degrees,
      U_TURN_CUTOFF_RAD * RAD_TO_DEG,
      sqrtf(drift_x * drift_x + drift_y * drift_y),
      uturn_reacquired_ms - uturn_completed_ms,
      odometry.pose.x, odometry.pose.y,
      distanceFrom(phase_start_x, phase_start_y));
    sendControllerNote(server, note);
    return;
  }

  bool line_detected = lineDetected(robot);

  if (mode == FOLLOWING_LINE && line_reacquisition_pending) {
    if (centreLineDetected(robot)) {
      if (line_reacquire_candidate_ms == 0) {
        line_reacquire_candidate_ms = now;
      }
      if (now - line_reacquire_candidate_ms >= LINE_REACQUIRE_CONFIRM_MS) {
        line_reacquisition_pending = false;
        line_reacquired_ms = now;
        publishEvent(server,
          route_phase == STEP2_TO_DEAD_END
            ? "step2_line_reacquired" : "return_line_reacquired",
          now);
        if (route_phase == RETURN_TO_START) {
          phase_start_x = odometry.pose.x;
          phase_start_y = odometry.pose.y;
          mode = RETURNING_TO_START;
        } else if (route_phase == RETURN_FROM_STEP2) {
          uturn_reacquired_ms = now;
        }
      }
    } else {
      line_reacquire_candidate_ms = 0;
    }
  }

  if (mode == FOLLOWING_LINE && route_phase == STEP3_TO_JUNCTION) {
    if (patternConfirmed(step3JunctionPatternDetected(robot), now)) {
      action_start_x = odometry.pose.x;
      action_start_y = odometry.pose.y;
      pattern_candidate_ms = 0;
      mode = CENTRING_STEP3_JUNCTION;
      publishEvent(server, "step3_junction_detected", now);
      return;
    }
  } else if (mode == FOLLOWING_LINE && route_phase == STEP2_TO_DEAD_END) {
    bool armed = !line_reacquisition_pending
      && distanceFrom(phase_start_x, phase_start_y)
        >= DEAD_END_ARM_DISTANCE_MM;
    if (patternConfirmed(armed && pairedMarkerPatternDetected(robot), now)) {
      dead_end_detected_ms = now;
      pattern_candidate_ms = 0;
      mode = DEAD_END_STOP;
      commandMotors(robot, server, now, 0, 0);
      wheel_balance.reset();
      publishEvent(server, "dead_end_detected", now);
      return;
    }
  } else if (mode == FOLLOWING_LINE && route_phase == RETURN_FROM_STEP2) {
    bool armed = !line_reacquisition_pending
      && distanceFrom(phase_start_x, phase_start_y)
        >= RETURN_JUNCTION_ARM_DISTANCE_MM;
    if (patternConfirmed(armed && returnJunctionPatternDetected(robot), now)) {
      action_start_x = odometry.pose.x;
      action_start_y = odometry.pose.y;
      pattern_candidate_ms = 0;
      mode = CENTRING_RETURN_JUNCTION;
      publishEvent(server, "return_junction_detected", now);
      return;
    }
  }

  runMatchedLineFollower(robot, server, now, line_detected);
}

void Controller_c::runMatchedLineFollower(Robot_c &robot,
    RobotWifiAP_c &server, unsigned long now, bool line_detected) {
  if (line_detected) white_timer_active = false;

  if (!line_detected && mode == FOLLOWING_LINE) {
    if (!white_timer_active) {
      white_timer_active = true;
      white_start_ms = now;
    }
    if (now - white_start_ms < WHITE_FORWARD_MS) {
      driveStraight(robot, server, now);
      return;
    }
    white_timer_active = false;
    mode = SEARCHING_FOR_LINE;
    recovery_start_ms = now;
    recovery_attempts++;
    publishEvent(server, "line_search_started", now);
    if (recovery_attempts > MAX_RECOVERY_ATTEMPTS) {
      stopWithEvent(robot, server, "line_recovery_limit", now);
      return;
    }
  }

  if (mode == SEARCHING_FOR_LINE && line_detected) {
    mode = FOLLOWING_LINE;
    publishEvent(server, "line_search_recovered", now);
  }
  if (mode == SEARCHING_FOR_LINE
      && now - recovery_start_ms >= RECOVERY_TIMEOUT_MS) {
    stopWithEvent(robot, server, "line_recovery_failed", now);
    return;
  }
  if (mode == SEARCHING_FOR_LINE) {
    wheel_balance.reset();
    if (last_turn < 0.0f) {
      commandMotors(robot, server, now, TURN_PWM, -TURN_PWM);
    } else {
      commandMotors(robot, server, now, -TURN_PWM, TURN_PWM);
    }
    return;
  }

  applyLineFollowingPWM(robot, server, now);
}

void Controller_c::beginWheelBalance(Robot_c &robot, unsigned long now,
    int nominal_pwm, int left_direction, int right_direction) {
  const float radians_per_count =
    TWO_PI / odometry.encoderCountsPerRevolution;
  wheel_balance.emplace(
    nominal_pwm, robot.getLeftEncoderCount(), robot.getRightEncoderCount(),
    odometry.leftWheelRadiusMm * radians_per_count,
    odometry.rightWheelRadiusMm * radians_per_count,
    now, left_direction, right_direction);
}

bool Controller_c::applyWheelBalance(Robot_c &robot, RobotWifiAP_c &server,
    unsigned long now, int left_direction, int right_direction) {
  if (!wheel_balance) {
    beginWheelBalance(robot, now, static_cast<int>(TURN_PWM),
      left_direction, right_direction);
  }
  wheel_balance->observe(robot.getLeftEncoderCount(),
    robot.getRightEncoderCount(), now);
  return commandMotors(robot, server, now,
    left_direction * wheel_balance->leftMagnitude(),
    right_direction * wheel_balance->rightMagnitude());
}

bool Controller_c::driveStraight(Robot_c &robot, RobotWifiAP_c &server,
    unsigned long now) {
  if (!wheel_balance) {
    beginWheelBalance(robot, now, static_cast<int>(BASE_PWM), 1, 1);
  }
  wheel_balance->observe(robot.getLeftEncoderCount(),
    robot.getRightEncoderCount(), now);
  return commandMotors(robot, server, now,
    wheel_balance->leftMagnitude(), wheel_balance->rightMagnitude());
}

bool Controller_c::commandMotors(Robot_c &robot, RobotWifiAP_c &server,
    unsigned long now, float left_pwm, float right_pwm) {
  if (robot.setMotorPWM(left_pwm, right_pwm)) return true;

  const bool stopRetrySucceeded = robot.setMotorPWM(0, 0);
  wheel_balance.reset();
  mode = STOPPED;
  char note[160];
  snprintf(note, sizeof(note),
    "# motor_command_failed t_ms=%lu requested_left=%.1f requested_right=%.1f "
    "stop_retry=%u",
    now, left_pwm, right_pwm, stopRetrySucceeded ? 1U : 0U);
  sendControllerNote(server, note);
  return false;
}

void Controller_c::applyLineFollowingPWM(Robot_c &robot,
    RobotWifiAP_c &server, unsigned long now) {
  if (centreLineDetected(robot)) {
    driveStraight(robot, server, now);
    return;
  }

  const float error = static_cast<float>(robot.surface.reading[1])
    - static_cast<float>(robot.surface.reading[3]);
  const float turn = error * LINE_POSITION_GAIN;
  if (turn == 0.0f) {
    driveStraight(robot, server, now);
    return;
  }

  last_turn = turn;
  wheel_balance.reset();
  commandMotors(robot, server, now, BASE_PWM - turn, BASE_PWM + turn);
}

void Controller_c::stopWithEvent(Robot_c &robot, RobotWifiAP_c &server,
    const char* event_name, unsigned long now) {
  commandMotors(robot, server, now, 0, 0);
  wheel_balance.reset();
  mode = STOPPED;
  publishEvent(server, event_name, now);
}

void Controller_c::publishEvent(RobotWifiAP_c &server,
    const char* event_name, unsigned long now) {
  char note[208];
  snprintf(note, sizeof(note),
    "# %s t_ms=%lu x_mm=%.2f y_mm=%.2f theta_deg=%.2f mode=%u phase=%u",
    event_name, now, odometry.pose.x, odometry.pose.y,
    odometry.pose.theta * RAD_TO_DEG, (unsigned int)mode,
    (unsigned int)route_phase);
  sendControllerNote(server, note);
}

void Controller_c::publishTelemetry(Robot_c &robot, RobotWifiAP_c &server,
    unsigned long timestamp_ms) {
  const char* header =
    "timestamp_ms,x_mm,y_mm,theta_rad,left_pwm,right_pwm,left_count,right_count,"
    "DN1,DN2,DN3,DN4,DN5,signal,mode,phase,returning";

  if (server.clientConnected()) {
    if (!wifi_header_sent) {
      server.sendLine(header);
      wifi_header_sent = true;
    }
  } else {
    wifi_header_sent = false;
  }

  if (!serial_header_sent) {
    Serial.println(header);
    serial_header_sent = true;
  }

  server.printf(
    "%lu,%.2f,%.2f,%.5f,%d,%d,%ld,%ld,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
    timestamp_ms, odometry.pose.x, odometry.pose.y, odometry.pose.theta,
    robot.getLeftMotorPWM(), robot.getRightMotorPWM(),
    (long)robot.getLeftEncoderCount(), (long)robot.getRightEncoderCount(),
    robot.surface.reading[0], robot.surface.reading[1],
    robot.surface.reading[2], robot.surface.reading[3],
    robot.surface.reading[4], signal, (unsigned int)mode,
    (unsigned int)route_phase, returning_from_dead_end ? 1U : 0U);

  Serial.printf(
    "%lu,%.2f,%.2f,%.5f,%d,%d,%ld,%ld,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
    timestamp_ms, odometry.pose.x, odometry.pose.y, odometry.pose.theta,
    robot.getLeftMotorPWM(), robot.getRightMotorPWM(),
    (long)robot.getLeftEncoderCount(), (long)robot.getRightEncoderCount(),
    robot.surface.reading[0], robot.surface.reading[1],
    robot.surface.reading[2], robot.surface.reading[3],
    robot.surface.reading[4], signal, (unsigned int)mode,
    (unsigned int)route_phase, returning_from_dead_end ? 1U : 0U);
}
