#include "Controller.h"

namespace {
void sendControllerNote(RobotWifiAP_c &server, const char* text) {
  server.sendLine(text);
  Serial.println(text);
}
}

const unsigned long Controller_c::UPDATE_INTERVAL_MS;
const unsigned long Controller_c::TELEMETRY_INTERVAL_MS;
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
constexpr float Controller_c::LINE_FOLLOW_MAX_CORRECTION;
constexpr float Controller_c::U_TURN_PWM;
constexpr float Controller_c::U_TURN_BALANCE_KP;
constexpr float Controller_c::U_TURN_MAX_CORRECTION;
constexpr float Controller_c::U_TURN_RAD;
constexpr float Controller_c::START_X_MM;
constexpr float Controller_c::START_Y_MM;
constexpr float Controller_c::START_THETA_RAD;
constexpr float Controller_c::FINAL_X_MM;
constexpr float Controller_c::FINAL_Y_MM;
constexpr float Controller_c::FINAL_X_TOLERANCE_MM;
constexpr float Controller_c::FINAL_HEADING_RAD;
constexpr float Controller_c::FINAL_HEADING_TOLERANCE_RAD;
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
  recovery_start_ms = 0;
  white_start_ms = 0;
  validation_start_ms = 0;
  dead_end_detected_ms = 0;
  turn_start_ms = 0;
  turn_completed_ms = 0;
  line_reacquired_ms = 0;
  line_reacquire_candidate_ms = 0;
  white_timer_active = false;
  returning_from_dead_end = false;
  first_right_junction_seen = false;
  first_right_junction_passed = false;
  line_reacquisition_pending = false;
  diagnostic_turn_only = false;
  last_turn = -1.0f;
  turn_start_heading = 0.0f;
  turn_start_x = 0.0f;
  turn_start_y = 0.0f;
  turn_end_heading = 0.0f;
  turn_end_x = 0.0f;
  turn_end_y = 0.0f;
  turn_start_left_count = 0;
  turn_start_right_count = 0;
  recovery_attempts = 0;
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
    recovery_start_ms = 0;
    white_timer_active = false;
    returning_from_dead_end = false;
    first_right_junction_seen = false;
    first_right_junction_passed = false;
    line_reacquisition_pending = false;
    diagnostic_turn_only = false;
    line_reacquire_candidate_ms = 0;
    last_turn = -1.0f;
    recovery_attempts = 0;
    validation_start_ms = millis();
    odometry.reset(START_X_MM, START_Y_MM, START_THETA_RAD);
  }
}

void Controller_c::update(Robot_c &robot, RobotWifiAP_c &server) {
  unsigned long now = robot.getMillis();
  if (!update_timer.isReady(now)) return;
  update_timer.resetTimer(now);

  robot.getSurfaceSensors();
  if (robot.getEncoders()) {
    odometry.update(robot.getLeftEncoderCount(), robot.getRightEncoderCount());
  }
  robot.getPose();

  int command = -1;
  if (Serial.available() > 0) command = Serial.read();
  else if (server.available() > 0) command = server.read();

  if (command == 'x') {
    robot.setMotorPWM(0, 0);
    setSignal(0);
    sendControllerNote(server, "# stop_command_received");
  } else if (command == 'a') {
    startAutomaticValidation(robot, server, now);
  } else if (command == 'r') {
    if (signal == 0) {
      setSignal(1);
      odometry.update(robot.getLeftEncoderCount(), robot.getRightEncoderCount());
    }
    diagnostic_turn_only = true;
    beginValidationTurn(robot, server, now, "diagnostic_turn_started");
  }

  // A button press starts the complete automatic experiment, not an immediate
  // turn. Holding the button cannot restart a run while signal remains one.
  if (signal == 0 && robot.isButtonPressed()) {
    startAutomaticValidation(robot, server, now);
  }

  if (signal == 1) runValidation(robot, server, now);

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

bool Controller_c::deadEndPatternDetected(const Robot_c &robot) const {
  return robot.surface.reading[0] >= LINE_THRESHOLD
    && robot.surface.reading[1] < LINE_THRESHOLD
    && robot.surface.reading[2] < LINE_THRESHOLD
    && robot.surface.reading[3] < LINE_THRESHOLD
    && robot.surface.reading[4] >= LINE_THRESHOLD;
}

float Controller_c::wrappedHeadingError(float heading, float target) const {
  return atan2f(sinf(heading - target), cosf(heading - target));
}

bool Controller_c::startAutomaticValidation(Robot_c &robot,
    RobotWifiAP_c &server, unsigned long now) {
  if (signal != 0) return false;

  setSignal(1);
  diagnostic_turn_only = false;
  validation_start_ms = now;
  // Establish the current absolute encoder counts as the P0 baseline before
  // the first motor command, avoiding loss of the first control interval.
  odometry.update(robot.getLeftEncoderCount(), robot.getRightEncoderCount());
  publishEvent(server, "validation_started", now);

  char note[192];
  snprintf(note, sizeof(note),
    "# validation_parameters base_pwm=%.0f stop_ms=%lu turn_pwm=%.0f "
    "threshold=%u start_x_mm=%.1f start_y_mm=%.1f start_theta_deg=90.0",
    BASE_PWM, DEAD_END_PAUSE_MS, U_TURN_PWM, LINE_THRESHOLD,
    START_X_MM, START_Y_MM);
  sendControllerNote(server, note);
  return true;
}

bool Controller_c::beginValidationTurn(Robot_c &robot,
    RobotWifiAP_c &server, unsigned long now, const char* event_name) {
  if (mode == TURNING_180) return false;

  robot.setMotorPWM(0, 0);
  turn_start_heading = odometry.pose.theta;
  turn_start_x = odometry.pose.x;
  turn_start_y = odometry.pose.y;
  turn_start_left_count = robot.getLeftEncoderCount();
  turn_start_right_count = robot.getRightEncoderCount();
  turn_start_ms = now;
  mode = TURNING_180;
  publishEvent(server, event_name, now);
  return true;
}

void Controller_c::runValidation(Robot_c &robot, RobotWifiAP_c &server,
    unsigned long now) {
  if (mode == STOPPED || mode == VALIDATION_COMPLETE) {
    robot.setMotorPWM(0, 0);
    return;
  }

  if (now - validation_start_ms >= VALIDATION_TIMEOUT_MS) {
    stopWithEvent(robot, server, "validation_timeout", now);
    return;
  }

  if (mode == DEAD_END_STOP) {
    robot.setMotorPWM(0, 0);
    if (now - dead_end_detected_ms >= DEAD_END_PAUSE_MS) {
      beginValidationTurn(robot, server, now, "turn_started");
    }
    return;
  }

  if (mode == TURNING_180) {
    float turned = odometry.pose.theta - turn_start_heading;
    if (turned >= U_TURN_RAD) {
      robot.setMotorPWM(0, 0);
      turn_end_heading = odometry.pose.theta;
      turn_end_x = odometry.pose.x;
      turn_end_y = odometry.pose.y;
      turn_completed_ms = now;

      float turn_degrees = turned * RAD_TO_DEG;
      float drift_x = turn_end_x - turn_start_x;
      float drift_y = turn_end_y - turn_start_y;
      char note[160];
      snprintf(note, sizeof(note),
        "# turn_result turn_deg=%.2f heading_error_deg=%.2f "
        "centre_drift_mm=%.3f",
        turn_degrees, turn_degrees - 180.0f,
        sqrtf(drift_x * drift_x + drift_y * drift_y));
      sendControllerNote(server, note);

      if (diagnostic_turn_only) {
        mode = STOPPED;
        publishEvent(server, "diagnostic_turn_completed", now);
        return;
      }

      returning_from_dead_end = true;
      line_reacquisition_pending = true;
      line_reacquire_candidate_ms = 0;
      white_timer_active = false;
      mode = FOLLOWING_LINE;
      publishEvent(server, "turn_completed", now);
    } else if (now - turn_start_ms >= TURN_TIMEOUT_MS) {
      stopWithEvent(robot, server, "turn_timeout", now);
    } else {
      float left_progress = fabsf((float)(robot.getLeftEncoderCount()
        - turn_start_left_count));
      float right_progress = fabsf((float)(robot.getRightEncoderCount()
        - turn_start_right_count));
      float balance_correction = constrain(
        (right_progress - left_progress) * U_TURN_BALANCE_KP,
        -U_TURN_MAX_CORRECTION, U_TURN_MAX_CORRECTION);
      robot.setMotorPWM(-(U_TURN_PWM + balance_correction),
        U_TURN_PWM - balance_correction);
    }
    return;
  }

  bool line_detected = lineDetected(robot);
  bool centre_black = robot.surface.reading[2] >= LINE_THRESHOLD;
  bool right_black = robot.surface.reading[4] >= LINE_THRESHOLD;

  if (mode == FOLLOWING_LINE && !returning_from_dead_end
      && deadEndPatternDetected(robot)) {
    dead_end_detected_ms = now;
    mode = DEAD_END_STOP;
    robot.setMotorPWM(0, 0);
    publishEvent(server, "dead_end_detected", now);
    return;
  }

  if (returning_from_dead_end && mode == FOLLOWING_LINE) {
    if (line_reacquisition_pending) {
      if (centreLineDetected(robot)) {
        if (line_reacquire_candidate_ms == 0) {
          line_reacquire_candidate_ms = now;
        }
        if (now - line_reacquire_candidate_ms >= LINE_REACQUIRE_CONFIRM_MS) {
          line_reacquisition_pending = false;
          line_reacquired_ms = now;
          publishEvent(server, "line_reacquired", now);
        }
      } else {
        line_reacquire_candidate_ms = 0;
      }
    }

    if (!line_reacquisition_pending && !first_right_junction_seen
        && right_black && centre_black) {
      first_right_junction_seen = true;
      publishEvent(server, "first_right_junction_detected", now);
    }

    if (first_right_junction_seen && !first_right_junction_passed
        && !right_black) {
      first_right_junction_passed = true;
      publishEvent(server, "first_right_junction_passed", now);
    }

    if (first_right_junction_passed && odometry.pose.y <= FINAL_Y_MM) {
      float final_x_error = fabsf(odometry.pose.x - FINAL_X_MM);
      float final_heading_error = fabsf(wrappedHeadingError(
        odometry.pose.theta, FINAL_HEADING_RAD));
      if (final_x_error > FINAL_X_TOLERANCE_MM
          || final_heading_error > FINAL_HEADING_TOLERANCE_RAD) {
        char note[192];
        snprintf(note, sizeof(note),
          "# pf_gate_rejected x_error_mm=%.2f heading_error_deg=%.2f",
          final_x_error, final_heading_error * RAD_TO_DEG);
        sendControllerNote(server, note);
        stopWithEvent(robot, server, "pf_gate_failed", now);
        return;
      }

      robot.setMotorPWM(0, 0);
      mode = VALIDATION_COMPLETE;
      publishEvent(server, "validation_completed", now);

      float turn_degrees = (turn_end_heading - turn_start_heading) * RAD_TO_DEG;
      float drift_x = turn_end_x - turn_start_x;
      float drift_y = turn_end_y - turn_start_y;
      float final_dx = odometry.pose.x - FINAL_X_MM;
      float final_dy = odometry.pose.y - FINAL_Y_MM;
      char note[224];
      snprintf(note, sizeof(note),
        "# validation_result elapsed_ms=%lu turn_deg=%.2f "
        "heading_error_deg=%.2f centre_drift_mm=%.3f "
        "reacquisition_ms=%lu final_x_mm=%.2f final_y_mm=%.2f "
        "pf_error_mm=%.2f",
        now - validation_start_ms, turn_degrees, turn_degrees - 180.0f,
        sqrtf(drift_x * drift_x + drift_y * drift_y),
        line_reacquired_ms - turn_completed_ms,
        odometry.pose.x, odometry.pose.y,
        sqrtf(final_dx * final_dx + final_dy * final_dy));
      sendControllerNote(server, note);
      return;
    }

    if (first_right_junction_seen && !first_right_junction_passed) {
      robot.setMotorPWM(BASE_PWM, BASE_PWM);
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
      robot.setMotorPWM(BASE_PWM, BASE_PWM);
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
  }
  if (mode == SEARCHING_FOR_LINE
      && now - recovery_start_ms >= RECOVERY_TIMEOUT_MS) {
    stopWithEvent(robot, server, "line_recovery_failed", now);
    return;
  }
  if (mode == SEARCHING_FOR_LINE) {
    if (last_turn < 0.0f) robot.setMotorPWM(U_TURN_PWM, -U_TURN_PWM);
    else robot.setMotorPWM(-U_TURN_PWM, U_TURN_PWM);
    return;
  }

  applyLineFollowingPWM(robot);
}

void Controller_c::applyLineFollowingPWM(Robot_c &robot) {
  static const float sensor_weight[5] = {2.0f, 1.0f, 0.0f, -1.0f, -2.0f};
  float weighted_position = 0.0f;
  float total_strength = 0.0f;
  for (uint8_t index = 0; index < 5; index++) {
    float strength = max(0.0f,
      (float)robot.surface.reading[index] - (float)LINE_THRESHOLD);
    weighted_position += sensor_weight[index] * strength;
    total_strength += strength;
  }

  float turn = 0.0f;
  if (total_strength > 0.0f) {
    turn = weighted_position / total_strength * LINE_POSITION_GAIN;
  }
  turn = constrain(turn, -LINE_FOLLOW_MAX_CORRECTION,
    LINE_FOLLOW_MAX_CORRECTION);
  if (fabsf(turn) > 0.1f) last_turn = turn;
  robot.setMotorPWM(BASE_PWM - turn, BASE_PWM + turn);
}

void Controller_c::stopWithEvent(Robot_c &robot, RobotWifiAP_c &server,
    const char* event_name, unsigned long now) {
  robot.setMotorPWM(0, 0);
  mode = STOPPED;
  publishEvent(server, event_name, now);
}

void Controller_c::publishEvent(RobotWifiAP_c &server,
    const char* event_name, unsigned long now) {
  char note[192];
  snprintf(note, sizeof(note),
    "# %s t_ms=%lu x_mm=%.2f y_mm=%.2f theta_deg=%.2f mode=%u",
    event_name, now, odometry.pose.x, odometry.pose.y,
    odometry.pose.theta * RAD_TO_DEG, (unsigned int)mode);
  sendControllerNote(server, note);
}

void Controller_c::publishTelemetry(Robot_c &robot, RobotWifiAP_c &server,
    unsigned long timestamp_ms) {
  const char* header =
    "timestamp_ms,x_mm,y_mm,theta_rad,left_pwm,right_pwm,left_count,right_count,"
    "DN1,DN2,DN3,DN4,DN5,signal,mode,returning";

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
    "%lu,%.2f,%.2f,%.5f,%d,%d,%ld,%ld,%u,%u,%u,%u,%u,%u,%u,%u\n",
    timestamp_ms, odometry.pose.x, odometry.pose.y, odometry.pose.theta,
    robot.getLeftMotorPWM(), robot.getRightMotorPWM(),
    (long)robot.getLeftEncoderCount(), (long)robot.getRightEncoderCount(),
    robot.surface.reading[0], robot.surface.reading[1],
    robot.surface.reading[2], robot.surface.reading[3],
    robot.surface.reading[4], signal, (unsigned int)mode,
    returning_from_dead_end ? 1U : 0U);

  Serial.printf(
    "%lu,%.2f,%.2f,%.5f,%d,%d,%ld,%ld,%u,%u,%u,%u,%u,%u,%u,%u\n",
    timestamp_ms, odometry.pose.x, odometry.pose.y, odometry.pose.theta,
    robot.getLeftMotorPWM(), robot.getRightMotorPWM(),
    (long)robot.getLeftEncoderCount(), (long)robot.getRightEncoderCount(),
    robot.surface.reading[0], robot.surface.reading[1],
    robot.surface.reading[2], robot.surface.reading[3],
    robot.surface.reading[4], signal, (unsigned int)mode,
    returning_from_dead_end ? 1U : 0U);
}
