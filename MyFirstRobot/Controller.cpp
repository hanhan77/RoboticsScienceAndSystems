#include "Controller.h"

namespace {
void sendControllerNote(RobotWifiAP_c &server, const char* text) {
  server.sendLine(text);
  if (Serial) Serial.println(text);
}
}

const unsigned long Controller_c::UPDATE_INTERVAL_MS;
const unsigned long Controller_c::TELEMETRY_INTERVAL_MS;
const unsigned long Controller_c::RECOVERY_TIMEOUT_MS;
const uint16_t Controller_c::LINE_THRESHOLD;
constexpr float Controller_c::BASE_PWM;
constexpr float Controller_c::LINE_FOLLOW_GAIN;
constexpr float Controller_c::RECOVERY_LEFT_PWM;
constexpr float Controller_c::RECOVERY_RIGHT_PWM;
constexpr float Controller_c::VALIDATION_TURN_RAD;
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
    odometry.reset();
  }
}

void Controller_c::update(Robot_c &robot, RobotWifiAP_c &server) {

  // Get the current count of milliseconds since the StampC3 was powered on.
  unsigned long now = robot.getMillis();

  // Check if our TaskTimer_c for the general controller update indicates
  // that it is the correct time to operate.  Note, we give the TaskTimer_c
  // the current count in milliseconds.
  // We do this because we don't want to query the robot faster than at 10ms
  // intervals.
  if (!update_timer.isReady(now)) {

    // TaskTimer_c says it is not ready, so we simply end this call to
    // the controller here by calling return.
    return;
  }

  // The TaskTimer_c was ready, so we now reset the TaskTimer_c so it
  // begins counting again.  We now run the remaining controller code.
  update_timer.resetTimer(now);

  // Ask the robot for latest information on surface reflectance sensors.
  robot.getSurfaceSensors();

  // Ask the robot for the latest encoder information, and then use this
  // to update the odometry on board the StampC3 (see OdometryModel.h).
  if (robot.getEncoders()) {
    odometry.update(robot.getLeftEncoderCount(), robot.getRightEncoderCount());
  }

  // Pose estimation from the Pololu 3Pi robot itself.
  robot.getPose();

  // Optional physical validation controls. The same commands work over the
  // USB serial stream or the active WiFi telemetry connection: `r` performs
  // one calibrated 180-degree turn, and `x` stops the robot.
  int command = -1;
  if (Serial.available() > 0) {
    command = Serial.read();
  } else if (server.available() > 0) {
    command = server.read();
  }
  if (command == 'x') {
    robot.setMotorPWM(0, 0);
    setSignal(0);
    sendControllerNote(server, "# stop_command_received");
  } else if (command == 'r') {
    if (signal == 0) setSignal(1);
    if (signal == 1) {
      if (beginValidationTurn(robot)) {
        sendControllerNote(server, "# validation_turn_started");
      } else {
        sendControllerNote(server, "# validation_turn_failed");
      }
    }
  }

  // While waiting, a button press starts the complete physical validation:
  // calibrated 180-degree rotation first, then nominal line following so that
  // line reacquisition is captured in the same telemetry file. This avoids
  // relying on an interactive character being forwarded through `nc`.
  if (signal == 0 && robot.isButtonPressed()) {
    setSignal(1);
    if (beginValidationTurn(robot)) {
      sendControllerNote(server, "# validation_turn_started");
    } else {
      sendControllerNote(server, "# validation_turn_failed");
    }
  }

  // The user has started the demonstration, so we run the line following
  // controller code.
  if (signal == 1) {
    runLineFollower(robot, now);

  }

  // Use another TaskTimer_c to limit how often we transmit telemetry data
  // on WiFi and Serial.
  if (telemetry_timer.isReady(now)) {
    telemetry_timer.resetTimer(now);
    publishTelemetry(robot, server, now);

  }
}

bool Controller_c::lineDetected(const Robot_c &robot) const {
  // Note: only using the central sensor to detect a line.
  if (robot.surface.reading[2] >= LINE_THRESHOLD) {
    return true;
  }

  return false;
}

void Controller_c::runLineFollower(Robot_c &robot, unsigned long now) {
  if (mode == TURNING_FOR_VALIDATION) {
    if (!robot.getMotionStatus()) {
      robot.setMotorPWM(0, 0);
      mode = STOPPED;
      return;
    }

    if (!robot.isMotionHelperRunning()) {
      robot.setMotorPWM(0, 0);
      mode = FOLLOWING_LINE;
    }
    return;
  }

  bool line_detected = lineDetected(robot);

  if (!line_detected && mode == FOLLOWING_LINE) {
    mode = SEARCHING_FOR_LINE;
    recovery_start_ms = now;
  }

  if (mode == SEARCHING_FOR_LINE) {
    if (line_detected) {
      mode = FOLLOWING_LINE;
    } else if (now - recovery_start_ms >= RECOVERY_TIMEOUT_MS) {
      mode = STOPPED;
    }
  }

  if (mode == STOPPED) {
    robot.setMotorPWM(0, 0);
    return;
  }

  if (mode == SEARCHING_FOR_LINE) {
    robot.setMotorPWM(RECOVERY_LEFT_PWM, RECOVERY_RIGHT_PWM);
    return;
  }

  float error = (float)robot.surface.reading[1] - (float)robot.surface.reading[3];
  float turn = error * LINE_FOLLOW_GAIN;
  robot.setMotorPWM(BASE_PWM - turn, BASE_PWM + turn);
}

bool Controller_c::beginValidationTurn(Robot_c &robot) {
  if (mode == TURNING_FOR_VALIDATION) return false;

  robot.setMotorPWM(0, 0);
  if (!robot.setMotionHelperGeometry(
        ODOMETRY_WHEEL_RADIUS_MM,
        ODOMETRY_WHEEL_RADIUS_MM,
        ODOMETRY_WHEEL_SEPARATION_MM)) {
    mode = STOPPED;
    return false;
  }

  if (!robot.startRotateAngle(VALIDATION_TURN_RAD)) {
    mode = STOPPED;
    return false;
  }

  mode = TURNING_FOR_VALIDATION;
  return true;
}

void Controller_c::publishTelemetry(Robot_c &robot, RobotWifiAP_c &server, unsigned long timestamp_ms) {
  const char* header =
    "timestamp_ms,x_mm,y_mm,theta_rad,left_pwm,right_pwm,left_count,right_count,"
    "DN1,DN2,DN3,DN4,DN5,signal";

  if (server.clientConnected()) {
    if (!wifi_header_sent) {
      server.sendLine(header);
      wifi_header_sent = true;
    }
  } else {
    wifi_header_sent = false;
  }

  if (Serial && !serial_header_sent) {
    Serial.println(header);
    serial_header_sent = true;
  }

  server.printf(
    "%lu,%.2f,%.2f,%.5f,%d,%d,%ld,%ld,%u,%u,%u,%u,%u,%u\n",
    timestamp_ms,
    odometry.pose.x,
    odometry.pose.y,
    odometry.pose.theta,
    robot.getLeftMotorPWM(),
    robot.getRightMotorPWM(),
    (long)robot.getLeftEncoderCount(),
    (long)robot.getRightEncoderCount(),
    robot.surface.reading[0],
    robot.surface.reading[1],
    robot.surface.reading[2],
    robot.surface.reading[3],
    robot.surface.reading[4],
    signal
  );
  if ( Serial ) { // If serial is connected
    Serial.printf(
      "%lu,%.2f,%.2f,%.5f,%d,%d,%ld,%ld,%u,%u,%u,%u,%u,%u\n",
      timestamp_ms,
      odometry.pose.x,
      odometry.pose.y,
      odometry.pose.theta,
      robot.getLeftMotorPWM(),
      robot.getRightMotorPWM(),
      (long)robot.getLeftEncoderCount(),
      (long)robot.getRightEncoderCount(),
      robot.surface.reading[0],
      robot.surface.reading[1],
      robot.surface.reading[2],
      robot.surface.reading[3],
      robot.surface.reading[4],
      signal
    );
  }
}
