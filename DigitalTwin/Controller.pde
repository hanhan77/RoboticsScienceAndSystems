/**
 * @brief Matched Step 2 controller for the Digital Twin experiment.
 * @details The validation path and controller constants mirror the group's
 * physical protocol so that odometry results can be compared directly.
 */
class Controller_c {
  final int UPDATE_INTERVAL_MS = 10;
  final int TELEMETRY_INTERVAL_MS = 50;
  final int RECOVERY_TIMEOUT_MS = 5000;
  final int MAX_RECOVERY_ATTEMPTS = 3;
  final float LINE_THRESHOLD = 1400;
  final float BASE_PWM = 30;
  final float LINE_POSITION_GAIN = 6.0;
  final float LINE_FOLLOW_MAX_CORRECTION = 12.0;
  final float RECOVERY_TURN_PWM = 35.0;
  final float U_TURN_PWM = 35.0;
  final float U_TURN_BALANCE_KP = 0.06;
  final float U_TURN_MAX_CORRECTION = 12.0;
  final float U_TURN_RAD = PI;
  final int WHITE_FORWARD_MS = 500;
  final int LINE_REACQUIRE_CONFIRM_MS = 150;
  final int DEAD_END_PAUSE_MS = 1000;
  final float FINAL_X_MM = 125.0;
  final float FINAL_Y_MM = -47.0;
  final float FINAL_X_TOLERANCE_MM = 20.0;
  final float FINAL_HEADING_RAD = 3.0 * PI / 2.0;
  final float FINAL_HEADING_TOLERANCE_RAD = radians(25.0);

  final int WAITING = 0;
  final int FOLLOWING = 1;
  final int SEARCHING = 2;
  final int STOPPED = 3;
  final int DEAD_END_STOP = 4;
  final int TURNING_180 = 5;
  final int VALIDATION_COMPLETE = 6;

  int signal = 0;
  int mode = WAITING;
  long lastUpdateMs = 0;
  long lastTelemetryMs = 0;
  long recoveryStartMs = 0;
  long whiteStartMs = -1;

  boolean validationEnabled = false;
  boolean returningFromDeadEnd = false;
  boolean firstRightJunctionSeen = false;
  boolean firstRightJunctionPassed = false;
  boolean lineReacquisitionPending = false;
  float lastTurn = -1.0;

  long validationStartedMs = -1;
  long deadEndDetectedMs = -1;
  long turnStartedMs = -1;
  long turnCompletedMs = -1;
  long lineReacquiredMs = -1;
  long lineReacquireCandidateMs = -1;
  long validationCompletedMs = -1;
  float turnStartHeading = 0;
  float turnEndHeading = 0;
  float turnStartX = 0;
  float turnStartY = 0;
  float turnEndX = 0;
  float turnEndY = 0;
  float turnStartLeftEncoder = 0;
  float turnStartRightEncoder = 0;
  int recoveryAttempts = 0;

  /** @brief Returns the controller to its inactive waiting state. */
  void reset() {
    signal = 0;
    mode = WAITING;
    lastUpdateMs = lastTelemetryMs = recoveryStartMs = 0;
    whiteStartMs = -1;
    validationEnabled = false;
    returningFromDeadEnd = false;
    firstRightJunctionSeen = false;
    firstRightJunctionPassed = false;
    lineReacquisitionPending = false;
    lastTurn = -1.0;
    validationStartedMs = deadEndDetectedMs = turnStartedMs = -1;
    turnCompletedMs = lineReacquiredMs = validationCompletedMs = -1;
    lineReacquireCandidateMs = -1;
    turnStartHeading = turnEndHeading = 0;
    turnStartX = turnStartY = turnEndX = turnEndY = 0;
    turnStartLeftEncoder = turnStartRightEncoder = 0;
    recoveryAttempts = 0;
  }

  int getSignal() {
    return signal;
  }

  /** @brief Starts or stops ordinary line following outside the validation. */
  void setSignal(int requested) {
    if (requested == 0) {
      reset();
      return;
    }
    if (signal == 0) {
      signal = 1;
      mode = FOLLOWING;
      recoveryStartMs = 0;
      validationEnabled = false;
    }
  }

  /** @brief Arms the matched P0-to-dead-end-to-PF group experiment. */
  void startDeadEndValidation(RobotSimulation_c robot) {
    reset();
    signal = 1;
    mode = FOLLOWING;
    validationEnabled = true;
    validationStartedMs = robot.getMillis();
    lastUpdateMs = robot.getMillis();
    lastTelemetryMs = robot.getMillis();
    println("# sim_validation_started t_ms=" + validationStartedMs
      + " x_mm=" + nf(robot.odometry.pose.x, 0, 1)
      + " y_mm=" + nf(robot.odometry.pose.y, 0, 1)
      + " theta_deg=" + nf(degrees(robot.odometry.pose.theta), 0, 1)
      + " base_pwm=" + nf(BASE_PWM, 0, 0)
      + " stop_ms=" + DEAD_END_PAUSE_MS
      + " turn_pwm=" + nf(U_TURN_PWM, 0, 0));
  }

  /** @brief Runs one periodic controller update. */
  void update(RobotSimulation_c robot) {
    long now = robot.getMillis();
    if (now - lastUpdateMs < UPDATE_INTERVAL_MS) return;
    lastUpdateMs = now;
    robot.getSurfaceSensors();
    robot.getEncoders();
    robot.getPose();

    if (signal == 1 && validationEnabled) runDeadEndValidation(robot, now);
    else if (signal == 1) runLineFollower(robot, now);
    else robot.setMotorPWM(0, 0);

    if (now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
      lastTelemetryMs = now;
      publishTelemetry(robot);
    }
  }

  boolean lineDetected(RobotSimulation_c robot) {
    return anyLineDetected(robot);
  }

  boolean centreLineDetected(RobotSimulation_c robot) {
    return robot.surface.reading[2] >= LINE_THRESHOLD;
  }

  boolean anyLineDetected(RobotSimulation_c robot) {
    for (int i = 0; i < robot.surface.reading.length; i++) {
      if (robot.surface.reading[i] >= LINE_THRESHOLD) return true;
    }
    return false;
  }

  /**
   * @return True for the group's dead-end signature:
   * DN1/DN5 black and DN2/DN3/DN4 white.
   */
  boolean deadEndPatternDetected(RobotSimulation_c robot) {
    return robot.surface.reading[0] >= LINE_THRESHOLD
      && robot.surface.reading[1] < LINE_THRESHOLD
      && robot.surface.reading[2] < LINE_THRESHOLD
      && robot.surface.reading[3] < LINE_THRESHOLD
      && robot.surface.reading[4] >= LINE_THRESHOLD;
  }

  /** @brief Runs the matched automatic dead-end validation. */
  void runDeadEndValidation(RobotSimulation_c robot, long now) {
    if (mode == STOPPED || mode == VALIDATION_COMPLETE) {
      robot.setMotorPWM(0, 0);
      return;
    }

    if (mode == DEAD_END_STOP) {
      robot.setMotorPWM(0, 0);
      if (now - deadEndDetectedMs >= DEAD_END_PAUSE_MS) {
        turnStartHeading = robot.odometry.pose.theta;
        turnStartX = robot.odometry.pose.x;
        turnStartY = robot.odometry.pose.y;
        turnStartLeftEncoder = robot.odometry.encoders.left;
        turnStartRightEncoder = robot.odometry.encoders.right;
        turnStartedMs = now;
        mode = TURNING_180;
        println("# sim_turn_started t_ms=" + now
          + " theta_deg=" + nf(degrees(turnStartHeading), 0, 2));
      }
      return;
    }

    if (mode == TURNING_180) {
      float turned = robot.odometry.pose.theta - turnStartHeading;
      if (turned >= U_TURN_RAD) {
        turnEndHeading = robot.odometry.pose.theta;
        turnEndX = robot.odometry.pose.x;
        turnEndY = robot.odometry.pose.y;
        turnCompletedMs = now;
        returningFromDeadEnd = true;
        lineReacquisitionPending = true;
        lineReacquireCandidateMs = -1;
        mode = FOLLOWING;
        whiteStartMs = -1;
        robot.setMotorPWM(0, 0);
        println("# sim_turn_completed t_ms=" + now
          + " turn_deg=" + nf(measuredTurnDegrees(robot), 0, 2)
          + " error_deg=" + nf(turnErrorDegrees(robot), 0, 2)
          + " centre_drift_mm=" + nf(turnCentreDriftMm(robot), 0, 3));
      } else {
        float leftProgress = abs(robot.odometry.encoders.left
          - turnStartLeftEncoder);
        float rightProgress = abs(robot.odometry.encoders.right
          - turnStartRightEncoder);
        float balanceCorrection = constrain(
          (rightProgress - leftProgress) * U_TURN_BALANCE_KP,
          -U_TURN_MAX_CORRECTION, U_TURN_MAX_CORRECTION);
        robot.setMotorPWM(-(U_TURN_PWM + balanceCorrection),
          U_TURN_PWM - balanceCorrection);
      }
      return;
    }

    boolean anyDetected = anyLineDetected(robot);
    float[] readings = robot.surface.reading;
    boolean centreBlack = readings[2] >= LINE_THRESHOLD;
    boolean rightBlack = readings[4] >= LINE_THRESHOLD;

    if (mode == FOLLOWING && !returningFromDeadEnd
      && deadEndPatternDetected(robot)) {
      deadEndDetectedMs = now;
      mode = DEAD_END_STOP;
      robot.setMotorPWM(0, 0);
      println("# sim_dead_end_detected t_ms=" + now
        + " elapsed_ms=" + (now - validationStartedMs)
        + " x_mm=" + nf(robot.odometry.pose.x, 0, 2)
        + " y_mm=" + nf(robot.odometry.pose.y, 0, 2));
      return;
    }

    if (returningFromDeadEnd && mode == FOLLOWING) {
      if (lineReacquisitionPending) {
        if (centreLineDetected(robot)) {
          if (lineReacquireCandidateMs < 0) lineReacquireCandidateMs = now;
          if (now - lineReacquireCandidateMs >= LINE_REACQUIRE_CONFIRM_MS) {
            lineReacquisitionPending = false;
            lineReacquiredMs = now;
            println("# sim_line_reacquired t_ms=" + now
              + " reacquisition_ms=" + reacquisitionTimeMs());
          }
        } else {
          lineReacquireCandidateMs = -1;
        }
      }

      if (!lineReacquisitionPending && !firstRightJunctionSeen
        && rightBlack && centreBlack) {
        firstRightJunctionSeen = true;
        println("# sim_first_right_junction_detected t_ms=" + now);
      }

      if (firstRightJunctionSeen && !firstRightJunctionPassed && !rightBlack) {
        firstRightJunctionPassed = true;
        println("# sim_first_right_junction_passed t_ms=" + now);
      }

      if (firstRightJunctionPassed && robot.odometry.pose.y <= FINAL_Y_MM) {
        float finalXError = abs(robot.odometry.pose.x - FINAL_X_MM);
        float finalHeadingError = abs(wrappedHeadingError(
          robot.odometry.pose.theta, FINAL_HEADING_RAD));
        if (finalXError > FINAL_X_TOLERANCE_MM
          || finalHeadingError > FINAL_HEADING_TOLERANCE_RAD) {
          mode = STOPPED;
          robot.setMotorPWM(0, 0);
          println("# sim_pf_gate_failed t_ms=" + now
            + " x_error_mm=" + nf(finalXError, 0, 2)
            + " heading_error_deg=" + nf(degrees(finalHeadingError), 0, 2));
          return;
        }

        validationCompletedMs = now;
        mode = VALIDATION_COMPLETE;
        robot.setMotorPWM(0, 0);
        println("# sim_validation_completed t_ms=" + now
          + " elapsed_ms=" + validationElapsedMs()
          + " x_mm=" + nf(robot.odometry.pose.x, 0, 2)
          + " y_mm=" + nf(robot.odometry.pose.y, 0, 2)
          + " pf_error_mm=" + nf(finalPositionErrorMm(robot), 0, 2));
        println("# sim_validation_result turn_deg="
          + nf(measuredTurnDegrees(robot), 0, 2)
          + " heading_error_deg=" + nf(turnErrorDegrees(robot), 0, 2)
          + " centre_drift_mm=" + nf(turnCentreDriftMm(robot), 0, 3)
          + " reacquisition_ms=" + reacquisitionTimeMs()
          + " final_x_mm=" + nf(robot.odometry.pose.x, 0, 2)
          + " final_y_mm=" + nf(robot.odometry.pose.y, 0, 2)
          + " pf_error_mm=" + nf(finalPositionErrorMm(robot), 0, 2));
        return;
      }

      // Keep the robot straight while crossing the right junction, matching
      // the group controller rather than selecting the branch.
      if (firstRightJunctionSeen && !firstRightJunctionPassed) {
        robot.setMotorPWM(BASE_PWM, BASE_PWM);
        return;
      }
    }

    runMatchedLineFollower(robot, now, anyDetected);
  }

  /** @brief Group line following, including the 500 ms white-line grace. */
  void runMatchedLineFollower(RobotSimulation_c robot, long now,
    boolean anyDetected) {
    if (anyDetected) whiteStartMs = -1;

    if (!anyDetected && mode == FOLLOWING) {
      if (whiteStartMs < 0) whiteStartMs = now;
      if (now - whiteStartMs < WHITE_FORWARD_MS) {
        robot.setMotorPWM(BASE_PWM, BASE_PWM);
        return;
      }
      whiteStartMs = -1;
      mode = SEARCHING;
      recoveryStartMs = now;
      recoveryAttempts++;
      println("# sim_line_search_started t_ms=" + now
        + " attempt=" + recoveryAttempts);
      if (recoveryAttempts > MAX_RECOVERY_ATTEMPTS) {
        mode = STOPPED;
        robot.setMotorPWM(0, 0);
        println("# sim_line_recovery_limit t_ms=" + now);
        return;
      }
    }

    if (mode == SEARCHING && anyDetected) mode = FOLLOWING;
    if (mode == SEARCHING && now - recoveryStartMs >= RECOVERY_TIMEOUT_MS) {
      mode = STOPPED;
      robot.setMotorPWM(0, 0);
      println("# sim_line_recovery_failed t_ms=" + now);
      return;
    }

    if (mode == SEARCHING) {
      if (lastTurn < 0) robot.setMotorPWM(RECOVERY_TURN_PWM, -RECOVERY_TURN_PWM);
      else robot.setMotorPWM(-RECOVERY_TURN_PWM, RECOVERY_TURN_PWM);
      return;
    }

    applyLineFollowingPWM(robot);
  }

  /** @brief Ordinary line follower retained for live-comparison mode. */
  void runLineFollower(RobotSimulation_c robot, long now) {
    boolean detected = lineDetected(robot);
    if (!detected && mode == FOLLOWING) {
      mode = SEARCHING;
      recoveryStartMs = now;
    }
    if (mode == SEARCHING && detected) mode = FOLLOWING;
    if (mode == SEARCHING && now - recoveryStartMs >= RECOVERY_TIMEOUT_MS)
      mode = STOPPED;
    if (mode == STOPPED) {
      robot.setMotorPWM(0, 0);
      return;
    }
    if (mode == SEARCHING) {
      robot.setMotorPWM(-RECOVERY_TURN_PWM, RECOVERY_TURN_PWM);
      return;
    }
    applyLineFollowingPWM(robot);
  }

  void applyLineFollowingPWM(RobotSimulation_c robot) {
    float[] sensorWeight = {2.0, 1.0, 0.0, -1.0, -2.0};
    float weightedPosition = 0;
    float totalStrength = 0;
    for (int i = 0; i < robot.surface.reading.length; i++) {
      float strength = max(0, robot.surface.reading[i] - LINE_THRESHOLD);
      weightedPosition += sensorWeight[i] * strength;
      totalStrength += strength;
    }

    float turn = 0;
    if (totalStrength > 0) {
      turn = weightedPosition / totalStrength * LINE_POSITION_GAIN;
    }
    turn = constrain(turn, -LINE_FOLLOW_MAX_CORRECTION,
      LINE_FOLLOW_MAX_CORRECTION);
    if (abs(turn) > 0.1) lastTurn = turn;
    robot.setMotorPWM(BASE_PWM - turn, BASE_PWM + turn);
  }

  String phaseLabel() {
    if (!validationEnabled) return "nominal line following";
    if (mode == FOLLOWING && !returningFromDeadEnd)
      return "following P0 to dead end";
    if (mode == DEAD_END_STOP) return "dead end detected / 1 s stop";
    if (mode == TURNING_180) return "constant-PWM 180 degree turn";
    if (mode == SEARCHING) return "searching for line";
    if (mode == FOLLOWING && returningFromDeadEnd)
      return "line reacquired / returning to PF";
    if (mode == VALIDATION_COMPLETE) return "PF reached / validation complete";
    if (mode == STOPPED) return "stopped after recovery failure";
    return "waiting";
  }

  float measuredTurnDegrees(RobotSimulation_c robot) {
    if (turnStartedMs < 0) return 0;
    float endHeading = turnCompletedMs >= 0
      ? turnEndHeading : robot.odometry.pose.theta;
    return degrees(endHeading - turnStartHeading);
  }

  float turnErrorDegrees(RobotSimulation_c robot) {
    return measuredTurnDegrees(robot) - 180.0;
  }

  float turnCentreDriftMm(RobotSimulation_c robot) {
    if (turnStartedMs < 0) return 0;
    float endX = turnCompletedMs >= 0 ? turnEndX : robot.odometry.pose.x;
    float endY = turnCompletedMs >= 0 ? turnEndY : robot.odometry.pose.y;
    return dist(turnStartX, turnStartY, endX, endY);
  }

  long reacquisitionTimeMs() {
    if (turnCompletedMs < 0 || lineReacquiredMs < 0) return -1;
    return lineReacquiredMs - turnCompletedMs;
  }

  long validationElapsedMs() {
    if (validationStartedMs < 0 || validationCompletedMs < 0) return -1;
    return validationCompletedMs - validationStartedMs;
  }

  float finalPositionErrorMm(RobotSimulation_c robot) {
    return dist(FINAL_X_MM, FINAL_Y_MM,
      robot.odometry.pose.x, robot.odometry.pose.y);
  }

  float wrappedHeadingError(float heading, float target) {
    return atan2(sin(heading - target), cos(heading - target));
  }

  /** @brief Simulator telemetry is rendered by Simulator/Graphing. */
  void publishTelemetry(RobotSimulation_c robot) {
  }
}
