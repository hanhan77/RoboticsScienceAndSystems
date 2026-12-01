/**
 * @brief Processing simulation of the integrated physical route controller.
 * @details Controller decisions mirror MyFirstRobot/Controller.h and
 * Controller.cpp. Wheel response, surface sensing, and odometry remain ideal
 * Digital Twin models; printed results are simulated, not measured evidence.
 */
class Controller_c {
  final int UPDATE_INTERVAL_MS = 10;
  final int TELEMETRY_INTERVAL_MS = 50;
  final int LINE_THRESHOLD = 1400;
  final float BASE_PWM = 24.0;
  final float LINE_POSITION_GAIN = 0.01;
  final float TURN_PWM = 25.0;
  final float WHEEL_SEPARATION_MM = 85.98;
  final float WHEEL_RADIUS_MM = 16.0;
  final float ENCODER_COUNTS_PER_REVOLUTION = 358.3;

  // Keep the physical firmware's wheel-travel-derived cutoff expressions.
  final float LEFT_TURN_CUTOFF_RAD =
    82.5 * 90.0 / WHEEL_SEPARATION_MM * 0.01745329252;
  final float U_TURN_CUTOFF_RAD =
    175.0 * 180.0 / 192.0 * 90.0
      / WHEEL_SEPARATION_MM * 0.01745329252;

  final float JUNCTION_CENTRE_ADVANCE_MM = 52.0;
  final float DEAD_END_ARM_DISTANCE_MM = 25.0;
  final float RETURN_JUNCTION_ARM_DISTANCE_MM = 25.0;
  final float RETURN_CROSS_DISTANCE_MM = 55.0;
  final int PATTERN_CONFIRM_MS = 80;
  final int DEAD_END_PAUSE_MS = 1000;
  final int WHITE_FORWARD_MS = 1000;
  final int LINE_REACQUIRE_CONFIRM_MS = 150;
  final int RECOVERY_TIMEOUT_MS = 5000;
  final int MAX_RECOVERY_ATTEMPTS = 3;
  final int TURN_TIMEOUT_MS = 6000;
  final int VALIDATION_TIMEOUT_MS = 30000;

  final int WAITING = 0;
  final int FOLLOWING_LINE = 1;
  final int SEARCHING_FOR_LINE = 2;
  final int STOPPED = 3;
  final int CENTRING_STEP3_JUNCTION = 4;
  final int TURNING_LEFT_90 = 5;
  final int DEAD_END_STOP = 6;
  final int TURNING_180 = 7;
  final int CENTRING_RETURN_JUNCTION = 8;
  final int TURNING_RIGHT_90 = 9;
  final int RETURNING_TO_START = 10;
  final int VALIDATION_COMPLETE = 11;

  final int STEP3_TO_JUNCTION = 0;
  final int STEP2_TO_DEAD_END = 1;
  final int RETURN_FROM_STEP2 = 2;
  final int RETURN_TO_START = 3;
  final int ROUTE_COMPLETE = 4;

  int signal = 0;
  int mode = WAITING;
  int routePhase = STEP3_TO_JUNCTION;
  long lastUpdateMs = 0;
  long lastTelemetryMs = 0;
  long recoveryStartMs = 0;
  long whiteStartMs = 0;
  long validationStartMs = -1;
  long patternCandidateMs = 0;
  long deadEndDetectedMs = 0;
  long turnStartMs = 0;
  long uTurnCompletedMs = -1;
  long uTurnReacquiredMs = -1;
  long lineReacquiredMs = -1;
  long lineReacquireCandidateMs = 0;

  boolean validationEnabled = false;
  boolean whiteTimerActive = false;
  boolean returningFromDeadEnd = false;
  boolean lineReacquisitionPending = false;
  boolean wheelBalanceActive = false;
  float lastTurn = -1.0;
  float routeStartX = 0;
  float routeStartY = 0;
  float phaseStartX = 0;
  float phaseStartY = 0;
  float actionStartX = 0;
  float actionStartY = 0;
  float turnStartHeading = 0;
  float turnStartX = 0;
  float turnStartY = 0;
  float turnEndHeading = 0;
  float turnEndX = 0;
  float turnEndY = 0;
  float uTurnStartX = 0;
  float uTurnStartY = 0;
  float uTurnEndX = 0;
  float uTurnEndY = 0;
  float turn90Degrees = 0;
  float uTurnStopDegrees = 0;
  int recoveryAttempts = 0;

  // State for the firmware-mirrored WheelBalance PI controller.
  int wheelBalanceNominalPwm = 0;
  int wheelBalanceLeftDirection = 1;
  int wheelBalanceRightDirection = 1;
  int wheelBalanceLeftPwm = 0;
  int wheelBalanceRightPwm = 0;
  float previousLeftCount = 0;
  float previousRightCount = 0;
  float leftTravelMm = 0;
  float rightTravelMm = 0;
  float lastGapMm = 0;
  float filteredGapMmPerSecond = 0;
  long lastWheelBalanceMs = 0;

  /** @brief Returns the controller to its inactive waiting state. */
  void reset() {
    signal = 0;
    mode = WAITING;
    routePhase = STEP3_TO_JUNCTION;
    lastUpdateMs = lastTelemetryMs = recoveryStartMs = 0;
    whiteStartMs = 0;
    validationStartMs = -1;
    patternCandidateMs = deadEndDetectedMs = turnStartMs = 0;
    uTurnCompletedMs = uTurnReacquiredMs = lineReacquiredMs = -1;
    lineReacquireCandidateMs = 0;
    validationEnabled = false;
    whiteTimerActive = false;
    returningFromDeadEnd = false;
    lineReacquisitionPending = false;
    lastTurn = -1.0;
    routeStartX = routeStartY = phaseStartX = phaseStartY = 0;
    actionStartX = actionStartY = 0;
    turnStartHeading = turnStartX = turnStartY = 0;
    turnEndHeading = turnEndX = turnEndY = 0;
    uTurnStartX = uTurnStartY = uTurnEndX = uTurnEndY = 0;
    turn90Degrees = uTurnStopDegrees = 0;
    recoveryAttempts = 0;
    resetWheelBalance();
  }

  int getSignal() {
    return signal;
  }

  /** @brief Starts/stops the non-validation line-follow comparison mode. */
  void setSignal(int requested) {
    if (requested == 0) {
      reset();
      return;
    }
    if (signal == 0) {
      signal = 1;
      mode = FOLLOWING_LINE;
      validationEnabled = false;
      recoveryStartMs = 0;
      whiteTimerActive = false;
      lastTurn = -1.0;
      resetWheelBalance();
    }
  }

  /** @brief Arms the firmware-matched Step 3 -> Step 2 -> return route. */
  void startAutomaticValidation(RobotSimulation_c robot) {
    reset();
    robot.getSurfaceSensors();
    signal = 1;
    mode = FOLLOWING_LINE;
    routePhase = STEP3_TO_JUNCTION;
    validationEnabled = true;
    validationStartMs = robot.getMillis();
    lastUpdateMs = robot.getMillis();
    lastTelemetryMs = robot.getMillis();
    println("# validation_start_sensors source=simulation"
      + " values=" + nf(robot.surface.reading[0], 0, 0) + ","
      + nf(robot.surface.reading[1], 0, 0) + ","
      + nf(robot.surface.reading[2], 0, 0) + ","
      + nf(robot.surface.reading[3], 0, 0) + ","
      + nf(robot.surface.reading[4], 0, 0));
    routeStartX = phaseStartX = robot.odometry.pose.x;
    routeStartY = phaseStartY = robot.odometry.pose.y;
    println("# validation_started source=simulation t_ms=" + validationStartMs
      + " x_mm=0.00 y_mm=0.00 theta_deg=0.00");
    println("# validation_parameters source=simulation"
      + " base_pwm=" + nf(BASE_PWM, 0, 0)
      + " turn_pwm=" + nf(TURN_PWM, 0, 0)
      + " threshold=" + LINE_THRESHOLD
      + " line_position_gain=" + nf(LINE_POSITION_GAIN, 0, 2)
      + " wheel_balance_kp=0.18 wheel_balance_ki=0.25"
      + " wheel_balance_update_ms=50 filter_alpha=0.45"
      + " integral_limit_pwm=3 output_pwm_min=22 output_pwm_max=30"
      + " route=step3_left_step2_uturn_return_right"
      + " left_cutoff_deg=" + nf(degrees(LEFT_TURN_CUTOFF_RAD), 0, 2)
      + " uturn_cutoff_deg=" + nf(degrees(U_TURN_CUTOFF_RAD), 0, 2));
  }

  /** @brief Runs one periodic controller update. */
  void update(RobotSimulation_c robot) {
    long now = robot.getMillis();
    if (now - lastUpdateMs < UPDATE_INTERVAL_MS) return;
    lastUpdateMs = now;
    robot.getSurfaceSensors();
    robot.getEncoders();
    robot.getPose();

    if (signal == 1 && validationEnabled) runValidation(robot, now);
    else if (signal == 1) runLineFollower(robot, now);
    else robot.setMotorPWM(0, 0);

    if (now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
      lastTelemetryMs = now;
      publishTelemetry(robot);
    }
  }

  boolean lineDetected(RobotSimulation_c robot) {
    for (int i = 0; i < robot.surface.reading.length; i++) {
      if (robot.surface.reading[i] >= LINE_THRESHOLD) return true;
    }
    return false;
  }

  boolean centreLineDetected(RobotSimulation_c robot) {
    return robot.surface.reading[2] >= LINE_THRESHOLD;
  }

  boolean step3JunctionPatternDetected(RobotSimulation_c robot) {
    return robot.surface.reading[0] >= LINE_THRESHOLD
      && robot.surface.reading[2] >= LINE_THRESHOLD;
  }

  boolean pairedMarkerPatternDetected(RobotSimulation_c robot) {
    return robot.surface.reading[0] >= LINE_THRESHOLD
      && robot.surface.reading[1] < LINE_THRESHOLD
      && robot.surface.reading[2] < LINE_THRESHOLD
      && robot.surface.reading[3] < LINE_THRESHOLD
      && robot.surface.reading[4] >= LINE_THRESHOLD;
  }

  // Returning south from Step 2, the Step 3 branch is on the robot's right.
  boolean returnJunctionPatternDetected(RobotSimulation_c robot) {
    return robot.surface.reading[2] >= LINE_THRESHOLD
      && robot.surface.reading[4] >= LINE_THRESHOLD;
  }

  float distanceFrom(RobotSimulation_c robot, float x, float y) {
    return dist(robot.odometry.pose.x, robot.odometry.pose.y, x, y);
  }

  float routeX(RobotSimulation_c robot) {
    return robot.odometry.pose.x - routeStartX;
  }

  float routeY(RobotSimulation_c robot) {
    return robot.odometry.pose.y - routeStartY;
  }

  boolean patternConfirmed(boolean detected, long now) {
    if (!detected) {
      patternCandidateMs = 0;
      return false;
    }
    if (patternCandidateMs == 0) patternCandidateMs = now;
    return now - patternCandidateMs >= PATTERN_CONFIRM_MS;
  }

  void runValidation(RobotSimulation_c robot, long now) {
    if (mode == STOPPED || mode == VALIDATION_COMPLETE) {
      stopMotors(robot);
      return;
    }
    if (now - validationStartMs >= VALIDATION_TIMEOUT_MS) {
      stopWithEvent(robot, "validation_timeout", now);
      return;
    }

    if (mode == CENTRING_STEP3_JUNCTION) {
      if (distanceFrom(robot, actionStartX, actionStartY)
          >= JUNCTION_CENTRE_ADVANCE_MM) {
        beginTurn(robot, now, TURNING_LEFT_90, "left_turn_started");
      } else {
        driveStraight(robot, now);
      }
      return;
    }

    if (mode == DEAD_END_STOP) {
      stopMotors(robot);
      if (now - deadEndDetectedMs >= DEAD_END_PAUSE_MS) {
        beginTurn(robot, now, TURNING_180, "turn_started");
      }
      return;
    }

    if (mode == CENTRING_RETURN_JUNCTION) {
      if (distanceFrom(robot, actionStartX, actionStartY)
          >= JUNCTION_CENTRE_ADVANCE_MM) {
        beginTurn(robot, now, TURNING_RIGHT_90, "return_right_turn_started");
      } else {
        driveStraight(robot, now);
      }
      return;
    }

    if (mode == TURNING_LEFT_90 || mode == TURNING_RIGHT_90
        || mode == TURNING_180) {
      runActiveTurn(robot, now);
      return;
    }

    if (mode == RETURNING_TO_START) {
      driveStraight(robot, now);
      if (lineReacquisitionPending
          || distanceFrom(robot, phaseStartX, phaseStartY)
            < RETURN_CROSS_DISTANCE_MM) return;

      stopMotors(robot);
      returningFromDeadEnd = false;
      routePhase = ROUTE_COMPLETE;
      mode = VALIDATION_COMPLETE;
      println("# validation_completed source=simulation t_ms=" + now);
      println("# validation_result source=simulation"
        + " elapsed_ms=" + (now - validationStartMs)
        + " left_turn_stop_deg=" + nf(turn90Degrees, 0, 2)
        + " uturn_stop_deg=" + nf(uTurnStopDegrees, 0, 2)
        + " uturn_cutoff_target_deg=" + nf(degrees(U_TURN_CUTOFF_RAD), 0, 2)
        + " uturn_centre_drift_mm=" + nf(uTurnCentreDriftMm(robot), 0, 3)
        + " reacquisition_ms=" + uTurnReacquisitionTimeMs()
        + " final_x_mm=" + nf(routeX(robot), 0, 2)
        + " final_y_mm=" + nf(routeY(robot), 0, 2)
        + " return_distance_mm="
          + nf(distanceFrom(robot, phaseStartX, phaseStartY), 2, 2));
      return;
    }

    boolean lineIsDetected = lineDetected(robot);
    if (mode == FOLLOWING_LINE && lineReacquisitionPending) {
      if (centreLineDetected(robot)) {
        if (lineReacquireCandidateMs == 0) lineReacquireCandidateMs = now;
        if (now - lineReacquireCandidateMs >= LINE_REACQUIRE_CONFIRM_MS) {
          lineReacquisitionPending = false;
          lineReacquiredMs = now;
          println("# line_reacquired source=simulation t_ms=" + now
            + " route_phase=" + routePhase
            + " x_mm=" + nf(robot.odometry.pose.x, 0, 2)
            + " y_mm=" + nf(robot.odometry.pose.y, 0, 2)
            + " theta_deg=" + nf(degrees(robot.odometry.pose.theta), 0, 2));
          if (routePhase == RETURN_TO_START) {
            phaseStartX = robot.odometry.pose.x;
            phaseStartY = robot.odometry.pose.y;
            mode = RETURNING_TO_START;
          } else if (routePhase == RETURN_FROM_STEP2) {
            uTurnReacquiredMs = now;
          }
        }
      } else {
        lineReacquireCandidateMs = 0;
      }
    }

    if (mode == FOLLOWING_LINE && routePhase == STEP3_TO_JUNCTION) {
      if (patternConfirmed(step3JunctionPatternDetected(robot), now)) {
        actionStartX = robot.odometry.pose.x;
        actionStartY = robot.odometry.pose.y;
        patternCandidateMs = 0;
        mode = CENTRING_STEP3_JUNCTION;
        println("# step3_junction_detected source=simulation t_ms=" + now
          + " x_mm=" + nf(robot.odometry.pose.x, 0, 2)
          + " y_mm=" + nf(robot.odometry.pose.y, 0, 2)
          + " theta_deg=" + nf(degrees(robot.odometry.pose.theta), 0, 2));
        return;
      }
    } else if (mode == FOLLOWING_LINE && routePhase == STEP2_TO_DEAD_END) {
      boolean armed = !lineReacquisitionPending
        && distanceFrom(robot, phaseStartX, phaseStartY)
          >= DEAD_END_ARM_DISTANCE_MM;
      if (patternConfirmed(armed && pairedMarkerPatternDetected(robot), now)) {
        deadEndDetectedMs = now;
        patternCandidateMs = 0;
        mode = DEAD_END_STOP;
        stopMotors(robot);
        println("# dead_end_detected source=simulation t_ms=" + now
          + " elapsed_ms=" + (now - validationStartMs)
          + " x_mm=" + nf(robot.odometry.pose.x, 0, 2)
          + " y_mm=" + nf(robot.odometry.pose.y, 0, 2));
        return;
      }
    } else if (mode == FOLLOWING_LINE && routePhase == RETURN_FROM_STEP2) {
      boolean armed = !lineReacquisitionPending
        && distanceFrom(robot, phaseStartX, phaseStartY)
          >= RETURN_JUNCTION_ARM_DISTANCE_MM;
      if (patternConfirmed(armed && returnJunctionPatternDetected(robot), now)) {
        actionStartX = robot.odometry.pose.x;
        actionStartY = robot.odometry.pose.y;
        patternCandidateMs = 0;
        mode = CENTRING_RETURN_JUNCTION;
        println("# return_junction_detected source=simulation t_ms=" + now);
        return;
      }
    }

    runMatchedLineFollower(robot, now, lineIsDetected);
  }

  void beginTurn(RobotSimulation_c robot, long now, int turnMode,
    String eventName) {
    if (turnMode != TURNING_LEFT_90 && turnMode != TURNING_RIGHT_90
        && turnMode != TURNING_180) return;
    if (mode == TURNING_LEFT_90 || mode == TURNING_RIGHT_90
        || mode == TURNING_180) return;

    robot.setMotorPWM(0, 0);
    resetWheelBalance();
    turnStartHeading = robot.odometry.pose.theta;
    turnStartX = robot.odometry.pose.x;
    turnStartY = robot.odometry.pose.y;
    if (turnMode == TURNING_180) {
      uTurnStartX = turnStartX;
      uTurnStartY = turnStartY;
    }
    turnStartMs = now;
    mode = turnMode;
    patternCandidateMs = 0;
    boolean clockwise = turnMode == TURNING_RIGHT_90;
    beginWheelBalance(robot, now, round(TURN_PWM),
      clockwise ? 1 : -1, clockwise ? -1 : 1);
    println("# " + eventName + " source=simulation t_ms=" + now
      + " route_phase=" + routePhase);
  }

  void runActiveTurn(RobotSimulation_c robot, long now) {
    boolean clockwise = mode == TURNING_RIGHT_90;
    float targetMagnitude = mode == TURNING_180
      ? U_TURN_CUTOFF_RAD : LEFT_TURN_CUTOFF_RAD;
    float direction = clockwise ? -1.0 : 1.0;
    float turned = direction * (robot.odometry.pose.theta - turnStartHeading);

    if (turned >= targetMagnitude) {
      stopMotors(robot);
      if (mode == TURNING_LEFT_90) {
        turn90Degrees = degrees(turned);
        routePhase = STEP2_TO_DEAD_END;
        phaseStartX = robot.odometry.pose.x;
        phaseStartY = robot.odometry.pose.y;
        lineReacquisitionPending = true;
        lineReacquireCandidateMs = 0;
        whiteTimerActive = false;
        mode = FOLLOWING_LINE;
        println("# left_turn_result source=simulation"
          + " odom_turn_at_stop_deg=" + nf(turn90Degrees, 0, 2)
          + " cutoff_target_deg=" + nf(degrees(LEFT_TURN_CUTOFF_RAD), 0, 2)
          + " cutoff_residual_deg="
            + nf(turn90Degrees - degrees(LEFT_TURN_CUTOFF_RAD), 0, 2));
        println("# left_turn_completed source=simulation t_ms=" + now);
        return;
      }

      if (mode == TURNING_RIGHT_90) {
        routePhase = RETURN_TO_START;
        lineReacquisitionPending = true;
        lineReacquireCandidateMs = 0;
        whiteTimerActive = false;
        mode = FOLLOWING_LINE;
        println("# return_right_turn_completed source=simulation t_ms=" + now);
        return;
      }

      turnEndHeading = robot.odometry.pose.theta;
      turnEndX = robot.odometry.pose.x;
      turnEndY = robot.odometry.pose.y;
      uTurnEndX = turnEndX;
      uTurnEndY = turnEndY;
      uTurnStopDegrees = degrees(turned);
      uTurnCompletedMs = now;
      float drift = uTurnCentreDriftMm(robot);
      println("# turn_result source=simulation"
        + " odom_turn_at_stop_deg=" + nf(uTurnStopDegrees, 0, 2)
        + " cutoff_target_deg=" + nf(degrees(U_TURN_CUTOFF_RAD), 0, 2)
        + " cutoff_residual_deg="
          + nf(uTurnStopDegrees - degrees(U_TURN_CUTOFF_RAD), 0, 2)
        + " centre_drift_mm=" + nf(drift, 0, 3));
      returningFromDeadEnd = true;
      routePhase = RETURN_FROM_STEP2;
      phaseStartX = robot.odometry.pose.x;
      phaseStartY = robot.odometry.pose.y;
      lineReacquisitionPending = true;
      lineReacquireCandidateMs = 0;
      whiteTimerActive = false;
      mode = FOLLOWING_LINE;
      println("# turn_completed source=simulation t_ms=" + now);
      return;
    }

    if (now - turnStartMs >= TURN_TIMEOUT_MS) {
      stopWithEvent(robot, "turn_timeout", now);
      return;
    }
    boolean clockwiseDirection = mode == TURNING_RIGHT_90;
    applyWheelBalance(robot, now,
      clockwiseDirection ? 1 : -1, clockwiseDirection ? -1 : 1);
  }

  void runMatchedLineFollower(RobotSimulation_c robot, long now,
    boolean lineIsDetected) {
    if (lineIsDetected) whiteTimerActive = false;

    if (!lineIsDetected && mode == FOLLOWING_LINE) {
      if (!whiteTimerActive) {
        whiteTimerActive = true;
        whiteStartMs = now;
      }
      if (now - whiteStartMs < WHITE_FORWARD_MS) {
        driveStraight(robot, now);
        return;
      }
      whiteTimerActive = false;
      mode = SEARCHING_FOR_LINE;
      recoveryStartMs = now;
      recoveryAttempts++;
      println("# line_search_started source=simulation t_ms=" + now
        + " attempt=" + recoveryAttempts
        + " x_mm=" + nf(robot.odometry.pose.x, 0, 2)
        + " y_mm=" + nf(robot.odometry.pose.y, 0, 2)
        + " theta_deg=" + nf(degrees(robot.odometry.pose.theta), 0, 2)
        + " sensors=" + nf(robot.surface.reading[0], 0, 0) + ","
        + nf(robot.surface.reading[1], 0, 0) + ","
        + nf(robot.surface.reading[2], 0, 0) + ","
        + nf(robot.surface.reading[3], 0, 0) + ","
        + nf(robot.surface.reading[4], 0, 0));
      if (recoveryAttempts > MAX_RECOVERY_ATTEMPTS) {
        stopWithEvent(robot, "line_recovery_limit", now);
        return;
      }
    }

    if (mode == SEARCHING_FOR_LINE && lineIsDetected) {
      mode = FOLLOWING_LINE;
      println("# line_search_recovered source=simulation t_ms=" + now
        + " x_mm=" + nf(robot.odometry.pose.x, 0, 2)
        + " y_mm=" + nf(robot.odometry.pose.y, 0, 2)
        + " theta_deg=" + nf(degrees(robot.odometry.pose.theta), 0, 2));
    }
    if (mode == SEARCHING_FOR_LINE
        && now - recoveryStartMs >= RECOVERY_TIMEOUT_MS) {
      stopWithEvent(robot, "line_recovery_failed", now);
      return;
    }
    if (mode == SEARCHING_FOR_LINE) {
      resetWheelBalance();
      if (lastTurn < 0.0) robot.setMotorPWM(TURN_PWM, -TURN_PWM);
      else robot.setMotorPWM(-TURN_PWM, TURN_PWM);
      return;
    }
    applyLineFollowingPWM(robot, now);
  }

  /** @brief Normal line-follow mode uses the firmware's DN2-DN4 error. */
  void runLineFollower(RobotSimulation_c robot, long now) {
    runMatchedLineFollower(robot, now, lineDetected(robot));
  }

  void applyLineFollowingPWM(RobotSimulation_c robot, long now) {
    if (centreLineDetected(robot)) {
      driveStraight(robot, now);
      return;
    }
    float error = robot.surface.reading[1] - robot.surface.reading[3];
    float turn = error * LINE_POSITION_GAIN;
    if (turn == 0.0) {
      driveStraight(robot, now);
      return;
    }
    lastTurn = turn;
    resetWheelBalance();
    robot.setMotorPWM(BASE_PWM - turn, BASE_PWM + turn);
  }

  void beginWheelBalance(RobotSimulation_c robot, long now, int nominalPwm,
    int leftDirection, int rightDirection) {
    wheelBalanceActive = true;
    wheelBalanceNominalPwm = nominalPwm;
    wheelBalanceLeftDirection = leftDirection;
    wheelBalanceRightDirection = rightDirection;
    previousLeftCount = round(robot.odometry.encoders.left);
    previousRightCount = round(robot.odometry.encoders.right);
    wheelBalanceLeftPwm = nominalPwm;
    wheelBalanceRightPwm = nominalPwm;
    leftTravelMm = rightTravelMm = lastGapMm = filteredGapMmPerSecond = 0;
    lastWheelBalanceMs = now;
  }

  void applyWheelBalance(RobotSimulation_c robot, long now,
    int leftDirection, int rightDirection) {
    if (!wheelBalanceActive) {
      beginWheelBalance(robot, now, round(TURN_PWM), leftDirection,
        rightDirection);
    }
    observeWheelBalance(robot, now);
    robot.setMotorPWM(leftDirection * wheelBalanceLeftPwm,
      rightDirection * wheelBalanceRightPwm);
  }

  void driveStraight(RobotSimulation_c robot, long now) {
    if (!wheelBalanceActive) {
      beginWheelBalance(robot, now, round(BASE_PWM), 1, 1);
    }
    observeWheelBalance(robot, now);
    robot.setMotorPWM(wheelBalanceLeftPwm, wheelBalanceRightPwm);
  }

  void observeWheelBalance(RobotSimulation_c robot, long now) {
    // Firmware encoder getters return integer counts; keep this discrete even
    // though the ideal odometry integrator stores fractional count estimates.
    float leftCount = round(robot.odometry.encoders.left);
    float rightCount = round(robot.odometry.encoders.right);
    float mmPerCount = TWO_PI * WHEEL_RADIUS_MM / ENCODER_COUNTS_PER_REVOLUTION;
    leftTravelMm += wheelBalanceLeftDirection
      * (leftCount - previousLeftCount) * mmPerCount;
    rightTravelMm += wheelBalanceRightDirection
      * (rightCount - previousRightCount) * mmPerCount;
    previousLeftCount = leftCount;
    previousRightCount = rightCount;

    if (now - lastWheelBalanceMs < 50) return;
    float gapMm = rightTravelMm - leftTravelMm;
    float elapsedMs = now - lastWheelBalanceMs;
    float gapMmPerSecond = (gapMm - lastGapMm) * 1000.0 / elapsedMs;
    lastGapMm = gapMm;
    lastWheelBalanceMs = now;
    filteredGapMmPerSecond += 0.45 * (gapMmPerSecond - filteredGapMmPerSecond);
    float integralPwm = constrain(0.25 * gapMm, -3.0, 3.0);
    float trim = 0.18 * filteredGapMmPerSecond + integralPwm;
    wheelBalanceLeftPwm = round(constrain(
      wheelBalanceNominalPwm + trim, 22, 30));
    wheelBalanceRightPwm = round(constrain(
      wheelBalanceNominalPwm - trim, 22, 30));
  }

  void resetWheelBalance() {
    wheelBalanceActive = false;
  }

  void stopMotors(RobotSimulation_c robot) {
    robot.setMotorPWM(0, 0);
    resetWheelBalance();
  }

  void stopWithEvent(RobotSimulation_c robot, String eventName, long now) {
    stopMotors(robot);
    mode = STOPPED;
    println("# " + eventName + " source=simulation t_ms=" + now
      + " x_mm=" + nf(robot.odometry.pose.x, 0, 2)
      + " y_mm=" + nf(robot.odometry.pose.y, 0, 2));
  }

  String phaseLabel() {
    if (!validationEnabled) {
      if (mode == WAITING) return "waiting";
      if (mode == STOPPED) return "stopped";
      if (mode == SEARCHING_FOR_LINE) return "searching for line";
      return "line following (comparison mode)";
    }
    if (mode == CENTRING_STEP3_JUNCTION) return "centring at Step 3 junction";
    if (mode == TURNING_LEFT_90) return "turning left into Step 2";
    if (routePhase == STEP3_TO_JUNCTION && mode == FOLLOWING_LINE)
      return "following Step 3 to junction";
    if (routePhase == STEP2_TO_DEAD_END && mode == FOLLOWING_LINE)
      return lineReacquisitionPending
        ? "reacquiring Step 2 line" : "following Step 2 to dead end";
    if (mode == DEAD_END_STOP) return "dead end detected / 1 s stop";
    if (mode == TURNING_180) return "WheelBalance U-turn";
    if (routePhase == RETURN_FROM_STEP2 && mode == FOLLOWING_LINE)
      return lineReacquisitionPending
        ? "reacquiring line after U-turn" : "returning to junction";
    if (mode == CENTRING_RETURN_JUNCTION) return "centring at return junction";
    if (mode == TURNING_RIGHT_90) return "turning right onto Step 3";
    if (mode == RETURNING_TO_START) return "crossing Step 3 to route end";
    if (mode == VALIDATION_COMPLETE) return "route complete";
    if (mode == SEARCHING_FOR_LINE) return "searching for line";
    if (mode == STOPPED) return "stopped";
    return "waiting";
  }

  float measuredTurnDegrees(RobotSimulation_c robot) {
    if (mode == TURNING_180) {
      return degrees(robot.odometry.pose.theta - turnStartHeading);
    }
    return uTurnStopDegrees;
  }

  float turnCutoffResidualDegrees(RobotSimulation_c robot) {
    if (!uTurnStarted()) return 0;
    float measured = measuredTurnDegrees(robot);
    return measured - degrees(U_TURN_CUTOFF_RAD);
  }

  boolean uTurnStarted() {
    return mode == TURNING_180 || uTurnCompletedMs >= 0;
  }

  float uTurnCentreDriftMm(RobotSimulation_c robot) {
    if (mode == TURNING_180 && uTurnCompletedMs < 0) {
      return dist(uTurnStartX, uTurnStartY, robot.odometry.pose.x,
        robot.odometry.pose.y);
    }
    if (uTurnCompletedMs < 0) return 0;
    return dist(uTurnStartX, uTurnStartY, uTurnEndX, uTurnEndY);
  }

  long uTurnReacquisitionTimeMs() {
    if (uTurnCompletedMs < 0 || uTurnReacquiredMs < 0) return -1;
    return uTurnReacquiredMs - uTurnCompletedMs;
  }

  /** @brief Telemetry graphs render the simulated model values directly. */
  void publishTelemetry(RobotSimulation_c robot) {
  }
}
