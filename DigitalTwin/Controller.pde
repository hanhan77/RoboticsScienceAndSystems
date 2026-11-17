/**
 * @brief Nominal line-following controller shared conceptually with StampC3.
 * @details The controller reads cached robot values at a fixed interval and
 * commands requested PWM values. It is intentionally separate from the
 * physical-response models so those models can be revised independently.
 */
class Controller_c {
  /** @brief Minimum interval between control/acquisition updates, in ms. */
  final int UPDATE_INTERVAL_MS = 10;
  /** @brief Interval reserved for telemetry work, in ms. */
  final int TELEMETRY_INTERVAL_MS = 50;
  final int RECOVERY_TIMEOUT_MS = 5000;
  final float LINE_THRESHOLD = 1400;
  // Keep these values aligned with StampC3_Template/Controller.h.
  final float BASE_PWM = 30;
  final float LINE_FOLLOW_GAIN = 0.01;
  final float RECOVERY_LEFT_PWM = -35.0;
  final float RECOVERY_RIGHT_PWM = 35.0;
  final float VALIDATION_TURN_PWM = 35.0;
  final float VALIDATION_FINE_TURN_PWM = 15.0;
  final float VALIDATION_TURN_RAD = PI;
  final float REACQUIRE_TURN_PWM = 12.0;
  final float REACQUIRE_SWEEP_RAD = PI / 15.0;
  final int REACQUIRE_TIMEOUT_MS = 2000;
  final float POST_REACQUIRE_FOLLOW_MM = 30.0;
  final int BEFORE_PIVOT_FORWARD_MS = 1100;
  final int WHITE_FORWARD_MS = 500;
  final int DEAD_END_CONFIRM_MS = 80;
  final int DEAD_END_STOP_MS = 400;
  final int WAITING = 0, FOLLOWING = 1, SEARCHING = 2, STOPPED = 3,
    DEAD_END_STOP = 4, TURNING_180 = 5, REACQUIRING = 6,
    FOLLOWING_AFTER_REACQUISITION = 7, VALIDATION_COMPLETE = 8;
  int signal = 0, mode = WAITING;
  long lastUpdateMs = 0, lastTelemetryMs = 0, recoveryStartMs = 0;
  boolean validationEnabled = false;
  long deadEndCandidateMs = -1;
  long deadEndDetectedMs = -1;
  long turnStartedMs = -1;
  long turnCompletedMs = -1;
  long lineReacquiredMs = -1;
  long reacquisitionStartedMs = -1;
  float turnStartHeading = 0;
  float turnEndHeading = 0;
  float turnStartX = 0;
  float turnStartY = 0;
  float turnEndX = 0;
  float turnEndY = 0;
  float reacquireBaseHeading = 0;
  float reacquireX = 0;
  float reacquireY = 0;
  float lastTurn = -1.0;
  float pivotStartHeading = 0;
  int pivotDirection = 0;
  int routePivotCount = 0;
  boolean advancingBeforePivot = false;
  boolean step2ApproachReady = false;
  long beforePivotStartMs = 0;
  long pivotStartMs = 0;
  long whiteStartMs = -1;
  int reacquireDirection = 1;

  /** @brief Returns the controller to its inactive waiting state. */
  void reset() {
    signal = 0;
    mode = WAITING;
    lastUpdateMs = lastTelemetryMs = recoveryStartMs = 0;
    validationEnabled = false;
    deadEndCandidateMs = deadEndDetectedMs = turnStartedMs = -1;
    turnCompletedMs = lineReacquiredMs = -1;
    reacquisitionStartedMs = -1;
    turnStartHeading = turnEndHeading = 0;
    turnStartX = turnStartY = turnEndX = turnEndY = 0;
    reacquireBaseHeading = 0;
    reacquireX = reacquireY = 0;
    lastTurn = -1.0;
    pivotStartHeading = 0;
    pivotDirection = routePivotCount = 0;
    advancingBeforePivot = step2ApproachReady = false;
    beforePivotStartMs = pivotStartMs = 0;
    whiteStartMs = -1;
    reacquireDirection = 1;
  }
  /** @return The latched start signal: 0 while waiting, 1 once started. */
  int getSignal() {
    return signal;
  }
  /**
   * @brief Updates the latched start signal.
   * @param requested Zero resets the controller; a non-zero value starts it.
   */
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

  /** @brief Arms the repeatable dead-end, turn, and reacquisition scenario. */
  void startDeadEndValidation(RobotSimulation_c robot) {
    reset();
    signal = 1;
    mode = FOLLOWING;
    validationEnabled = true;
    lastUpdateMs = robot.getMillis();
    lastTelemetryMs = robot.getMillis();
    println("# sim_validation_started x_mm=" + nf(robot.odometry.pose.x, 0, 1)
      + " y_mm=" + nf(robot.odometry.pose.y, 0, 1)
      + " theta_deg=" + nf(degrees(robot.odometry.pose.theta), 0, 1));
  }
  /**
   * @brief Runs at most one periodic controller update.
   * @param robot Simulated robot supplying cached readings and accepting PWM.
   * @note No update occurs until UPDATE_INTERVAL_MS has elapsed in simulation
   * time.
   */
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
  /** @brief Tests whether any surface channel is at or above the line threshold. */
  boolean lineDetected(RobotSimulation_c robot) {
    return anyLineDetected(robot);
  }

  /** @return True when at least one of the five modelled sensors sees black. */
  boolean anyLineDetected(RobotSimulation_c robot) {
    for (int i = 0; i < robot.surface.reading.length; i++) {
      if (robot.surface.reading[i] >= LINE_THRESHOLD) return true;
    }
    return false;
  }

  /** @brief Runs the fixed Digital Twin validation used for the group demo. */
  void runDeadEndValidation(RobotSimulation_c robot, long now) {
    boolean anyDetected = anyLineDetected(robot);

    if (!step2ApproachReady) {
      runSensorGuidedApproach(robot, now, anyDetected);
      return;
    }

    if (mode == FOLLOWING) {
      boolean deadEndPattern =
        robot.surface.reading[0] >= LINE_THRESHOLD
        && robot.surface.reading[1] < LINE_THRESHOLD
        && robot.surface.reading[2] < LINE_THRESHOLD
        && robot.surface.reading[3] < LINE_THRESHOLD
        && robot.surface.reading[4] >= LINE_THRESHOLD;
      boolean deadEndEvidence = deadEndPattern || !anyDetected;
      if (!deadEndEvidence) {
        deadEndCandidateMs = -1;
      } else {
        if (deadEndCandidateMs < 0) deadEndCandidateMs = now;
        if (now - deadEndCandidateMs >= DEAD_END_CONFIRM_MS) {
          deadEndDetectedMs = now;
          mode = DEAD_END_STOP;
          robot.setMotorPWM(0, 0);
          println("# sim_dead_end_detected t_ms=" + now
            + " x_mm=" + nf(robot.odometry.pose.x, 0, 1)
            + " y_mm=" + nf(robot.odometry.pose.y, 0, 1));
          return;
        }
      }
      applyLineFollowingPWM(robot);
      return;
    }

    if (mode == DEAD_END_STOP) {
      robot.setMotorPWM(0, 0);
      if (now - deadEndDetectedMs >= DEAD_END_STOP_MS) {
        turnStartHeading = robot.odometry.pose.theta;
        turnStartX = robot.odometry.pose.x;
        turnStartY = robot.odometry.pose.y;
        turnStartedMs = now;
        mode = TURNING_180;
        println("# sim_turn_started t_ms=" + now
          + " theta_deg=" + nf(degrees(turnStartHeading), 0, 2));
      }
      return;
    }

    if (mode == TURNING_180) {
      float turned = robot.odometry.pose.theta - turnStartHeading;
      if (turned >= VALIDATION_TURN_RAD) {
        turnEndHeading = robot.odometry.pose.theta;
        turnEndX = robot.odometry.pose.x;
        turnEndY = robot.odometry.pose.y;
        turnCompletedMs = now;
        reacquisitionStartedMs = now;
        reacquireBaseHeading = turnEndHeading;
        reacquireDirection = 1;
        mode = REACQUIRING;
        robot.setMotorPWM(0, 0);
        println("# sim_turn_completed t_ms=" + now
          + " turn_deg=" + nf(measuredTurnDegrees(robot), 0, 2)
          + " error_deg=" + nf(turnErrorDegrees(robot), 0, 2)
          + " centre_drift_mm=" + nf(turnCentreDriftMm(robot), 0, 3));
        return;
      }
      float remaining = VALIDATION_TURN_RAD - turned;
      float turnPwm = remaining < radians(15)
        ? VALIDATION_FINE_TURN_PWM : VALIDATION_TURN_PWM;
      robot.setMotorPWM(-turnPwm, turnPwm);
      return;
    }

    if (mode == REACQUIRING) {
      if (anyDetected) {
        lineReacquiredMs = now;
        reacquireX = robot.odometry.pose.x;
        reacquireY = robot.odometry.pose.y;
        mode = FOLLOWING_AFTER_REACQUISITION;
        applyLineFollowingPWM(robot);
        println("# sim_line_reacquired t_ms=" + now
          + " reacquisition_ms=" + reacquisitionTimeMs());
      } else {
        if (now - reacquisitionStartedMs >= REACQUIRE_TIMEOUT_MS) {
          mode = STOPPED;
          robot.setMotorPWM(0, 0);
          println("# sim_line_reacquisition_failed t_ms=" + now
            + " timeout_ms=" + REACQUIRE_TIMEOUT_MS);
          return;
        }

        // Search only by rotating about the axle centre. Equal and opposite
        // wheel commands prevent the fallback from driving into white space.
        float headingOffset = robot.odometry.pose.theta - reacquireBaseHeading;
        if (reacquireDirection > 0 && headingOffset >= REACQUIRE_SWEEP_RAD)
          reacquireDirection = -1;
        else if (reacquireDirection < 0 && headingOffset <= -REACQUIRE_SWEEP_RAD)
          reacquireDirection = 1;
        float searchPwm = REACQUIRE_TURN_PWM * reacquireDirection;
        robot.setMotorPWM(-searchPwm, searchPwm);
      }
      return;
    }

    if (mode == FOLLOWING_AFTER_REACQUISITION) {
      float followedDistance = dist(reacquireX, reacquireY,
        robot.odometry.pose.x, robot.odometry.pose.y);
      if (!anyDetected) {
        mode = STOPPED;
        robot.setMotorPWM(0, 0);
        println("# sim_post_reacquire_line_lost t_ms=" + now
          + " distance_mm=" + nf(followedDistance, 0, 2));
        return;
      }
      if (followedDistance >= POST_REACQUIRE_FOLLOW_MM) {
        mode = VALIDATION_COMPLETE;
        robot.setMotorPWM(0, 0);
        println("# sim_validation_completed t_ms=" + now
          + " post_reacquire_distance_mm=" + nf(followedDistance, 0, 2));
        return;
      }
      applyLineFollowingPWM(robot);
      return;
    }

    if (mode == VALIDATION_COMPLETE) {
      robot.setMotorPWM(0, 0);
      return;
    }

    robot.setMotorPWM(0, 0);
  }

  /** @brief Follows the group's five-sensor route from S into Step 2. */
  void runSensorGuidedApproach(RobotSimulation_c robot, long now,
    boolean anyDetected) {
    if (advancingBeforePivot) {
      if (now - beforePivotStartMs < BEFORE_PIVOT_FORWARD_MS) {
        robot.setMotorPWM(BASE_PWM, BASE_PWM);
        return;
      }
      advancingBeforePivot = false;
      pivotStartHeading = robot.odometry.pose.theta;
      pivotStartMs = now;
    }

    if (pivotDirection != 0 && !advancingBeforePivot) {
      float angleTravelled = pivotDirection
        * (robot.odometry.pose.theta - pivotStartHeading);
      if (angleTravelled >= HALF_PI) {
        pivotDirection = 0;
        routePivotCount++;
        robot.setMotorPWM(0, 0);
        println("# sim_route_pivot_completed count=" + routePivotCount
          + " t_ms=" + now);
        if (routePivotCount >= 3) {
          step2ApproachReady = true;
          mode = FOLLOWING;
          deadEndCandidateMs = -1;
          println("# sim_step2_approach_started t_ms=" + now
            + " x_mm=" + nf(robot.odometry.pose.x, 0, 1)
            + " y_mm=" + nf(robot.odometry.pose.y, 0, 1));
        }
      } else if (now - pivotStartMs >= RECOVERY_TIMEOUT_MS) {
        pivotDirection = 0;
        mode = STOPPED;
        robot.setMotorPWM(0, 0);
      } else {
        robot.setMotorPWM(-35.0 * pivotDirection,
          35.0 * pivotDirection);
      }
      return;
    }

    float[] readings = robot.surface.reading;
    boolean centreBlack = readings[2] >= LINE_THRESHOLD;
    boolean leftBlack = readings[0] >= LINE_THRESHOLD;
    boolean rightBlack = readings[4] >= LINE_THRESHOLD;
    boolean middleThreeBlack = centreBlack
      && readings[1] >= LINE_THRESHOLD
      && readings[3] >= LINE_THRESHOLD;

    if (mode == FOLLOWING && middleThreeBlack && (leftBlack || rightBlack)) {
      // The group upload chose randomly when both sides were black. For the
      // agreed route, the central T junction must enter the Step 2 branch.
      if (routePivotCount == 2) pivotDirection = 1;
      else if (leftBlack && rightBlack) pivotDirection = 1;
      else pivotDirection = leftBlack ? 1 : -1;
      advancingBeforePivot = true;
      beforePivotStartMs = now;
      lastTurn = pivotDirection;
      println("# sim_route_pivot_detected count=" + (routePivotCount + 1)
        + " direction=" + pivotDirection + " t_ms=" + now);
      return;
    }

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
    }

    if (mode == SEARCHING && anyDetected) mode = FOLLOWING;
    if (mode == SEARCHING && now - recoveryStartMs >= RECOVERY_TIMEOUT_MS)
      mode = STOPPED;
    if (mode == STOPPED) {
      robot.setMotorPWM(0, 0);
      return;
    }
    if (mode == SEARCHING) {
      if (lastTurn < 0) robot.setMotorPWM(35, -35);
      else robot.setMotorPWM(-35, 35);
      return;
    }

    float turn = (readings[1] - readings[3]) * LINE_FOLLOW_GAIN;
    if (abs(turn) > 0.1) lastTurn = turn;
    robot.setMotorPWM(BASE_PWM - turn, BASE_PWM + turn);
  }

  /** @brief Applies following, search, or stopped motor commands. */
  void runLineFollower(RobotSimulation_c robot, long now) {
    boolean detected = lineDetected(robot);
    if (!detected && mode == FOLLOWING) {
      mode = SEARCHING;
      recoveryStartMs = now;
    }
    
    if (mode == SEARCHING && detected) {
      mode = FOLLOWING;
    }
    if (mode == SEARCHING && now - recoveryStartMs >= RECOVERY_TIMEOUT_MS) {
      mode = STOPPED;
    }

    if (mode == STOPPED) {
      robot.setMotorPWM(0, 0);
      return;
    }
    if (mode == SEARCHING) {
      robot.setMotorPWM(RECOVERY_LEFT_PWM, RECOVERY_RIGHT_PWM);
      return;
    }
    
    applyLineFollowingPWM(robot);
  }

  /** @brief Applies the shared proportional line-following motor command. */
  void applyLineFollowingPWM(RobotSimulation_c robot) {
    float turn = (robot.surface.reading[1] - robot.surface.reading[3])
      * LINE_FOLLOW_GAIN;
    robot.setMotorPWM(BASE_PWM - turn, BASE_PWM + turn);
  }

  String phaseLabel() {
    if (!validationEnabled && lineReacquiredMs >= 0)
      return "line reacquired / following";
    if (!validationEnabled) return "nominal line following";
    if (!step2ApproachReady && (advancingBeforePivot || pivotDirection != 0))
      return "sensor-detected route turn " + (routePivotCount + 1);
    if (!step2ApproachReady)
      return "sensor line following from group S";
    if (mode == FOLLOWING) return "approaching dead end";
    if (mode == DEAD_END_STOP) return "dead end detected / stopped";
    if (mode == TURNING_180) return "turning 180 degrees";
    if (mode == REACQUIRING) return "reacquiring line";
    if (mode == FOLLOWING_AFTER_REACQUISITION)
      return "line reacquired / controlled follow";
    if (mode == VALIDATION_COMPLETE) return "Step 2 validation complete / stopped";
    if (mode == STOPPED) return "stopped";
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

  /** @return Translation of the axle centre during the 180-degree turn. */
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
  /**
   * @brief Placeholder matching the StampC3 controller's telemetry task.
   * @note Simulator owns TCP reception and graphing. This empty method keeps
   * the 50 ms controller task visible without creating a second transport.
   */
  void publishTelemetry(RobotSimulation_c robot) {
  }
}
