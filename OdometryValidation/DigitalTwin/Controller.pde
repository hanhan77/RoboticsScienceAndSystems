// Port of DemonstrationTest/Controller.cpp and Controller.h.
// All times below are simulated milliseconds.
enum DriveMode { WAITING, FOLLOWING, FINISHING, STOPPED }
enum TurnApproach { INACTIVE, CHECKING_OPPOSITE, INTERSECTION }
enum DeadEndPhase { INACTIVE, PAUSING, TURNING, SETTLING }

class Controller_c {
  final int BASE_PWM = 24, U_TURN_PWM = 25, LINE_THRESHOLD = 1400;
  final float LINE_FOLLOW_GAIN = 0.01f;
  // The simulated wheels stop in the cutoff step. Use the intended headings
  // directly here; the Arduino uses earlier, hardware-specific cutoffs.
  final float CORNER_ANGLE = HALF_PI, DEAD_END_ANGLE = PI;
  final long BEFORE_PIVOT_FORWARD_MS = 750, WHITE_FORWARD_MS = 1000;
  final long DEAD_END_PAUSE_MS = 1000, DEAD_END_SETTLE_MS = 1000;
  final long RECOVERY_TIMEOUT_MS = 5000, UPDATE_INTERVAL_MS = 10;
  DriveMode mode;
  TurnApproach approach;
  DeadEndPhase deadEnd;
  WheelBalance balance;
  int signal, pivotDirection, finishBeeps;
  int pivotLeftStart, pivotRightStart;
  boolean deadEndLatched;
  long lastUpdateMs, pivotStartMs, approachStartMs, phaseStartMs, whiteStartMs, lastBeepMs;

  Controller_c() { reset(); }

  void reset() {
    signal = pivotDirection = finishBeeps = 0;
    mode = DriveMode.WAITING;
    approach = TurnApproach.INACTIVE;
    deadEnd = DeadEndPhase.INACTIVE;
    deadEndLatched = false;
    whiteStartMs = -1;
    balance = null;
  }

  int getSignal() { return signal; }

  void setSignal(int requested) {
    if (requested == 0) reset();
    else if (signal == 0) {
      signal = 1;
      mode = DriveMode.FOLLOWING;
    }
  }

  void update(RobotSimulation_c robot) {
    long now = robot.getMillis();
    if (now - lastUpdateMs < UPDATE_INTERVAL_MS) return;
    lastUpdateMs = now;
    robot.getSurfaceSensors();
    boolean fresh = robot.getEncoders();
    if (signal == 1) follow(robot, now, fresh);
  }

  void driveStraight(RobotSimulation_c robot, long now, boolean fresh) {
    if (!fresh) {
      balance = null;
      robot.setMotorPWM(BASE_PWM, BASE_PWM);
      return;
    }
    if (balance == null) balance = new WheelBalance(robot, BASE_PWM, 1, 1, now);
    balance.drive(robot, now);
  }

  void beginPivot(RobotSimulation_c robot, long now, int direction) {
    pivotStartMs = now;
    pivotLeftStart = robot.leftCount();
    pivotRightStart = robot.rightCount();
    balance = new WheelBalance(robot, U_TURN_PWM, -direction, direction, now);
  }

  boolean updatePivot(RobotSimulation_c robot, long now, float cutoff, boolean fresh) {
    int deltaLeft = robot.leftCount() - pivotLeftStart;
    int deltaRight = robot.rightCount() - pivotRightStart;
    float angle = balance.rightDirection * (deltaRight - deltaLeft)
                * robot.odometry.mmPerEncoderCount / robot.wheelSeparationMm;
    if (!fresh || now - pivotStartMs >= RECOVERY_TIMEOUT_MS) mode = DriveMode.STOPPED;
    else if (angle < cutoff) {
      balance.drive(robot, now);
      return false;
    }
    robot.setMotorPWM(0, 0);
    balance = null;
    return true;
  }

  void signalFinish(RobotSimulation_c robot, long now) {
    robot.setMotorPWM(0, 0);
    if (finishBeeps > 0 && now - lastBeepMs < 250) return;
    robot.playFinishTone();
    lastBeepMs = now;
    if (++finishBeeps == 3) mode = DriveMode.STOPPED;
  }

  void follow(RobotSimulation_c robot, long now, boolean fresh) {
    if (mode == DriveMode.FINISHING) { signalFinish(robot, now); return; }
    if (mode == DriveMode.STOPPED) { robot.setMotorPWM(0, 0); return; }

    float[] r = robot.surface.reading;
    boolean left = r[0] >= LINE_THRESHOLD, right = r[4] >= LINE_THRESHOLD;
    boolean centre = r[2] >= LINE_THRESHOLD;
    if (approach != TurnApproach.INACTIVE) {
      if (pivotDirection > 0 ? right : left) approach = TurnApproach.INTERSECTION;
      if (now - approachStartMs < BEFORE_PIVOT_FORWARD_MS) {
        driveStraight(robot, now, fresh);
        return;
      }
      if (approach == TurnApproach.INTERSECTION) pivotDirection = random(1) < 0.5f ? 1 : -1;
      approach = TurnApproach.INACTIVE;
      beginPivot(robot, now, pivotDirection);
    }

    if (pivotDirection != 0) {
      if (updatePivot(robot, now, CORNER_ANGLE, fresh)) pivotDirection = 0;
      return;
    }

    boolean pattern = left && right && !centre && r[1] < LINE_THRESHOLD && r[3] < LINE_THRESHOLD;
    if (deadEnd == DeadEndPhase.INACTIVE) {
      if (!pattern) deadEndLatched = false;
      else if (!deadEndLatched) {
        deadEndLatched = true;
        deadEnd = DeadEndPhase.PAUSING;
        phaseStartMs = now;
        whiteStartMs = -1;
        balance = null;
      }
    }
    if (deadEnd == DeadEndPhase.PAUSING) {
      if (now - phaseStartMs < DEAD_END_PAUSE_MS || !fresh) {
        robot.setMotorPWM(0, 0);
        if (now-phaseStartMs >= DEAD_END_PAUSE_MS+RECOVERY_TIMEOUT_MS) mode = DriveMode.STOPPED;
        return;
      }
      beginPivot(robot, now, 1);
      deadEnd = DeadEndPhase.TURNING;
    }
    if (deadEnd == DeadEndPhase.TURNING) {
      if (updatePivot(robot, now, DEAD_END_ANGLE, fresh)) {
        deadEnd = mode == DriveMode.STOPPED ? DeadEndPhase.INACTIVE : DeadEndPhase.SETTLING;
        phaseStartMs = now;
      }
      return;
    }
    if (deadEnd == DeadEndPhase.SETTLING) {
      if (now - phaseStartMs < DEAD_END_SETTLE_MS) return;
      deadEnd = DeadEndPhase.INACTIVE;
    }

    if (centre && (left || right)) {
      pivotDirection = left ? 1 : -1;
      approach = left && right ? TurnApproach.INTERSECTION : TurnApproach.CHECKING_OPPOSITE;
      approachStartMs = now;
      whiteStartMs = -1;
      driveStraight(robot, now, fresh);
      return;
    }

    if (!(left || centre || right || r[1] >= LINE_THRESHOLD || r[3] >= LINE_THRESHOLD)) {
      if (whiteStartMs < 0) whiteStartMs = now;
      if (now - whiteStartMs < WHITE_FORWARD_MS) driveStraight(robot, now, fresh);
      else {
        balance = null;
        mode = DriveMode.FINISHING;
        signalFinish(robot, now);
      }
      return;
    }
    whiteStartMs = -1;
    float turn = (r[1] - r[3]) * LINE_FOLLOW_GAIN;
    if (centre || turn == 0) driveStraight(robot, now, fresh);
    else {
      balance = null;
      robot.setMotorPWM(BASE_PWM - turn, BASE_PWM + turn);
    }
  }
}
