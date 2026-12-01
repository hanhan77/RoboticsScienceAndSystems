// Port of DemonstrationTest/WheelBalance.h. Counts are sampled at each
// control cycle; PWM is adjusted every 50 ms and held between adjustments.
class WheelBalance {
  final int nominal, leftDirection, rightDirection;
  int leftPwm, rightPwm, previousLeft, previousRight;
  float leftTravel, rightTravel, lastGap, filteredGapRate;
  long lastControlMs;

  WheelBalance(RobotSimulation_c robot, int nominal, int leftDir, int rightDir, long now) {
    this.nominal = nominal;
    leftPwm = rightPwm = nominal;
    leftDirection = leftDir;
    rightDirection = rightDir;
    previousLeft = robot.leftCount();
    previousRight = robot.rightCount();
    lastControlMs = now;
  }

  void drive(RobotSimulation_c robot, long now) {
    int left = robot.leftCount(), right = robot.rightCount();
    float mmPerCount = robot.odometry.mmPerEncoderCount;
    leftTravel += leftDirection * (left - previousLeft) * mmPerCount;
    rightTravel += rightDirection * (right - previousRight) * mmPerCount;
    previousLeft = left;
    previousRight = right;
    long elapsed = now - lastControlMs;
    if (elapsed >= 50) {
      float gap = rightTravel - leftTravel;
      float gapRate = (gap - lastGap) * 1000 / elapsed;
      filteredGapRate += 0.45f * (gapRate - filteredGapRate);
      float trim = 0.18f * filteredGapRate + constrain(0.25f * gap, -3, 3);
      leftPwm = round(constrain(nominal + trim, 22, 30));
      rightPwm = round(constrain(nominal - trim, 22, 30));
      lastGap = gap;
      lastControlMs = now;
    }
    robot.setMotorPWM(leftDirection * leftPwm, rightDirection * rightPwm);
  }
}
