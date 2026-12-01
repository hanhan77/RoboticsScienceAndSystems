class MotorsModel_c {
  final MotorCalibration calibration = new MotorCalibration();
  final MotorModel_c left = new MotorModel_c(0);
  final MotorModel_c right = new MotorModel_c(1);
  boolean balancedTurn;
  final float leftCcwGain = 1.00f, rightCcwGain = 0.70f;

  void setBalancedTurnPWM(float magnitude) {
    setPWM(-magnitude, magnitude);
    balancedTurn = magnitude > 0;
  }

  void setPWM(float leftPwm, float rightPwm) {
    balancedTurn = false;
    left.setPWM(leftPwm);
    right.setPWM(rightPwm);
  }

  void update(int dtMs) {
    if (dtMs <= 0) return;
    left.update(balancedTurn ? calibration.balanced : straight(left.pwm));
    right.update(balancedTurn ? calibration.balanced : straight(right.pwm));
    if (!balancedTurn && left.pwm < 0 && right.pwm > 0) {
      left.speedMmPerMs *= leftCcwGain;
      right.speedMmPerMs *= rightCcwGain;
    }
  }

  DriveCurve straight(float pwm) {
    return pwm < 0 ? calibration.straightNegative : calibration.straightPositive;
  }
}

class DriveCurve {
  final float[][] rows;

  DriveCurve(float[][] rows) {
    this.rows = rows;
  }

  float speed(float pwm, int column) {
    if (pwm < rows[0][0]) return 0;
    for (int i = 1; i < rows.length; i++) {
      float[] a = rows[i - 1], b = rows[i];
      if (pwm <= b[0]) {
        return lerp(a[column], b[column], (pwm - a[0]) / (b[0] - a[0]));
      }
    }
    float[] last = rows[rows.length - 1];
    return lerp(last[column], 250, (pwm - last[0]) / (200 - last[0]));
  }
}

class MotorModel_c {
  final int wheel;
  float pwm;
  float speedMmPerMs;

  MotorModel_c(int wheel) {
    this.wheel = wheel;
  }

  void setPWM(float requested) {
    float next = constrain(requested, -200, 200);
    if (next == 0 || pwm * next < 0) speedMmPerMs = 0;
    pwm = next;
  }

  void update(DriveCurve curve) {
    float magnitude = abs(pwm);
    if (magnitude < curve.rows[0][0]) {
      speedMmPerMs = 0;
      return;
    }
    float speed = curve.speed(magnitude, 1 + wheel);
    speedMmPerMs = (pwm < 0 ? -speed : speed) / 1000.0;
  }
}
