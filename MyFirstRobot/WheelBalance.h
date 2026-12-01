#pragma once

#include <math.h>
#include <stdint.h>

class WheelBalance {
 public:
  static constexpr int MIN_PWM = 22;
  static constexpr int MAX_PWM = 30;

  WheelBalance(int nominalPwm, int32_t leftCount, int32_t rightCount,
               float leftMmPerCount, float rightMmPerCount, unsigned long now,
               int leftDirection, int rightDirection)
      : nominalPwm(nominalPwm), leftDirection(leftDirection), rightDirection(rightDirection),
        leftMmPerCount(leftMmPerCount),
        rightMmPerCount(rightMmPerCount), previousLeftCount(leftCount),
        previousRightCount(rightCount), lastControlMs(now),
        leftPwm(nominalPwm), rightPwm(nominalPwm) {}

  void observe(int32_t leftCount, int32_t rightCount, unsigned long now) {
    leftTravelMm += leftDirection * countChange(leftCount, previousLeftCount) * leftMmPerCount;
    rightTravelMm += rightDirection * countChange(rightCount, previousRightCount) * rightMmPerCount;
    previousLeftCount = leftCount;
    previousRightCount = rightCount;

    if (now - lastControlMs < CONTROL_MS) return;

    const float gapMm = rightTravelMm - leftTravelMm;
    const float elapsedMs = static_cast<float>(now - lastControlMs);
    const float gapMmS = (gapMm - lastGapMm) * 1000.0f / elapsedMs;
    lastGapMm = gapMm;
    lastControlMs = now;

    filteredGapMmS += FILTER_ALPHA * (gapMmS - filteredGapMmS);
    const float integralPwm = clamp(KI * gapMm, -MAX_INTEGRAL_PWM, MAX_INTEGRAL_PWM);
    const float trim = KP * filteredGapMmS + integralPwm;
    leftPwm = lroundf(clamp(nominalPwm + trim, MIN_PWM, MAX_PWM));
    rightPwm = lroundf(clamp(nominalPwm - trim, MIN_PWM, MAX_PWM));
  }

  int leftMagnitude() const { return leftPwm; }
  int rightMagnitude() const { return rightPwm; }

 private:
  static constexpr unsigned long CONTROL_MS = 50;
  static constexpr float KP = 0.18f;
  static constexpr float KI = 0.25f;
  static constexpr float FILTER_ALPHA = 0.45f;
  static constexpr float MAX_INTEGRAL_PWM = 3.0f;

  int nominalPwm;
  int leftDirection;
  int rightDirection;
  float leftMmPerCount;
  float rightMmPerCount;
  int32_t previousLeftCount;
  int32_t previousRightCount;
  unsigned long lastControlMs;
  int leftPwm;
  int rightPwm;
  float leftTravelMm = 0.0f;
  float rightTravelMm = 0.0f;
  float lastGapMm = 0.0f;
  float filteredGapMmS = 0.0f;

  static float clamp(float value, float minimum, float maximum) {
    return fminf(fmaxf(value, minimum), maximum);
  }

  static int64_t countChange(int32_t current, int32_t previous) {
    int64_t difference = int64_t(current) - int64_t(previous);
    const int64_t counterRange = int64_t(1) << 32;
    if (difference > INT32_MAX) difference -= counterRange;
    if (difference < INT32_MIN) difference += counterRange;
    return difference;
  }
};
