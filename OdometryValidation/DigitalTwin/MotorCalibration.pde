// Straight-run deadband and steady speeds: Mesures/essai_01.csv only.
// Rows: |PWM|, left speed, right speed (mm/s along each commanded direction).
// Each completed trial has equal weight; samples within a trial use dt_ms.
// Running knots use trials with both wheel means >= 1 mm/s along the command.
// The start threshold requires every completed trial at a knot to pass.
class MotorCalibration {
  final DriveCurve straightPositive = new DriveCurve(22, new float[][] {
    {22.0000f, 41.0140f, 47.9081f},
    {24.0000f, 49.3144f, 57.0505f},
    {26.0000f, 59.4713f, 65.8272f},
    {28.0000f, 67.0002f, 72.4239f},
    {30.0000f, 74.7490f, 81.0600f},
  });
  final DriveCurve straightNegative = new DriveCurve(22, new float[][] {
    {18.0000f, 4.2087f, 25.2520f},
    {22.0000f, 36.1968f, 42.8099f},
    {24.0000f, 45.3019f, 51.9174f},
    {26.0000f, 53.3710f, 60.3608f},
    {28.0000f, 62.7477f, 69.5950f},
    {30.0000f, 69.5389f, 76.9896f},
  });
  // Balanced 180-degree turns: whole-turn means only (five trials per PWM).
  final DriveCurve balanced = new DriveCurve(22, new float[][] {
    {22.0000f, 36.8940f, 33.8900f},
    {23.0000f, 39.8460f, 38.1100f},
    {24.0000f, 42.4740f, 40.9460f},
    {25.0000f, 46.1940f, 45.2720f},
    {26.0000f, 51.3880f, 49.9580f},
    {27.0000f, 54.7840f, 53.3620f},
    {28.0000f, 60.1740f, 58.5960f},
    {29.0000f, 62.3580f, 60.1360f},
    {30.0000f, 65.3340f, 62.5200f},
  });
}
