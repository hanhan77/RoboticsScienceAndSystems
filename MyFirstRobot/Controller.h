#ifndef CONTROLLER_H
#define CONTROLLER_H

#include "Robot.h"
#include "RobotWifiAP.h"
#include "TaskTimer.h"
#include "OdometryModel.h"
#include "WheelBalance.h"

#include <optional>

/**
 * @brief Physical controller for the matched Step 3 -> Step 2 experiment.
 *
 * The robot starts on the middle of the Step 3 straight, facing the central
 * intersection. It follows the line, uses the paired marker signature to
 * centre the axle on the junction, turns left 90 degrees into Step 2, follows
 * to the deadband, pauses, turns 180 degrees, returns through the same
 * junction, and stops on the straight below it.
 */
class Controller_c {
  public:
    OdometryModel_c odometry;

    static const unsigned long UPDATE_INTERVAL_MS = 10;
    static const unsigned long TELEMETRY_INTERVAL_MS = 50;
    static constexpr float ODOMETRY_WHEEL_RADIUS_MM = 16.0f;
    static constexpr float ODOMETRY_WHEEL_SEPARATION_MM = 85.98f;
    static constexpr float ODOMETRY_COUNTS_PER_REVOLUTION = 358.3f;

    // Group v4 controller settings; odometry geometry is this robot's profile.
    static const uint16_t LINE_THRESHOLD = 1400;
    static constexpr float BASE_PWM = 24.0f;
    static constexpr float LINE_POSITION_GAIN = 0.01f;
    static constexpr float TURN_PWM = 25.0f;
    static constexpr float LEFT_TURN_CUTOFF_RAD =
      82.5f * 90.0f / ODOMETRY_WHEEL_SEPARATION_MM * 0.01745329252f;
    static constexpr float U_TURN_CUTOFF_RAD =
      175.0f * 180.0f / 192.0f * 90.0f
      / ODOMETRY_WHEEL_SEPARATION_MM * 0.01745329252f;

    // Sensor patterns choose the manoeuvre. Odometry centres and limits it.
    static constexpr float JUNCTION_CENTRE_ADVANCE_MM = 52.0f;
    static constexpr float DEAD_END_ARM_DISTANCE_MM = 25.0f;
    static constexpr float RETURN_JUNCTION_ARM_DISTANCE_MM = 25.0f;
    static constexpr float RETURN_CROSS_DISTANCE_MM = 55.0f;
    static const unsigned long PATTERN_CONFIRM_MS = 80;
    static const unsigned long DEAD_END_PAUSE_MS = 1000;
    static const unsigned long WHITE_FORWARD_MS = 1000;
    static const unsigned long LINE_REACQUIRE_CONFIRM_MS = 150;

    static const unsigned long RECOVERY_TIMEOUT_MS = 5000;
    static const uint8_t MAX_RECOVERY_ATTEMPTS = 3;
    static const unsigned long TURN_TIMEOUT_MS = 6000;
    static const unsigned long VALIDATION_TIMEOUT_MS = 30000;

    Controller_c();
    void reset();
    uint8_t getSignal() const;
    void setSignal(uint8_t requested_signal);
    void update(Robot_c &robot, RobotWifiAP_c &server);

  private:
    enum Mode {
      WAITING = 0,
      FOLLOWING_LINE = 1,
      SEARCHING_FOR_LINE = 2,
      STOPPED = 3,
      CENTRING_STEP3_JUNCTION = 4,
      TURNING_LEFT_90 = 5,
      DEAD_END_STOP = 6,
      TURNING_180 = 7,
      CENTRING_RETURN_JUNCTION = 8,
      TURNING_RIGHT_90 = 9,
      RETURNING_TO_START = 10,
      VALIDATION_COMPLETE = 11
    };

    enum RoutePhase {
      STEP3_TO_JUNCTION = 0,
      STEP2_TO_DEAD_END = 1,
      RETURN_FROM_STEP2 = 2,
      RETURN_TO_START = 3,
      ROUTE_COMPLETE = 4
    };

    uint8_t signal;
    Mode mode;
    RoutePhase route_phase;
    TaskTimer_c update_timer;
    TaskTimer_c telemetry_timer;

    unsigned long recovery_start_ms;
    unsigned long white_start_ms;
    unsigned long validation_start_ms;
    unsigned long pattern_candidate_ms;
    unsigned long dead_end_detected_ms;
    unsigned long turn_start_ms;
    unsigned long turn_completed_ms;
    unsigned long uturn_completed_ms;
    unsigned long uturn_reacquired_ms;
    unsigned long line_reacquired_ms;
    unsigned long line_reacquire_candidate_ms;
    bool white_timer_active;
    bool returning_from_dead_end;
    bool line_reacquisition_pending;
    float last_turn;
    float action_start_x;
    float action_start_y;
    float phase_start_x;
    float phase_start_y;
    float turn_start_heading;
    float turn_start_x;
    float turn_start_y;
    float turn_end_heading;
    float turn_end_x;
    float turn_end_y;
    float turn_90_degrees;
    float uturn_stop_degrees;
    uint8_t recovery_attempts;
    bool serial_header_sent;
    bool wifi_header_sent;
    std::optional<WheelBalance> wheel_balance;

    bool lineDetected(const Robot_c &robot) const;
    bool centreLineDetected(const Robot_c &robot) const;
    bool step3JunctionPatternDetected(const Robot_c &robot) const;
    bool pairedMarkerPatternDetected(const Robot_c &robot) const;
    bool returnJunctionPatternDetected(const Robot_c &robot) const;
    float distanceFrom(float x, float y) const;
    bool patternConfirmed(bool detected, unsigned long now);
    bool startAutomaticValidation(Robot_c &robot, RobotWifiAP_c &server,
      unsigned long now);
    bool beginTurn(Robot_c &robot, RobotWifiAP_c &server,
      unsigned long now, Mode turn_mode, const char* event_name);
    void runActiveTurn(Robot_c &robot, RobotWifiAP_c &server,
      unsigned long now);
    void runValidation(Robot_c &robot, RobotWifiAP_c &server,
      unsigned long now);
    void runMatchedLineFollower(Robot_c &robot, RobotWifiAP_c &server,
      unsigned long now, bool line_detected);
    void beginWheelBalance(Robot_c &robot, unsigned long now,
      int nominal_pwm, int left_direction, int right_direction);
    bool applyWheelBalance(Robot_c &robot, RobotWifiAP_c &server,
      unsigned long now, int left_direction, int right_direction);
    bool driveStraight(Robot_c &robot, RobotWifiAP_c &server,
      unsigned long now);
    bool commandMotors(Robot_c &robot, RobotWifiAP_c &server,
      unsigned long now, float left_pwm, float right_pwm);
    void applyLineFollowingPWM(Robot_c &robot, RobotWifiAP_c &server,
      unsigned long now);
    void stopWithEvent(Robot_c &robot, RobotWifiAP_c &server,
      const char* event_name, unsigned long now);
    void publishEvent(RobotWifiAP_c &server, const char* event_name,
      unsigned long now);
    void publishTelemetry(Robot_c &robot, RobotWifiAP_c &server,
      unsigned long timestamp_ms);
};

#endif
