#ifndef CONTROLLER_H
#define CONTROLLER_H

#include "Robot.h"
#include "RobotWifiAP.h"
#include "TaskTimer.h"
#include "OdometryModel.h"

/**
 * @brief Physical controller for the matched Step 2 dead-end experiment.
 *
 * One button press starts the complete sequence: follow from P0, detect the
 * dead end from the five-sensor pattern, stop, turn 180 degrees, reacquire the
 * line, pass the first right junction, and stop at PF.
 */
class Controller_c {
  public:
    OdometryModel_c odometry;

    static const unsigned long UPDATE_INTERVAL_MS = 10;
    static const unsigned long TELEMETRY_INTERVAL_MS = 50;
    static constexpr float ODOMETRY_WHEEL_RADIUS_MM = 16.0f;
    static constexpr float ODOMETRY_WHEEL_SEPARATION_MM = 85.98f;
    static constexpr float ODOMETRY_COUNTS_PER_REVOLUTION = 358.3f;

    // Shared group experiment parameters.
    static const uint16_t LINE_THRESHOLD = 1400;
    static constexpr float BASE_PWM = 30.0f;
    static constexpr float LINE_POSITION_GAIN = 6.0f;
    static constexpr float LINE_FOLLOW_MAX_CORRECTION = 12.0f;
    static constexpr float U_TURN_PWM = 35.0f;
    static constexpr float U_TURN_BALANCE_KP = 0.06f;
    static constexpr float U_TURN_MAX_CORRECTION = 12.0f;
    static constexpr float U_TURN_RAD = 3.14159265359f;
    static constexpr float START_X_MM = 125.0f;
    static constexpr float START_Y_MM = -66.5f;
    static constexpr float START_THETA_RAD = 1.57079632679f;
    static constexpr float FINAL_X_MM = 125.0f;
    static constexpr float FINAL_Y_MM = -47.0f;
    static constexpr float FINAL_X_TOLERANCE_MM = 20.0f;
    static constexpr float FINAL_HEADING_RAD = 4.71238898038f;
    static constexpr float FINAL_HEADING_TOLERANCE_RAD = 0.43633231299f;
    static const unsigned long DEAD_END_PAUSE_MS = 1000;
    static const unsigned long WHITE_FORWARD_MS = 500;
    static const unsigned long LINE_REACQUIRE_CONFIRM_MS = 150;

    // Safety limits do not alter the nominal group experiment.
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
      DEAD_END_STOP = 4,
      TURNING_180 = 5,
      VALIDATION_COMPLETE = 6
    };

    uint8_t signal;
    Mode mode;
    TaskTimer_c update_timer;
    TaskTimer_c telemetry_timer;

    unsigned long recovery_start_ms;
    unsigned long white_start_ms;
    unsigned long validation_start_ms;
    unsigned long dead_end_detected_ms;
    unsigned long turn_start_ms;
    unsigned long turn_completed_ms;
    unsigned long line_reacquired_ms;
    unsigned long line_reacquire_candidate_ms;
    bool white_timer_active;
    bool returning_from_dead_end;
    bool first_right_junction_seen;
    bool first_right_junction_passed;
    bool line_reacquisition_pending;
    bool diagnostic_turn_only;
    float last_turn;
    float turn_start_heading;
    float turn_start_x;
    float turn_start_y;
    float turn_end_heading;
    float turn_end_x;
    float turn_end_y;
    int32_t turn_start_left_count;
    int32_t turn_start_right_count;
    uint8_t recovery_attempts;
    bool serial_header_sent;
    bool wifi_header_sent;

    bool lineDetected(const Robot_c &robot) const;
    bool centreLineDetected(const Robot_c &robot) const;
    bool deadEndPatternDetected(const Robot_c &robot) const;
    float wrappedHeadingError(float heading, float target) const;
    bool startAutomaticValidation(Robot_c &robot, RobotWifiAP_c &server,
      unsigned long now);
    bool beginValidationTurn(Robot_c &robot, RobotWifiAP_c &server,
      unsigned long now, const char* event_name);
    void runValidation(Robot_c &robot, RobotWifiAP_c &server,
      unsigned long now);
    void runMatchedLineFollower(Robot_c &robot, RobotWifiAP_c &server,
      unsigned long now, bool line_detected);
    void applyLineFollowingPWM(Robot_c &robot);
    void stopWithEvent(Robot_c &robot, RobotWifiAP_c &server,
      const char* event_name, unsigned long now);
    void publishEvent(RobotWifiAP_c &server, const char* event_name,
      unsigned long now);
    void publishTelemetry(Robot_c &robot, RobotWifiAP_c &server,
      unsigned long timestamp_ms);
};

#endif
