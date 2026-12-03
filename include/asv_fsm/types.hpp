#ifndef ASV_FSM__TYPES_HPP_
#define ASV_FSM__TYPES_HPP_

#include <cmath>
#include <cstdint>
#include <string>

namespace asv_fsm
{

/// Level-1 Mission FSM states (aligned 1-to-1 with KKI 2027 execution order).
enum class MissionState : uint8_t
{
  IDLE = 0,
  PRECHECK = 1,
  NAVIGATING_BUOYS = 2,
  UNDERWATER_IMAGING = 3,
  SURFACE_IMAGING = 4,
  DOCKING = 5,
  PAUSED = 6,
  COMPLETED = 7,
  ABORTED = 8,
  TIMEOUT = 9,
  FAILSAFE = 10
};

/// Level-2A Buoy Gate Controller FSM states.
enum class BuoyState : uint8_t
{
  STANDBY = 0,
  SEARCHING = 1,
  APPROACHING = 2,
  PASSING = 3,
  CLEARING_GATE = 4,
  BLIND_CORNERING_ARC = 5,
  TURN_STABILIZING = 6,
  FINISHED = 7,
  FAULT_STOP = 8
};

/// Level-2B Sub-Mission Controller modes.
enum class SubMissionMode : uint8_t
{
  UNDERWATER = 0,
  SURFACE = 1,
  DOCKING = 2
};

/// Level-2B Sub-Mission Controller internal states.
enum class SubMissionState : uint8_t
{
  INACTIVE = 0,
  SEARCHING = 1,
  APPROACHING = 2,
  STABILIZING = 3,
  COMPLETED = 4,
  FALLBACK_COMPLETED = 5,
  TIMED_OUT = 6
};

/// KKI arena course layout (determines Gate 3 & Gate 7 turn direction).
enum class CourseLayout : uint8_t
{
  LAYOUT_A = 0,  // Turn LEFT (-90 deg compass, +angular.z)
  LAYOUT_B = 1   // Turn RIGHT (+90 deg compass, -angular.z)
};

/// Penalty reasons matching KKI 2027 data contract (-5 pts each, >5 resets run).
enum class PenaltyReason : uint8_t
{
  BUOY_TOUCH = 0,
  BOUNDARY_VIOLATION = 1,
  OTHER = 2
};

/// Failsafe / precheck fault flags mapped to ASV 2027 electrical wiring.
enum class FaultReason : uint8_t
{
  NONE = 0,
  ESTOP_TRIGGERED = 1,      // MCB / XA2 (FMU PWM 1) / FlySky SwA
  FCU_DISCONNECTED = 2,     // Pixhawk 6C UART TELEM2 lost
  RC_LINK_LOST = 3,         // FlySky FS-iA6B iBUS lost -> ArduPilot HOLD
  LOW_BATTERY = 4,          // LiPo 4S Zeee via PM06 V2 POWER1
  DRYBOX_OVERTEMP = 5,      // DS18B20 sensor on Jetson GPIO
  OAKD_CAMERA_LOST = 6,     // OAK-D Lite USB 3.0 stream stale
  COMPASS_LOST = 7,         // Holybro M10 GPS2 heading stale
  MANEUVER_TIMEOUT = 8,     // Cornering / turn timeout exceeded
  MISSION_TIMEOUT = 9       // Run elapsed >= max_run_seconds
};

/// NeoPixel LED status color hint (FMU PWM 5 on Pixhawk 6C).
enum class LedStatus : uint8_t
{
  OFF = 0,
  WHITE_IDLE = 1,
  CYAN_PRECHECK = 2,
  GREEN_AUTONOMOUS = 3,
  YELLOW_PAUSED = 4,
  BLUE_COMPLETED = 5,
  RED_FAULT_STOP = 6
};

/// REP-103 planar velocity command: linear_x > 0 forward, angular_z > 0 left (CCW).
struct TwistCommand
{
  double linear_x{0.0};
  double angular_z{0.0};

  bool isFinite() const
  {
    return std::isfinite(linear_x) && std::isfinite(angular_z);
  }

  static TwistCommand stop() { return TwistCommand{0.0, 0.0}; }
};

/// Differential thrust output for 2x BlueRobotics T200 + ESC Basic 30A
/// (I/O PWM 1 = Left ESC, I/O PWM 2 = Right ESC).
struct DifferentialThrustOutput
{
  double left_norm{0.0};    // [-1.0, +1.0]
  double right_norm{0.0};   // [-1.0, +1.0]
  uint16_t left_pwm{1500};  // microseconds
  uint16_t right_pwm{1500}; // microseconds
};

/// Hardware & sensor health snapshot matching Wiring_Bergambar_ASV_2027 (v6).
struct HardwareStatus
{
  bool fcu_connected{false};       // Pixhawk 6C via UART TELEM2
  bool fcu_armed{false};           // ArduRover armed flag
  bool estop_active{false};        // E-stop XA2 (FMU PWM 1) or FlySky SwA
  bool rc_link_ok{true};           // FlySky FS-iA6B iBUS link
  bool oakd_camera_ok{false};      // OAK-D Lite (USB 3.0)
  bool underwater_cam_ok{false};   // Logitech C270 (USB 2.0)
  bool compass_ok{false};          // Holybro M10 (GPS2) heading valid
  bool rtk_fixed{false};           // H-RTK F9P Rover Lite (GPS1)
  double battery_voltage_v{16.0};  // 4S LiPo via PM06 V2 (nominal 14.8V, full 16.8V)
  double drybox_temp_c{35.0};      // DS18B20 temperature via Jetson GPIO
};

/// Tracked buoy gate candidate (supports both OAK-D Lite stereo depth & 2D pixel fallback).
struct GateObservation
{
  bool valid{false};
  std::string tracker_session{};
  int64_t red_id{-1};
  int64_t green_id{-1};
  bool red_visible{false};
  bool green_visible{false};

  // Normalized horizontal error [-1.0 (far left), +1.0 (far right)] of gate midpoint.
  double horizontal_error{0.0};
  // Pixel radius fallback (pixels).
  double red_radius_px{0.0};
  double green_radius_px{0.0};
  // OAK-D Lite stereo depth in meters (<= 0 means depth unavailable -> fallback to pixel radius).
  double gate_depth_m{-1.0};
  // Relative forward coordinate X in base_link (meters; < 0 means gate behind bow).
  double gate_x_rel_m{0.0};
  bool has_metric_pose{false};
  double timestamp_sec{0.0};
};

/// Single target observation for underwater, surface, or docking sub-missions.
struct TargetObservation
{
  bool detected{false};
  double horizontal_error{0.0};  // [-1.0, +1.0]
  double width_ratio{0.0};       // bbox_width / image_width in [0.0, 1.0]
  double depth_m{-1.0};          // OAK-D Lite stereo depth (docking/surface), <=0 if unavailable
  bool has_valid_frame{true};
  double timestamp_sec{0.0};
};

/// Unified configuration parameters for all FSM layers and hardware limits.
struct FsmConfig
{
  // Mission Level-1
  uint32_t total_buoy_pairs{10};
  uint32_t max_penalties_before_reset{5};
  double max_run_seconds{1200.0};
  bool pause_on_penalty_reset{true};
  bool require_armed_in_precheck{false};
  bool require_underwater_cam_in_precheck{false};

  // Hardware safety thresholds (ASV 2027 wiring)
  double min_battery_voltage_v{13.6};  // 3.4V/cell for 4S LiPo Zeee
  double max_drybox_temp_c{65.0};      // DS18B20 thermal shutdown threshold

  // Buoy Gate Level-2A
  CourseLayout course_layout{CourseLayout::LAYOUT_A};
  int candidate_confirm_frames{3};
  int approaching_lost_frames_tolerance{6};
  int partial_gate_recovery_frames{12};
  int lost_frames_for_pass{8};
  double min_passing_duration_s{0.6};  // Anti-wave-occlusion confirmation
  double pass_radius_threshold_px{50.0};
  double pass_depth_threshold_m{2.2};  // OAK-D Lite stereo depth trigger
  double passed_gate_suppression_s{30.0};

  double max_linear_speed{0.8};
  double max_yaw_rate{1.0};
  double heading_kp{1.5};
  double speed_reduction_factor{0.6};
  double first_gate_search_speed{0.30};
  double search_linear_speed{0.15};
  double passing_linear_speed{0.30};
  double recovery_linear_speed{0.15};
  double recovery_yaw_rate{0.35};

  // Gate 3 & 7 cornering
  bool use_blind_arc_preemption{true};
  int preemption_confirm_frames{2};
  double gate_clear_time_s{2.0};
  double clear_forward_speed{0.30};
  double clear_heading_kp{0.02};
  double turn_angle_deg{90.0};
  double turn_forward_speed{0.20};
  double turn_angular_command{0.40};
  double turn_heading_tolerance_deg{5.0};
  int turn_stable_samples{5};
  double detection_timeout_s{1.0};
  double heading_timeout_s{1.0};
  double turn_timeout_s{30.0};

  // Sub-Mission Level-2B
  double uw_search_timeout_s{10.0};
  double surface_search_timeout_s{20.0};
  double docking_search_timeout_s{25.0};
  double sub_search_linear{0.05};
  double sub_search_angular{0.12};
  double sub_center_tolerance{0.10};
  double sub_stabilize_s{0.75};
  int uw_consistent_frames{3};
  double surface_capture_width_ratio{0.25};
  double dock_near_width_ratio{0.18};
  double dock_contact_width_ratio{0.38};
  double dock_contact_depth_m{0.85};  // OAK-D Lite close-range docking trigger
  double dock_near_speed_ratio{0.40};
  double dock_final_speed_ratio{0.20};

  // Command Mux & T200 Differential ESC
  double mux_command_timeout_s{0.5};
  double mux_mission_state_timeout_s{2.5};
  double actuator_deadman_timeout_s{0.75};
  uint16_t pwm_min{1200};
  uint16_t pwm_trim{1500};
  uint16_t pwm_max{1800};
  uint16_t esc_deadband_us{25};  // Basic 30A / T200 deadband around 1500us
};

inline const char * toString(MissionState s)
{
  switch (s) {
    case MissionState::IDLE: return "IDLE";
    case MissionState::PRECHECK: return "PRECHECK";
    case MissionState::NAVIGATING_BUOYS: return "NAVIGATING_BUOYS";
    case MissionState::UNDERWATER_IMAGING: return "UNDERWATER_IMAGING";
    case MissionState::SURFACE_IMAGING: return "SURFACE_IMAGING";
    case MissionState::DOCKING: return "DOCKING";
    case MissionState::PAUSED: return "PAUSED";
    case MissionState::COMPLETED: return "COMPLETED";
    case MissionState::ABORTED: return "ABORTED";
    case MissionState::TIMEOUT: return "TIMEOUT";
    case MissionState::FAILSAFE: return "FAILSAFE";
  }
  return "UNKNOWN";
}

inline const char * toString(BuoyState s)
{
  switch (s) {
    case BuoyState::STANDBY: return "STANDBY";
    case BuoyState::SEARCHING: return "SEARCHING";
    case BuoyState::APPROACHING: return "APPROACHING";
    case BuoyState::PASSING: return "PASSING";
    case BuoyState::CLEARING_GATE: return "CLEARING_GATE";
    case BuoyState::BLIND_CORNERING_ARC: return "BLIND_CORNERING_ARC";
    case BuoyState::TURN_STABILIZING: return "TURN_STABILIZING";
    case BuoyState::FINISHED: return "FINISHED";
    case BuoyState::FAULT_STOP: return "FAULT_STOP";
  }
  return "UNKNOWN";
}

inline const char * toString(SubMissionState s)
{
  switch (s) {
    case SubMissionState::INACTIVE: return "INACTIVE";
    case SubMissionState::SEARCHING: return "SEARCHING";
    case SubMissionState::APPROACHING: return "APPROACHING";
    case SubMissionState::STABILIZING: return "STABILIZING";
    case SubMissionState::COMPLETED: return "COMPLETED";
    case SubMissionState::FALLBACK_COMPLETED: return "FALLBACK_COMPLETED";
    case SubMissionState::TIMED_OUT: return "TIMED_OUT";
  }
  return "UNKNOWN";
}

inline const char * toString(FaultReason f)
{
  switch (f) {
    case FaultReason::NONE: return "NONE";
    case FaultReason::ESTOP_TRIGGERED: return "ESTOP_TRIGGERED";
    case FaultReason::FCU_DISCONNECTED: return "FCU_DISCONNECTED";
    case FaultReason::RC_LINK_LOST: return "RC_LINK_LOST";
    case FaultReason::LOW_BATTERY: return "LOW_BATTERY";
    case FaultReason::DRYBOX_OVERTEMP: return "DRYBOX_OVERTEMP";
    case FaultReason::OAKD_CAMERA_LOST: return "OAKD_CAMERA_LOST";
    case FaultReason::COMPASS_LOST: return "COMPASS_LOST";
    case FaultReason::MANEUVER_TIMEOUT: return "MANEUVER_TIMEOUT";
    case FaultReason::MISSION_TIMEOUT: return "MISSION_TIMEOUT";
  }
  return "UNKNOWN";
}

/// Wrap angle in degrees into [-180, +180).
inline double wrapDegrees(double degrees)
{
  return degrees - 360.0 * std::floor((degrees + 180.0) / 360.0);
}

/// Compass target heading in [0, 360). Layout A = left (-angle), Layout B = right (+angle).
inline double compassTargetHeading(double start_deg, double turn_angle_deg, CourseLayout layout)
{
  const double delta = (layout == CourseLayout::LAYOUT_A) ? -turn_angle_deg : turn_angle_deg;
  double target = wrapDegrees(start_deg + delta);
  if (target < 0.0) {
    target += 360.0;
  }
  return target;
}

}  // namespace asv_fsm

#endif  // ASV_FSM__TYPES_HPP_
