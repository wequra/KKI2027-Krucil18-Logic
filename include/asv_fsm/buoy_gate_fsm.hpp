#ifndef ASV_FSM__BUOY_GATE_FSM_HPP_
#define ASV_FSM__BUOY_GATE_FSM_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "asv_fsm/types.hpp"

namespace asv_fsm
{

/// Level-2A Buoy Gate Controller FSM.
/// Fixes KKI 2026 baseline gaps:
/// - Gated by MissionState::NAVIGATING_BUOYS (stays in STANDBY when IDLE/PAUSED)
/// - Synchronizes full reset on MissionFsm run_id change
/// - Supports OAK-D Lite stereo depth for near-gate & passing confirmation (pixel fallback)
/// - Supports BLIND_CORNERING_ARC + Visual Preemption on Gate 3 & 7
class BuoyGateFsm
{
public:
  explicit BuoyGateFsm(const FsmConfig & config = FsmConfig{});

  /// Synchronize mission state & run_id from MissionFsm.
  void syncMission(MissionState mission_state, uint32_t run_id);

  /// Feed latest Holybro M10 compass heading (degrees, 0=N, CW positive).
  void onHeading(double heading_deg, double now_sec);

  /// Feed latest tracked gate observation (OAK-D Lite + YOLO/ByteTrack).
  void onGateObservation(const GateObservation & obs, double now_sec);

  /// Periodic control step (e.g. 20 Hz / 50 ms). Returns REP-103 TwistCommand.
  TwistCommand update(double dt_sec, double now_sec);

  /// Explicit full reset (also triggered automatically when run_id changes).
  void reset();

  BuoyState state() const { return state_; }
  uint32_t gateCount() const { return gate_count_; }
  uint32_t activeRunId() const { return active_run_id_; }
  bool hasManeuverFault() const { return maneuver_fault_; }
  double turnTargetHeadingDeg() const { return turn_target_heading_deg_; }

private:
  struct RetiredGate
  {
    std::string session;
    int64_t red_id{-1};
    int64_t green_id{-1};
    double retired_at_sec{0.0};
  };

  bool isRetired(const GateObservation & obs, double now_sec) const;
  void pruneRetired(double now_sec);
  bool isNearGate(const GateObservation & obs) const;
  bool isSameGate(const GateObservation & a, const GateObservation & b) const;
  bool isManeuverState() const;
  void markGatePassed(double now_sec);
  void enterSearching();
  void clearLocks();
  TwistCommand computeApproachCmd(double error_x) const;

  FsmConfig config_;
  BuoyState state_{BuoyState::STANDBY};
  MissionState mission_state_{MissionState::IDLE};
  uint32_t active_run_id_{0};
  uint32_t gate_count_{0};

  // Detection / lock state
  bool has_lock_{false};
  GateObservation locked_gate_{};
  GateObservation pending_gate_{};
  int candidate_confirm_count_{0};
  int preemption_confirm_count_{0};
  int approach_lost_frames_{0};
  int pass_lost_frames_{0};
  double passing_elapsed_sec_{0.0};
  std::string last_session_{};
  std::vector<RetiredGate> retired_gates_;

  // Watchdog & compass state
  double last_obs_time_sec_{-1.0};
  bool has_heading_{false};
  double heading_deg_{0.0};
  double last_heading_time_sec_{-1.0};

  // Gate 3 & 7 maneuver state
  bool clear_heading_captured_{false};
  double clear_heading_deg_{0.0};
  double clear_elapsed_sec_{0.0};
  double turn_started_sec_{0.0};
  double turn_target_heading_deg_{0.0};
  int stable_heading_samples_{0};
  bool maneuver_fault_{false};

  TwistCommand last_cmd_{};
};

}  // namespace asv_fsm

#endif  // ASV_FSM__BUOY_GATE_FSM_HPP_
