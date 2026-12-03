#ifndef ASV_FSM__MISSION_FSM_HPP_
#define ASV_FSM__MISSION_FSM_HPP_

#include <cstdint>
#include <string>

#include "asv_fsm/types.hpp"

namespace asv_fsm
{

struct MissionTransitionResult
{
  bool success{false};
  std::string message{};
};

/// Level-1 Mission FSM (ASV KKI 2027).
/// Fixes KKI 2026 baseline gaps:
/// - 1-to-1 clean enum order (NAVIGATING_BUOYS -> UNDERWATER -> SURFACE -> DOCKING)
/// - PRECHECK hardware verification (Pixhawk 6C, OAK-D Lite, M10 compass, 4S LiPo, E-stop)
/// - Real PAUSED / resume without losing gate count
/// - Synchronized run_id broadcast so Level-2 controllers reset cleanly on start / penalty > 5
/// - Distinct FAILSAFE state separate from manual ABORTED
class MissionFsm
{
public:
  explicit MissionFsm(const FsmConfig & config = FsmConfig{});

  /// Operator requests mission start (enters PRECHECK and increments run_id).
  MissionTransitionResult startMission(double now_sec);

  /// Operator aborts mission from any state.
  MissionTransitionResult abortMission();

  /// Pause an active mission state (preserves phase & gate_count).
  MissionTransitionResult pauseMission();

  /// Resume a paused mission back to its previous active phase.
  MissionTransitionResult resumeMission();

  /// Reset back to IDLE from terminal/paused states.
  MissionTransitionResult resetToIdle();

  /// Periodic evaluation (PRECHECK validation, hardware failsafe, run timeout).
  void update(double now_sec, const HardwareStatus & hw);

  /// Update gate count from BuoyGateFsm (guarded by run_id to ignore stale messages).
  bool onBuoyGateCount(uint32_t gate_count, uint32_t source_run_id);

  /// Explicit completion events from Level-2B controllers (guarded by run_id).
  MissionTransitionResult markUnderwaterCaptured(uint32_t source_run_id);
  MissionTransitionResult markSurfaceCaptured(uint32_t source_run_id);
  MissionTransitionResult markDockingCompleted(uint32_t source_run_id);

  /// Escalate an external fault (e.g. Level-2 maneuver timeout) into FAILSAFE.
  void triggerFailsafe(FaultReason reason, double now_sec);

  /// Record a KKI penalty (-5 pts). If penalties > max_penalties_before_reset (5),
  /// resets progress, increments run_id, and restarts run.
  MissionTransitionResult recordPenalty(PenaltyReason reason, double now_sec);

  // Accessors
  MissionState state() const { return state_; }
  MissionState pausedFromState() const { return paused_from_state_; }
  FaultReason lastFault() const { return last_fault_; }
  uint32_t runId() const { return run_id_; }
  uint32_t buoyPairsPassed() const { return buoy_pairs_passed_; }
  uint32_t totalBuoyPairs() const { return config_.total_buoy_pairs; }
  uint32_t penaltyCount() const { return penalty_count_; }
  int32_t penaltyScoreDelta() const { return -5 * static_cast<int32_t>(penalty_count_); }
  bool underwaterCaptured() const { return underwater_captured_; }
  bool surfaceCaptured() const { return surface_captured_; }
  bool dockingCompleted() const { return docking_completed_; }
  bool isMissionActive() const;
  double elapsedSeconds(double now_sec) const;
  LedStatus recommendedLed() const;

private:
  FaultReason checkHardwareFault(const HardwareStatus & hw, bool is_precheck) const;
  void resetProgress();

  FsmConfig config_;
  MissionState state_{MissionState::IDLE};
  MissionState paused_from_state_{MissionState::IDLE};
  FaultReason last_fault_{FaultReason::NONE};
  uint32_t run_id_{0};
  uint32_t buoy_pairs_passed_{0};
  uint32_t penalty_count_{0};
  bool underwater_captured_{false};
  bool surface_captured_{false};
  bool docking_completed_{false};
  double run_started_at_sec_{0.0};
  double paused_at_sec_{0.0};
  double accumulated_pause_sec_{0.0};
  double run_ended_elapsed_sec_{0.0};
};

}  // namespace asv_fsm

#endif  // ASV_FSM__MISSION_FSM_HPP_
