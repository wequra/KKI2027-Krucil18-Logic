#include "asv_fsm/mission_fsm.hpp"

#include <algorithm>

namespace asv_fsm
{

MissionFsm::MissionFsm(const FsmConfig & config)
: config_(config)
{
}

MissionTransitionResult MissionFsm::startMission(double now_sec)
{
  resetProgress();
  ++run_id_;
  run_started_at_sec_ = now_sec;
  paused_at_sec_ = 0.0;
  accumulated_pause_sec_ = 0.0;
  run_ended_elapsed_sec_ = 0.0;
  last_fault_ = FaultReason::NONE;
  state_ = MissionState::PRECHECK;
  return {true, "Entering PRECHECK (run_id=" + std::to_string(run_id_) + ")"};
}

MissionTransitionResult MissionFsm::abortMission()
{
  state_ = MissionState::ABORTED;
  return {true, "Mission ABORTED by operator"};
}

MissionTransitionResult MissionFsm::pauseMission()
{
  if (!isMissionActive()) {
    return {false, "Cannot pause: mission is not active"};
  }
  paused_from_state_ = state_;
  state_ = MissionState::PAUSED;
  return {true, std::string("Mission PAUSED from ") + toString(paused_from_state_)};
}

MissionTransitionResult MissionFsm::resumeMission()
{
  if (state_ != MissionState::PAUSED) {
    return {false, "Cannot resume: mission is not PAUSED"};
  }
  if (paused_from_state_ == MissionState::IDLE) {
    state_ = MissionState::PRECHECK;
    return {true, "Resuming via PRECHECK"};
  }
  state_ = paused_from_state_;
  return {true, std::string("Mission RESUMED to ") + toString(state_)};
}

MissionTransitionResult MissionFsm::resetToIdle()
{
  resetProgress();
  last_fault_ = FaultReason::NONE;
  state_ = MissionState::IDLE;
  return {true, "Mission reset to IDLE"};
}

FaultReason MissionFsm::checkHardwareFault(const HardwareStatus & hw, bool is_precheck) const
{
  if (hw.estop_active) {
    return FaultReason::ESTOP_TRIGGERED;
  }
  if (!hw.fcu_connected) {
    return FaultReason::FCU_DISCONNECTED;
  }
  if (!hw.rc_link_ok) {
    return FaultReason::RC_LINK_LOST;
  }
  if (hw.battery_voltage_v < config_.min_battery_voltage_v) {
    return FaultReason::LOW_BATTERY;
  }
  if (hw.drybox_temp_c > config_.max_drybox_temp_c) {
    return FaultReason::DRYBOX_OVERTEMP;
  }
  if (is_precheck) {
    if (!hw.oakd_camera_ok) {
      return FaultReason::OAKD_CAMERA_LOST;
    }
    if (!hw.compass_ok) {
      return FaultReason::COMPASS_LOST;
    }
    if (config_.require_armed_in_precheck && !hw.fcu_armed) {
      return FaultReason::FCU_DISCONNECTED;
    }
    if (config_.require_underwater_cam_in_precheck && !hw.underwater_cam_ok) {
      return FaultReason::OAKD_CAMERA_LOST;
    }
  }
  return FaultReason::NONE;
}

void MissionFsm::update(double now_sec, const HardwareStatus & hw)
{
  if (state_ == MissionState::PAUSED) {
    if (paused_at_sec_ <= 0.0) {
      paused_at_sec_ = now_sec;
    }
    // Even while paused, critical hardware faults escalate to FAILSAFE.
    const FaultReason fault = checkHardwareFault(hw, false);
    if (fault != FaultReason::NONE) {
      last_fault_ = fault;
      state_ = MissionState::FAILSAFE;
    }
    return;
  }

  if (paused_at_sec_ > 0.0) {
    accumulated_pause_sec_ += std::max(0.0, now_sec - paused_at_sec_);
    paused_at_sec_ = 0.0;
  }

  if (state_ == MissionState::PRECHECK) {
    const FaultReason fault = checkHardwareFault(hw, true);
    if (fault == FaultReason::NONE) {
      run_started_at_sec_ = now_sec;
      accumulated_pause_sec_ = 0.0;
      state_ = MissionState::NAVIGATING_BUOYS;
    } else if (fault == FaultReason::ESTOP_TRIGGERED ||
      fault == FaultReason::LOW_BATTERY ||
      fault == FaultReason::DRYBOX_OVERTEMP)
    {
      last_fault_ = fault;
      state_ = MissionState::FAILSAFE;
    } else {
      // Transient sensor startup (FCU/OAK-D/Compass): stay in PRECHECK and report reason.
      last_fault_ = fault;
    }
    return;
  }

  if (!isMissionActive()) {
    return;
  }

  const FaultReason fault = checkHardwareFault(hw, false);
  if (fault != FaultReason::NONE) {
    run_ended_elapsed_sec_ = elapsedSeconds(now_sec);
    last_fault_ = fault;
    state_ = MissionState::FAILSAFE;
    return;
  }

  if (elapsedSeconds(now_sec) >= config_.max_run_seconds) {
    run_ended_elapsed_sec_ = elapsedSeconds(now_sec);
    last_fault_ = FaultReason::MISSION_TIMEOUT;
    state_ = MissionState::TIMEOUT;
  }
}

bool MissionFsm::onBuoyGateCount(uint32_t gate_count, uint32_t source_run_id)
{
  if (state_ != MissionState::NAVIGATING_BUOYS || source_run_id != run_id_) {
    return false;
  }
  buoy_pairs_passed_ = std::min(gate_count, config_.total_buoy_pairs);
  if (buoy_pairs_passed_ >= config_.total_buoy_pairs) {
    state_ = MissionState::UNDERWATER_IMAGING;
    return true;
  }
  return false;
}

MissionTransitionResult MissionFsm::markUnderwaterCaptured(uint32_t source_run_id)
{
  if (state_ != MissionState::UNDERWATER_IMAGING || source_run_id != run_id_) {
    return {false, "Not in UNDERWATER_IMAGING or stale run_id"};
  }
  underwater_captured_ = true;
  state_ = MissionState::SURFACE_IMAGING;
  return {true, "Underwater captured -> SURFACE_IMAGING"};
}

MissionTransitionResult MissionFsm::markSurfaceCaptured(uint32_t source_run_id)
{
  if (state_ != MissionState::SURFACE_IMAGING || source_run_id != run_id_) {
    return {false, "Not in SURFACE_IMAGING or stale run_id"};
  }
  surface_captured_ = true;
  state_ = MissionState::DOCKING;
  return {true, "Surface captured -> DOCKING"};
}

MissionTransitionResult MissionFsm::markDockingCompleted(uint32_t source_run_id)
{
  if (state_ != MissionState::DOCKING || source_run_id != run_id_) {
    return {false, "Not in DOCKING or stale run_id"};
  }
  docking_completed_ = true;
  state_ = MissionState::COMPLETED;
  return {true, "Docking completed -> COMPLETED"};
}

void MissionFsm::triggerFailsafe(FaultReason reason, double now_sec)
{
  if (isMissionActive() || state_ == MissionState::PAUSED || state_ == MissionState::PRECHECK) {
    run_ended_elapsed_sec_ = elapsedSeconds(now_sec);
    last_fault_ = reason;
    state_ = MissionState::FAILSAFE;
  }
}

MissionTransitionResult MissionFsm::recordPenalty(PenaltyReason reason, double now_sec)
{
  (void)reason;
  if (!isMissionActive()) {
    return {false, "Cannot record penalty: no active run"};
  }

  ++penalty_count_;
  if (penalty_count_ > config_.max_penalties_before_reset) {
    resetProgress();
    ++run_id_;  // Forces all Level-2 controllers to clear gate_count & locks!
    run_started_at_sec_ = now_sec;
    accumulated_pause_sec_ = 0.0;
    paused_at_sec_ = 0.0;
    if (config_.pause_on_penalty_reset) {
      paused_from_state_ = MissionState::NAVIGATING_BUOYS;
      state_ = MissionState::PAUSED;
      return {true, "Penalties > 5: run reset (run_id=" + std::to_string(run_id_) +
        "), PAUSED for repositioning to START"};
    }
    state_ = MissionState::NAVIGATING_BUOYS;
    return {true, "Penalties > 5: run reset (run_id=" + std::to_string(run_id_) +
      ") directly to NAVIGATING_BUOYS"};
  }

  return {true, "Penalty recorded (" + std::to_string(penalty_count_) + "/" +
    std::to_string(config_.max_penalties_before_reset) + ")"};
}

bool MissionFsm::isMissionActive() const
{
  return state_ == MissionState::NAVIGATING_BUOYS ||
         state_ == MissionState::UNDERWATER_IMAGING ||
         state_ == MissionState::SURFACE_IMAGING ||
         state_ == MissionState::DOCKING;
}

double MissionFsm::elapsedSeconds(double now_sec) const
{
  if (state_ == MissionState::IDLE || state_ == MissionState::PRECHECK) {
    return 0.0;
  }
  if (state_ == MissionState::COMPLETED || state_ == MissionState::ABORTED ||
    state_ == MissionState::TIMEOUT || state_ == MissionState::FAILSAFE)
  {
    return run_ended_elapsed_sec_;
  }
  const double effective_now = (state_ == MissionState::PAUSED && paused_at_sec_ > 0.0) ?
    paused_at_sec_ : now_sec;
  return std::max(0.0, effective_now - run_started_at_sec_ - accumulated_pause_sec_);
}

LedStatus MissionFsm::recommendedLed() const
{
  switch (state_) {
    case MissionState::IDLE: return LedStatus::WHITE_IDLE;
    case MissionState::PRECHECK: return LedStatus::CYAN_PRECHECK;
    case MissionState::NAVIGATING_BUOYS:
    case MissionState::UNDERWATER_IMAGING:
    case MissionState::SURFACE_IMAGING:
    case MissionState::DOCKING:
      return LedStatus::GREEN_AUTONOMOUS;
    case MissionState::PAUSED: return LedStatus::YELLOW_PAUSED;
    case MissionState::COMPLETED: return LedStatus::BLUE_COMPLETED;
    case MissionState::ABORTED:
    case MissionState::TIMEOUT:
    case MissionState::FAILSAFE:
      return LedStatus::RED_FAULT_STOP;
  }
  return LedStatus::OFF;
}

void MissionFsm::resetProgress()
{
  buoy_pairs_passed_ = 0;
  penalty_count_ = 0;
  underwater_captured_ = false;
  surface_captured_ = false;
  docking_completed_ = false;
}

}  // namespace asv_fsm
